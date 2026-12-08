// STEM_V3 firmware: drives the 5-bar seat linkage (three reversed Eyou
// CANopen/DS402 actuator pairs over CAN) and exposes it over native USB as an
// espp "dispatcher" device. The USB vendor (WebUSB) and CDC (Web Serial) streams each carry
// stream_frame traffic routed by module id:
//
//   module 0 -> OTA        (standard espp ota_stream protocol -> ota_console)
//   module 4 -> core dump  (espp::CoreDumpService               -> coredump_console)
//   module 7 -> STEM       (this project's protocol             -> web/stem_console.html)
//
// plus dispatcher capability discovery (module 0xFF) so the espp Device Hub
// lists all three. The interactive CLI stays on the console (USB-Serial-JTAG /
// UART0), which on the ESP32-P4 has its own PHY and coexists with TinyUSB on
// the USB-OTG HS port.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <atomic>
#include <cstdlib>
#include <cstring>
#include <cstdio>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "can_bus.hpp"
#include "cli.hpp"
#include "coredump.hpp"
#include "coredump_service.hpp"
#include "detail/ota_stream_protocol.hpp"
#include "dispatcher.hpp"
#include "esp32-p4-eth.hpp"
#include "eyou_motor.hpp"
#include "logger.hpp"
#include "messages.hpp"
#include "ota.hpp"
#include "rtps_participant.hpp"
#include "stem_controller.hpp"
#include "stem_module.hpp"
#include "stem_seat.hpp"
#include "stream_frame.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "task.hpp"
#include "usb_device.hpp"

using namespace std::chrono_literals;

namespace {

// pid.codes VID 0x1209 (espp default) with a PID distinct from the espp examples
// (0x0d32 ota, 0x0d34 haptics, 0x0d36 coredump); the web consoles filter by VID.
constexpr uint16_t kUsbPid = 0x0d3a;
// Named by TWAI function, the way CanBus(rx_gpio, tx_gpio) takes them: RX from
// the transceiver's RXD on GPIO 16, TX to its TXD on GPIO 17 (the wiring every
// project in this repository uses on the P4-ETH). The previous names had them
// the other way round and relied on the call swapping them back.
constexpr gpio_num_t kCanRxGpio = GPIO_NUM_16;
constexpr gpio_num_t kCanTxGpio = GPIO_NUM_17;

// Torque limit (0x6072, per-thousand of the rated torque): written to every
// motor before the drives are enabled, raised later from the console / CLI up
// to the menuconfig ceiling (see Kconfig.projbuild).
constexpr uint16_t kMaxTorquePermille = CONFIG_STEM_MAX_TORQUE_PERMILLE;
constexpr uint16_t kBootTorquePermille =
    std::min<uint16_t>(CONFIG_STEM_BOOT_TORQUE_PERMILLE, kMaxTorquePermille);

using Transport = stem::StemModule::Transport;
using Frame = espp::stream_frame::Frame;
using send_fn = stem::StemModule::send_fn;
namespace otap = espp::detail::ota_stream;

// A well-behaved host keeps one frame in flight per stream; cap the RX queue so a
// misbehaving one cannot exhaust RAM while the worker blocks in flash operations.
constexpr size_t kMaxQueuedRxBytes = 8 * espp::stream_frame::kMaxFrameSize;

// If telemetry sends keep failing for this long the host stopped draining the
// endpoint (tab closed / frozen): pause the stream instead of flooding a full
// FIFO and burying the next connect's replies.
constexpr auto kTelemetryStallTimeout = 2s;
} // namespace

extern "C" void app_main(void) {
  auto &board = espp::Esp32P4Eth::get();
  espp::Logger logger({.tag = "STEM", .level = espp::Logger::Verbosity::INFO});
  logger.info("Bootup");

  // --------------------------------------------------------------------------
  // Previous-crash report (flash core dump) and OTA state
  // --------------------------------------------------------------------------
  espp::CoreDump core_dump;
  const std::string crash_report = core_dump.format_report();
  if (!crash_report.empty()) {
    logger.error("Previous abnormal reset:\n{}", crash_report);
  }

  espp::Ota ota({.reject_same_version = false, .log_level = espp::Logger::Verbosity::INFO});
  const auto running = ota.running_app_description();
  logger.info("Running '{}' version '{}' (built {} {}, IDF {}) from partition '{}'",
              running.project_name, running.version, running.date, running.time,
              running.idf_version, ota.running_partition_label());

  std::mutex ethernet_ip_mutex;
  std::string ethernet_ip;
  espp::Esp32P4Eth::EthernetConfig ethernet_config{};
  ethernet_config.mode = espp::Esp32P4Eth::DhcpMode::CLIENT;
  ethernet_config.on_got_ip = [&](esp_ip4_addr_t ip) {
    std::lock_guard<std::mutex> lock(ethernet_ip_mutex);
    ethernet_ip =
        std::to_string(esp_ip4_addr1_16(&ip)) + "." + std::to_string(esp_ip4_addr2_16(&ip)) + "." +
        std::to_string(esp_ip4_addr3_16(&ip)) + "." + std::to_string(esp_ip4_addr4_16(&ip));
  };
  if (!board.initialize_ethernet(ethernet_config)) {
    logger.error("Failed to initialize Ethernet");
  } else {
    logger.info("Ethernet initialized as DHCP client");
  }

  // --------------------------------------------------------------------------
  // CAN bus and the seat (motors, pairs, controller, swivel, joystick jog,
  // heartbeat, motion task): stem_seat.hpp, shared with the chair build
  // (base_linkage), which runs the same seat next to the base on one board.
  // --------------------------------------------------------------------------
  CanBus can_bus(kCanRxGpio, kCanTxGpio);
  // the seat's motors register their CAN receivers in its constructor, before
  // start_bus() brings the bus up
  stem::StemSeat seat({
      .can_bus = can_bus,
      .max_torque_permille = kMaxTorquePermille,
      .boot_torque_permille = kBootTorquePermille,
      .log_level = espp::Logger::Verbosity::INFO,
  });
  const bool can_ok = seat.start_bus();
  seat.boot();
  seat.start_tasks();
  auto &controller = seat.controller();
  auto &seat_swivel = seat.swivel();


  // --------------------------------------------------------------------------
  // RTPS: on_got_ip runs in the event loop, so it is brought up from this task.
  // Started after the motors exist because the subscribers command them.
  // --------------------------------------------------------------------------
  std::unique_ptr<espp::RtpsParticipant> rtps_participant;
  espp::Task rtps_task(
      {.callback = [&](std::mutex &m, std::condition_variable &cv) -> bool {
         std::string ip;
         {
           std::lock_guard<std::mutex> lock(ethernet_ip_mutex);
           ip = ethernet_ip;
         }
         if (ip.empty()) {
           std::unique_lock<std::mutex> lock(m);
           cv.wait_for(lock, 100ms);
           return false;
         }
         logger.info("Ethernet got IP {}; starting RTPS", ip);
         auto participant = std::make_unique<espp::RtpsParticipant>(espp::RtpsParticipant::Config{
             .interface_address = ip,
             .log_level = espp::Logger::Verbosity::INFO,
         });
         if (!participant->start()) {
           logger.error("Failed to start RTPS on {}", ip);
           return true;
         }
         rtps_participant = std::move(participant);
         logger.info("RTPS participant started on {}", ip);
         seat.attach_rtps(*rtps_participant); // seat + swivel joystick subscribers
         return true;
       },
       .task_config = {.name = "stem_rtps", .stack_size_bytes = 8192}});
  rtps_task.start();

  // --------------------------------------------------------------------------
  // USB composite device: vendor / WebUSB + CDC, each an independent frame stream
  // --------------------------------------------------------------------------
  espp::UsbDevice::Config usb_cfg;
  usb_cfg.pid = kUsbPid;
  usb_cfg.manufacturer = "rammp";
  usb_cfg.product = "STEM Linkage";
  usb_cfg.log_level = espp::Logger::Verbosity::INFO;
  espp::UsbDevice::CdcFunction cdc;
  cdc.interface_name = "STEM Linkage (serial frames)";
  usb_cfg.cdc = cdc;
  espp::UsbDevice::VendorFunction vendor;
  vendor.interface_name = "STEM Linkage (WebUSB)";
  vendor.webusb = true; // BOS / WebUSB / MS OS 2.0 descriptors
  // Chrome offers this on plug-in; the hosted hub discovers the modules and
  // links the stock OTA / core-dump consoles (see web/README.md for the STEM
  // console, which is served locally next to a copy of the hub).
  vendor.landing_page_url = "esp-cpp.github.io/espp/apps/dispatcher_hub.html";
  usb_cfg.vendor = vendor;
  espp::UsbDevice usb(usb_cfg);

  // One TX mutex per stream: replies (RX worker), telemetry and discovery all write.
  std::mutex vendor_tx_mutex, cdc_tx_mutex;
  auto send_vendor = [&](std::span<const uint8_t> frame) -> bool {
    if (frame.empty())
      return true;
    std::lock_guard<std::mutex> lock(vendor_tx_mutex);
    std::error_code ec;
    if (!usb.write_vendor(frame, ec)) {
      logger.warn_rate_limited("USB vendor TX dropped {}-byte frame: {}", frame.size(),
                               ec.message());
      return false;
    }
    return true;
  };
  auto send_cdc = [&](std::span<const uint8_t> frame) -> bool {
    if (frame.empty())
      return true;
    std::lock_guard<std::mutex> lock(cdc_tx_mutex);
    std::error_code ec;
    if (!usb.write_cdc(frame, ec)) {
      logger.warn_rate_limited("USB CDC TX dropped {}-byte frame: {}", frame.size(), ec.message());
      return false;
    }
    return true;
  };
  auto sender = [&](Transport transport) -> send_fn {
    return transport == Transport::Vendor ? send_fn(send_vendor) : send_fn(send_cdc);
  };

  // RX bytes arrive in the TinyUSB task context: queue them (tagged by stream)
  // and dispatch from the worker below (OTA flash erase / core-dump erase can
  // block for a long time and must not stall the USB stack).
  std::mutex rx_mutex;
  std::condition_variable rx_cv;
  std::deque<std::pair<Transport, std::vector<uint8_t>>> rx_queue;
  size_t rx_queued_bytes = 0;
  std::array<bool, stem::StemModule::kTransportCount> rx_dropped{};
  auto enqueue_rx = [&](Transport transport, std::span<const uint8_t> data) {
    {
      std::lock_guard<std::mutex> lock(rx_mutex);
      if (rx_queued_bytes + data.size() > kMaxQueuedRxBytes) {
        rx_dropped[static_cast<size_t>(transport)] = true; // worker resyncs that stream
        return;
      }
      rx_queue.emplace_back(transport, std::vector<uint8_t>(data.begin(), data.end()));
      rx_queued_bytes += data.size();
    }
    rx_cv.notify_one();
  };
  usb.set_vendor_receive_callback(
      [&](std::span<const uint8_t> data) { enqueue_rx(Transport::Vendor, data); });
  usb.set_cdc_receive_callback(
      [&](std::span<const uint8_t> data) { enqueue_rx(Transport::Cdc, data); });

  std::error_code usb_ec;
  const bool usb_ok = usb.initialize(usb_ec);
  if (!usb_ok) {
    logger.error("USB device failed to initialize: {} (web console / OTA / core dump "
                 "unavailable; CLI and motors still run)",
                 usb_ec.message());
  }

  // --------------------------------------------------------------------------
  // Protocol modules on each stream's dispatcher
  // --------------------------------------------------------------------------
  espp::Dispatcher vendor_dispatcher, cdc_dispatcher;
  espp::CoreDumpService vendor_coredump(
      core_dump, {.send = [&](std::span<const uint8_t> f) { send_vendor(f); },
                  .log_level = espp::Logger::Verbosity::INFO});
  espp::CoreDumpService cdc_coredump(core_dump,
                                     {.send = [&](std::span<const uint8_t> f) { send_cdc(f); },
                                      .log_level = espp::Logger::Verbosity::INFO});
  stem::StemModule stem_module({
      .controller = controller,
      .swivel = &seat_swivel,
      .app = {.project = running.project_name,
              .version = running.version,
              .build = running.date + " " + running.time,
              .idf = running.idf_version},
      .log_level = espp::Logger::Verbosity::INFO,
  });
  std::atomic<bool> restart_pending{false};

  // --- OTA (module 0): the standard espp ota_stream handling, replying on the
  //     stream the request came in on, so a plain ota_console can update us.
  auto handle_ota_frame = [&](const Frame &frame, const send_fn &send) {
    auto ota_error = [&](const std::error_code &err, const std::string &ctx) {
      send(otap::make_error(static_cast<uint32_t>(err.value()), ctx + ": " + err.message()));
    };
    std::error_code ec;
    switch (static_cast<otap::MessageType>(frame.type)) {
    case otap::MessageType::Begin: {
      const auto image_size = otap::parse_u32_payload(frame);
      if (!image_size.has_value()) {
        ota_error(std::make_error_code(std::errc::invalid_argument), "malformed BEGIN");
        break;
      }
      if (ota.begin(*image_size, ec))
        send(otap::make_ok(0));
      else
        ota_error(ec, "OTA begin failed");
      break;
    }
    case otap::MessageType::Data:
      if (!ota.session_active()) {
        ota_error(std::make_error_code(std::errc::operation_not_permitted),
                  "no update session (send BEGIN first)");
        break;
      }
      if (ota.write(frame.payload, ec))
        send(otap::make_ok(static_cast<uint32_t>(ota.bytes_written())));
      else
        ota_error(ec, "OTA write failed"); // write() aborted the session on failure
      break;
    case otap::MessageType::Finish: {
      if (!ota.session_active()) {
        ota_error(std::make_error_code(std::errc::operation_not_permitted),
                  "no update session (send BEGIN first)");
        break;
      }
      const auto written = static_cast<uint32_t>(ota.bytes_written());
      if (ota.finish(ec)) {
        send(otap::make_ok(written));
        restart_pending = true; // reply first; the worker restarts shortly
      } else {
        ota_error(ec, "OTA finish (validate/activate) failed");
      }
      break;
    }
    case otap::MessageType::Abort: {
      if (!ota.session_active()) {
        ota_error(std::make_error_code(std::errc::operation_not_permitted),
                  "no update session to abort");
        break;
      }
      const auto written = static_cast<uint32_t>(ota.bytes_written());
      if (ota.abort(ec))
        send(otap::make_ok(written));
      else
        ota_error(ec, "OTA abort failed");
      break;
    }
    default:
      ota_error(std::make_error_code(std::errc::not_supported), "unknown OTA message");
      break;
    }
  };

  // Register the three modules on a stream's dispatcher. Every handler gates on
  // !is_reply() so an echoed reply can never re-enter it.
  auto register_modules = [&](espp::Dispatcher &dispatcher, Transport transport,
                              espp::CoreDumpService &coredump_service) {
    const send_fn send = sender(transport);
    dispatcher.register_module(otap::kModule,
                               [&, send](const Frame &frame) {
                                 if (!frame.is_reply())
                                   handle_ota_frame(frame, send);
                               },
                               {.name = "OTA",
                                .app = "ota_console.html",
                                .description = "Firmware update over USB",
                                .protocol = "espp.ota",
                                .protocol_version = 1});
    dispatcher.register_module(espp::CoreDumpService::kModule,
                               [&coredump_service](const Frame &frame) {
                                 if (!frame.is_reply())
                                   coredump_service.handle_frame(frame.type, frame.payload);
                               },
                               {.name = "Core Dump",
                                .app = "coredump_console.html",
                                .description = "Inspect the last crash core dump",
                                .protocol = "espp.coredump",
                                .protocol_version = 1});
    dispatcher.register_module(
        stem_proto::kModule,
        [&, send, transport](const Frame &frame) {
          if (!frame.is_reply())
            stem_module.handle_frame(frame, transport, send);
        },
        stem::StemModule::module_info());
    dispatcher.set_device_info(usb_cfg.product, running.version);
    dispatcher.serve_discovery([send](std::span<const uint8_t> f) { send(f); });
  };
  register_modules(vendor_dispatcher, Transport::Vendor, vendor_coredump);
  register_modules(cdc_dispatcher, Transport::Cdc, cdc_coredump);

  auto dispatcher_for = [&](Transport transport) -> espp::Dispatcher & {
    return transport == Transport::Vendor ? vendor_dispatcher : cdc_dispatcher;
  };

  espp::Task rx_task(
      {.callback = [&](std::mutex &, std::condition_variable &) -> bool {
         std::deque<std::pair<Transport, std::vector<uint8_t>>> chunks;
         std::array<bool, stem::StemModule::kTransportCount> dropped{};
         {
           std::unique_lock<std::mutex> lock(rx_mutex);
           rx_cv.wait_for(lock, 100ms, [&] { return !rx_queue.empty(); });
           std::swap(chunks, rx_queue);
           rx_queued_bytes = 0;
           dropped = rx_dropped;
           rx_dropped = {};
         }
         for (size_t i = 0; i < dropped.size(); ++i) {
           if (!dropped[i])
             continue;
           // Bytes were lost on this stream: any in-flight frame / OTA image is
           // unusable. Resync the parser and tell the host so it does not wait
           // for its own timeout.
           const auto transport = static_cast<Transport>(i);
           dispatcher_for(transport).reset();
           if (ota.session_active()) {
             std::error_code abort_ec;
             ota.abort(abort_ec);
             sender(transport)(otap::make_error(
                 static_cast<uint32_t>(std::make_error_code(std::errc::no_buffer_space).value()),
                 "RX overflow: frames dropped, update aborted"));
           } else {
             sender(transport)(stem_proto::make_error(
                 stem_proto::Msg::GetState,
                 static_cast<uint32_t>(std::make_error_code(std::errc::no_buffer_space).value()),
                 "RX overflow: frames dropped -- wait for replies between commands"));
           }
         }
         for (const auto &[transport, bytes] : chunks) {
           dispatcher_for(transport).feed(bytes);
         }
         if (restart_pending) {
           std::this_thread::sleep_for(750ms); // let the final OK reach the host
           ota.restart();
         }
         return false; // don't stop the task
       },
       .task_config = {.name = "stem_usb_rx", .stack_size_bytes = 8192}});

  // --------------------------------------------------------------------------
  // Telemetry streaming (per stream: its own device-side period and deadline)
  // --------------------------------------------------------------------------
  using TelemetryClock = std::chrono::steady_clock;
  std::array<TelemetryClock::time_point, stem::StemModule::kTransportCount> telemetry_stall_start{};
  std::array<TelemetryClock::time_point, stem::StemModule::kTransportCount> telemetry_next_send{};
  constexpr auto kTelemetryIdlePoll = 100ms; // how soon a newly enabled stream is noticed
  espp::Task telemetry_task(
      {.callback = [&](std::mutex &m, std::condition_variable &cv) -> bool {
         const auto now = TelemetryClock::now();
         auto wake = now + kTelemetryIdlePoll;
         // one snapshot per tick, and only when some stream is due: the status
         // reads it costs are blocking CAN transactions
         std::optional<decltype(controller.snapshot(true))> state;
         // Pause while an OTA transfer runs so the bulk pipes carry only the
         // flow-controlled OTA replies.
         const bool paused = ota.session_active();
         for (size_t i = 0; i < stem::StemModule::kTransportCount; ++i) {
           const auto transport = static_cast<Transport>(i);
           if (!stem_module.streaming(transport))
             continue;
           const char *name = transport == Transport::Vendor ? "WebUSB" : "CDC";
           const bool connected =
               transport == Transport::Vendor ? usb.is_vendor_connected() : usb.is_cdc_connected();
           auto &stall_start = telemetry_stall_start[i];
           if (!connected) {
             // An abrupt disconnect ends the stream with its session: no more
             // snapshots for nobody, and a reconnecting host starts clean
             // (its own SET_STREAMING) instead of inheriting this one.
             stem_module.set_streaming(transport, false);
             stall_start = {};
             if (transport == Transport::Vendor)
               usb.vendor_write_clear();
             else
               usb.cdc_write_clear();
             logger.info("Telemetry stopped on {}: the host disconnected", name);
             continue;
           }
           const auto period = std::chrono::milliseconds(stem_module.stream_period_ms(transport));
           auto &next_send = telemetry_next_send[i];
           if (next_send == TelemetryClock::time_point{} || next_send > now + period)
             next_send = now; // (re)started, or the period was shortened
           if (now < next_send) {
             wake = std::min(wake, next_send);
             continue;
           }
           next_send = now + period;
           wake = std::min(wake, next_send);
           if (paused)
             continue;
           if (!state)
             state = controller.snapshot(true);
           const auto frame =
               stem_module.build_state_frame(stem_proto::Msg::Telemetry, *state, transport);
           if (sender(transport)(frame)) {
             stall_start = {}; // queued OK -> the host is draining
           } else if (stall_start == TelemetryClock::time_point{}) {
             stall_start = now; // first drop -> start the stall clock
           } else if (now - stall_start > kTelemetryStallTimeout) {
             // The host abandoned the stream (a tab close does not unmount, so
             // the FIFO is not cleared for us): stop, and drop the backlog so a
             // reconnecting host reads a clean stream.
             stem_module.set_streaming(transport, false);
             stall_start = {};
             if (transport == Transport::Vendor)
               usb.vendor_write_clear();
             else
               usb.cdc_write_clear();
             logger.warn("Telemetry auto-paused on {}: the host stopped draining the endpoint",
                         name);
           }
         }
         {
           std::unique_lock<std::mutex> lock(m);
           cv.wait_until(lock, wake);
         }
         return false; // don't stop the task
       },
       // fmt-based rate-limited TX warnings need a few KB of stack
       .task_config = {.name = "stem_telemetry", .stack_size_bytes = 8192}});

  if (usb_ok) {
    rx_task.start();
    telemetry_task.start();
    logger.info("USB ready: WebUSB vendor + CDC frame streams (modules: OTA 0, core dump 4, "
                "STEM 7); open web/stem_console.html or https://{}",
                vendor.landing_page_url);
  }

  // With CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE an image booted right after an
  // OTA update is PENDING_VERIFY: CAN + USB brought up is this firmware's
  // health check, so mark it valid then, or the bootloader rolls back on the
  // next reset. An image that broke either subsystem is left PENDING (the
  // console still works for a look) and is rolled back by that next reset.
  if (ota.is_pending_verify()) {
    logger.warn("This image is PENDING VERIFY (first boot after an OTA update)");
    std::error_code ota_ec;
    if (!can_ok || !usb_ok) {
      logger.error("Self-check FAILED (CAN {}, USB {}): image left PENDING; the next reset "
                   "rolls back to the previous image",
                   can_ok ? "ok" : "FAILED", usb_ok ? "ok" : "FAILED");
    } else if (ota.mark_app_valid(ota_ec)) {
      logger.info("Self-check passed -> image marked VALID; rollback cancelled");
    } else {
      logger.error("Marking app valid failed ({}) -> rolling back", ota_ec.message());
      ota.mark_app_invalid_and_rollback(ota_ec); // reboots into the old image
    }
  }

  // --------------------------------------------------------------------------
  // Console CLI
  // --------------------------------------------------------------------------
  static auto cli = std::make_unique<cli::Cli>(seat.make_cli_menu("STEM"));
  std::thread([cli_ptr = cli.get()] {
    espp::Cli input(*cli_ptr);
    input.Start();
  }).detach();
  logger.info("CLI ready: set <pair> <deg>, move <x> <y>, home, tilt <deg>, stop, get, status, "
              "release, reset_fault, zero <pair|all>, zero_align <pair|all>, save_zero, read_zero, "
              "load_zero, check_zero, ik <x> <y>, ik_ref <x> <y>, swivel, swivel_move <deg> <speed>, "
              "swivel_jog <deg>, swivel_stop, swivel_zero <here|keep>, swivel_dir <1|-1>, "
              "swivel_protocol <2|3> <ok|force>, swivel_clear, swivel_set_id <old> <new> ok, import_stem_cal ok, "
              "torque_limit <Nm>, "
              "torque_limit_permille <n>, "
              "set_node_id <old> <new>, can, can_recover");

  bool have_ethernet_status = false;
  bool last_ethernet_status = false;
  bool cdc_was_connected = false;
  while (true) {
    const bool ethernet_status = board.is_ethernet_connected();
    if (!have_ethernet_status || ethernet_status != last_ethernet_status) {
      logger.info("Ethernet connected: {}", ethernet_status);
      last_ethernet_status = ethernet_status;
      have_ethernet_status = true;
    }
    // A terminal attaching to the CDC port missed the boot output; re-log the
    // previous-crash summary once per connection.
    const bool cdc_connected = usb_ok && usb.is_cdc_connected();
    if (cdc_connected && !cdc_was_connected && !crash_report.empty()) {
      logger.error("Previous abnormal reset:\n{}", crash_report);
    }
    cdc_was_connected = cdc_connected;
    std::this_thread::sleep_for(1s);
  }
}

// base_linkage firmware: the 6 wheel linkages of the Lift Drive - Holonomic base
// (4 corner 4-bars + 2 middle 5-bars, 8 Eyou PHU-25H-110 actuators, CANopen nodes
// 107..114) on the Waveshare ESP32-P4-ETH, exposed over native USB as an espp
// "dispatcher" device, the same way as STEM_V3. The USB vendor (WebUSB) and CDC
// (Web Serial) streams each carry stream_frame traffic routed by module id:
//
//   module 0 -> OTA        (standard espp ota_stream protocol -> ota_console)
//   module 4 -> core dump  (espp::CoreDumpService               -> coredump_console)
//   module 8 -> base       (this project's protocol             -> web/base_console.html)
//
// plus dispatcher discovery (module 0xFF). The interactive CLI stays on the UART0
// console (COM port of the board's USB-UART bridge).

#include "esp_app_desc.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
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

#include "base_controller.hpp"
#include "base_module.hpp"
#include "can_bus.hpp"
#include "ds402_velocity_motor.hpp"
#include "wheel_drive.hpp"
#include "drive_controller.hpp"
#include "ethernet.hpp"
#include "joystick_link.hpp"
#include "cli.hpp"
#include "coredump.hpp"
#include "coredump_service.hpp"
#include "detail/ota_stream_protocol.hpp"
#include "dispatcher.hpp"
#include "eyou_motor.hpp"
#include "logger.hpp"
#include "nvs.hpp"
#include "ota.hpp"
#include "stream_frame.hpp"
#include "task.hpp"
#include "usb_device.hpp"

using namespace std::chrono_literals;

namespace {

// pid.codes VID 0x1209 (espp default); PIDs in this repo: 0x0d3a STEM, 0x0d3c base.
constexpr uint16_t kUsbPid = 0x0d3c;
constexpr gpio_num_t kCanRxGpio = GPIO_NUM_16;
constexpr gpio_num_t kCanTxGpio = GPIO_NUM_17;
constexpr uint32_t kCanBitrate = 1'000'000;

constexpr uint16_t kMaxTorquePermille = CONFIG_BASE_MAX_TORQUE_PERMILLE;
constexpr uint16_t kBootTorquePermille =
    std::min<uint16_t>(CONFIG_BASE_BOOT_TORQUE_PERMILLE, kMaxTorquePermille);

using Transport = base::BaseModule::Transport;
using Frame = espp::stream_frame::Frame;
using send_fn = base::BaseModule::send_fn;
namespace otap = espp::detail::ota_stream;

constexpr size_t kMaxQueuedRxBytes = 8 * espp::stream_frame::kMaxFrameSize;
constexpr auto kTelemetryStallTimeout = 2s;
constexpr auto kWatchdogPeriod = 50ms;

std::string fmt_deg(float v) {
  if (!std::isfinite(v))
    return "     -";
  char s[16];
  std::snprintf(s, sizeof(s), "%8.2f", v);
  return s;
}

// Console CLI: the same operations the USB module exposes, on the same controller.
/// The joystick link's state for the console: 0 no link, 1 HMI heard, 2 HMI streaming the stick.
std::atomic<uint8_t> g_joystick_state{0};

base::DriveStatus drive_status(const base::DriveController &drive) {
  const auto s = drive.snapshot();
  base::DriveStatus d;
  d.mode = static_cast<uint8_t>(s.mode);
  d.state = static_cast<uint8_t>(s.state);
  d.source = static_cast<uint8_t>(s.source);
  d.holo_why = s.holo_why;
  d.fwd_why = s.fwd_why;
  d.last_stop = s.last_stop;
  d.vx = static_cast<float>(s.twist.vx);
  d.vy = static_cast<float>(s.twist.vy);
  d.wz_deg = static_cast<float>(s.twist.wz * 180.0 / M_PI);
  d.v_cap = static_cast<float>(s.caps.v_mps);
  d.w_cap_deg = static_cast<float>(s.caps.w_deg_s);
  d.scale = static_cast<float>(s.scale);
  d.joystick = g_joystick_state.load();
  return d;
}

std::unique_ptr<cli::Menu> make_cli_menu(base::BaseController &c, base::WheelDrive &wd, base::DriveController &dc) {
  auto menu = std::make_unique<cli::Menu>("base");
  menu->Insert(
      "scan",
      [&wd](std::ostream &out) {
        const auto hits = wd.scan(1, 127);
        out << hits.size() << " node(s) answered (107..114 skipped: the linkage motors)\n";
        for (const auto &h : hits) {
          char line[96];
          std::snprintf(line, sizeof(line), "  node %3u  device type 0x%08lX  vendor %s0x%08lX\n", h.node,
                        static_cast<unsigned long>(h.device_type), h.vendor_ok ? "" : "? ",
                        static_cast<unsigned long>(h.vendor));
          out << line;
        }
      },
      "Read-only CAN scan of nodes 1..127 (device type + vendor), skipping the linkage motors");
  menu->Insert(
      "wheel",
      [&wd](std::ostream &out, int wheel, float rpm) {
        std::string why;
        const auto r = wd.spin(static_cast<size_t>(wheel), rpm, why);
        out << base::WheelDrive::to_string(r) << (why.empty() ? "" : ": " + why)
            << " (stops after 0.5 s without a new command)\n";
      },
      "Spin one wheel briefly: wheel <0 FL|1 FR|2 ML|3 MR|4 RL|5 RR> <rpm, + = forward>");
  menu->Insert(
      "wheel_fwd",
      [&wd](std::ostream &out, int wheel, int sign) {
        std::string why;
        const auto r = wd.set_forward(static_cast<size_t>(wheel), static_cast<int8_t>(sign), why);
        out << base::WheelDrive::to_string(r) << (why.empty() ? "" : ": " + why) << "\n";
      },
      "Set which drive sign rolls a wheel forward (saved): wheel_fwd <0..5> <1|-1|0 = default>");
  menu->Insert(
      "wheels_off", [&wd](std::ostream &out) { out << (wd.disable_all() ? "every wheel drive off\n" : "see errors\n"); },
      "Every wheel drive off");
  menu->Insert(
      "drive",
      [&dc](std::ostream &out, const std::string &mode) {
        std::optional<base::drive::Mode> md;
        if (mode == "off") md = base::drive::Mode::Off;
        else if (mode == "holo") md = base::drive::Mode::Holonomic;
        else if (mode == "fwd") md = base::drive::Mode::ForwardDrive;
        else if (mode != "auto") { out << "drive <off|holo|fwd|auto>\n"; return; }
        const auto err = dc.set_mode(md, base::DriveController::Source::Console);
        out << (err.empty() ? std::string("drive mode ") + base::drive::mode_name(dc.mode()) : err) << "\n";
      },
      "Drive mode on / off: drive <off|holo|fwd|auto> (auto = the pose the robot is in)");
  menu->Insert(
      "dstat",
      [&dc](std::ostream &out) {
        const auto s = dc.snapshot();
        out << "mode " << base::drive::mode_name(s.mode) << ", state " << static_cast<int>(s.state)
            << (s.last_stop.empty() ? "" : " (" + s.last_stop + ")") << "\n  holonomic: "
            << (s.holo_why.empty() ? "ready" : s.holo_why) << "\n  forward drive: " << (s.fwd_why.empty() ? "ready" : s.fwd_why) << "\n";
      },
      "Drive mode status and why a mode is not ready");
  menu->Insert(
      "status",
      [&c](std::ostream &out) {
        const auto s = c.snapshot();
        out << "node  motor        state                  raw_deg  model_deg  torque(permille)\n";
        for (size_t i = 0; i < s.motors.size(); ++i) {
          const auto &m = s.motors[i];
          char line[160];
          std::snprintf(line, sizeof(line), "%4u  %-11s  %-20s %s   %s   %6d%s\n", m.node,
                        base::kMotors[i].name,
                        m.ok ? EyouMotor::ds402_state_name(m.statusword) : "NO REPLY",
                        fmt_deg(m.raw_deg).c_str(), fmt_deg(m.model_deg).c_str(),
                        m.torque_permille, m.moving ? "  MOVING" : "");
          out << line;
        }
        for (size_t k = 0; k < s.sides.size(); ++k) {
          const auto &sd = s.sides[k];
          out << (k == 0 ? "left : " : "right: ");
          if (!sd.pose_valid) {
            out << sd.reason << "\n";
            continue;
          }
          char line[200];
          std::snprintf(line, sizeof(line),
                        "front s %.2f, 5-bar a1 %.2f a2 %.2f, rear s %.2f, gaps %.1f / %.1f mm: %s\n",
                        sd.pose.front_s, sd.pose.a1, sd.pose.a2, sd.pose.rear_s, sd.front_gap_mm,
                        sd.rear_gap_mm, sd.allowed ? "ok" : sd.reason.c_str());
          out << line;
        }
      },
      "All motors + both sides (pose, clearance, limit check): status");
  menu->Insert(
      "jog",
      [&c](std::ostream &out, int node, float deg) {
        std::string why;
        const auto r = c.jog(static_cast<uint8_t>(node), deg, why);
        out << "jog " << node << " " << deg << ": " << base::BaseController::to_string(r)
            << (why.empty() ? "" : " - " + why) << "\n";
      },
      "Move one motor by raw output degrees, |deg| <= 3 (direction test): jog <node> <deg>");
  menu->Insert(
      "corner",
      [&c](std::ostream &out, const std::string &name, float s) {
        static const char *names[] = {"FL", "FR", "RL", "RR"};
        for (uint8_t k = 0; k < 4; ++k) {
          if (name != names[k])
            continue;
          std::string why;
          const auto r = c.move_corner(k, s, why);
          out << name << " -> s " << s << ": " << base::BaseController::to_string(r)
              << (why.empty() ? "" : " - " + why) << "\n";
          return;
        }
        out << "corner is FL, FR, RL or RR\n";
      },
      "Move a corner to slider s (deg from CAD, + = wheel up): corner <FL|FR|RL|RR> <s>");
  menu->Insert(
      "mid",
      [&c](std::ostream &out, const std::string &side, float a1, float a2) {
        if (side != "L" && side != "R") {
          out << "side is L or R\n";
          return;
        }
        std::string why;
        const auto r = c.move_mid(side == "L" ? base::Side::Left : base::Side::Right, a1, a2, why);
        out << "mid " << side << " -> " << a1 << " / " << a2 << ": "
            << base::BaseController::to_string(r) << (why.empty() ? "" : " - " + why) << "\n";
      },
      "Move a middle 5-bar to crank angles (CAD deg): mid <L|R> <a1 90..270> <a2 -90..90>");
  menu->Insert(
      "sign",
      [&c](std::ostream &out, int node, int sign) {
        std::string why;
        const auto r = c.set_corner_sign(static_cast<uint8_t>(node), static_cast<int8_t>(sign), why);
        out << "corner " << node << " direction " << sign << ": "
            << base::BaseController::to_string(r) << (why.empty() ? "" : " - " + why) << "\n";
      },
      "After the jog test, save a corner's direction: sign <node> <1 = jog +2 raised the wheel | "
      "-1 = lowered it | 0 = clear>");
  menu->Insert(
      "ref",
      [&c](std::ostream &out, int node, float s) {
        std::string why;
        const auto r = c.set_corner_reference(static_cast<uint8_t>(node), s, why);
        out << "corner " << node << " reference (now s = " << s << "): "
            << base::BaseController::to_string(r) << (why.empty() ? "" : " - " + why) << "\n";
      },
      "Corner is physically at slider s now (normally 30.53, the CAD pose): ref <node> <s>");
  menu->Insert(
      "stop", [&c](std::ostream &out) { out << (c.stop() ? "halted, holding\n" : "see errors\n"); },
      "Halt every enabled drive and hold: stop");
  menu->Insert(
      "off",
      [&c](std::ostream &out, int node) {
        out << (c.disable(static_cast<uint8_t>(node)) ? "disabled\n" : "did not confirm\n");
      },
      "Disable one drive: off <node>");
  menu->Insert(
      "brakes", [&c](std::ostream &out) { out << (c.engage_brakes() ? "brakes engaged, every drive off\n" : "see errors\n"); },
      "STOP and engage every brake at once (every drive off): brakes");
  menu->Insert(
      "release",
      [&c](std::ostream &out) {
        out << (c.release_brakes() ? "brakes released, every drive holding\n"
                                   : "refused - brakes engaged again (see errors)\n");
      },
      "Release every brake: every drive on, holding where it is: release");
  menu->Insert(
      "off_all", [&c](std::ostream &out) { out << (c.disable_all() ? "all disabled\n" : "see errors\n"); },
      "Disable every drive: off_all");
  menu->Insert(
      "reset_fault",
      [&c](std::ostream &out) { out << (c.reset_fault() ? "ok\n" : "see errors\n"); },
      "Clear every drive fault: reset_fault");
  menu->Insert(
      "torque_limit_permille",
      [&c](std::ostream &out, int permille) {
        out << base::BaseController::to_string(c.set_torque_limit(static_cast<uint16_t>(permille)))
            << " (ceiling " << c.torque_ceiling() << ")\n";
      },
      "Set every motor's torque limit, per-thousand of rated: torque_limit_permille <n>");
  menu->Insert(
      "speed",
      [&c](std::ostream &out, float deg_s) {
        out << base::BaseController::to_string(c.set_speed(deg_s)) << " (now " << c.speed()
            << " deg/s, ceiling " << c.max_speed() << ")\n";
      },
      "Move speed for every following move, deg/s at the output: speed <deg/s>");
  menu->Insert(
      "level",
      [&c](std::ostream &out, float depth_mm, float mm_s) {
        std::string why;
        // middle axles kept where they are: read them from the current pose
        const auto st = c.snapshot();
        float hx[2] = {0, 0};
        for (size_t k = 0; k < 2; ++k)
          if (st.sides[k].pose_valid)
            if (const auto m = base::mid::solve(st.sides[k].pose.a1, st.sides[k].pose.a2))
              hx[k] = static_cast<float>(m->h.x);
        const auto r = c.move_level(static_cast<float>(base::mid::kBaseUnderside - depth_mm), mm_s, hx[0], hx[1], why);
        out << base::BaseController::to_string(r) << (why.empty() ? "" : ": " + why) << "\n";
      },
      "All 6 wheels on one plane: level <depth mm below the plate> <mm/s> (start must be level)");
  return menu;
}

} // namespace

std::string elf_hash() {
  char hex[9] = {};
  esp_app_get_elf_sha256(hex, sizeof(hex));
  return hex;
}

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "BaseLinkage", .level = espp::Logger::Verbosity::INFO});
  logger.info("Bootup");

  espp::CoreDump core_dump;
  const std::string crash_report = core_dump.format_report();
  if (!crash_report.empty())
    logger.error("Previous abnormal reset:\n{}", crash_report);

  espp::Ota ota({.reject_same_version = false, .log_level = espp::Logger::Verbosity::INFO});
  const auto running = ota.running_app_description();
  logger.info("Running '{}' version '{}' (built {} {}, IDF {}) from partition '{}'",
              running.project_name, running.version, running.date, running.time,
              running.idf_version, ota.running_partition_label());

  // --------------------------------------------------------------------------
  // CAN bus, actuators, controller
  // --------------------------------------------------------------------------
  CanBus can_bus(kCanRxGpio, kCanTxGpio);
  // EyouMotor registers its receivers in its constructor: before CanBus::start().
  // Order = base::kMotors.
  std::array<EyouMotor, base::kMotorCount> actuators{{
      EyouMotor(can_bus, 108), EyouMotor(can_bus, 107), EyouMotor(can_bus, 110),
      EyouMotor(can_bus, 112), EyouMotor(can_bus, 109), EyouMotor(can_bus, 111),
      EyouMotor(can_bus, 114), EyouMotor(can_bus, 113),
  }};
  // the six hub-wheel drives (L2DB48xx, speed mode): also registered before start()
  // Units are scaled by each wheel's drive_turns_per_rev (the middles' drives count 5.25 turns
  // per wheel turn), so every rpm / position here is the real wheel's.
  const auto wheel_cfg = [](size_t k) {
    const float g = base::kWheels[k].drive_turns_per_rev;
    Ds402VelocityMotor::Config c{.acceleration_rps2 = 1.0f, .deceleration_rps2 = 1.0f};
    c.velocity_counts_per_rpm *= g;
    c.position_counts_per_rev *= g;
    c.acceleration_counts_per_rps2 *= g;
    c.velocity_actual.scale /= g;
    return c;
  };
  std::array<Ds402VelocityMotor, base::kWheelCount> wheel_motors{{
      Ds402VelocityMotor(can_bus, base::kWheels[0].node, wheel_cfg(0)), Ds402VelocityMotor(can_bus, base::kWheels[1].node, wheel_cfg(1)),
      Ds402VelocityMotor(can_bus, base::kWheels[2].node, wheel_cfg(2)), Ds402VelocityMotor(can_bus, base::kWheels[3].node, wheel_cfg(3)),
      Ds402VelocityMotor(can_bus, base::kWheels[4].node, wheel_cfg(4)), Ds402VelocityMotor(can_bus, base::kWheels[5].node, wheel_cfg(5)),
  }};
  const bool can_ok = can_bus.start(kCanBitrate);
  if (!can_ok)
    logger.error("CAN bus failed to start; motor commands will fail until reboot");

  base::BaseController controller({
      .motors = actuators,
      .can_ok = can_ok,
      .can_bus = &can_bus,
      .corner_sign = {static_cast<int8_t>(CONFIG_BASE_SIGN_108), static_cast<int8_t>(CONFIG_BASE_SIGN_107),
                      0, 0, 0, 0,
                      static_cast<int8_t>(CONFIG_BASE_SIGN_114), static_cast<int8_t>(CONFIG_BASE_SIGN_113)},
      // corner directions from the jog test, saved on this board (namespace "base_linkage")
      .load_sign = [](uint8_t node) -> std::optional<int8_t> {
        espp::Nvs nvs;
        std::error_code ec;
        nvs.init(ec);
        int8_t sign = 0;
        if (!ec)
          nvs.get_var("base_linkage", "sign_" + std::to_string(node), sign, ec);
        if (ec)
          return std::nullopt; // none saved yet: the menuconfig default stands
        return sign;
      },
      .save_sign = [](uint8_t node, int8_t sign) {
        espp::Nvs nvs;
        std::error_code ec;
        nvs.init(ec);
        if (!ec)
          nvs.set_var("base_linkage", "sign_" + std::to_string(node), sign, ec);
        return !ec;
      },
      // corner references set on the bench: raw x 1000 as int32 ("ref_<node>")
      .load_ref = [](uint8_t node) -> std::optional<double> {
        espp::Nvs nvs;
        std::error_code ec;
        nvs.init(ec);
        int32_t milli = 0;
        if (!ec)
          nvs.get_var("base_linkage", "ref_" + std::to_string(node), milli, ec);
        if (ec)
          return std::nullopt; // none saved: the default from base_calibration.hpp
        return milli / 1000.0;
      },
      .save_ref = [](uint8_t node, double raw_ref_deg) {
        espp::Nvs nvs;
        std::error_code ec;
        nvs.init(ec);
        if (!ec)
          nvs.set_var("base_linkage", "ref_" + std::to_string(node),
                      static_cast<int32_t>(std::lround(raw_ref_deg * 1000.0)), ec);
        return !ec;
      },
      .boot_torque_permille = kBootTorquePermille,
      .max_torque_permille = kMaxTorquePermille,
      .profile = {.velocity_degrees_per_second = 10.0f,
                  .acceleration_degrees_per_second_squared = 20.0f,
                  .deceleration_degrees_per_second_squared = 20.0f},
      // ceiling for the console / CLI speed: the PHU-25H-110 rated output speed (20 rpm = 120 deg/s,
      // life-limited; peak 36 rpm). Kept in code, not menuconfig, so a stale sdkconfig can't hide it.
      .max_speed_deg_s = 120.0f,
      .log_level = espp::Logger::Verbosity::INFO,
  });
  // Drives stay OFF through boot: profile position prepared, torque limit written.
  { // the 3D CAD clearance check runs on every command and watchdog tick: log what it costs here
    const auto f = *base::level::mid_ik({-100.0, 118.85});
    const auto t0 = std::chrono::steady_clock::now();
    bool ok = true;
    for (int k = 0; k < 10; ++k)
      ok = !base::check_side({49.58, f[0], f[1], 0.0, (k & 1) != 0}) && ok;
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / 10.0;
    logger.info("clearance check (3D CAD, Rev I): {:.2f} ms per side; Forward-mode pose {}", ms, ok ? "allowed" : "REFUSED");
  }
  if (!controller.initialize())
    logger.error("Controller initialization incomplete (see above); moves may be refused");

  espp::Task watchdog_task({.callback = [&](std::mutex &m, std::condition_variable &cv) -> bool {
                              controller.watchdog_tick();
                              controller.auto_setup_tick(); // motors powered after boot
                              std::unique_lock<std::mutex> lock(m);
                              cv.wait_for(lock, kWatchdogPeriod);
                              return false;
                            },
                            .task_config = {.name = "base_watchdog", .stack_size_bytes = 8192, .priority = 8}});
  if (can_ok)
    watchdog_task.start();

  // the hub-wheel drives: hold-to-run from the console (dead-man), streamed at 20 Hz
  base::WheelDrive wheels({.motors = wheel_motors,
                           .bus = &can_bus,
                           .max_rpm = 60.0f,
                           .allowed = [&controller] { return !controller.brakes_latched(); },
                           .load_forward = [](uint8_t node) -> std::optional<int8_t> {
                             espp::Nvs nvs;
                             std::error_code ec;
                             nvs.init(ec);
                             int8_t sign = 0;
                             if (!ec)
                               nvs.get_var("base_linkage", "wfwd_" + std::to_string(node), sign, ec);
                             return !ec && (sign == 1 || sign == -1) ? std::optional<int8_t>(sign) : std::nullopt;
                           },
                           .save_forward = [](uint8_t node, int8_t sign) {
                             espp::Nvs nvs;
                             std::error_code ec;
                             nvs.init(ec);
                             if (!ec)
                               nvs.set_var("base_linkage", "wfwd_" + std::to_string(node), sign, ec);
                             return !ec;
                           },
                           .log_level = espp::Logger::Verbosity::INFO});
  // driving (Rev J): console drive pad and the joystick HMI, one controller
  base::DriveController drive({
      .pose = [&controller] {
        const auto p = controller.drive_pose();
        return base::DriveController::LinkagePose{{p.sides[0], p.sides[1]}, p.moving};
      },
      .wheels = [&wheels](const std::array<std::optional<float>, base::drive::kWheels> &sp) { return wheels.drive_set(sp); },
      .lock_linkages = [&controller](bool on) { controller.set_drive_lock(on); },
      .allowed = [&controller] { return !controller.brakes_latched(); },
      .max_wheel_rpm = 40.0,
  });
  espp::Task wheel_task({.callback = [&](std::mutex &m, std::condition_variable &cv) -> bool {
                           drive.tick();
                           wheels.tick();
                           std::unique_lock<std::mutex> lock(m);
                           cv.wait_for(lock, std::chrono::milliseconds(50));
                           return false;
                         },
                         .task_config = {.name = "base_wheels", .stack_size_bytes = 6144, .priority = 7}});
  if (can_ok)
    wheel_task.start();

  // --------------------------------------------------------------------------
  // Joystick HMI over Ethernet (Rev J): DHCP server on a direct cable, RTPS link once the
  // interface has an address. Nothing here blocks the linkages or the console.
  // --------------------------------------------------------------------------
  // The Waveshare ESP32-P4-ETH's RMII pins and IP101 PHY, as espp's esp32-p4-eth board package
  // (used directly: that package also pulls in the display / camera stacks).
  const auto ip_text = [](const esp_ip4_addr_t &ip) {
    return fmt::format("{}.{}.{}.{}", esp_ip4_addr1_16(&ip), esp_ip4_addr2_16(&ip), esp_ip4_addr3_16(&ip),
                       esp_ip4_addr4_16(&ip));
  };
  espp::Ethernet::Config eth_config{};
  eth_config.interface = espp::Ethernet::RmiiConfig{
      .mdc_gpio = 31,
      .mdio_gpio = 52,
      .phy_addr = 1,
      .phy_reset_gpio = 51,
      .phy = espp::Ethernet::PhyModel::IP101,
      .clock_ext_in = true,
      .clock_gpio = 50,
      .data_pins = espp::Ethernet::RmiiConfig::DataPins{.tx_en = 49, .txd0 = 34, .txd1 = 35, .crs_dv = 28, .rxd0 = 29, .rxd1 = 30},
  };
#if CONFIG_BASE_DHCP_SERVER
  eth_config.mode = espp::Ethernet::DhcpMode::SERVER; // 192.168.4.1/24, the HMI is a DHCP client
  eth_config.on_client_assigned = [&](esp_ip4_addr_t ip, espp::Ethernet::MacAddress) {
    logger.info("DHCP lease handed out: {}", ip_text(ip));
  };
#else
  eth_config.mode = espp::Ethernet::DhcpMode::CLIENT;
#endif
  eth_config.on_link_up = [&]() { logger.info("Ethernet link up"); };
  eth_config.on_link_down = [&]() { logger.warn("Ethernet link down"); };
  espp::Ethernet ethernet(eth_config);
  const bool eth_ok = ethernet.initialize();
  if (!eth_ok)
    logger.error("Ethernet did not start: no joystick link (the console still works)");
  base::JoystickLink joystick({.drive = drive});
  espp::Task rtps_task({.callback = [&](std::mutex &m, std::condition_variable &cv) -> bool {
                          if (!eth_ok)
                            return true;
                          if (!ethernet.is_connected()) {
                            std::unique_lock<std::mutex> lock(m);
                            cv.wait_for(lock, std::chrono::milliseconds(200));
                            return false;
                          }
                          const auto addr = ip_text(ethernet.ip());
                          logger.info("Ethernet up: {}; starting the joystick link", addr);
                          if (!joystick.start(addr)) {
                            logger.error("joystick link did not start");
                            return true;
                          }
                          joystick.set_ready(can_ok);
                          return true; // done
                        },
                        .task_config = {.name = "base_rtps", .stack_size_bytes = 8192}});
  rtps_task.start();
  espp::Task joy_state_task({.callback = [&](std::mutex &m, std::condition_variable &cv) -> bool {
                               g_joystick_state = joystick.started() ? joystick.state() : 0;
                               std::unique_lock<std::mutex> lock(m);
                               cv.wait_for(lock, std::chrono::milliseconds(250));
                               return false;
                             },
                             .task_config = {.name = "base_joy_state", .stack_size_bytes = 3072}});
  joy_state_task.start();

  // --------------------------------------------------------------------------
  // USB composite device: vendor / WebUSB + CDC, each an independent frame stream
  // --------------------------------------------------------------------------
  espp::UsbDevice::Config usb_cfg;
  usb_cfg.pid = kUsbPid;
  usb_cfg.manufacturer = "rammp";
  usb_cfg.product = "Base Linkages";
  usb_cfg.log_level = espp::Logger::Verbosity::INFO;
  espp::UsbDevice::CdcFunction cdc;
  cdc.interface_name = "Base Linkages (serial frames)";
  usb_cfg.cdc = cdc;
  espp::UsbDevice::VendorFunction vendor;
  vendor.interface_name = "Base Linkages (WebUSB)";
  vendor.webusb = true;
  vendor.landing_page_url = "esp-cpp.github.io/espp/apps/dispatcher_hub.html";
  usb_cfg.vendor = vendor;
  espp::UsbDevice usb(usb_cfg);

  std::mutex vendor_tx_mutex, cdc_tx_mutex;
  auto send_vendor = [&](std::span<const uint8_t> frame) -> bool {
    if (frame.empty())
      return true;
    std::lock_guard<std::mutex> lock(vendor_tx_mutex);
    std::error_code ec;
    if (!usb.write_vendor(frame, ec)) {
      logger.warn_rate_limited("USB vendor TX dropped {}-byte frame: {}", frame.size(), ec.message());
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

  // RX bytes arrive in the TinyUSB task: queue them and dispatch from the worker.
  std::mutex rx_mutex;
  std::condition_variable rx_cv;
  std::deque<std::pair<Transport, std::vector<uint8_t>>> rx_queue;
  size_t rx_queued_bytes = 0;
  std::array<bool, base::BaseModule::kTransportCount> rx_dropped{};
  auto enqueue_rx = [&](Transport transport, std::span<const uint8_t> data) {
    {
      std::lock_guard<std::mutex> lock(rx_mutex);
      if (rx_queued_bytes + data.size() > kMaxQueuedRxBytes) {
        rx_dropped[static_cast<size_t>(transport)] = true;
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
  if (!usb_ok)
    logger.error("USB device failed to initialize: {} (web console / OTA / core dump "
                 "unavailable; CLI and motors still run)",
                 usb_ec.message());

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
  base::BaseModule base_module({
      .controller = controller,
      .app = {.project = running.project_name,
              .version = running.version,
              // the date / time only change when the app descriptor recompiles; the ELF hash
              // changes with every different build, so it tells whether a flash took
              .build = running.date + " " + running.time + " · elf " + elf_hash(),
              .idf = running.idf_version},
      .log_level = espp::Logger::Verbosity::INFO,
      .wheels = {.snapshot = [&wheels] { return wheels.snapshot(); },
                 .spin = [&wheels](size_t w, float rpm) {
                   std::string why;
                   const auto r = wheels.spin(w, rpm, why);
                   return r == base::WheelDrive::Result::Ok ? std::string() : std::string(base::WheelDrive::to_string(r)) + (why.empty() ? "" : ": " + why);
                 },
                 .off = [&wheels] { return wheels.disable_all(); },
                 .stop = [&wheels] { wheels.stop_all(); },
                 .reset_fault = [&wheels] { return wheels.reset_fault(); },
                 .scan = [&wheels](uint8_t a, uint8_t b) { return wheels.scan(a, b); },
                 .set_forward = [&wheels](size_t w, int8_t sign) {
                   std::string why;
                   const auto r = wheels.set_forward(w, sign, why);
                   return r == base::WheelDrive::Result::Ok ? std::string() : std::string(base::WheelDrive::to_string(r)) + (why.empty() ? "" : ": " + why);
                 },
                 .max_rpm = wheels.max_rpm()},
      .drive = {.set_mode = [&drive](uint8_t mode) {
                  return drive.set_mode(mode == 3 ? std::nullopt : std::optional{static_cast<base::drive::Mode>(mode)},
                                        base::DriveController::Source::Console);
                },
                .command = [&drive](float x, float y, float tw) {
                  return drive.command(x, y, tw, base::DriveController::Source::Console);
                },
                .stop = [&drive](const char *why) { drive.stop(why); },
                .off = [&drive](const char *why) { drive.off(why); },
                .status = [&drive] { return drive_status(drive); },
                .holo_v = static_cast<float>(base::DriveController::kHoloCaps.v_mps),
                .holo_w_deg = static_cast<float>(base::DriveController::kHoloCaps.w_deg_s),
                .fwd_v = static_cast<float>(base::DriveController::kFwdCaps.v_mps),
                .fwd_w_deg = static_cast<float>(base::DriveController::kFwdCaps.w_deg_s)},
  });
  std::atomic<bool> restart_pending{false};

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
      // never flash while a linkage may move
      controller.stop();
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
        ota_error(ec, "OTA write failed");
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
        restart_pending = true;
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
        base_proto::kModule,
        [&, send, transport](const Frame &frame) {
          if (!frame.is_reply())
            base_module.handle_frame(frame, transport, send);
        },
        base::BaseModule::module_info());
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
         std::array<bool, base::BaseModule::kTransportCount> dropped{};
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
           const auto transport = static_cast<Transport>(i);
           dispatcher_for(transport).reset();
           if (ota.session_active()) {
             std::error_code abort_ec;
             ota.abort(abort_ec);
             sender(transport)(otap::make_error(
                 static_cast<uint32_t>(std::make_error_code(std::errc::no_buffer_space).value()),
                 "RX overflow: frames dropped, update aborted"));
           } else {
             sender(transport)(base_proto::make_error(
                 base_proto::Msg::GetState,
                 static_cast<uint32_t>(std::make_error_code(std::errc::no_buffer_space).value()),
                 "RX overflow: frames dropped -- wait for replies between commands"));
           }
         }
         for (const auto &[transport, bytes] : chunks)
           dispatcher_for(transport).feed(bytes);
         if (restart_pending) {
           std::this_thread::sleep_for(750ms);
           ota.restart();
         }
         return false;
       },
       .task_config = {.name = "base_usb_rx", .stack_size_bytes = 8192}});

  // --------------------------------------------------------------------------
  // Telemetry streaming (per stream: its own period)
  // --------------------------------------------------------------------------
  using TelemetryClock = std::chrono::steady_clock;
  std::array<TelemetryClock::time_point, base::BaseModule::kTransportCount> telemetry_stall_start{};
  std::array<TelemetryClock::time_point, base::BaseModule::kTransportCount> telemetry_next_send{};
  constexpr auto kTelemetryIdlePoll = 100ms;
  espp::Task telemetry_task(
      {.callback = [&](std::mutex &m, std::condition_variable &cv) -> bool {
         const auto now = TelemetryClock::now();
         auto wake = now + kTelemetryIdlePoll;
         std::optional<base::State> state;
         const bool paused = ota.session_active();
         for (size_t i = 0; i < base::BaseModule::kTransportCount; ++i) {
           const auto transport = static_cast<Transport>(i);
           if (!base_module.streaming(transport))
             continue;
           const char *name = transport == Transport::Vendor ? "WebUSB" : "CDC";
           const bool connected =
               transport == Transport::Vendor ? usb.is_vendor_connected() : usb.is_cdc_connected();
           auto &stall_start = telemetry_stall_start[i];
           if (!connected) {
             base_module.set_streaming(transport, false);
             stall_start = {};
             if (transport == Transport::Vendor)
               usb.vendor_write_clear();
             else
               usb.cdc_write_clear();
             logger.info("Telemetry stopped on {}: the host disconnected", name);
             continue;
           }
           const auto period = std::chrono::milliseconds(base_module.stream_period_ms(transport));
           auto &next_send = telemetry_next_send[i];
           if (next_send == TelemetryClock::time_point{} || next_send > now + period)
             next_send = now;
           if (now < next_send) {
             wake = std::min(wake, next_send);
             continue;
           }
           next_send = now + period;
           wake = std::min(wake, next_send);
           if (paused)
             continue;
           if (!state)
             state = controller.snapshot();
           const auto frame =
               base_module.build_state_frame(base_proto::Msg::Telemetry, *state, transport);
           if (sender(transport)(frame)) {
             stall_start = {};
           } else if (stall_start == TelemetryClock::time_point{}) {
             stall_start = now;
           } else if (now - stall_start > kTelemetryStallTimeout) {
             base_module.set_streaming(transport, false);
             stall_start = {};
             if (transport == Transport::Vendor)
               usb.vendor_write_clear();
             else
               usb.cdc_write_clear();
             logger.warn("Telemetry auto-paused on {}: the host stopped draining the endpoint", name);
           }
         }
         {
           std::unique_lock<std::mutex> lock(m);
           cv.wait_until(lock, wake);
         }
         return false;
       },
       .task_config = {.name = "base_telemetry", .stack_size_bytes = 8192}});

  if (usb_ok) {
    rx_task.start();
    telemetry_task.start();
    logger.info("USB ready (modules: OTA 0, core dump 4, base 8); open web/base_console.html");
  }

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
      ota.mark_app_invalid_and_rollback(ota_ec);
    }
  }

  // --------------------------------------------------------------------------
  // Console CLI
  // --------------------------------------------------------------------------
  static auto cli = std::make_unique<cli::Cli>(make_cli_menu(controller, wheels, drive));
  std::thread([cli_ptr = cli.get()] {
    espp::Cli input(*cli_ptr);
    input.Start();
  }).detach();
  logger.info("CLI ready: status, jog <node> <deg>, sign <node> <1|-1|0>, ref <node> <s>, corner <FL|FR|RL|RR> <s>, mid <L|R> <a1> <a2>, "
              "stop, brakes, release, off <node>, off_all, reset_fault, torque_limit_permille <n>");

  while (true)
    std::this_thread::sleep_for(1s);
}

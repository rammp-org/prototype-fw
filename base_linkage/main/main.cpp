// base_linkage firmware: the 6 wheel linkages of the Lift Drive - Holonomic base
// (4 corner 4-bars + 2 middle 5-bars, 8 Eyou PHU-25H-110 actuators, CANopen nodes
// 107..114) on the Waveshare ESP32-P4-ETH, exposed over native USB as an espp
// "dispatcher" device, the same way as STEM_V3. The USB vendor (WebUSB) and CDC
// (Web Serial) streams each carry stream_frame traffic routed by module id:
//
//   module 0 -> OTA        (standard espp ota_stream protocol -> ota_console)
//   module 4 -> core dump  (espp::CoreDumpService               -> coredump_console)
//   module 8 -> base       (this project's protocol             -> web/base_console.html)
//   module 7 -> seat       (STEM_V3's protocol, CONFIG_BASE_WITH_SEAT -> STEM_V3/web/stem_console.html)
//
// plus dispatcher discovery (module 0xFF). The interactive CLI stays on the UART0
// console (COM port of the board's USB-UART bridge); the seat's commands are its
// `seat` sub-menu. web/chair_console.html shows both consoles over one link.
//
// The chair build (CONFIG_BASE_WITH_SEAT, default on, 2026-12-03): the STEM seat
// (six Eyou motors in three pairs - 91-94 for M1/M2 since 2026-12-07, 105/106 for M3 -
// the MyActuator swivel, joystick jog,
// heartbeat) runs on this board's CAN bus too, from STEM_V3/main (stem_seat.hpp:
// one copy of the seat code, also built by STEM_V3). One STOP stops everything:
// a base STOP (console, CLI, the HMI's DISABLE ending joystick driving) stops the
// seat and its swivel, and a seat STOP (console, CLI, a seat guard, seat brakes)
// stops the base linkages, the wheels and driving.

#include "esp_app_desc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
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
#include "pose_runner.hpp"
#include "seat_hooks.hpp" // the joystick's seat moves (ProtoBOB)
#include "wave_runner.hpp" // the chair wave (console button)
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

#include "stem_module.hpp" // the seat (STEM_V3/main)
#include "stem_protocol.hpp"
#include "stem_seat.hpp"

using namespace std::chrono_literals;

namespace {

// pid.codes VID 0x1209 (espp default); PIDs in this repo: 0x0d3a STEM, 0x0d3c base.
constexpr uint16_t kUsbPid = 0x0d3c;
constexpr gpio_num_t kCanRxGpio = GPIO_NUM_16;
constexpr gpio_num_t kCanTxGpio = GPIO_NUM_17;
constexpr uint32_t kCanBitrate = 1'000'000;

#if CONFIG_BASE_WITH_SEAT
constexpr bool kWithSeat = true;
constexpr uint16_t kSeatMaxTorquePermille = CONFIG_SEAT_MAX_TORQUE_PERMILLE;
constexpr uint16_t kSeatBootTorquePermille = CONFIG_SEAT_BOOT_TORQUE_PERMILLE;
#else
constexpr bool kWithSeat = false;
constexpr uint16_t kSeatMaxTorquePermille = 0;
constexpr uint16_t kSeatBootTorquePermille = 0;
#endif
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

std::unique_ptr<cli::Menu> make_cli_menu(base::BaseController &c, base::WheelDrive &wd, base::DriveController &dc,
                                         std::function<void()> stop_seat) {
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
      "stop",
      [&c, stop_seat](std::ostream &out) {
        const bool ok = c.stop();
        if (stop_seat)
          stop_seat(); // the chair build: one STOP stops the seat too
        out << (ok ? "halted, holding\n" : "see errors\n");
      },
      "Halt every enabled drive and hold (and the seat, in the chair build): stop");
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
  // The seat (chair build): its six motors register their receivers here, then its
  // start_bus() registers the swivel's and starts the shared bus (receiver slots:
  // base 16 + wheels 12 + seat 12 + swivel 4 = 44 of 64).
  // One STOP stops everything: a seat STOP calls stop_base_for_seat (set below, once
  // the drive and wheels exist); a base STOP calls stop_seat, which marks itself so
  // the seat's STOP does not come back to the base.
  std::atomic<bool> seat_stop_from_base{false};
  std::function<void()> stop_base_for_seat;
  std::optional<stem::StemSeat> seat;
  if (kWithSeat)
    seat.emplace(stem::StemSeat::Config{
        .can_bus = can_bus,
        .max_torque_permille = kSeatMaxTorquePermille,
        .boot_torque_permille = kSeatBootTorquePermille,
        .on_stop = [&] {
          if (!seat_stop_from_base.load() && stop_base_for_seat)
            stop_base_for_seat();
        },
        .log_level = espp::Logger::Verbosity::INFO,
    });
  const auto stop_seat = [&] {
    if (!seat)
      return;
    seat_stop_from_base = true;
    seat->stop();
    seat_stop_from_base = false;
  };
  const bool can_ok = seat ? seat->start_bus(kCanBitrate) : can_bus.start(kCanBitrate);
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
      // 2x the first-test profile (Jon, 2026-12-04: was 10 deg/s, 20 deg/s^2). STOP still
      // decelerates at 60 deg/s^2: ~3-4 deg of travel to halt from 20 deg/s (was ~1 deg).
      // scripts/virtual_chair/base_sim (pace-hmi-fw) uses the same numbers: change both.
      .profile = {.velocity_degrees_per_second = 20.0f,
                  .acceleration_degrees_per_second_squared = 40.0f,
                  .deceleration_degrees_per_second_squared = 40.0f},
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
      ok = !base::check_side({44.0, f[0], f[1], 0.0, (k & 1) != 0}) && ok; // +44: the FWD front corners (Rev M; +49.58 failed the travel check at once)
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / 10.0;
    logger.info("clearance check (3D CAD, Rev I): {:.2f} ms per side; Forward-mode pose {}", ms, ok ? "allowed" : "REFUSED");
  }
  if (!controller.initialize())
    logger.error("Controller initialization incomplete (see above); moves may be refused");
  if (seat) // drives prepared but OFF (brakes engaged), boot torque, saved zeros, swivel probed
    seat->boot();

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
  // the chair wave (below): while it runs, or is stopped part way, poses and driving are refused
  base::WaveRunner *wave_ptr = nullptr;
  base::DriveController drive({
      .pose = [&controller] {
        const auto p = controller.drive_pose();
        return base::DriveController::LinkagePose{{p.sides[0], p.sides[1]}, p.moving};
      },
      .wheels = [&wheels](const std::array<std::optional<float>, base::drive::kWheels> &sp) { return wheels.drive_set(sp); },
      .lock_linkages = [&controller](bool on) { controller.set_drive_lock(on); },
      .allowed = [&] { return !controller.brakes_latched() && !(wave_ptr && wave_ptr->active()); },
      .max_wheel_rpm = 40.0,
  });
  // preset poses from the joystick HMI: planned and run on the board, hold-to-run
  base::PoseRunner pose_runner({
      .pose = [&controller] {
        const auto p = controller.drive_pose();
        return base::PoseRunner::LivePose{{p.sides[0], p.sides[1]}, p.moving};
      },
      .blocked = [&]() -> std::string {
        if (!can_ok) return "CAN bus not up";
        if (controller.brakes_latched()) return "brakes engaged: Release brakes in the console";
        if (drive.mode() != base::drive::Mode::Off) return "drive mode is on: stop driving first";
        if (wave_ptr && wave_ptr->active()) return "the wave is running or stopped part way: finish it (Back to HOME) or clear it in the console";
        return "";
      },
      .move_group = [&controller](const base::PoseRunner::Group &g) {
        std::string why;
        const auto r = controller.move_group({.corner_s = g.corner_s, .corner_scale = g.corner_scale, .mid = g.mid,
                                              .mid_scale = g.mid_scale}, why);
        return r == base::BaseController::Result::Ok ? std::string()
               : why.empty() ? std::string(base::BaseController::to_string(r)) : why;
      },
      .move_level = [&controller](float bottom_y, float speed_mm_s) {
        std::string why;
        // the middle axles keep their fore/aft position in move_level: hx is ignored
        const auto r = controller.move_level(bottom_y, speed_mm_s, 0.0f, 0.0f, why);
        return r == base::BaseController::Result::Ok ? std::string()
               : why.empty() ? std::string(base::BaseController::to_string(r)) : why;
      },
      .stop = [&controller, &logger](const char *why) {
        logger.warn("{}: STOP", why);
        controller.stop();
      },
      .speed_deg_s = [&controller] { return controller.speed(); },
      .log = [&logger](const std::string &s) { logger.info("{}", s); },
      .level_speed_mm_s = 40.0f, // heights: 2x the console's 20 mm/s (2026-12-04)
  });
  // The chair wave (wave_runner.hpp; console button, 2026-12-08). Every move is one of the
  // controller's own checked commands; the seat tilt keeps the seat level to the floor.
  float wave_tilt_cmd = 0.0f; // base-alone build: no seat, the tilt is only remembered
  // the seat pair angle that is level at seat HOME (the IK's, without the tilt offset)
  const auto seat_level_deg = [&]() -> std::optional<float> {
    stem::PoseCommand pc{};
    auto &sc = seat->controller();
    if (!sc.solve(sc.config().home_x - sc.config().reference.x, sc.config().home_y - sc.config().reference.y, pc))
      return std::nullopt;
    return pc.pair_deg[2] - sc.seat_tilt();
  };
  base::WaveRunner wave({
      .pose = [&controller] {
        const auto p = controller.drive_pose();
        return base::WaveRunner::Live{p.sides[0], p.sides[1], p.moving};
      },
      .blocked = [&]() -> std::string {
        if (!can_ok) return "CAN bus not up";
        if (controller.brakes_latched()) return "base brakes engaged: Release both first";
        if (drive.mode() != base::drive::Mode::Off) return "drive mode is on: Off first";
        if (pose_runner.status().active) return "a pose move is running";
        if (seat && seat->controller().brakes_engaged()) return "seat brakes engaged: Release both first";
        if (seat && seat->controller().measuring()) return "the seat is in measure mode";
        return "";
      },
      .move_group = [&controller](const base::WaveRunner::Group &g) {
        std::string why;
        const auto r = controller.move_group({.corner_s = g.corner_s, .corner_scale = g.corner_scale, .mid = g.mid,
                                              .mid_scale = g.mid_scale, .boost = g.boost}, why);
        return r == base::BaseController::Result::Ok ? std::string()
               : why.empty() ? std::string(base::BaseController::to_string(r)) : why;
      },
      .move_corner = [&controller](int corner, float s) {
        std::string why;
        const auto r = controller.move_corner(static_cast<uint8_t>(corner), s, why);
        return r == base::BaseController::Result::Ok ? std::string()
               : why.empty() ? std::string(base::BaseController::to_string(r)) : why;
      },
      .move_corner_free = [&controller](int corner, float s, float deg_s) {
        std::string why;
        const auto r = controller.move_corner_free(static_cast<uint8_t>(corner), s, deg_s, why);
        return r == base::BaseController::Result::Ok ? std::string()
               : why.empty() ? std::string(base::BaseController::to_string(r)) : why;
      },
      .stop = [&](const char *why) {
        logger.warn("{}: STOP (base and seat)", why);
        controller.stop();
        stop_seat();
      },
      .speed_deg_s = [&controller] { return controller.speed(); },
      .seat_ready = [&]() -> std::string {
        if (!seat) return "";
        auto &sc = seat->controller();
        if (sc.moving()) return "the seat is moving";
        const auto st = sc.snapshot(false);
        const float hx = sc.config().home_x - sc.config().reference.x, hy = sc.config().home_y - sc.config().reference.y;
        if (!st.pose_valid) return "the seat position is not known";
        if (std::fabs(st.pose_x - hx) > 4.0f || std::fabs(st.pose_y - hy) > 4.0f) return "not at seat HOME: Home the seat first";
        if (std::fabs(sc.seat_tilt()) > 0.5f) return "tilt is not 0: set the seat tilt to 0 first";
        const auto level = seat_level_deg();
        if (!level || std::fabs(st.pair_deg[2] - *level) > 1.0f) return "the seat is not level (M3 off its level angle)";
        const auto sw = seat->swivel().snapshot();
        if (!sw.zero_valid || !std::isfinite(sw.seat_deg)) return "swivel zero not confirmed this boot (seat console: Keep saved zero / Set zero here)";
        if (sw.moving || std::fabs(sw.seat_deg) > 2.0f) return "the seat is not facing forward (swivel 0)";
        return "";
      },
      .seat_tilt = [&](float tilt_deg, float deg_s) -> std::string {
        wave_tilt_cmd = tilt_deg;
        if (!seat) return "";
        const auto r = seat->controller().tilt_move(tilt_deg, deg_s); // one smooth planned move
        return r == stem::StemController::Result::Ok ? std::string() : std::string(stem::StemController::to_string(r));
      },
      .seat_tilt_now = [&]() -> std::optional<float> {
        if (!seat) return wave_tilt_cmd;
        const auto level = seat_level_deg();
        const auto st = seat->controller().snapshot(false);
        if (!level || !st.pose_valid) return std::nullopt;
        return st.pair_deg[2] - *level; // measured seat pair angle - its level angle
      },
      .log = [&logger](const std::string &s) { logger.info("{}", s); },
  });
  wave_ptr = &wave;
  espp::Task wave_task({.callback = [&](std::mutex &m, std::condition_variable &cv) -> bool {
                          wave.tick();
                          std::unique_lock<std::mutex> lock(m);
                          cv.wait_for(lock, std::chrono::milliseconds(100));
                          return false;
                        },
                        .task_config = {.name = "base_wave", .stack_size_bytes = 12288, .priority = 3}});
  if (can_ok)
    wave_task.start();
  base::poses::plan_yield() = [] { vTaskDelay(1); }; // a long plan lets the idle tasks run
  espp::Task pose_task({.callback = [&](std::mutex &m, std::condition_variable &cv) -> bool {
                          if (!pose_runner.precomputed())
                            pose_runner.precompute(); // the stored routes, once (~1 min after boot)
                          pose_runner.tick(); // may plan for a while: its own task, below the watchdog
                          std::unique_lock<std::mutex> lock(m);
                          cv.wait_for(lock, std::chrono::milliseconds(50));
                          return false;
                        },
                        .task_config = {.name = "base_pose", .stack_size_bytes = 16384, .priority = 2}});
  if (can_ok)
    pose_task.start();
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
  stop_base_for_seat = [&] {
    logger.warn("seat STOP: stopping the base too (driving, wheels, linkages)");
    wave.abort("seat STOP");
    drive.stop("seat STOP");
    wheels.stop_all();
    controller.stop();
  };
  if (seat)
    seat->start_tasks(); // the seat drives' heartbeat + the seat motion task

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
  // ProtoBOB (base_message.hpp Rev C): the joystick moves the seat, and releases / engages the
  // brakes as the console's Release brakes / Engage brakes do -- the base's and the seat's together
  std::optional<base::SeatRunner> seat_runner;
  if (seat)
    seat_runner.emplace(base::stem_seat_hooks(*seat, [&] { stop_seat(); }));
  // The chair's brakes in the same instant (2026-12-08, Jon): the base and the seat are both
  // halted and latched first, then all their drives (8 + 6) switch off / on with one group call
  // (EyouMotor::disable_together / enable_together: the frames back to back, then confirmed).
  // Before: the base's drives one at a time, then the seat's pair by pair, each waited for.
  const auto chair_drives = [&] {
    std::vector<EyouMotor *> v;
    for (EyouMotor *m : controller.motor_ptrs())
      v.push_back(m);
    if (seat)
      for (EyouMotor *m : seat->controller().motor_ptrs())
        v.push_back(m);
    return v;
  };
  const auto chair_engage_brakes = [&] {
    wave.abort("brakes engaged");
    stop_seat();
    controller.engage_prepare();
    if (seat)
      seat->controller().engage_prepare();
    const auto drives = chair_drives();
    const bool ok = EyouMotor::disable_together(drives, 300);
    controller.engage_done(ok);
    if (seat)
      seat->controller().engage_done(ok);
    return ok;
  };
  const auto chair_release_brakes = [&](std::string &why) {
    if (!controller.release_prepare()) {
      controller.release_done(false);
      why = "a base motor is not ready (torque limit or no answer, see the log)";
      return false;
    }
    if (seat && !seat->controller().release_prepare()) {
      controller.release_done(false);
      why = "the seat is in measure mode (see the log)";
      return false;
    }
    const auto drives = chair_drives();
    const bool ok = EyouMotor::enable_together(drives, 1000);
    if (!ok)
      EyouMotor::disable_together(drives, 300); // all or nothing
    controller.release_done(ok);
    if (seat)
      seat->controller().release_done(ok);
    if (!ok)
      why = "a drive did not switch on (see the log); every brake engaged again";
    return ok;
  };
  base::JoystickLink joystick({.drive = drive,
                               .pose = &pose_runner,
                               .on_disable = [&] { stop_seat(); },
                               .seat = seat_runner ? &*seat_runner : nullptr,
                               .release_brakes = chair_release_brakes,
                               .engage_brakes = [&] { chair_engage_brakes(); }});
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
                          if (seat && joystick.participant())
                            seat->attach_rtps(*joystick.participant()); // the seat / swivel sticks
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
  usb_cfg.product = kWithSeat ? "Chair (base + seat)" : "Base Linkages";
  usb_cfg.log_level = espp::Logger::Verbosity::INFO;
  espp::UsbDevice::CdcFunction cdc;
  cdc.interface_name = kWithSeat ? "Chair (serial frames)" : "Base Linkages (serial frames)";
  usb_cfg.cdc = cdc;
  espp::UsbDevice::VendorFunction vendor;
  vendor.interface_name = kWithSeat ? "Chair (WebUSB)" : "Base Linkages (WebUSB)";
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
      .on_stop = [&] {
        wave.abort("STOP (console)");
        stop_seat();
      },
      .wave = [&](uint8_t action, uint8_t waves, std::string &err) -> uint32_t {
        switch (action) {
        case 0: // stop: base and seat, the wave stays "stopped part way"
          wave.abort("STOP (wave button)");
          controller.stop();
          stop_seat();
          break;
        case 1: err = wave.start(waves); break;
        case 2: wave.ping(); break;
        case 3: err = wave.go_on(); break;
        case 4: err = wave.back_home(); break;
        case 5: wave.reset(); break;
        default: err = "unknown wave action"; break;
        }
        const auto s = wave.status();
        // a stop reason is told once, as the answer to the next ping
        static std::string told;
        if (err.empty() && action == 2 && s.state == base::WaveRunner::State::Stopped && told != s.reason) {
          told = s.reason;
          err = "wave stopped: " + s.reason;
        }
        if (s.state != base::WaveRunner::State::Stopped)
          told.clear();
        return static_cast<uint32_t>(s.state) | static_cast<uint32_t>(s.stage) << 8 | static_cast<uint32_t>(s.done) << 16 |
               static_cast<uint32_t>(s.cycles) << 24;
      },
      // the chair console's "both" buttons: base + seat drives in the same instant
      .engage_chair = [&] { return chair_engage_brakes(); },
      .release_chair = [&](std::string &why) { return chair_release_brakes(why); },
  });
  std::optional<stem::StemModule> stem_module; // module 7: the seat (chair build)
  if (seat)
    stem_module.emplace(stem::StemModule::Config{
        .controller = seat->controller(),
        .swivel = &seat->swivel(),
        .app = {.project = running.project_name,
                .version = running.version,
                .build = running.date + " " + running.time + " · elf " + elf_hash(),
                .idf = running.idf_version},
        .log_level = espp::Logger::Verbosity::INFO,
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
      stop_seat();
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
    if (stem_module)
      dispatcher.register_module(
          stem_proto::kModule,
          [&, send, transport](const Frame &frame) {
            if (!frame.is_reply())
              stem_module->handle_frame(frame, static_cast<stem::StemModule::Transport>(transport), send);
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
  // the seat's module 7 streams on its own period / stall clock (its snapshot reads six
  // drives' status: CAN transactions, so only when its stream is due)
  std::array<TelemetryClock::time_point, base::BaseModule::kTransportCount> seat_stall_start{};
  std::array<TelemetryClock::time_point, base::BaseModule::kTransportCount> seat_next_send{};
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
         // the seat (module 7), the same rules as STEM_V3's telemetry task
         std::optional<stem::State> seat_state;
         for (size_t i = 0; stem_module && i < base::BaseModule::kTransportCount; ++i) {
           const auto transport = static_cast<Transport>(i);
           const auto seat_transport = static_cast<stem::StemModule::Transport>(i);
           if (!stem_module->streaming(seat_transport))
             continue;
           const char *name = transport == Transport::Vendor ? "WebUSB" : "CDC";
           const bool connected =
               transport == Transport::Vendor ? usb.is_vendor_connected() : usb.is_cdc_connected();
           auto &stall_start = seat_stall_start[i];
           if (!connected) {
             stem_module->set_streaming(seat_transport, false);
             stall_start = {};
             logger.info("Seat telemetry stopped on {}: the host disconnected", name);
             continue;
           }
           const auto period = std::chrono::milliseconds(stem_module->stream_period_ms(seat_transport));
           auto &next_send = seat_next_send[i];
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
           if (!seat_state)
             seat_state = seat->controller().snapshot(true);
           const auto frame =
               stem_module->build_state_frame(stem_proto::Msg::Telemetry, *seat_state, seat_transport);
           if (sender(transport)(frame)) {
             stall_start = {};
           } else if (stall_start == TelemetryClock::time_point{}) {
             stall_start = now;
           } else if (now - stall_start > kTelemetryStallTimeout) {
             stem_module->set_streaming(seat_transport, false);
             stall_start = {};
             logger.warn("Seat telemetry auto-paused on {}: the host stopped draining the endpoint", name);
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
    logger.info("USB ready (modules: OTA 0, core dump 4, base 8{}); open web/base_console.html{}",
                seat ? ", seat 7" : "", seat ? " or web/chair_console.html" : "");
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
  auto root_menu = make_cli_menu(controller, wheels, drive, [&] { stop_seat(); });
  if (seat)
    root_menu->Insert(seat->make_cli_menu("seat")); // `seat` enters the seat's commands, `exit` comes back
  static auto cli = std::make_unique<cli::Cli>(std::move(root_menu));
  std::thread([cli_ptr = cli.get()] {
    espp::Cli input(*cli_ptr);
    input.Start();
  }).detach();
  logger.info("CLI ready: status, jog <node> <deg>, sign <node> <1|-1|0>, ref <node> <s>, corner <FL|FR|RL|RR> <s>, mid <L|R> <a1> <a2>, "
              "stop, brakes, release, off <node>, off_all, reset_fault, torque_limit_permille <n>{}",
              seat ? "; seat (the seat's commands: help there, exit back)" : "");

  while (true)
    std::this_thread::sleep_for(1s);
}

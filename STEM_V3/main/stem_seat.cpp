// The STEM seat as one unit (see stem_seat.hpp). Moved out of STEM_V3's main.cpp
// (2026-12-03) so base_linkage can run the same seat code on the chair's one board.

#include "stem_seat.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <ostream>
#include <span>
#include <thread>
#include <utility>
#include <vector>

#include "ik_5bar.hpp"
#include "nvs.hpp"

using namespace std::chrono_literals;

namespace stem {

namespace {

// CANopen heartbeat from this board (COB 0x700 + id, state 5 = operational).
// Every seat actuator is a heartbeat consumer of it (0x1016): if the board stops
// talking (crash, reset, cable) for kHeartbeatTimeoutMs the drives should raise a
// fault and stop. The EYOU drives ignore it (tested 2026-11-20).
constexpr uint8_t kHeartbeatNodeId = 0x7F;
constexpr auto kHeartbeatPeriod = 50ms;
constexpr uint16_t kHeartbeatTimeoutMs = 300;

constexpr float kSwivelJoystickDeadband = 0.2f;
constexpr float kSwivelJoystickMaxRate = 10.0f; // seat deg/s at full stick

// The seat read-out of 2026-12-02 (STEM_V3 board, CLI read_zero / swivel), for
// import_stem_cal: project doc claude/stem_calibration_transfer.md Rev C. Only the
// M3_Seat zeros are still current: M1 / M2 (101-104) were replaced on 2026-12-07,
// see kM1M2SwapZeros.
struct SavedZero {
  uint8_t node;
  int32_t pulses;
};
constexpr SavedZero kStemCalZeros[] = {
    {106, -9497782}, {105, -18403730}, // M3_Seat
};
// M1 / M2 replacement motors 91-94 (non-F PHU-25H-110, replace 101-104), for
// import_m1m2_zeros: the EYOU stand zero (arm tip on the plate) of each, as the
// drive's raw position. Each was installed at the angle the motor it replaces read,
// so the pair angles and every angle-based setting are unchanged. Source:
// eyou_calibration/calibrations/stem_m1m2_motor_replacement.json Rev C (2026-12-07).
constexpr SavedZero kM1M2SwapZeros[] = {
    {92, -14884407}, {91, -8459337}, // M1_Seat (install angles -25.25 / +25.22 deg)
    {94, -9884469},  {93, -17121462}, // M2_Seat (+0.25 / -0.22 deg)
};
constexpr int32_t kStemCalSwivelProtocol = 2;    // V2 (confirmed)
constexpr int32_t kStemCalSwivelDirection = 1;   // motor + = seat left
constexpr int32_t kStemCalSwivelZeroCdeg = -1282; // actuator output at seat 0, centidegrees

void print_solution(std::ostream &out, const stem::IkSolution &s) {
  out << "M3=(" << s.m3[0] << ", " << s.m3[1] << ")\n"
      << "J1=(" << s.j1[0] << ", " << s.j1[1] << ")\n"
      << "J2=(" << s.j2[0] << ", " << s.j2[1] << ")\n"
      << "J3=(" << s.j3[0] << ", " << s.j3[1] << ")\n"
      << "theta1_deg=" << s.theta1_deg << "\n"
      << "theta2_deg=" << s.theta2_deg << "\n"
      << "plate_angle_deg=" << s.plate_angle_deg << "\n"
      << "m3_angle_deg=" << s.m3_angle_deg << "\n";
}

uint32_t now_ms() {
  return static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                   std::chrono::steady_clock::now().time_since_epoch())
                                   .count());
}


// Console CLI: the same operations the USB module exposes, on top of the same
// controller (so limits / rejections / tracked state agree).
std::unique_ptr<cli::Menu> make_seat_cli_menu(const std::string &name,
                                              stem::StemController &controller,
                                              std::span<EyouMotor> actuators,
                                              stem::SeatSwivel &swivel, CanBus &can_bus,
                                              stem::SeatJoystick &seat_joy,
                                              std::atomic<bool> &heartbeat_enabled) {
  auto menu = std::make_unique<cli::Menu>(name);
  menu->Insert(
      "seat_joy",
      [&seat_joy](std::ostream &out, int on) {
        seat_joy.set_enabled(on != 0);
        out << "seat joystick (seat + swivel sticks) " << (on != 0 ? "ON" : "OFF")
            << " until reboot; state: " << stem::SeatJoystick::to_string(seat_joy.state()) << "\n";
      },
      "Joystick control of the seat linkage + swivel, off at every boot: seat_joy <0|1>");
  menu->Insert(
      "set",
      [&controller](std::ostream &out, const std::string &pair_name, float degrees) {
        const auto pair = stem::pair_from_name(pair_name);
        if (!pair) {
          out << "Unknown pair '" << pair_name << "'. Use M1_Seat, M2_Seat or M3_Seat (or m1 / m2 / m3).\n";
          return;
        }
        const auto result = controller.set_pair(*pair, degrees, 0.0f);
        out << pair_name << " -> " << degrees << " deg: " << stem::StemController::to_string(result)
            << "\n";
      },
      "Set one pair position at the default set speed: set <M1_Seat|M2_Seat|M3_Seat> <degrees>");
  menu->Insert(
      "ik",
      [](std::ostream &out, float x, float y) {
        stem::IkSolution solution{};
        if (!stem::solve_ik_for_m3(x, y, solution)) {
          out << "IK solution failed for x=" << x << ", y=" << y << "\n";
          return;
        }
        print_solution(out, solution);
      },
      "Solve the 5-bar IK at an absolute M3 point (analysis frame): ik <x> <y>");
  menu->Insert(
      "ik_ref",
      [&controller](std::ostream &out, float x_rel, float y_rel) {
        stem::PoseCommand pose{};
        if (!controller.solve(x_rel, y_rel, pose)) {
          out << "IK solution failed for x_rel=" << x_rel << ", y_rel=" << y_rel << "\n";
          return;
        }
        print_solution(out, pose.solution);
        out << "pairs: M1_Seat=" << pose.pair_deg[0] << " M2_Seat=" << pose.pair_deg[1]
            << " M3_Seat=" << pose.pair_deg[2] << " deg"
            << (pose.within_limits ? "" : " (OUTSIDE LIMITS)") << "\n";
      },
      "Solve the IK relative to the calibration reference (no motion): ik_ref <x_rel> <y_rel>");
  menu->Insert(
      "move",
      [&controller](std::ostream &out, float x_rel, float y_rel) {
        stem::PoseCommand pose{};
        const auto result = controller.move_to(x_rel, y_rel, 0.0f, &pose);
        out << "move x=" << x_rel << ", y=" << y_rel << ": "
            << stem::StemController::to_string(result);
        if (result != stem::StemController::Result::Unreachable) {
          out << " (M1_Seat=" << pose.pair_deg[0] << " M2_Seat=" << pose.pair_deg[1]
              << " M3_Seat=" << pose.pair_deg[2] << " deg)";
        }
        out << "\n";
      },
      "Solve IK relative to the reference and move all pairs: move <x_rel> <y_rel>");
  menu->Insert(
      "home",
      [&controller](std::ostream &out) {
        out << "home: " << stem::StemController::to_string(controller.home(0.0f)) << "\n";
      },
      "Move to the home position, M3 (120, 290): home");
  menu->Insert(
      "stream_tuning",
      [&controller](std::ostream &out, int lead_ms, int every) {
        if (lead_ms == 0 && every == 0) {
          out << "stream_tuning: lead " << static_cast<int>(controller.stream_lead_s() * 1000.0f)
              << " ms, set-point every " << static_cast<int>(controller.stream_every()) << " tick(s)\n";
          return;
        }
        const bool ok = every >= 1 && every <= 4 &&
                        controller.set_stream_tuning(static_cast<float>(lead_ms) / 1000.0f,
                                                     static_cast<uint8_t>(every));
        out << "stream_tuning: " << (ok ? "set" : "refused (lead 100..600 ms, every 1..4)") << " - lead "
            << static_cast<int>(controller.stream_lead_s() * 1000.0f) << " ms, every "
            << static_cast<int>(controller.stream_every()) << " tick(s) (until reboot)\n";
      },
      "Pose-move streaming (smoothness tests, until reboot): stream_tuning <lead_ms 100..600> <every 1..4>; "
      "stream_tuning 0 0 shows it. Default 350 1.");
  menu->Insert(
      "stream_speed",
      [&controller](std::ostream &out, int plan) {
        controller.set_stream_plan_speed(plan != 0);
        out << "stream_speed: each set-point's speed from "
            << (controller.stream_plan_speed() ? "the plan (default)" : "step / period") << " (until reboot)\n";
      },
      "Pose-move set-point speed (smoothness tests, until reboot): stream_speed <0 = step / period (the Nov baseline) | 1 = the plan's (default)>");
  // Diagnostics: read objects from the drives (read only - nothing moves).
  auto print_sdo = [](std::ostream &out, EyouMotor &motor, uint16_t index, uint8_t sub,
                      const char *label) {
    uint32_t raw = 0;
    uint8_t size = 0;
    char line[160];
    if (!motor.read_sdo(index, sub, raw, size)) {
      std::snprintf(line, sizeof(line), "  %3d  0x%04X:%02X %-26s  no answer / aborted (code in the log)\n",
                    static_cast<int>(motor.node_id()), static_cast<unsigned>(index),
                    static_cast<unsigned>(sub), label);
    } else {
      float as_float = 0.0f;
      std::memcpy(&as_float, &raw, sizeof(as_float));
      const int32_t as_int = size == 1 ? static_cast<int8_t>(raw)
                             : size == 2 ? static_cast<int16_t>(raw)
                                         : static_cast<int32_t>(raw);
      std::snprintf(line, sizeof(line), "  %3d  0x%04X:%02X %-26s  raw 0x%08lX (%d B)  int %ld  real %g\n",
                    static_cast<int>(motor.node_id()), static_cast<unsigned>(index),
                    static_cast<unsigned>(sub), label, static_cast<unsigned long>(raw),
                    static_cast<int>(size),
                    static_cast<long>(as_int), size == 4 ? static_cast<double>(as_float) : 0.0);
    }
    out << line;
  };
  menu->Insert(
      "sdo_read",
      [actuators, print_sdo](std::ostream &out, int node, const std::string &index, int sub) {
        const auto idx = static_cast<uint16_t>(std::strtoul(index.c_str(), nullptr, 0));
        for (auto &motor : actuators) {
          if (node == 0 || motor.node_id() == node) {
            print_sdo(out, motor, idx, static_cast<uint8_t>(sub), "");
          }
        }
      },
      "Read an object from a drive (0 = all six): sdo_read <node> <index, e.g. 0x27BD> <sub>");
  menu->Insert(
      "sensor_info",
      [actuators, print_sdo](std::ostream &out) {
        struct Item {
          uint16_t index;
          uint8_t sub;
          const char *label;
        };
        constexpr Item items[] = {
            {0x1018, 2, "product code"},          {0x1018, 3, "revision"},
            {0x1018, 4, "serial number"},         {0x603F, 0, "error code (0x7512 = sensor)"},
            {0x2087, 0, "rated torque (int = mNm)"}, {0x2452, 0, "torque offset (tare)"},
            {0x2453, 0, "torque filter Hz"},      {0x27BD, 0, "torque value (int = mNm)"},
            {0x27BC, 0, "torque reference"},   {0x6061, 0, "mode display"},
        };
        for (auto &motor : actuators) {
          out << "motor " << static_cast<int>(motor.node_id()) << ":\n";
          for (const auto &item : items) {
            print_sdo(out, motor, item.index, item.sub, item.label);
          }
        }
      },
      "Torque-sensor diagnostics on all six drives (read only): sensor_info");
  menu->Insert(
      "heartbeat",
      [&heartbeat_enabled](std::ostream &out, int on) {
        heartbeat_enabled.store(on != 0);
        out << "heartbeat " << (on ? "ON" : "PAUSED (drives should fault within 300 ms)") << "\n";
      },
      "Pause / resume this board's CANopen heartbeat (watchdog test): heartbeat <0|1>");
  menu->Insert(
      "heartbeat_test",
      [&controller, actuators, &heartbeat_enabled](std::ostream &out) {
        // The gate for velocity streaming: every seat drive must fault when this board's
        // heartbeat stops. Brakes released, seat still (nothing moving), hand on the supply.
        if (controller.brakes_engaged() || controller.moving()) {
          out << "refused: release the brakes and let the seat stand still first (the drives must be on)\n";
          return;
        }
        out << "heartbeat paused for 700 ms..." << std::flush;
        heartbeat_enabled.store(false);
        std::this_thread::sleep_for(std::chrono::milliseconds(700));
        int faulted = 0, total = 0;
        std::string list;
        for (auto &motor : actuators) {
          ++total;
          const bool f = motor.is_faulted(100);
          faulted += f ? 1 : 0;
          list += " " + std::to_string(motor.node_id()) + (f ? ":FAULT" : ":still-on");
        }
        heartbeat_enabled.store(true);
        const bool passed = total > 0 && faulted == total;
        controller.set_heartbeat_verified(passed);
        controller.engage_brakes(); // the faulted drives are off: make the controller agree
        out << " resumed.\n  " << list << "\n  " << (passed ? "PASSED" : "FAILED")
            << ": " << faulted << " of " << total << " drives faulted. Brakes engaged; reset the faults"
            << " (console: Reset fault) before releasing.\n";
        if (!passed) {
          out << "  velocity streaming stays refused. A drive that stayed on ignores the heartbeat:\n"
                 "  check its consumer (0x1016) and save_params, power-cycle, test again.\n";
        }
      },
      "Velocity-streaming gate: pause the heartbeat 700 ms, check every seat drive faulted: heartbeat_test");
  menu->Insert(
      "stream_mode",
      [&controller](std::ostream &out, int velocity) {
        const auto why = controller.set_stream_mode(velocity ? stem::StemController::StreamMode::Velocity
                                                             : stem::StemController::StreamMode::Position);
        out << "stream_mode: " << (why.empty() ? "set" : "refused - " + why) << "; now "
            << (controller.stream_mode() == stem::StemController::StreamMode::Velocity ? "VELOCITY" : "position")
            << " (until reboot)\n";
      },
      "Pose-move streaming: stream_mode <0 = position (default) | 1 = velocity (optional build, after heartbeat_test)>");
  menu->Insert(
      "save_params",
      [actuators, &controller](std::ostream &out) {
        // 0x1010:01 "save" = every drive parameter to the drive's own EEPROM (~3 s each,
        // never power off meanwhile). Brakes must be engaged so nothing can move.
        if (!controller.brakes_engaged()) {
          out << "refused: engage the brakes first (console: Engage brakes & stop)\n";
          return;
        }
        for (auto &motor : actuators) {
          out << "  " << int(motor.node_id()) << ": saving..." << std::flush;
          if (!motor.save_parameters(1, 1000)) {
            out << " FAILED (write refused, see the log)\n";
            continue;
          }
          uint32_t raw = 0;
          uint8_t size = 0;
          bool done = false;
          for (int waited = 0; waited < 6000 && !done; waited += 250) {
            vTaskDelay(pdMS_TO_TICKS(250));
            done = motor.read_sdo(0x1010, 1, raw, size, 200) && raw == 2;
          }
          out << (done ? " saved\n" : " NOT confirmed (0x1010:01 never read 2)\n");
        }
        out << "done. Power-cycle the drives, then repeat the heartbeat test.\n";
      },
      "Save every drive parameter to the drives' EEPROM (brakes engaged; ~3 s per drive): "
      "save_params");
  menu->Insert(
      "measure",
      [&controller](std::ostream &out, int on, int mode) {
        out << "measure " << (on ? "on" : "off") << ": "
            << stem::StemController::to_string(
                   controller.set_measure_mode(on != 0, static_cast<int8_t>(mode)))
            << "\n";
      },
      "Measure mode (drives off, brakes hold, torque sensors read): measure <1|0> <mode 13|1>");
  menu->Insert(
      "tilt",
      [&controller](std::ostream &out, float tilt_deg) {
        out << "seat tilt " << tilt_deg
            << " deg: " << stem::StemController::to_string(controller.set_seat_tilt(tilt_deg, 0.0f))
            << "\n";
      },
      "Set the seat tilt offset (deg on top of the IK level angle), kept across moves: tilt <deg>");
  menu->Insert(
      "stop",
      [&controller](std::ostream &out) {
        out << (controller.stop() ? "All pairs stopped.\n" : "Stop failed for some pair.\n");
      },
      "Stop all actuator pairs: stop");
  menu->Insert(
      "get",
      [&controller](std::ostream &out) {
        const auto state = controller.snapshot(false);
        for (uint8_t i = 0; i < stem::kPairCount; ++i) {
          out << stem::to_string(static_cast<stem::Pair>(i)) << ": " << state.pair_deg[i]
              << " deg\n";
        }
        out << "seat tilt: " << state.seat_tilt_deg << " deg\n";
        out << "pose: ";
        if (state.pose_valid)
          out << "x_rel=" << state.pose_x << " y_rel=" << state.pose_y;
        else
          out << "(invalid)";
        out << "; target: ";
        if (state.target_valid)
          out << "x_rel=" << state.target_x << " y_rel=" << state.target_y;
        else
          out << "(none)";
        out << "\n";
      },
      "Get tracked pair positions and the resulting pose: get");
  menu->Insert(
      "status",
      [actuators](std::ostream &out) {
        for (auto &actuator : actuators) {
          uint16_t statusword = 0;
          float position_degrees = 0.0f;
          if (actuator.get_statusword(statusword) && actuator.get_position(position_degrees)) {
            out << "Motor " << static_cast<int>(actuator.node_id())
                << ": state=" << EyouMotor::ds402_state_name(statusword)
                << ", position=" << position_degrees << " deg";
            int16_t torque = 0;
            float velocity = 0.0f;
            if (actuator.get_torque(torque) && actuator.get_velocity(velocity)) {
              out << ", torque=" << torque << " permille, velocity=" << velocity << " deg/s";
            }
            out << "\n";
          } else {
            out << "Motor " << static_cast<int>(actuator.node_id()) << ": status read failed\n";
          }
        }
      },
      "Get status for all motors: status");
  auto report_torque_limit = [&controller](std::ostream &out, stem::StemController::Result result) {
    out << stem::StemController::to_string(result);
    if (result == stem::StemController::Result::OutOfLimits) {
      out << " (ceiling " << controller.config().max_torque_permille << " permille";
      if (controller.rated_torque_mnm() != 0) {
        out << " = " << controller.permille_to_nm(controller.config().max_torque_permille) << " Nm";
      }
      out << ", menuconfig)";
    }
    if (result == stem::StemController::Result::Ok) {
      out << ": every motor at " << controller.torque_limit() << " permille of rated";
      if (controller.rated_torque_mnm() != 0) {
        out << " = " << controller.permille_to_nm(controller.torque_limit()) << " Nm";
      }
    }
    out << "\n";
  };
  menu->Insert(
      "torque_limit",
      [&controller, report_torque_limit](std::ostream &out, float newton_metres) {
        out << "torque limit " << newton_metres << " Nm: ";
        report_torque_limit(out, controller.set_torque_limit_nm(newton_metres));
        if (controller.rated_torque_mnm() == 0) {
          out << "  (the rated torque could not be read from any motor: torque_limit_permille "
                 "<n> sets it relative to the rated torque)\n";
        }
      },
      "Set every motor's torque limit in newton-metres, up to the menuconfig ceiling: "
      "torque_limit <Nm>");
  menu->Insert(
      "torque_limit_permille",
      [&controller, report_torque_limit](std::ostream &out, int permille) {
        if (permille < 0 || permille > 0xFFFF) {
          out << "torque limit must be 0..65535 permille of the rated torque\n";
          return;
        }
        out << "torque limit " << permille << " permille: ";
        report_torque_limit(out, controller.set_torque_limit(static_cast<uint16_t>(permille)));
      },
      "The same, per-thousand of the rated torque (1000 = rated): torque_limit_permille <n>");
  menu->Insert(
      "set_node_id",
      [actuators](std::ostream &out, int old_id, int new_id) {
        if (old_id < 1 || old_id > 127 || new_id < 1 || new_id > 127) {
          out << "node ids are 1..127\n";
          return;
        }
        for (auto &actuator : actuators) {
          if (actuator.node_id() != static_cast<uint8_t>(old_id)) {
            continue;
          }
          out << "re-addressing the drive at node " << old_id << " to " << new_id
              << " (writes both Node-ID objects, saves, resets communication; ~5 s)...\n";
          switch (actuator.set_drive_node_id(static_cast<uint8_t>(new_id))) {
          case EyouMotor::NodeIdResult::Applied:
            out << "applied: the drive answers on " << new_id
                << " and this motor object follows it; its software zero is per node - "
                   "load_zero / zero again\n";
            return;
          case EyouMotor::NodeIdResult::SavedNeedsPowerCycle:
            out << "saved: the drive keeps " << old_id
                << " until it is power-cycled; this object stays on the old id\n";
            return;
          case EyouMotor::NodeIdResult::Failed:
            out << "FAILED: nothing changed (see the log)\n";
            return;
          }
        }
        out << "no motor object talks to node " << old_id << " (the pairs use 91-94, 105, 106)\n";
      },
      "Re-address an Eyou drive (replacement actuator): set_node_id <current id> <new id>");
  menu->Insert(
      "can",
      [&can_bus](std::ostream &out) {
        const auto s = can_bus.get_status();
        out << "CAN controller: " << s.state << "\n  TEC " << s.tx_error_count << ", REC "
            << s.rx_error_count << ", bus errors since start " << s.bus_error_count
            << ", TX queue free " << s.tx_queue_free << "\n  by type: stuff " << s.stuff_errors
            << ", form " << s.form_errors << ", bit " << s.bit_errors << ", ack " << s.ack_errors
            << ", arbitration lost " << s.arbitration_lost << " (normal, retransmitted)\n  bus-off "
            << s.bus_off_count << " time(s) since start (recovered automatically)\n";
        if (s.bus_off) {
          out << "  the controller left the bus: fix the wiring / bitrate, then `can_recover`\n";
        } else if (s.stuff_errors + s.form_errors + s.bit_errors > 0) {
          out << "  corrupted frames: signal integrity - 120 ohm termination at BOTH ends only "
                 "(about 60 ohm across H/L, bus unpowered), every node's isolated CAN ground "
                 "tied to the bus ground, short stubs, or a node at another bitrate (the Eyou "
                 "drives run 1 Mbit/s)\n";
        } else if (s.ack_errors > 0) {
          out << "  frames we sent were not acknowledged by anyone: bus open / all nodes off at "
                 "that moment\n";
        } else {
          out << "  no bus errors: a node that does not answer is off, unpowered, at another id "
                 "or not on this bus\n";
        }
      },
      "Print the CAN controller state and error counters (bitrate / wiring check)");
  menu->Insert(
      "can_recover",
      [&can_bus](std::ostream &out) {
        out << (can_bus.recover() ? "bus-off recovery started; `can` shows when it is back\n"
                                  : "recovery not started (see the log)\n");
      },
      "Start the CAN bus-off recovery");
  menu->Insert(
      "release",
      [&controller](std::ostream &out) {
        out << (controller.release_brakes() ? "All motor brakes released.\n"
                                            : "Failed to release some brakes.\n");
      },
      "Release brakes for all actuator pairs: release");
  menu->Insert(
      "engage",
      [&controller](std::ostream &out) {
        out << (controller.engage_brakes() ? "Brakes engaged: drives off, moves refused until release.\n"
                                           : "Engage: a drive did not confirm (see the log).\n");
      },
      "Stop and engage the brakes (drives off) until release: engage");
  menu->Insert(
      "reset_fault",
      [&controller](std::ostream &out) {
        out << (controller.reset_fault()
                    ? "Faults cleared, drives enabled (see `status`).\n"
                    : "A fault did not clear or a drive did not re-enable: its cause is still "
                      "there (overload, a hard stop, the limit) - see `status` for the error "
                      "code, fix the cause, try again.\n");
      },
      "Clear the DS402 fault of every faulted motor and re-enable its pair: reset_fault");
  menu->Insert(
      "zero",
      [&controller](std::ostream &out, const std::string &pair_name) {
        const auto pair = stem::pair_from_name(pair_name);
        if (!pair && pair_name != "all") {
          out << "Unknown pair '" << pair_name << "'. Use M1_Seat, M2_Seat, M3_Seat (m1 / m2 / m3), or all.\n";
          return;
        }
        controller.zero(pair, false);
        out << pair_name << " zeroed without alignment.\n";
      },
      "Set a pair's (or all pairs') current position as zero without alignment: zero "
      "<M1_Seat|M2_Seat|M3_Seat|all>");
  menu->Insert(
      "zero_to",
      [&controller](std::ostream &out, const std::string &pair_name, float deg) {
        const auto pair = stem::pair_from_name(pair_name);
        if (!pair) {
          out << "Unknown pair '" << pair_name << "'. Use M1_Seat, M2_Seat or M3_Seat (m1 / m2 / m3).\n";
          return;
        }
        out << (controller.zero_pair_to(*pair, deg)
                    ? pair_name + " now reads " + std::to_string(deg) +
                          " deg here (nothing moved). check_zero, then save_zero to keep it.\n"
                    : std::string("zero_to failed (see the log).\n"));
      },
      "Re-zero a pair so its current position reads <deg>, nothing moves (e.g. after leveling the "
      "seat by hand at HOME: zero_to M3_Seat 15.10): zero_to <M1_Seat|M2_Seat|M3_Seat> <deg>");
  menu->Insert(
      "zero_align",
      [&controller](std::ostream &out, const std::string &pair_name) {
        const auto pair = stem::pair_from_name(pair_name);
        if (!pair && pair_name != "all") {
          out << "Unknown pair '" << pair_name << "'. Use M1_Seat, M2_Seat, M3_Seat (m1 / m2 / m3), or all.\n";
          return;
        }
        controller.zero(pair, true);
        out << pair_name << " zeroed after alignment.\n";
      },
      "Set a pair's (or all pairs') current position as zero after alignment: zero_align "
      "<M1_Seat|M2_Seat|M3_Seat|all>");
  menu->Insert(
      "save_zero",
      [&controller](std::ostream &out) {
        out << (controller.save_zero() ? "All pairs' zero saved to NVS.\n"
                                       : "Zero save failed for one or more pairs.\n");
      },
      "Persist every pair's software zero to NVS: save_zero");
  menu->Insert(
      "read_zero",
      [&controller](std::ostream &out) {
        std::array<std::array<int32_t, 2>, stem::kPairCount> zero_pulses{};
        if (!controller.read_zero(zero_pulses)) {
          out << "Failed to read one or more saved software zeros from NVS.\n";
          return;
        }
        const auto &config = controller.config();
        const PairedEyouActuator *pairs[] = {&config.m1_seat, &config.m2_seat, &config.m3_seat};
        for (uint8_t i = 0; i < stem::kPairCount; ++i) {
          out << stem::to_string(static_cast<stem::Pair>(i)) << " (nodes "
              << static_cast<int>(pairs[i]->primary_id()) << ", "
              << static_cast<int>(pairs[i]->secondary_id()) << "): " << zero_pulses[i][0] << ", "
              << zero_pulses[i][1] << " pulses\n";
        }
      },
      "Read every motor's saved software zero without loading it: read_zero");
  menu->Insert(
      "load_zero",
      [&controller](std::ostream &out) {
        out << (controller.load_zero() ? "All pairs' zero loaded from NVS.\n"
                                       : "Zero load failed for one or more pairs.\n");
        if (controller.has_zero_mismatch()) {
          out << "ERROR: pair zero mismatch detected; moves are blocked until re-zeroed.\n";
        }
      },
      "Load every pair's software zero from NVS: load_zero");
  menu->Insert(
      "check_zero",
      [&controller](std::ostream &out) {
        out << (controller.check_pairs()
                    ? "All pairs are mirrored within tolerance.\n"
                    : "ERROR: pair zero mismatch detected; moves are blocked until re-zeroed.\n");
      },
      "Check every pair's positions are mirrored (primary ~= -secondary): check_zero");
  menu->Insert(
      "swivel",
      [&swivel](std::ostream &out) {
        const auto sw = swivel.snapshot();
        const auto f = [](float v) { return std::isfinite(v) ? std::to_string(v) : std::string("-"); };
        out << "seat swivel (motor " << int(swivel.config().motor_id) << "): "
            << (sw.probed ? (sw.answered ? "answering" : "NOT answering") : "never answered") << "\n"
            << "  protocol: detected " << stem::swivel::to_string(sw.detected) << ", confirmed "
            << stem::swivel::to_string(sw.confirmed) << (sw.model[0] ? " model " : "")
            << sw.model.data() << "\n"
            << "  direction " << int(sw.direction) << " (+1/-1, 0 = not tested), zero "
            << (sw.zero_valid ? "confirmed" : "NOT confirmed this boot")
            << (sw.saved_zero ? " (saved zero would read " + f(sw.saved_zero_seat_deg) + " deg)" : "")
            << "\n  seat " << f(sw.seat_deg) << " deg, target " << f(sw.target_deg)
            << " deg, actuator output " << sw.output_deg << " deg, " << int(sw.temperature_c)
            << " C, " << sw.current_a << " A\n  fault " << int(sw.fault)
            << (sw.moving ? ", moving" : "") << "\n";
      },
      "Seat swivel status: swivel");
  menu->Insert(
      "swivel_move",
      [&swivel](std::ostream &out, float degrees, float speed) {
        out << "swivel_move " << degrees << ": "
            << stem::SeatSwivel::to_string(swivel.move_to(degrees, speed)) << "\n";
      },
      "Turn the seat to an angle (+ = left), speed deg/s (0 = default): swivel_move <deg> <speed>");
  menu->Insert(
      "swivel_jog",
      [&swivel](std::ostream &out, float degrees) {
        out << "swivel_jog " << degrees << ": "
            << stem::SeatSwivel::to_string(swivel.jog(degrees, 0.0f)) << "\n";
      },
      "Turn the seat by a small angle (<= 10 deg before a zero): swivel_jog <deg>");
  menu->Insert(
      "swivel_probe",
      [&swivel](std::ostream &out) {
        out << (swivel.probe() ? "swivel answered\n" : "swivel did not answer\n");
      },
      "Look for the swivel motor again (detect protocol, read NVS settings): swivel_probe");
  menu->Insert(
      "swivel_stop",
      [&swivel](std::ostream &out) {
        out << (swivel.stop() ? "swivel stopped (holding)\n" : "swivel stop not confirmed\n");
      },
      "Stop the seat swivel and hold: swivel_stop");
  menu->Insert(
      "swivel_zero",
      [&swivel](std::ostream &out, const std::string &mode) {
        const auto r = mode == "keep" ? swivel.keep_saved_zero() : mode == "here" ? swivel.set_zero_here()
                                                                                : stem::SeatSwivel::Result::InvalidArgument;
        out << "swivel_zero " << mode << ": " << stem::SeatSwivel::to_string(r) << "\n";
      },
      "Seat faces forward now: swivel_zero here | use the saved zero: swivel_zero keep");
  menu->Insert(
      "swivel_dir",
      [&swivel](std::ostream &out, int sign) {
        out << "swivel_dir " << sign << ": "
            << stem::SeatSwivel::to_string(swivel.set_direction(static_cast<int8_t>(sign))) << "\n";
      },
      "After swivel_jog 2: 1 if the seat turned LEFT, -1 if it turned right: swivel_dir <1|-1>");
  menu->Insert(
      "swivel_protocol",
      [&swivel](std::ostream &out, int version, const std::string &force) {
        const auto r = swivel.confirm_protocol(static_cast<stem::swivel::Protocol>(version),
                                               force == "force");
        out << "swivel_protocol " << version << ": " << stem::SeatSwivel::to_string(r) << "\n";
      },
      "Confirm the MyActuator protocol after checking the label: swivel_protocol <2|3> <ok|force>");
  menu->Insert(
      "swivel_clear",
      [&swivel](std::ostream &out) {
        swivel.clear_fault();
        out << "swivel fault cleared\n";
      },
      "Clear a latched swivel guard fault: swivel_clear");
  menu->Insert(
      "swivel_set_id",
      [&swivel](std::ostream &out, int old_id, int new_id, const std::string &confirm) {
        // MyActuator 0x79 "CAN ID setting" goes out on the broadcast id 0x300: EVERY
        // MyActuator on the bus takes the new id. On this chair the swivel is the
        // only one (the base's hub wheels and the Eyou / PHU drives are CANopen).
        auto &bus = swivel.config().bus;
        const auto answers = [&bus](int id) {
          MotorPacket probe{};
          probe.id = static_cast<uint32_t>(id);
          probe.length = 8;
          probe.data[0] = 0x9A; // read status 1 (temperature, voltage, errors): V2 and V3
          MotorPacket reply{};
          for (int attempt = 0; attempt < 3; ++attempt) {
            if (bus.request(probe, reply, 50)) return true;
          }
          return false;
        };
        const auto listened = [](int id) {
          return id == kSeatSwivelMotorId || id == kSeatSwivelPreviousMotorId;
        };
        if (confirm != "ok") {
          out << "swivel_set_id: add ok to confirm (swivel_set_id " << old_id << " " << new_id
              << " ok). Every MyActuator on the bus takes the new id.\n";
          return;
        }
        if (old_id == new_id || !listened(old_id) || !listened(new_id)) {
          out << "swivel_set_id: this build can only move the swivel between ids "
              << int(kSeatSwivelPreviousMotorId) << " and " << int(kSeatSwivelMotorId) << "\n";
          return;
        }
        swivel.stop();
        if (!answers(old_id)) {
          out << "swivel_set_id: no MyActuator answers on id " << old_id
              << (answers(new_id) ? " (it already answers on " + std::to_string(new_id) + ")" : "")
              << ": nothing changed\n";
          return;
        }
        if (answers(new_id)) {
          out << "swivel_set_id: id " << new_id << " is already taken on the bus: nothing changed\n";
          return;
        }
        MotorPacket write{};
        write.id = static_cast<uint32_t>(old_id);
        write.length = 8;
        write.data[0] = 0x79;  // CAN ID setting
        write.data[2] = 0;     // 0 = write
        write.data[7] = static_cast<uint8_t>(new_id);
        if (!bus.send(write)) {
          out << "swivel_set_id: CAN send failed: nothing changed\n";
          return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        const bool on_new = answers(new_id), on_old = answers(old_id);
        if (on_new && !on_old) {
          out << "swivel_set_id: done, the swivel now answers on id " << new_id
              << ". Run swivel to check; the saved protocol / direction / zero are kept.\n";
        } else if (on_old) {
          out << "swivel_set_id: the motor still answers on id " << old_id
              << ": it did not take the change (some V2 drivers may not support 0x79). "
                 "Set the id with MyActuator's PC tool instead.\n";
        } else {
          out << "swivel_set_id: sent. The motor answers on neither id now: power-cycle the motor "
                 "(motor power), then run swivel; it should answer on id "
              << new_id << ".\n";
        }
      },
      "Move the swivel MyActuator to another CAN id (broadcast: every MyActuator on the bus "
      "takes it): swivel_set_id <old> <new> ok");
  return menu;
}
// One-time import of the seat calibration read from the STEM_V3 board, so the
// combined board does not need re-zeroing. Refuses when any of those values is
// already saved here (unless "force"): it never silently replaces a calibration.
void add_import_command(cli::Menu &menu, stem::StemController &controller, stem::SeatSwivel &swivel) {
  menu.Insert(
      "import_stem_cal",
      [&controller, &swivel](std::ostream &out, const std::string &confirm) {
        if (confirm != "ok" && confirm != "force") {
          out << "import_stem_cal: writes the STEM_V3 board's read-out of 2026-12-02 into this "
                 "board's NVS (M3_Seat zeros 105 / 106, swivel protocol V2 / direction +1 / zero "
                 "-12.82 deg; M1 / M2 zeros: import_m1m2_zeros). Confirm: import_stem_cal ok\n";
          return;
        }
        espp::Nvs nvs;
        std::error_code ec;
        nvs.init(ec);
        if (ec) {
          out << "import_stem_cal: NVS init failed: " << ec.message() << "\n";
          return;
        }
        // what is there now
        std::vector<std::string> present;
        for (const auto &z : kStemCalZeros) {
          std::error_code e;
          int32_t v = 0;
          nvs.get_var("eyou_motor", "zero_" + std::to_string(z.node), v, e);
          if (!e)
            present.push_back("zero_" + std::to_string(z.node) + "=" + std::to_string(v));
        }
        for (const char *key : {"proto", "dir", "zero_cdeg"}) {
          std::error_code e;
          int32_t v = 0;
          nvs.get_var("stem_swivel", key, v, e);
          if (!e)
            present.push_back(std::string("swivel ") + key + "=" + std::to_string(v));
        }
        if (!present.empty() && confirm != "force") {
          out << "import_stem_cal: refused, this board already has seat calibration saved:";
          for (const auto &p : present)
            out << " " << p;
          out << ". Nothing written. (import_stem_cal force overwrites it.)\n";
          return;
        }
        bool ok = true;
        for (const auto &z : kStemCalZeros) {
          std::error_code e;
          nvs.set_var("eyou_motor", "zero_" + std::to_string(z.node), z.pulses, e);
          ok = ok && !e;
        }
        for (const auto &[key, value] :
             {std::pair<const char *, int32_t>{"proto", kStemCalSwivelProtocol},
              {"dir", kStemCalSwivelDirection},
              {"zero_cdeg", kStemCalSwivelZeroCdeg}}) {
          std::error_code e;
          nvs.set_var("stem_swivel", key, value, e);
          ok = ok && !e;
        }
        if (!ok) {
          out << "import_stem_cal: an NVS write failed: check read_zero / swivel before moving\n";
          return;
        }
        // take effect now: the seat zeros (what load_zero does at boot) and the swivel settings
        const bool zeros = controller.load_zero();
        swivel.probe();
        if (!zeros)
          out << "import_stem_cal: saved, but loading the zeros into the drives failed (motors "
                 "powered?): run load_zero once they answer\n";
        out << "import_stem_cal: done. Run check_zero, then swivel; confirm the swivel zero "
               "(swivel_zero keep) as every boot.\n";
      },
      "Write the STEM_V3 board's seat calibration (2026-12-02 read-out) into this board: "
      "import_stem_cal ok");
  // M1 / M2 replacement motors 91-94: their stand zeros only (M3 and the swivel are
  // not touched). Refuses when any of them is already saved (unless "force").
  menu.Insert(
      "import_m1m2_zeros",
      [&controller](std::ostream &out, const std::string &confirm) {
        if (confirm != "ok" && confirm != "force") {
          out << "import_m1m2_zeros: writes the stand zeros of the replacement M1 / M2 motors "
                 "(zero_91..zero_94, 2026-12-07) into this board's NVS. Nothing else changes. "
                 "Confirm: import_m1m2_zeros ok\n";
          return;
        }
        espp::Nvs nvs;
        std::error_code ec;
        nvs.init(ec);
        if (ec) {
          out << "import_m1m2_zeros: NVS init failed: " << ec.message() << "\n";
          return;
        }
        std::vector<std::string> present;
        for (const auto &z : kM1M2SwapZeros) {
          std::error_code e;
          int32_t v = 0;
          nvs.get_var("eyou_motor", "zero_" + std::to_string(z.node), v, e);
          if (!e && v != z.pulses)
            present.push_back("zero_" + std::to_string(z.node) + "=" + std::to_string(v));
        }
        if (!present.empty() && confirm != "force") {
          out << "import_m1m2_zeros: refused, different zeros are already saved:";
          for (const auto &p : present)
            out << " " << p;
          out << ". Nothing written. (import_m1m2_zeros force overwrites them.)\n";
          return;
        }
        bool ok = true;
        for (const auto &z : kM1M2SwapZeros) {
          std::error_code e;
          nvs.set_var("eyou_motor", "zero_" + std::to_string(z.node), z.pulses, e);
          ok = ok && !e;
        }
        if (!ok) {
          out << "import_m1m2_zeros: an NVS write failed: check read_zero before moving\n";
          return;
        }
        const bool zeros = controller.load_zero();
        out << "import_m1m2_zeros: saved."
            << (zeros ? " Loaded. Run status (91-94 within ~1 deg of their install angles "
                        "+25.22 / -25.25 / -0.22 / +0.25 at the old home pose), then check_zero.\n"
                      : " Loading them failed (motors powered? zero mismatch?): run load_zero, "
                        "then check_zero.\n");
      },
      "Write the replacement M1 / M2 motors' stand zeros (91-94, 2026-12-07): "
      "import_m1m2_zeros ok");
}

} // namespace

// ---------------------------------------------------------------------------
// StemSeat
// ---------------------------------------------------------------------------

StemSeat::StemSeat(const Config &config)
    : config_(config)
    , logger_({.tag = "StemSeat", .level = config.log_level})
    , actuators_{{
          // M1 / M2: non-F replacements for 101-104 since 2026-12-07 (same slots:
          // [0] M1 secondary, [1] M1 primary, [2] M2 secondary, [3] M2 primary)
          EyouMotor(config.can_bus, 91),
          EyouMotor(config.can_bus, 92),
          EyouMotor(config.can_bus, 93),
          EyouMotor(config.can_bus, 94),
          EyouMotor(config.can_bus, 105),
          EyouMotor(config.can_bus, 106),
      }}
    // only the swivel's ids (V3 replies on 0x24x, V2 on 0x14x), both ids so
    // swivel_set_id can see a motor on either: 4 of the bus's 64 receiver slots
    , swivel_can_bus_(config.can_bus, std::vector<uint8_t>{kSeatSwivelMotorId, kSeatSwivelPreviousMotorId})
    // Reversed pairs (front / back plane of each axis): 91-92 M1_Seat, 93-94 M2_Seat, 105-106 M3_Seat
    // The tags are literals: the logger keeps a view of its tag, and a tag set
    // after construction would need the mutable-tag logger option (RAM).
    , m2_seat_pair_(actuators_[3], actuators_[2], "PairedEyouActuator-M2_Seat")
    , m1_seat_pair_(actuators_[1], actuators_[0], "PairedEyouActuator-M1_Seat")
    , m3_seat_pair_(actuators_[5], actuators_[4], "PairedEyouActuator-M3_Seat")
    , profile_{
          .velocity_degrees_per_second = 60.0f,
          .acceleration_degrees_per_second_squared = 20.0f,
          .deceleration_degrees_per_second_squared = 20.0f,
      } {
  logger_.info("Six seat motor actuators (IDs 91-94, 105, 106) in three reversed pairs: M1_Seat "
               "92-91, M2_Seat 94-93, M3_Seat 106-105");
}

StemSeat::~StemSeat() {
  seat_xy_twist_subscriber_.reset();
  swivel_xy_twist_subscriber_.reset();
  motion_task_.reset();
  heartbeat_task_.reset();
}

bool StemSeat::start_bus(uint32_t bitrate) {
  // MotorCanBus registers its own receivers inside start(), then brings up the
  // shared CanBus (nobody else calls can_bus.start()).
  can_ok_ = swivel_can_bus_.start(bitrate);
  if (!can_ok_) {
    // Keep going: USB / OTA / core-dump access must not depend on the motors.
    logger_.error("CAN bus failed to start; seat motor commands will fail until reboot");
  }
  auto &can_bus = config_.can_bus;
  controller_ = std::make_unique<StemController>(StemController::Config{
      .m1_seat = m1_seat_pair_,
      .m2_seat = m2_seat_pair_,
      .m3_seat = m3_seat_pair_,
      .motors = actuators_,
      .can_ok = can_ok_,
      .max_torque_permille = config_.max_torque_permille,
      .can_bus = &can_bus,
      // a STOP must not queue behind a set-point nobody acknowledged
      .flush_pending_commands = [&can_bus]() { can_bus.flush_pending(); },
      // one STOP stops the seat swivel too, then whatever the app adds (the base)
      .on_stop = [this]() {
        if (swivel_)
          swivel_->stop();
        if (config_.on_stop)
          config_.on_stop();
      },
      .profile = profile_, // restored after every seat-level pose move
      .log_level = config_.log_level,
  });
  auto &controller = *controller_;

  // Seat swivel (MyActuator). Moves nothing at boot: the protocol, direction and
  // zero must be confirmed first (console Swivel panel / CLI). It may only move
  // while the linkage may: not with the brakes engaged (the boot state) and not
  // in measure mode.
  swivel_ = std::make_unique<SeatSwivel>(SeatSwivel::Config{
      .bus = swivel_can_bus_,
      .motor_id = kSeatSwivelMotorId,
      .motion_allowed =
          [&controller](std::string &why) {
            if (controller.brakes_engaged()) {
              why = "brakes engaged (release them first)";
              return false;
            }
            if (controller.measuring()) {
              why = "measure mode is on";
              return false;
            }
            return true;
          },
      .log_level = config_.log_level,
  });

  // Joystick jog of the seat linkage (and the gate for the swivel stick): OFF at
  // boot, `seat_joy 1` turns it on. Serviced by the motion task.
  seat_joy_ = std::make_unique<SeatJoystick>(SeatJoystick::Hooks{
      .blocked = [&controller]() -> const char * {
        if (controller.brakes_engaged()) {
          return "seat joystick: brakes engaged (release them first)";
        }
        if (controller.measuring()) {
          return "seat joystick: measure mode is on";
        }
        if (controller.has_zero_mismatch()) {
          return "seat joystick: pair zero mismatch (re-zero first)";
        }
        return nullptr;
      },
      .moving = [&controller]() { return controller.moving(); },
      .target = [&controller]() -> std::optional<SeatJoystick::Xy> {
        float x = 0.0f, y = 0.0f;
        if (!controller.target(x, y)) {
          return std::nullopt;
        }
        return SeatJoystick::Xy{x, y};
      },
      .pose = [&controller]() -> std::optional<SeatJoystick::Xy> {
        const auto state = controller.snapshot(false);
        if (!state.pose_valid) {
          return std::nullopt;
        }
        return SeatJoystick::Xy{state.pose_x, state.pose_y};
      },
      .stop_count = [&controller]() { return controller.stop_count(); },
      .move = [&controller](float x_rel, float y_rel) {
        using R = StemController::Result;
        using M = SeatJoystick::MoveResult;
        switch (controller.move_to(x_rel, y_rel, 0.0f)) {
        case R::Ok:
          return M::Ok;
        case R::Unreachable:
        case R::OutOfLimits:
          return M::Refused;
        case R::ZeroMismatch:
        case R::Measuring:
        case R::BrakesEngaged:
          return M::Blocked;
        default:
          return M::Failed;
        }
      },
      .warn = [this](const char *why) { logger_.warn("{}", why); },
  });
  return can_ok_;
}

void StemSeat::boot() {
  if (!controller_ || !can_ok_)
    return;
  auto &controller = *controller_;
  swivel_->probe();
  // Mode before the controlword: a fresh Eyou drive refuses the DS402 enable
  // sequence until modes of operation is set (enable_drive() also prepares
  // it, idempotently), and the torque limit before anything can move.
  // enable = false: the drives stay OFF (brakes engaged) through boot; only
  // the console's "Release brakes" switches them on.
  if (!m1_seat_pair_.configure_profile_position(profile_, false) ||
      !m2_seat_pair_.configure_profile_position(profile_, false) ||
      !m3_seat_pair_.configure_profile_position(profile_, false)) {
    logger_.error("Failed to configure profile-position mode on one or more pairs");
  }
  // Brakes ENGAGED before the torque limit is written (2026-12-08): set_torque_limit, when it
  // raises the limit with the brakes not marked engaged, re-aims every drive where it is - which
  // switched each seat drive ON, one after another, and start_engaged() below then switched
  // them off again: the seat brakes clicked off and on, in series, at every power-on.
  controller.start_engaged();
  const uint16_t boot_permille = std::min(config_.boot_torque_permille, config_.max_torque_permille);
  if (controller.set_torque_limit(boot_permille) != StemController::Result::Ok) {
    logger_.error("Failed to write the boot torque limit ({} permille) to one or more motors",
                  boot_permille);
  } else if (controller.rated_torque_mnm() != 0) {
    logger_.info("Torque limit {} permille of rated = {:.2f} Nm on every motor (ceiling {} = "
                 "{:.2f} Nm, menuconfig; rated {} mNm)",
                 boot_permille, controller.permille_to_nm(boot_permille),
                 config_.max_torque_permille, controller.permille_to_nm(config_.max_torque_permille),
                 controller.rated_torque_mnm());
  } else {
    logger_.info("Torque limit {} permille of rated on every motor (ceiling {}, menuconfig); "
                 "the rated torque was not read, Nm figures come once a motor answers",
                 boot_permille, config_.max_torque_permille);
  }
  for (auto &actuator : actuators_) {
    if (!actuator.set_heartbeat_consumer(kHeartbeatNodeId, kHeartbeatTimeoutMs)) {
      logger_.warn("Motor {}: heartbeat watchdog not configured", actuator.node_id());
    }
  }
  // Boot with the brakes ENGAGED: only the user releases them (console
  // "Release brakes"). Releasing enables the drives, which also clears any
  // fault left by the watchdog.
  controller.start_engaged();
  controller.zero(std::nullopt, false);
  if (!controller.load_zero()) {
    logger_.warn("Failed to load zero for one or more pairs, please load zero manually");
  }
  if (controller.has_zero_mismatch()) {
    logger_.error("Pair zero mismatch after load_zero: moves are blocked until re-zeroed");
  }
  for (auto &actuator : actuators_) {
    uint16_t statusword = 0;
    if (actuator.get_statusword(statusword)) {
      logger_.info("Motor {} state: {}", actuator.node_id(), EyouMotor::ds402_state_name(statusword));
    } else {
      logger_.warn("Motor {} status read failed", actuator.node_id());
    }
  }
}

void StemSeat::start_tasks() {
  if (!controller_ || !can_ok_)
    return;
  auto &can_bus = config_.can_bus;
  heartbeat_task_ = std::make_unique<espp::Task>(espp::Task::Config{
      .callback = [this, &can_bus](std::mutex &m, std::condition_variable &cv) -> bool {
        // Only while the bus is healthy: with the drives unpowered nothing ACKs,
        // and stacking heartbeats on an unacknowledged bus kept the TX queue
        // full (no SDO got through until a reset). Resumes by itself.
        const auto bus = can_bus.get_status();
        // A velocity-streaming move whose motion loop stopped (300 ms): no beat, so the drives'
        // watchdog stops them (see StemController::velocity_loop_stale; never in position mode).
        const bool loop_ok = !controller_ || !controller_->velocity_loop_stale();
        if (heartbeat_enabled_.load() && loop_ok && !bus.bus_off && bus.tx_error_count < 96) {
          CanFrame frame{};
          frame.id = 0x700 + kHeartbeatNodeId;
          frame.dlc = 1;
          frame.data[0] = 0x05; // operational
          can_bus.send(frame, false); // never block: a full queue just skips one beat
        }
        std::unique_lock<std::mutex> lock(m);
        cv.wait_for(lock, kHeartbeatPeriod);
        return false;
      },
      .task_config = {.name = "can_heartbeat", .stack_size_bytes = 3072, .priority = 10}});
  heartbeat_task_->start();
  logger_.info("Heartbeat {} ms as node {} (drives fault after {} ms without it)",
               std::chrono::duration_cast<std::chrono::milliseconds>(kHeartbeatPeriod).count(),
               kHeartbeatNodeId, kHeartbeatTimeoutMs);

  // Pose moves: MOVE / HOME start a seat-level trajectory; this task streams its
  // set-points and runs the level guard (StemController::service).
  motion_task_ = std::make_unique<espp::Task>(espp::Task::Config{
      .callback = [this](std::mutex &m, std::condition_variable &cv) -> bool {
        auto &controller = *controller_;
        // TEMP(tick-timing): measure how long service() takes and the real
        // tick period during pose moves, logged once a second. Remove after the
        // 20 Hz streaming decision (search "TEMP(tick-timing)").
        static auto tt_last_start = std::chrono::steady_clock::now();
        static auto tt_last_log = tt_last_start;
        static float tt_sum_ms = 0, tt_max_ms = 0, tt_period_sum_ms = 0, tt_period_max_ms = 0;
        static int tt_n = 0;
        const auto tt_start = std::chrono::steady_clock::now();
        const bool tt_moving = controller.moving();
        controller.service();
        if (tt_moving) {
          using ms = std::chrono::duration<float, std::milli>;
          const float busy = ms(std::chrono::steady_clock::now() - tt_start).count();
          const float period = ms(tt_start - tt_last_start).count();
          tt_sum_ms += busy;
          tt_max_ms = std::max(tt_max_ms, busy);
          tt_period_sum_ms += period;
          tt_period_max_ms = std::max(tt_period_max_ms, period);
          if (++tt_n > 0 && tt_start - tt_last_log >= 1s) {
            logger_.info("TEMP tick: service avg {:.1f} max {:.1f} ms | period avg {:.1f} max {:.1f} ms ({} ticks)",
                         tt_sum_ms / tt_n, tt_max_ms, tt_period_sum_ms / tt_n, tt_period_max_ms, tt_n);
            tt_sum_ms = tt_max_ms = tt_period_sum_ms = tt_period_max_ms = 0;
            tt_n = 0;
            tt_last_log = tt_start;
          }
        } else {
          tt_n = 0;
          tt_sum_ms = tt_max_ms = tt_period_sum_ms = tt_period_max_ms = 0;
          tt_last_log = tt_start;
        }
        tt_last_start = tt_start;
        // END TEMP(tick-timing)
        seat_joy_->service(now_ms()); // seat stick jog (+ its dead man); idle when off
        swivel_->service(); // poll + guards (+ joystick rate streaming)
        std::unique_lock<std::mutex> lock(m);
        cv.wait_for(lock, 100ms);
        return false; // don't stop the task
      },
      .task_config = {.name = "stem_motion", .stack_size_bytes = 6144}});
  motion_task_->start();
}

void StemSeat::attach_rtps(espp::RtpsParticipant &participant) {
  if (!seat_joy_)
    return;
  seat_xy_twist_subscriber_ = std::make_unique<espp::Subscriber<rammp::XYTwist>>(
      participant,
      espp::Subscriber<rammp::XYTwist>::Config{
          .topic = kSeatXyTwistTopic,
          .type_name = kXyTwistTypeName,
          .reliability = espp::RtpsParticipant::Reliability::BEST_EFFORT,
          .on_message = [this](const rammp::XYTwist &sample) { handle_seat_xy_twist(sample); }});
  if (!seat_xy_twist_subscriber_->is_valid()) {
    logger_.error("Failed to create RTPS subscriber for {}", kSeatXyTwistTopic);
  }
  swivel_xy_twist_subscriber_ = std::make_unique<espp::Subscriber<rammp::XYTwist>>(
      participant,
      espp::Subscriber<rammp::XYTwist>::Config{
          .topic = kSwivelXyTwistTopic,
          .type_name = kXyTwistTypeName,
          .reliability = espp::RtpsParticipant::Reliability::BEST_EFFORT,
          .on_message = [this](const rammp::XYTwist &sample) { handle_swivel_xy_twist(sample); }});
  if (!swivel_xy_twist_subscriber_->is_valid()) {
    logger_.error("Failed to create RTPS subscriber for {}", kSwivelXyTwistTopic);
  }
}

// The seat stick jogs the 5-bar (SeatJoystick, seat_joystick.hpp): the sample is
// only stored here; the motion task's tick moves the seat (and applies the dead
// man). Ignored unless `seat_joy 1` turned the joystick on this boot.
void StemSeat::handle_seat_xy_twist(const rammp::XYTwist &sample) {
  seat_joy_->on_sample(sample.x, sample.y, now_ms());
}

// The swivel stick's y turns the seat (x was the removed base swivel). A rate
// command: SeatSwivel streams position set-points while samples keep coming and
// stops on its own (dead man) when they stop.
// Gated by the same switch as the seat stick (`seat_joy`, off at boot): while it
// is off, a sample only ends a joystick rate jog still running (set_rate(0) is a
// no-op otherwise), so a console swivel move is never touched.
void StemSeat::handle_swivel_xy_twist(const rammp::XYTwist &sample) {
  auto &swivel = *swivel_;
  if (!seat_joy_->enabled()) {
    swivel.set_rate(0.0f);
    return;
  }
  const float y = std::clamp(sample.y, -1.0f, 1.0f);
  const float rate = std::fabs(y) > kSwivelJoystickDeadband
                         ? std::copysign((std::fabs(y) - kSwivelJoystickDeadband) /
                                             (1.0f - kSwivelJoystickDeadband),
                                         y) * kSwivelJoystickMaxRate
                         : 0.0f;
  const auto result = swivel.set_rate(rate);
  if (result != SeatSwivel::Result::Ok && rate != 0.0f) {
    logger_.warn_rate_limited("swivel joystick ignored: {}", SeatSwivel::to_string(result));
  }
}

std::unique_ptr<cli::Menu> StemSeat::make_cli_menu(const std::string &name) {
  auto menu = make_seat_cli_menu(name, *controller_, actuators_, *swivel_, config_.can_bus,
                                 *seat_joy_, heartbeat_enabled_);
  add_import_command(*menu, *controller_, *swivel_);
  return menu;
}

} // namespace stem

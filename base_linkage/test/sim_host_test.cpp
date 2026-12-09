// Simulated-robot test: the REAL BaseController and BaseModule (../main) against 8
// simulated Eyou actuators (sim/eyou_motor.hpp) - jog with an unknown direction,
// refusals at the limits, every watchdog trip, STOP, saved corner directions and the
// USB replies. Real time (each watchdog case takes a few seconds). Run via
// run_host_tests.sh.

#include <cmath>
#include <cstdio>
#include <map>
#include <string>
#include <thread>

#include "base_controller.hpp"
#include "base_module.hpp"

using namespace base;
using namespace std::chrono_literals;
using Fault = EyouMotor::Fault;
using R = BaseController::Result;

namespace {
int failures = 0;
void check(bool ok, const std::string &what) {
  if (!ok) {
    ++failures;
    std::printf("FAIL: %s\n", what.c_str());
  } else {
    std::printf("  ok  %s\n", what.c_str());
  }
}
bool logged(const std::string &needle) {
  for (const auto &l : espp::Logger::history)
    if (l.find(needle) != std::string::npos)
      return true;
  return false;
}
int32_t deg_to_pulses(double d) {
  return static_cast<int32_t>(std::lround(d * EyouMotor::kPulsesPerOutputTurn / EyouMotor::kDegreesPerOutputTurn));
}

struct Rig {
  CanBus bus;
  std::array<EyouMotor, kMotorCount> m{{EyouMotor(bus, 108), EyouMotor(bus, 107), EyouMotor(bus, 110),
                                       EyouMotor(bus, 112), EyouMotor(bus, 109), EyouMotor(bus, 111),
                                       EyouMotor(bus, 114), EyouMotor(bus, 113)}};
  std::map<uint8_t, int8_t> nvs; // the board's saved corner directions
  std::map<uint8_t, double> refs; // the board's saved corner references
  std::unique_ptr<BaseController> c;
  explicit Rig(std::array<int8_t, kMotorCount> menuconfig_signs = {1, 0, 0, 0, 0, 0, 1, 0}) {
    // the 2026-11-30 readings
    const double raw[] = {-120.0, 5.0, -65.828, 179.306, 178.841, 56.056, -120.0, 5.0};
    const double zero[] = {0, 0, 9.169, -255.691, 103.841, 131.056, 0, 0};
    for (size_t i = 0; i < kMotorCount; ++i) {
      m[i].set_raw(raw[i]);
      if (kMotors[i].role != Role::Corner)
        m[i].nvs_zero = deg_to_pulses(zero[i]);
    }
    c = std::make_unique<BaseController>(BaseController::Config{
        .motors = m,
        .can_ok = true,
        .can_bus = &bus,
        .corner_sign = menuconfig_signs,
        .load_sign = [this](uint8_t n) -> std::optional<int8_t> {
          if (auto it = nvs.find(n); it != nvs.end()) return it->second;
          return std::nullopt;
        },
        .save_sign = [this](uint8_t n, int8_t s) { nvs[n] = s; return true; },
        .load_ref = [this](uint8_t n) -> std::optional<double> {
          if (auto it = refs.find(n); it != refs.end()) return it->second;
          return std::nullopt;
        },
        .save_ref = [this](uint8_t n, double r) { refs[n] = r; return true; },
        .boot_torque_permille = 187,
        .max_torque_permille = 300,
        .profile = {10.0f, 20.0f, 20.0f},
    });
  }
  EyouMotor &node(uint8_t n) { return m[*motor_index(n)]; }
  /// run the watchdog at 20 Hz until nothing has moved for 0.5 s (or max time), so a
  /// drive that drifts after "arriving" is caught too
  void run(std::chrono::milliseconds max = 8000ms) {
    const auto t0 = std::chrono::steady_clock::now();
    auto idle_since = t0;
    bool idle = false;
    while (std::chrono::steady_clock::now() - t0 < max) {
      c->watchdog_tick();
      const bool moving = c->snapshot().any_moving;
      if (!moving && !idle) { idle = true; idle_since = std::chrono::steady_clock::now(); }
      if (moving) idle = false;
      if (idle && std::chrono::steady_clock::now() - idle_since > 500ms)
        return;
      std::this_thread::sleep_for(50ms);
    }
  }
};
} // namespace

int main() {
  std::string why;
  std::printf("[boot]\n");
  {
    Rig r;
    check(r.c->initialize(), "initialize succeeds");
    bool all_capped = true, none_enabled = true;
    for (auto &mm : r.m) {
      uint16_t cap = 0;
      mm.get_max_torque(cap);
      all_capped = all_capped && cap == 187;
      none_enabled = none_enabled && !mm.enabled();
    }
    check(all_capped, "torque limit 187 on every motor before anything moves");
    check(none_enabled, "every drive off after boot");
    const auto s = r.c->snapshot();
    check(s.sides[0].pose_valid && s.sides[0].allowed, "left side calibrated and allowed");
    check(s.sides[0].front_gap_mm > 2.0 && s.sides[0].front_gap_mm < 40.0, "left front gap (worst within the grace) reported");
    check(!s.sides[1].pose_valid, "right side not calibrated (corner directions unknown)");
    check(std::fabs(s.motors[2].model_deg - 195.0f) < 0.01f, "ML front reads 195");
  }

  std::printf("[corner moves]\n");
  {
    Rig r;
    r.c->initialize();
    r.c->release_brakes();
    check(r.c->move_corner(0, 31.53f, why) == R::Ok, "FL +1 deg accepted");
    r.run();
    check(std::fabs(r.node(108).pos - (-119.0)) < 0.35, "FL raw moved +1 (sign +1)");
    check(r.node(108).enabled(), "FL holding after the move");
    {
      const auto res = r.c->move_corner(0, 51.0f, why);
      check(res == R::OutOfLimits, "FL +51 refused (past the +44 travel) (" + why + ")");
    }
    check(r.c->move_corner(0, 0.0f, why) == R::Ok, "FL to 0 accepted: no per-command step limit (31.5 deg)");
    r.run(10000ms);
    check(std::fabs(r.node(108).pos - (-150.53)) < 0.35, "FL arrived 31.5 deg away in one move");
    // a wheel in the air at its own speed (the chair wave), and what a STOP then does
    check(r.c->move_corner(0, 5.0f, why, 2.0f) == R::InvalidArgument, "an ordinary corner move above the speed setting is refused");
    check(r.c->move_corner_free(0, 25.0f, 90.0f, why) == R::InvalidArgument, "free-wheel move at 90 deg/s refused (max 80)");
    check(r.c->move_corner_free(0, 51.0f, 50.0f, why) == R::OutOfLimits, "free-wheel move past the travel refused like any other");
    check(r.c->move_corner_free(0, 25.0f, 50.0f, why) == R::Ok, "free-wheel move at 50 deg/s accepted: " + why);
    {
      EyouMotor::ProfilePositionConfig p{};
      r.node(108).get_profile_position_config(p);
      check(std::fabs(p.velocity_degrees_per_second - 50) < 0.5 && std::fabs(p.deceleration_degrees_per_second_squared - 100) < 1, "its drive runs 50 deg/s with 100 deg/s^2 ramps");
      std::this_thread::sleep_for(100ms);
      r.c->stop();
      check(std::fabs(r.node(108).last_halt_decel - 100) < 1 && std::fabs(r.node(114).last_halt_decel - 60) < 1, "STOP brakes the fast wheel at its own 100 deg/s^2 (not the usual 60), the others at 60");
      r.node(108).get_profile_position_config(p);
      check(std::fabs(p.velocity_degrees_per_second - 10) < 0.1, "after the STOP the drive is back on the normal profile");
      BaseController::GroupMove g;
      g.corner_s[0] = 20.0f;
      g.boost = 4.0f;
      check(r.c->move_group(g, why) == R::InvalidArgument, "a group boosted above 30 deg/s is refused (" + why + ")");
      g.boost = 1.3f;
      check(r.c->move_group(g, why) == R::Ok, "a group at 1.3x accepted: " + why);
      r.node(108).get_profile_position_config(p);
      check(std::fabs(p.velocity_degrees_per_second - 13) < 0.2, "and runs 1.3x the speed setting");
      r.run(10000ms);
    }
    check(r.c->move_corner(1, 31.0f, why) == R::NotCalibrated, "FR refused: direction not confirmed");
  }

  std::printf("[drive lock]\n");
  {
    Rig r;
    r.c->initialize();
    r.c->release_brakes();
    r.c->set_drive_lock(true);
    check(r.c->move_corner(0, 31.0f, why) == R::Busy && why.find("drive mode") != std::string::npos, "corner move refused while driving");
    check(r.c->move_mid(Side::Left, 197.0f, -17.0f, why) == R::Busy, "5-bar move refused while driving");
    check(r.c->jog(110, 1.0f, why) == R::Busy, "jog refused while driving");
    const auto dp = r.c->drive_pose();
    check(dp.sides[0].has_value() && !dp.moving, "drive pose: left side known, nothing moving");
    r.c->set_drive_lock(false);
    check(r.c->move_corner(0, 31.0f, why) == R::Ok, "corner move accepted again");
    r.run();
  }

  std::printf("[corner low end + parked on a limit]\n");
  {
    Rig r;
    r.c->initialize();
    r.c->release_brakes();
    // RL down to its limit in one move: below s -149.5 the old reading wrapped to +210 and the side locked
    check(r.c->move_corner(2, -151.7f, why) == R::Ok, "RL to -151.7 (its limit) accepted: " + why);
    r.run(30000ms);
    {
      const auto st = r.c->snapshot();
      check(std::fabs(r.node(114).pos - (-120.0 - 182.23)) < 0.35, "RL arrived at s -151.7 (raw -302.2)");
      check(!logged("left the allowed region"), "no watchdog stop on the way down");
      (void)st;
    }
    // park RL 0.4 deg past its travel (overshoot / brake settle): the side is outside the strict limits
    r.node(114).set_raw(-120.0 - 182.63);
    check(r.c->move_corner(0, 25.0f, why) == R::Ok, "FL still moves with RL parked 0.4 deg past -151.7: " + why);
    r.run();
    check(r.c->move_mid(Side::Left, 197.0f, -17.0f, why) == R::Ok, "the 5-bar still moves too: " + why);
    r.run();
    check(r.c->move_corner(2, -168.0f, why) == R::OutOfLimits, "RL further down refused");
    check(r.c->move_corner(2, -100.0f, why) == R::Ok, "RL back up accepted: " + why);
    r.run(15000ms);
    check(std::fabs(r.node(114).pos - (-120.0 - 130.53)) < 0.35, "RL back at s -100");
  }

  std::printf("[5-bar moves]\n");
  {
    Rig r;
    r.c->initialize();
    r.c->release_brakes();
    {
      // Rev I (3D CAD): the left rear corner faces the 5-bar Lower Rear in its plane; with the
      // corners at the as-calibrated s +30.53 the rear crank may not rise past -15
      const auto res = r.c->move_mid(Side::Left, 190.0f, -12.0f, why);
      check(res == R::OutOfLimits, "rear crank to -12 refused: " + why);
    }
    {
      const auto res = r.c->move_mid(Side::Left, 195.0f, -13.0f, why);
      check(res == R::OutOfLimits, "rear crank toward horizontal refused: " + why);
    }
    check(r.c->move_mid(Side::Left, 197.0f, -17.0f, why) == R::Ok, "5-bar lowering move accepted");
    r.run();
    check(std::fabs(r.node(110).pos - (-65.828 + 2.0)) < 0.35, "ML front raw +2 (left: raw = crank)");
    check(std::fabs(r.node(112).pos - (179.306 - 2.0)) < 0.35, "ML rear raw -2");
    {  // unequal crank moves: both cranks run on scaled speeds and arrive together
      const double f0 = r.node(110).pos, q0 = r.node(112).pos;
      check(r.c->move_mid(Side::Left, 203.0f, -20.0f, why) == R::Ok, "5-bar 6 deg / 3 deg move accepted: " + why);
      std::this_thread::sleep_for(400ms);
      float pf = 0, pq = 0;
      r.node(110).get_position(pf); r.node(112).get_position(pq);
      const double fa = std::fabs(pf - f0), qa = std::fabs(pq - q0);
      check(qa > 0.2 && std::fabs(fa / qa - 2.0) < 0.35, "front crank runs ~2x the rear one (" + std::to_string(fa) + " / " + std::to_string(qa) + ")");
      r.run();
      check(std::fabs(std::fabs(r.node(110).pos - f0) - 6.0) < 0.35 && std::fabs(std::fabs(r.node(112).pos - q0) - 3.0) < 0.35, "both cranks arrived");
    }
    check(r.c->move_mid(Side::Right, 197.0f, -13.0f, why) == R::NotCalibrated,
          "right 5-bar refused while its corners are unconfirmed");
  }

  std::printf("[direction-test jog]\n");
  {
    Rig r;
    r.c->initialize();
    r.c->release_brakes();
    // FR faces the 5-bar Lower Rear in its plane (Rev I): +2 either way would reach it within the
    // +-3 deg grace; RR (other end, stacked) has room
    {
      const auto res = r.c->jog(107, 2.0f, why);
      check(res == R::OutOfLimits, "FR jog +2 refused: one direction would come within 2 mm of the 5-bar (" + why + ")");
    }
    check(r.c->jog(113, 2.0f, why) == R::Ok, "RR jog +2 with unknown direction accepted");
    r.run();
    check(std::fabs(r.node(113).pos - 7.0) < 0.35, "RR raw +2");
    check(r.c->jog(113, -2.0f, why) == R::Ok, "jog back accepted");
    r.run();
    check(r.c->jog(107, 5.0f, why) == R::InvalidArgument, "jog > 3 deg refused");
    check(r.c->jog(110, 1.0f, why) == R::Ok, "middle crank jog accepted");
    r.run();
  }

  std::printf("[saved corner direction]\n");
  {
    Rig r;
    r.c->initialize();
    r.c->release_brakes();
    check(r.c->set_corner_sign(107, -1, why) == R::Ok && r.nvs[107] == -1, "FR direction -1 saved");
    check(r.c->set_corner_sign(110, 1, why) == R::InvalidArgument, "a middle motor has no corner sign");
    check(r.c->move_corner(1, 29.53f, why) == R::NotCalibrated, "FR still refused: RR (same side) unknown");
    r.c->set_corner_sign(113, 1, why);
    check(r.c->move_corner(1, 29.53f, why) == R::Ok, "FR moves once the whole right side is known");
    r.run();
    check(std::fabs(r.node(107).pos - 6.0) < 0.35, "FR raw +1 for s -1 (sign -1)");
    Rig r2;  // a reboot: the saved value wins over the menuconfig default
    r2.nvs[107] = -1;
    r2.c->initialize();
    check(r2.c->calibration().corner_sign[1] == -1, "saved direction loaded at boot");
  }

  std::printf("[corner above the travel: recovery]\n");
  {
    // FL parked at +49.6 (the old FWD pose) after the top limit moved to +44 (Rev M): it must be able
    // to come back down, never go further up, and the side must still show as outside its travel
    Rig r;
    r.c->initialize();
    r.c->release_brakes();
    const auto fwd = *level::mid_ik({-100.0, 118.85});  // middles where FWD mode leaves them
    check(r.c->move_mid(Side::Left, static_cast<float>(fwd[0]), static_cast<float>(fwd[1]), why) == R::Ok, "left 5-bar to the FWD position: " + why);
    r.run(30000ms);
    r.node(108).set_raw(-120.0 + (49.6 - 30.53));        // FL at s +49.6 (sign +1, reference raw -120 = s 30.53)
    const auto st = r.c->snapshot();
    check(!st.sides[0].allowed && st.sides[0].reason.find("travel") != std::string::npos,
          "status still shows the left side outside its travel (" + st.sides[0].reason + ")");
    check(r.c->move_corner(0, 47.0f, why) == R::OutOfLimits, "FL to +47 refused: a target must be inside the travel");
    check(r.c->jog(108, 2.0f, why) == R::OutOfLimits, "FL jog further up refused: " + why);
    check(r.c->move_corner(2, 1.0f, why) == R::Ok, "RL still moves with FL parked above: " + why);
    r.run();
    check(r.c->move_corner(0, 0.0f, why) == R::Ok, "FL back down to 0 accepted: " + why);
    r.run(15000ms);
    check(std::fabs(r.node(108).pos - (-120.0 - 30.53)) < 0.35, "FL arrived at s 0");
    check(!logged("left the allowed region"), "no watchdog stop on the way back down");
    const auto st2 = r.c->snapshot();
    check(st2.sides[0].allowed, "left side allowed again (" + st2.sides[0].reason + ")");
    check(r.c->move_corner(0, 46.0f, why) == R::OutOfLimits, "and the normal travel applies again (+46 refused)");
  }

  std::printf("[corner reference]\n");
  {
    Rig r;
    r.c->initialize();
    r.c->release_brakes();
    // RL is really 3 deg higher than the reference says: jog it down 3 raw (sign +1),
    // then declare that pose the calibrated one
    r.c->jog(114, -3.0f, why);
    r.run();
    check(r.c->set_corner_reference(114, 30.53f, why) == R::Ok && std::fabs(r.refs[114] - (-123.0)) < 0.35,
          "RL reference set at its current reading and saved");
    check(std::fabs(r.c->snapshot().motors[6].model_deg - 30.53f) < 0.01f, "RL now reads s 30.53");
    check(r.c->set_corner_reference(107, 30.53f, why) == R::NotCalibrated, "reference refused without a direction");
    check(r.c->set_corner_reference(108, 51.0f, why) == R::InvalidArgument, "reference outside the travel refused");
    Rig r2; // reboot: the saved reference is loaded
    r2.refs[114] = -123.0;
    r2.node(114).set_raw(-123.0);
    r2.c->initialize();
    check(std::fabs(r2.c->snapshot().motors[6].model_deg - 30.53f) < 0.01f, "saved reference loaded at boot");
  }

  std::printf("[watchdog]\n");
  for (const auto &[fault, name, needle] : {std::tuple{Fault::WrongWay, "wrong way", "moving the wrong way"},
                                           std::tuple{Fault::Runaway, "runaway", "deg"},
                                           std::tuple{Fault::Stuck, "stuck (torque limit)", "timeout"},
                                           std::tuple{Fault::DriveFault, "drive fault", "drive faulted"}}) {
    Rig r;
    r.c->initialize();
    r.c->release_brakes();
    espp::Logger::history.clear();
    check(r.c->move_corner(2, 28.53f, why) == R::Ok, std::string("RL -2 accepted (") + name + ")");
    r.node(114).fault = fault;
    r.run(9000ms);
    // a runaway is caught as an overshoot, or - if it crossed the target inside one
    // tick - as a drift while holding; both log "WATCHDOG"
    check(logged("WATCHDOG") && logged(needle) && logged("STOP"), std::string("watchdog caught ") + name);
    check(!r.c->snapshot().any_moving, std::string("nothing moving after ") + name);
  }

  std::printf("[holding]\n");
  {
    Rig r;
    r.c->initialize();
    r.c->release_brakes();
    r.c->move_corner(0, 31.53f, why);
    r.run();
    espp::Logger::history.clear();
    r.node(108).set_raw(r.node(108).pos - 2.0); // the wheel sags 2 deg while "holding"
    r.c->watchdog_tick();
    check(logged("drifted") && logged("STOP"), "drift while holding -> STOP");
  }

  std::printf("[STOP]\n");
  {
    Rig r;
    r.c->initialize();
    r.c->release_brakes();
    check(r.c->move_mid(Side::Left, 205.0f, -25.0f, why) == R::Ok, "5-bar move started");
    r.node(112).fault = Fault::IgnoreHalt;
    std::this_thread::sleep_for(300ms);
    check(!r.c->stop(), "STOP reports the drive that ignored the halt");
    check(!r.node(112).enabled(), "that drive was disabled instead");
    check(r.node(110).enabled() && r.bus.flushes > 0, "the others halted and hold; CAN queue flushed");
    const double p = r.node(110).pos;
    std::this_thread::sleep_for(300ms);
    float now = 0;
    r.node(110).get_position(now);
    check(std::fabs(now - p) < 0.05, "a halted crank stays put");
  }

  std::printf("[brakes]\n");
  {
    Rig r;
    r.c->initialize();
    check(r.c->snapshot().brakes_engaged, "brakes engaged after boot (every drive off)");
    check(r.c->release_brakes(), "release brakes");
    bool all_on = true;
    for (auto &mm : r.m) all_on = all_on && mm.enabled();
    check(all_on && !r.c->snapshot().brakes_engaged, "every drive on, holding");
    espp::Logger::history.clear();
    r.node(110).set_raw(r.node(110).pos + 2.0); // a crank slips while held
    r.c->watchdog_tick();
    check(logged("drifted"), "drift while released is caught");
    r.c->move_corner(0, 29.53f, why);
    std::this_thread::sleep_for(200ms);
    check(r.c->engage_brakes(), "engage brakes mid-move");
    bool all_off = true;
    for (auto &mm : r.m) all_off = all_off && !mm.enabled();
    check(all_off && r.c->snapshot().brakes_engaged && !r.c->snapshot().any_moving, "every drive off, nothing watched");
    r.node(111).fault = Fault::NoReply;
    check(!r.c->release_brakes(), "release refused when a motor does not answer");
    bool none_on = true;
    for (auto &mm : r.m) none_on = none_on && !mm.enabled();
    check(none_on, "and every brake engaged again");
  }

  std::printf("[one motor at a time]\n");
  {
    // 2026-12-08: a motor in an error no longer blocks the others; jogs need only the jogged
    // motor on, and a side past a limit can be jogged back
    Rig r;
    r.c->initialize();
    r.node(111).fault = Fault::NoReply;
    check(!r.c->release_brakes(), "release all refused: 111 does not answer");
    check(r.c->release_motor(108, why) == R::Ok && r.node(108).enabled(), "Release one: 108 on (" + why + ")");
    bool others_off = true;
    for (auto &mm : r.m) if (mm.node_id() != 108) others_off = others_off && !mm.enabled();
    check(others_off, "... and only 108");
    const double p0 = r.node(108).pos;
    check(r.c->jog(108, 1.0f, why) == R::Ok, "108 jogs with every other brake on (" + why + ")");
    r.run();
    check(std::fabs(r.node(108).pos - (p0 + 1.0)) < 0.35 && r.node(108).enabled(), "... it moved 1 deg and holds");
    check(r.c->jog(110, 1.0f, why) == R::BrakesEngaged && !r.node(110).enabled(), "110 (brake on) does not jog, stays off");
    check(r.c->release_motor(111, why) != R::Ok && r.node(108).enabled(), "Release one on the silent 111 fails, 108 unaffected");
    check(r.c->move_corner(0, 29.53f, why) == R::BrakesEngaged, "pose / corner moves still need every brake released");
    check(r.c->disable(108) && !r.node(108).enabled(), "Off (Engage one) puts 108's brake back on");
  }
  {
    // FL left past its +44 travel (a stall / a dropped command): out further refused, back in allowed
    Rig r;
    r.c->initialize();
    r.node(108).set_raw(-120.0 + (46.0 - 30.53)); // s = 46
    check(r.c->release_motor(108, why) == R::Ok, "FL at s 46 (past +44): Release one");
    check(r.c->jog(108, 1.0f, why) == R::OutOfLimits, "jog further out refused (" + why + ")");
    check(r.c->jog(108, -1.0f, why) == R::Ok, "jog back toward its travel allowed (" + why + ")");
    r.run();
    check(r.node(108).pos < -120.0 + (46.0 - 30.53) - 0.6, "... and it moved back");
  }

  std::printf("[brake latch]\n");
  {
    Rig r;
    r.c->initialize();
    check(r.c->move_corner(0, 29.53f, why) == R::BrakesEngaged, "no move while the brakes are engaged (boot)");
    check(r.c->jog(108, 1.0f, why) == R::BrakesEngaged, "no jog either");
    check(!r.node(108).enabled(), "and the drive stays off");
    check(r.c->release_brakes(), "release");
    check(r.c->move_corner(0, 29.53f, why) == R::Ok, "then it moves");
    r.run();
    check(r.c->engage_brakes(), "engage");
    check(r.c->move_mid(Side::Left, 197.0f, -17.0f, why) == R::BrakesEngaged, "no 5-bar move after Engage brakes");
  }

  std::printf("[profile lost / overspeed]\n");
  {
    Rig r;
    r.c->initialize();
    r.c->release_brakes();
    r.node(114).reset_profile_to_default(); // node reset: the drive is back on 120 deg/s
    espp::Logger::history.clear();
    check(r.c->move_corner(2, 10.53f, why) == R::Ok, "RL 20 deg move accepted");
    check(logged("rewriting"), "the lost profile was found and rewritten before the move");
    std::this_thread::sleep_for(500ms);
    float p = 0;
    r.node(114).get_position(p);
    check(std::fabs(p - (-120.0)) < 7.0, "RL runs at ~10 deg/s, not 120 (" + std::to_string(p + 120.0) + " deg in 0.5 s)");
    r.run(5000ms);
    {  // speed scale: several linkages started together arrive together
      float p0 = 0, p1 = 0;
      r.node(114).get_position(p0);
      check(r.c->move_corner(2, 20.53f, why, 0.5f) == R::Ok, "RL move at half speed accepted");
      std::this_thread::sleep_for(600ms);
      r.node(114).get_position(p1);
      check(std::fabs(p1 - p0) > 1.5 && std::fabs(p1 - p0) < 3.5, "RL runs at ~5 deg/s (" + std::to_string(std::fabs(p1 - p0)) + " deg in 0.6 s)");
      r.run(5000ms);
    }
    r.node(108).speed_factor = 4.0; // a drive that runs 4x its profile anyway
    espp::Logger::history.clear();
    check(r.c->move_corner(0, 10.53f, why) == R::Ok, "FL move accepted");
    r.run(3000ms);
    check(logged("overspeed") && logged("STOP"), "overspeed caught: STOP");
  }

  std::printf("[lag guard + speed]\n");
  {
    Rig r;
    r.c->initialize();
    r.c->release_brakes();
    espp::Logger::history.clear();
    check(r.c->move_corner(2, 0.53f, why) == R::Ok, "RL 30 deg move accepted");
    std::this_thread::sleep_for(800ms);
    r.node(114).fault = Fault::Stuck; // jams part way
    const auto t0 = std::chrono::steady_clock::now();
    for (int k = 0; k < 40 && !logged("STOP"); ++k) { r.c->watchdog_tick(); std::this_thread::sleep_for(50ms); }
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    check(logged("fell behind") && logged("STOP"), "a stalled corner is caught by the lag guard");
    check(secs < 1.5, "within " + std::to_string(secs) + " s, long before the move's timeout");
    r.node(114).fault = Fault::None;
  }
  {
    Rig r;
    r.c->initialize();
    r.c->release_brakes();
    espp::Logger::history.clear();
    check(r.c->set_speed(50.0f) == R::OutOfLimits, "speed above the ceiling refused");
    check(r.c->set_speed(20.0f) == R::Ok && r.c->speed() == 20.0f, "speed 20 deg/s set");
    float p0 = 0, p1 = 0;
    r.node(114).get_position(p0);
    check(r.c->move_corner(2, 0.53f, why) == R::Ok, "RL 30 deg move at 20 deg/s");
    std::this_thread::sleep_for(1000ms);
    r.node(114).get_position(p1);
    check(std::fabs(p1 - p0) > 15.0, "runs at ~20 deg/s (" + std::to_string(std::fabs(p1 - p0)) + " deg in 1 s)");
    r.run(5000ms);
    check(!logged("WATCHDOG"), "no false lag / overspeed stop at 20 deg/s");
    check(r.c->snapshot().can.started, "CAN block reported");
  }

  std::printf("[level move]\n");
  {
    Rig r({1, 1, 0, 0, 0, 0, 1, 1}); // every corner direction confirmed
    r.c->initialize();
    check(r.c->move_level(-76.0f, 20.0f, 0.0f, 0.0f, why) == R::BrakesEngaged, "level move refused with the brakes engaged");
    r.c->release_brakes();
    check(r.c->move_level(-76.0f, 20.0f, 0.0f, 0.0f, why) == R::OutOfLimits, "refused when the wheels are not level now: " + why);
    // joint moves to the console home (bottoms at y -51): corners s -33.37, cranks 208.66 / -28.66
    for (uint8_t k = 0; k < 4; ++k) check(r.c->move_corner(k, -33.3686f, why) == R::Ok, "corner to home: " + why);
    r.run(9000ms);
    for (auto sd : {Side::Left, Side::Right}) check(r.c->move_mid(sd, 208.6581f, -28.6581f, why) == R::Ok, "5-bar to home: " + why);
    r.run(5000ms);
    auto bottoms = [&](double &lo, double &hi) {
      lo = 1e9; hi = -1e9;
      const auto st = r.c->snapshot();
      for (const auto &sd : st.sides) {
        if (!sd.pose_valid) { lo = -1e9; return; }
        const auto m = base::mid::solve(sd.pose.a1, sd.pose.a2);
        for (const double b : {*base::level::corner_bottom(sd.pose.front_s), *base::level::corner_bottom(sd.pose.rear_s), m->h.y - base::mid::kWheelRadius}) { lo = std::min(lo, b); hi = std::max(hi, b); }
      }
    };
    double lo, hi;
    bottoms(lo, hi);
    check(hi - lo < 1.0 && std::fabs(lo + 51.0) < 1.0, "all six level at y -51 (" + std::to_string(lo) + " .. " + std::to_string(hi) + ")");
    espp::Logger::history.clear();
    check(r.c->move_level(-76.0f, 20.0f, 0.0f, 0.0f, why) == R::Ok, "level move to y -76 accepted: " + why);
    double worst = 0;
    for (int k = 0; k < 400 && r.c->level_running(); ++k) {
      r.c->watchdog_tick();
      bottoms(lo, hi);
      worst = std::max(worst, hi - lo);
      std::this_thread::sleep_for(25ms);
    }
    check(!r.c->level_running() && logged("LEVEL done"), "level move finished");
    check(!logged("STOP"), "no STOP on the way");
    std::printf("  level move: worst spread %.2f mm\n", worst);
    check(worst < 3.0, "the six wheels stayed within " + std::to_string(worst) + " mm of each other the whole way");
    bottoms(lo, hi);
    check(std::fabs(lo + 76.0) < 1.0 && std::fabs(hi + 76.0) < 1.0, "and ended level at y -76");
    check(r.c->move_corner(0, -40.0f, why) == R::Ok, "a single corner still moves on its own afterwards");
    r.run(5000ms);
  }

  std::printf("[torque cap lost]\n");
  {
    Rig r;
    r.c->initialize();
    r.c->release_brakes();
    r.node(108).fault = Fault::TorqueNotSaved;
    r.node(108).configure_profile_position({10, 20, 20}, false); // a node reset restores 1000
    check(r.c->move_corner(0, 31.53f, why) == R::ActuatorFailed, "move refused when the cap cannot be restored");
    check(!r.node(108).enabled(), "and that drive stays off");
  }

  std::printf("[failed boot]\n");
  {
    Rig r;
    r.node(113).fault = Fault::NoReply; // one motor unpowered at boot
    check(!r.c->initialize(), "initialize reports the failure");
    check(r.c->torque_limit() == 0, "no torque limit confirmed");
    check(!r.c->release_brakes(), "release refused: torque limit not confirmed");
    check(r.c->jog(108, 1.0f, why) == R::BrakesEngaged && !r.node(108).enabled(),
          "jog refused and the drive never enabled");
    check(!r.c->auto_setup_tick(), "auto setup waits while a motor is unpowered");
    r.node(113).fault = Fault::None; // the supply comes on
    std::this_thread::sleep_for(2100ms);
    check(r.c->auto_setup_tick() && r.c->torque_limit() == 187, "auto setup finishes once every motor answers");
    check(r.c->release_brakes(), "release brakes once set up");
    check(r.c->jog(108, 1.0f, why) == R::Ok, "then the jog runs");
    r.run();
  }

  std::printf("[USB module]\n");
  {
    Rig r;
    r.c->initialize();
    r.c->release_brakes();
    BaseModule mod({.controller = *r.c, .app = {"base_linkage", "test", "now", "host"}});
    std::vector<espp::stream_frame::Frame> out;
    auto send = [&](std::span<const uint8_t> f) {
      espp::stream_frame::StreamParser p;
      for (auto &fr : p.feed({f.begin(), f.end()})) out.push_back(fr);
      return true;
    };
    auto req = [&](base_proto::Msg t, std::vector<uint8_t> payload = {}) {
      out.clear();
      espp::stream_frame::StreamParser p;
      for (auto &fr : p.feed(base_proto::build(t, payload)))
        mod.handle_frame(fr, BaseModule::Transport::Vendor, send);
      return out.empty() ? espp::stream_frame::Frame{} : out.front();
    };
    auto f = req(base_proto::Msg::GetInfo);
    check(f.type == 0x90 && f.payload[0] == base_proto::kProtocolVersion, "INFO reply");
    f = req(base_proto::Msg::GetState);
    check(f.type == 0x91 && f.payload.size() > 8 * 27, "STATE reply carries 8 motors + 2 sides");
    std::vector<uint8_t> jog{107};
    base_proto::put_f32(jog, 9.0f);
    f = req(base_proto::Msg::Jog, jog);
    check(f.type == 0x82 && f.payload[0] == 0x15, "JOG 9 deg answered with ERROR");
    std::vector<uint8_t> mc{0};
    base_proto::put_f32(mc, 51.0f);
    f = req(base_proto::Msg::MoveCorner, mc);
    const std::string msg(f.payload.begin() + 5, f.payload.end());
    check(f.type == 0x82 && msg.find("corner outside its travel") != std::string::npos, "MOVE_CORNER 51 refused with the reason: " + msg);
    f = req(base_proto::Msg::SetCornerSign, {113, static_cast<uint8_t>(-1)});
    check(f.type == 0x81 && r.nvs[113] == -1, "SET_CORNER_SIGN saved");
    f = req(base_proto::Msg::Stop);
    check(f.type == 0x81, "STOP answered OK");
  }

  if (failures == 0)
    std::printf("sim_host_test: all checks passed\n");
  else
    std::printf("sim_host_test: %d FAILED\n", failures);
  return failures == 0 ? 0 : 1;
}

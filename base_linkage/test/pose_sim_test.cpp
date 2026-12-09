// Simulated-robot test for PoseRunner (2026-12-02): the REAL BaseController and the
// planner against 8 simulated actuators (sim/eyou_motor.hpp), as the joystick would use them:
// hold HOLO / FWD / HOME / heights to the end, the greyed-out buttons, release part way, press
// again from where it stopped, refusals.
// Real time (~1-2 min). Run via run_host_tests.sh.
#include <cmath>
#include <cstdio>
#include <map>
#include <string>
#include <thread>

#include "base_controller.hpp"
#include "pose_runner.hpp"

using namespace base;
using namespace std::chrono_literals;
using Move = PoseRunner::Move;
using T = PoseRunner::Target;
const T HOLO{T::Kind::Holo, 0}, FWD{T::Kind::Fwd, 0};
T H(int in) { return T{T::Kind::Height, static_cast<uint8_t>(in)}; }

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
int32_t deg_to_pulses(double d) {
  return static_cast<int32_t>(std::lround(d * EyouMotor::kPulsesPerOutputTurn / EyouMotor::kDegreesPerOutputTurn));
}

struct Rig {
  CanBus bus;
  std::array<EyouMotor, kMotorCount> m{{EyouMotor(bus, 108), EyouMotor(bus, 107), EyouMotor(bus, 110),
                                       EyouMotor(bus, 112), EyouMotor(bus, 109), EyouMotor(bus, 111),
                                       EyouMotor(bus, 114), EyouMotor(bus, 113)}};
  std::unique_ptr<BaseController> c;
  std::unique_ptr<PoseRunner> runner;
  bool drive_on = false;
  std::vector<std::string> log;
  Rig() {
    // the 2026-11-30 readings (as sim_host_test), every corner direction confirmed
    const double raw[] = {-120.0, 5.0, -65.828, 179.306, 178.841, 56.056, -120.0, 5.0};
    const double zero[] = {0, 0, 9.169, -255.691, 103.841, 131.056, 0, 0};
    for (size_t i = 0; i < kMotorCount; ++i) {
      m[i].set_raw(raw[i]);
      if (kMotors[i].role != Role::Corner)
        m[i].nvs_zero = deg_to_pulses(zero[i]);
    }
    c = std::make_unique<BaseController>(BaseController::Config{
        .motors = m, .can_ok = true, .can_bus = &bus, .corner_sign = {1, 1, 0, 0, 0, 0, 1, 1},
        .boot_torque_permille = 187, .max_torque_permille = 300, .profile = {10.0f, 40.0f, 40.0f},
        .max_speed_deg_s = 60.0f});
    c->initialize();
    c->release_brakes();
    c->set_speed(60.0f); // sim time: fast moves
    runner = std::make_unique<PoseRunner>(PoseRunner::Config{
        .pose = [this] {
          const auto d = c->drive_pose();
          return PoseRunner::LivePose{d.sides, d.moving};
        },
        .blocked = [this]() -> std::string {
          if (drive_on) return "drive mode is on";
          if (c->brakes_latched()) return "brakes engaged";
          return "";
        },
        .move_group = [this](const PoseRunner::Group &g) {
          std::string why;
          const auto r = c->move_group({.corner_s = g.corner_s, .corner_scale = g.corner_scale, .mid = g.mid,
                                        .mid_scale = g.mid_scale}, why);
          return r == BaseController::Result::Ok ? std::string() : (why.empty() ? BaseController::to_string(r) : why);
        },
        .move_level = [this](float y, float mm_s) {
          std::string why;
          const auto r = c->move_level(y, mm_s, 0.0f, 0.0f, why);
          return r == BaseController::Result::Ok ? std::string() : (why.empty() ? BaseController::to_string(r) : why);
        },
        .stop = [this](const char *) { c->stop(); },
        .speed_deg_s = [] { return 60.0f; },
        .log = [this](const std::string &s) { log.push_back(s); std::printf("        %s\n", s.c_str()); },
        .level_speed_mm_s = 40.0f,
    });
    runner->precompute();
  }
  /// Hold the button (resend every 100 ms) for up to `max`, or until the run ends; the
  /// watchdog and the runner tick at 20 Hz. Returns the final status.
  PoseRunner::Status hold(T p, uint8_t press, std::chrono::milliseconds max = 60000ms) {
    const auto t0 = std::chrono::steady_clock::now();
    auto last_send = t0 - 1s;
    while (std::chrono::steady_clock::now() - t0 < max) {
      if (std::chrono::steady_clock::now() - last_send >= 100ms) {
        runner->request(p, press);
        last_send = std::chrono::steady_clock::now();
      }
      runner->tick();
      c->watchdog_tick();
      const auto s = runner->status();
      if (!s.active && std::chrono::steady_clock::now() - t0 > 200ms)
        return s;
      std::this_thread::sleep_for(50ms);
    }
    return runner->status();
  }
  /// Nothing sent for a while: ticks only.
  void idle(std::chrono::milliseconds d) {
    const auto t0 = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - t0 < d) {
      runner->tick();
      c->watchdog_tick();
      std::this_thread::sleep_for(50ms);
    }
  }
  bool any_moving() { return c->snapshot().any_moving; }
};
} // namespace

int main() {
  std::printf("[setup]\n");
  {
    Rig r;
    const auto d = r.c->drive_pose();
    check(d.sides[0] && d.sides[1], "both sides calibrated and reading");
    if (!d.sides[0] || !d.sides[1])
      return 1;
  }

  std::printf("[hold HOLO, then FWD, then HOLO: to the end]\n");
  {
    Rig r;
    auto s = r.hold(HOLO, 1);
    check(s.move == Move::Reached && s.at == HOLO, "HOLO reached from rest (" + s.reason + ")");
    check(r.runner->precomputed(), "stored routes ready");
    s = r.hold(FWD, 2);
    check(s.move == Move::Reached && s.at == FWD, "FWD reached from HOLO, middle wheels ramped (" + s.reason + ")");
    s = r.hold(HOLO, 3);
    check(s.move == Move::Reached && s.at == HOLO, "HOLO reached from FWD (" + s.reason + ")");
    check(!r.any_moving(), "nothing moving at the end");
    // the same press resent after it finished does not start anything
    r.runner->request(HOLO, 3);
    r.runner->tick();
    check(!r.runner->status().active, "the same press resent after REACHED starts nothing");
    s = r.hold(HOLO, 4, 2000ms);
    check(s.move == Move::Reached, "a new press at the preset: REACHED at once");
  }

  std::printf("[release part way, then go on]\n");
  {
    Rig r;
    auto s = r.hold(HOLO, 1);
    check(s.move == Move::Reached, "HOLO first");
    s = r.hold(FWD, 2, 900ms); // let go after 0.9 s (the sim finishes FWD in ~2 s; keep-alive 600 ms)
    check(s.active, "still moving when the button is let go");
    r.idle(900ms);
    s = r.runner->status();
    check(s.move == Move::Stopped && s.reason.find("released") != std::string::npos, "released: STOPPED (" + s.reason + ")");
    r.idle(1500ms);
    check(!r.any_moving(), "the linkages halted and stay put");
    check(!s.at.has_value(), "between poses: at no preset");
    s = r.hold(FWD, 3);
    if (s.move == Move::Refused) // the ramp may allow only the way back
      check(s.reason.find("other button") != std::string::npos, "FWD refused from here, pointing at the other button (" + s.reason + ")");
    else
      check(s.move == Move::Reached && s.at == FWD, "pressed again: FWD reached from where it stopped (" + s.reason + ")");
    s = r.hold(HOLO, 4);
    check(s.move == Move::Reached && s.at == HOLO, "and back to HOLO (" + s.reason + ")");
  }

  std::printf("[stop, NONE, another button]\n");
  {
    Rig r;
    check(r.hold(HOLO, 9).at == HOLO, "start at HOLO");
    r.c->set_speed(10.0f); // slow enough to stop part way
    r.runner->request(FWD, 1);
    for (int i = 0; i < 30; ++i) { // 1.5 s
      r.runner->request(FWD, 1);
      r.runner->tick();
      r.c->watchdog_tick();
      std::this_thread::sleep_for(50ms);
    }
    r.runner->stop("stick moved");
    auto s = r.runner->status();
    check(s.move == Move::Stopped && s.reason == "stick moved", "stop(): STOPPED with its reason");
    r.idle(1000ms);
    check(!r.any_moving(), "halted after stop()");
    r.runner->request(FWD, 2);
    for (int i = 0; i < 20; ++i) {
      r.runner->request(FWD, 2);
      r.runner->tick();
      r.c->watchdog_tick();
      std::this_thread::sleep_for(50ms);
    }
    check(r.runner->status().active, "FWD running");
    r.runner->request(HOLO, 2); // the other button while FWD runs
    s = r.runner->status();
    check(s.move == Move::Stopped && s.reason == "another pose asked for", "another button while one runs: STOPPED");
    r.idle(1000ms);
    r.runner->request(FWD, 3);
    for (int i = 0; i < 20; ++i) {
      r.runner->request(FWD, 3);
      r.runner->tick();
      r.c->watchdog_tick();
      std::this_thread::sleep_for(50ms);
    }
    check(r.runner->status().active, "FWD running again");
    r.runner->request(std::nullopt, 3);
    s = r.runner->status();
    check(s.move == Move::Stopped && !s.active, "NONE: stops now");
    r.idle(1000ms);
    check(!r.any_moving(), "halted after NONE");
  }

  std::printf("[refusals]\n");
  {
    Rig r;
    r.drive_on = true;
    auto s = r.hold(HOLO, 1, 3000ms);
    check(s.move == Move::Refused && s.reason == "drive mode is on", "refused while a drive mode is on (" + s.reason + ")");
    check(!r.any_moving(), "nothing moved");
    r.drive_on = false;
    s = r.hold(H(6), 2, 3000ms);
    check(s.move == Move::Refused, "a height from the rest pose (between): refused (" + s.reason + ")");
    r.c->engage_brakes();
    s = r.hold(HOLO, 3, 3000ms);
    check(s.move == Move::Refused && s.reason == "brakes engaged", "refused with the brakes engaged");
  }

  std::printf("[HOME and heights]\n");
  {
    Rig r;
    using PR = PoseRunner;
    auto s = r.hold(HOLO, 1);
    check(s.at == HOLO, "at HOLO");
    check(s.allowed == (PR::kAllowHolo | PR::kAllowFwd | PR::allow_height(3)), "at HOLO: HOLO, FWD, HOME offered, heights greyed");
    s = r.hold(H(5), 2, 3000ms);
    check(s.move == Move::Refused && s.reason.find("HOME first") != std::string::npos, "HOLO -> 5 in refused: HOME first (" + s.reason + ")");
    s = r.hold(H(3), 3);
    check(s.move == Move::Reached && s.at == H(3) && s.height_in == 3, "HOLO -> HOME (3 in) reached (" + s.reason + ")");
    uint16_t all_heights = 0;
    for (int in = 3; in <= 9; ++in) all_heights |= PR::allow_height(in);
    check(s.allowed == (PR::kAllowHolo | PR::kAllowFwd | all_heights), "at HOME: HOLO, FWD and every height 3..9 offered");
    for (int in : {6, 9, 4}) {
      s = r.hold(H(in), static_cast<uint8_t>(10 + in));
      check(s.move == Move::Reached && s.at == H(in) && s.height_in == in, "to " + std::to_string(in) + " in (level move) (" + s.reason + ")");
    }
    check(s.allowed == all_heights, "at a height: HOME and the heights offered, HOLO / FWD greyed");
    s = r.hold(FWD, 30, 3000ms);
    check(s.move == Move::Refused && s.reason.find("HOME first") != std::string::npos, "4 in -> FWD refused: HOME first (" + s.reason + ")");
    s = r.hold(H(3), 31);
    check(s.move == Move::Reached && s.at == H(3), "4 in -> HOME (" + s.reason + ")");
    s = r.hold(FWD, 32);
    check(s.move == Move::Reached && s.at == FWD, "HOME -> FWD (via HOLO, stored routes) (" + s.reason + ")");
    s = r.hold(H(7), 33, 3000ms);
    check(s.move == Move::Refused, "FWD -> 7 in refused (" + s.reason + ")");
    r.log.clear();
    s = r.hold(H(3), 34);
    check(s.move == Move::Reached && s.at == H(3), "FWD -> HOME (" + s.reason + ")");
    std::string first;
    for (const auto &l : r.log)
      if (l.find("step 1/") != std::string::npos) { first = l; break; }
    check(first.find("FL + FR") != std::string::npos && first.find("ML") == std::string::npos,
          "FWD -> HOME: front omnis come down first, alone (" + first + ")");
    bool stored = true;
    for (const auto &l : r.log)
      if (l.find(": step ") != std::string::npos && l.find("stored route") == std::string::npos) stored = false;
    check(stored, "FWD -> HOME ran on stored routes (no re-check pauses)");
    s = r.hold(HOLO, 35);
    check(s.move == Move::Reached && s.at == HOLO, "HOME -> HOLO (" + s.reason + ")");
    check(!r.any_moving(), "nothing moving at the end");
  }

  std::printf("[drive lock during a move]\n");
  {
    Rig r;
    r.c->set_speed(10.0f);
    for (int i = 0; i < 20; ++i) {
      r.runner->request(HOLO, 1);
      r.runner->tick();
      r.c->watchdog_tick();
      std::this_thread::sleep_for(50ms);
    }
    r.drive_on = true; // e.g. something switched a drive mode on
    r.runner->request(HOLO, 1);
    r.runner->tick();
    const auto s = r.runner->status();
    check(s.move == Move::Stopped && s.reason == "drive mode is on", "blocked during a move: STOPPED");
    r.idle(1000ms);
    check(!r.any_moving(), "halted");
  }

  if (failures)
    std::printf("pose_sim_test: %d FAILED\n", failures);
  else
    std::printf("pose_sim_test: all ok\n");
  return failures ? 1 : 0;
}

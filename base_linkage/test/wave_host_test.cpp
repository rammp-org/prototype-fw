// Host test of the chair wave (main/wave_runner.hpp): the real geometry checks on the real
// stance, and the runner's stages, pause, refusals, stops and Back to HOME on a fake base that
// moves its linkages at a constant speed. No ESP-IDF.
#include <cstdio>
#include <thread>

#include "wave_runner.hpp"

using namespace base;
using namespace std::chrono_literals;
using W = WaveRunner;

static int failures = 0;
static void check(bool ok, const std::string &what) {
  std::printf("%s %s\n", ok ? "  ok  " : "  FAIL", what.c_str());
  if (!ok) ++failures;
}

struct Fake {
  // FL, FR, RL, RR corner s; left a1 a2; right a1 a2: now and target
  std::array<double, 8> q{W::kHomeS, W::kHomeS, W::kHomeS, W::kHomeS, W::kMidHome[0], W::kMidHome[1], W::kMidHome[0], W::kMidHome[1]};
  std::array<double, 8> goal = q, rate{};
  double tilt = 0, tilt_goal = 0, tilt_rate = 0;
  double speed = 600; // deg/s: fast, the logic is the same
  std::string blocked, seat_problem, tilt_error;
  int slow_ms{0}; ///< the start checks take this long (the board: seconds)
  float boost_seen{0};
  int tilt_cmds{0};
  std::vector<std::array<double, 3>> fast_moves; ///< FR moves at their own speed: from, to, deg/s
  std::vector<std::array<double, 2>> slow_moves; ///< FR moves at the speed setting: from, to
  int stops = 0;
  double max_level_err = 0;
  bool stall_fl = false;
  std::vector<std::string> log;
  W::Clock::time_point last = W::Clock::now();
  std::unique_ptr<W> w;
  bool moving() const { for (int i = 0; i < 8; ++i) if (std::fabs(goal[i] - q[i]) > 1e-9) return true; return false; }
  void step() {
    const auto now = W::Clock::now();
    const double dt = std::chrono::duration<double>(now - last).count();
    last = now;
    for (int i = 0; i < 8; ++i) {
      if (i == 0 && stall_fl) { goal[i] = q[i]; continue; }
      const double d = goal[i] - q[i], s = rate[i] * dt;
      q[i] = std::fabs(d) <= s ? goal[i] : q[i] + std::copysign(s, d);
    }
    const double d = tilt_goal - tilt, s = tilt_rate * 30 * dt; // the seat sped up like the base
    tilt = std::fabs(d) <= s ? tilt_goal : tilt + std::copysign(s, d);
  }
  W::Live live() {
    step();
    SidePose l, r;
    l.right = false; l.front_s = q[0]; l.rear_s = q[2]; l.a1 = q[4]; l.a2 = q[5];
    r.right = true; r.front_s = q[1]; r.rear_s = q[3]; r.a1 = q[6]; r.a2 = q[7];
    return {l, r, moving()};
  }
  Fake() {
    w = std::make_unique<W>(W::Config{
        .pose = [this] { return live(); },
        .blocked = [this] { return blocked; },
        .move_group = [this](const W::Group &g) -> std::string {
          step();
          boost_seen = g.boost;
          for (int c = 0; c < 4; ++c) if (g.corner_s[c]) { goal[c] = *g.corner_s[c]; rate[c] = speed * g.boost * g.corner_scale[c]; }
          for (int m = 0; m < 2; ++m) if (g.mid[m]) { goal[4 + 2 * m] = (*g.mid[m])[0]; goal[5 + 2 * m] = (*g.mid[m])[1]; rate[4 + 2 * m] = rate[5 + 2 * m] = speed * g.boost * g.mid_scale[m]; }
          return "";
        },
        .move_corner = [this](int c, float s) -> std::string { step(); goal[c] = s; rate[c] = speed; slow_moves.push_back({q[c], s}); return ""; },
        .move_corner_free = [this](int c, float s, float deg_s) -> std::string { step(); goal[c] = s; rate[c] = speed * deg_s / 20.0; fast_moves.push_back({q[c], s, deg_s}); return ""; },
        .stop = [this](const char *) { step(); goal = q; tilt_goal = tilt; ++stops; },
        .speed_deg_s = [this] { return static_cast<float>(speed / 30.0); }, // what the runner plans the tilt rate with
        .seat_ready = [this] {
          if (slow_ms) std::this_thread::sleep_for(std::chrono::milliseconds(slow_ms));
          return seat_problem;
        },
        .seat_tilt = [this](float t, float deg_s) -> std::string { if (!tilt_error.empty()) return tilt_error; step(); tilt_goal = t; tilt_rate = deg_s; ++tilt_cmds; return ""; },
        .seat_tilt_now = [this]() -> std::optional<float> { step(); return static_cast<float>(tilt); },
        .log = [this](const std::string &s) { log.push_back(s); },
    });
  }
  // tick (and ping) until the state leaves Running, or the time is up
  W::Status run(std::chrono::milliseconds max = 20000ms, bool ping = true) {
    const auto t0 = W::Clock::now();
    while (W::Clock::now() - t0 < max) {
      if (ping) w->ping();
      w->tick();
      // seat level to the floor: tilt against the nose-up progress (fronts together)
      const double u = (W::kHomeS - q[0]) / (W::kHomeS - W::kPropS);
      if (std::fabs(q[0] - q[1]) < 1 && u > 0.01 && u < 0.99) {
        const double x = u * 4; const int i = std::min(3, static_cast<int>(x));
        const double pitch = -(W::kTilt[i] + (W::kTilt[i + 1] - W::kTilt[i]) * (x - i));
        max_level_err = std::max(max_level_err, std::fabs(pitch + tilt));
      }
      if (w->status().state != W::State::Running) break;
      std::this_thread::sleep_for(2ms);
    }
    if (w->status().state != W::State::Running) {
      std::this_thread::sleep_for(60ms); // the seat ends its one move within kTiltAtDeg of the base's end
      step();
    }
    return w->status();
  }
};

int main() {
  std::printf("[the stance against the firmware's own limits]\n");
  {
    SidePose l, r;
    l.right = false; r.right = true;
    for (SidePose *s : {&l, &r}) { s->front_s = s->rear_s = W::kHomeS; s->a1 = W::kMidHome[0]; s->a2 = W::kMidHome[1]; }
    check(!check_side(l) && !check_side(r), "HOME as the wave assumes it is an allowed pose");
    const auto hb = level::corner_bottom(W::kHomeS);
    const auto mb = level::mid_bottom(W::kMidHome[0], W::kMidHome[1]);
    check(hb && mb && std::fabs(*hb - *mb) < 1.0, "HOME: corner and middle wheel bottoms on one plane (" + std::to_string(hb ? *hb : 0) + " / " + std::to_string(mb ? *mb : 0) + " mm)");
    const std::string p = W::path_problem(l, r);
    check(p.empty(), "nose-up line (50 points, both sides) and the whole FR sweep pass check_side " + p);
    // smallest corner-to-5-bar gap on the way and in the wave
    double worst = 1e9;
    for (int j = 0; j <= 50; ++j) {
      const double u = j / 50.0;
      const double s = W::kHomeS + (W::kPropS - W::kHomeS) * u, a1 = W::kMidHome[0] + (W::kMidStance[0] - W::kMidHome[0]) * u, a2 = W::kMidHome[1] + (W::kMidStance[1] - W::kMidHome[1]) * u;
      for (bool right : {false, true})
        if (const auto g = corner_to_mid_gap_with_grace(s, a1, a2, false, right, kCornerGraceDeg)) worst = std::min(worst, g->mm);
    }
    for (double s = W::kPropS; s <= W::kTopS; s += 2.5)
      if (const auto g = corner_to_mid_gap_with_grace(s, W::kMidStance[0], W::kMidStance[1], false, true, kCornerGraceDeg)) worst = std::min(worst, g->mm);
    std::printf("    smallest front corner to 5-bar gap, nose-up and wave: %.1f mm (limit %.1f)\n", worst, clearance::kMinGapMm);
    check(worst >= clearance::kMinGapMm, "gap never under the limit");
    check(W::kTopS <= corner::kMaxS - 3.9 && W::kPropS >= corner::kMinS + 6.0, "wave top 4 deg inside the +44 limit, prop 6.7 deg inside the bottom");
    const auto top = level::corner_bottom(W::kTopS), bot = level::corner_bottom(W::kBotS), prop = level::corner_bottom(W::kPropS), lift = level::corner_bottom(W::kLiftS);
    std::printf("    FR wheel above the prop wheel's plane: lift-off %.0f mm, wave %.0f .. %.0f mm\n", *lift - *prop, *bot - *prop, *top - *prop);
    check(*lift - *prop > 10 && *bot - *prop > 80, "the waving wheel stays well clear of the floor");
  }

  std::printf("[full act]\n");
  {
    Fake f;
    check(f.w->start(3).empty(), "starts from HOME");
    auto s = f.run();
    check(s.state == W::State::Paused && s.stage == W::Stage::Check, "nose up, then it PAUSES for the operator");
    check(std::fabs(f.q[0] + 145) < 0.01 && std::fabs(f.q[1] + 145) < 0.01 && std::fabs(f.q[4] - 216.66) < 0.01 && std::fabs(f.q[7] + 36.66) < 0.01 && std::fabs(f.q[2] - W::kHomeS) < 1e-6, "stance: fronts -145, middles 216.66 / -36.66, rears untouched");
    check(std::fabs(f.tilt + 10.5) < 0.01, "seat tilt -10.5 (front down)");
    std::printf("    seat off level during nose-up (fake seat): at most %.2f deg\n", f.max_level_err);
    check(f.max_level_err < 1.5, "seat stays close to level through the move");
    check(f.tilt_cmds == 1, "the seat tilt is ONE move for the whole nose-up (was 4 steps): " + std::to_string(f.tilt_cmds));
    check(std::fabs(f.boost_seen - 1.5f) < 1e-3, "nose-up runs 1.5x the speed setting (30 deg/s)");
    std::this_thread::sleep_for(1800ms);
    f.w->tick();
    check(f.w->status().state == W::State::Paused && f.stops == 0, "paused: a silent console changes nothing (nothing is moving)");
    check(f.w->start(3) == "a wave is already running", "a second start is refused");
    check(f.w->go_on().empty(), "Continue");
    s = f.run();
    check(s.state == W::State::Done && s.done == 3, "lift, 3 waves, down, HOME: done");
    bool fast_ok = f.fast_moves.size() == 8;
    int swings = 0, hands = 0;
    for (const auto &m : f.fast_moves) {
      fast_ok = fast_ok && std::min(m[0], m[1]) > W::kLiftS - 1.5 && std::max(m[0], m[1]) < W::kTopS + 1.5;
      if (std::min(m[0], m[1]) > W::kBotS - 1.5 && m[2] == W::kWaveDegS) ++swings;
      if (std::min(m[0], m[1]) < W::kLiftS + 1.5 && m[2] == W::kHandDegS) ++hands;
    }
    check(fast_ok && swings == 6 && hands == 2, "in the air only: hand up and down at 50 deg/s, the 6 swings at 80, never below the lift-off height: " + std::to_string(f.fast_moves.size()));
    bool slow_ok = f.slow_moves.size() == 2;
    for (const auto &m : f.slow_moves) slow_ok = slow_ok && std::min(m[0], m[1]) < -144;
    check(slow_ok, "lift-off and touchdown (the wheel meets the floor) stay at the speed setting: " + std::to_string(f.slow_moves.size()));
    check(f.tilt_cmds == 2, "one more seat tilt move for the way down");
    bool home = true;
    for (int i = 0; i < 4; ++i) home = home && std::fabs(f.q[i] - W::kHomeS) < 0.01;
    check(home && std::fabs(f.q[4] - 198.18) < 0.01 && std::fabs(f.tilt) < 0.01 && f.stops == 0, "everything back at HOME, seat tilt 0, no stop on the way");
  }

  std::printf("[slow start checks]\n");
  {
    Fake f;
    f.slow_ms = 1800; // longer than the keep-alive, as the path check is on the board
    const std::string err = f.w->start(1);
    f.w->tick();
    check(err.empty() && f.w->status().state == W::State::Running && f.stops == 0, "start checks slower than the keep-alive: not taken for console silence");
    f.w->abort("test");
  }

  std::printf("[refusals]\n");
  {
    Fake f;
    f.q[1] = f.goal[1] = 20;
    check(f.w->start(3).find("not at HOME") != std::string::npos && f.w->status().state == W::State::Refused, "not at HOME: refused");
    f.q[1] = f.goal[1] = W::kHomeS;
    f.blocked = "brakes engaged";
    check(f.w->start(3) == "brakes engaged", "base blocked (brakes / driving): refused");
    f.blocked.clear();
    f.seat_problem = "not at HOME";
    check(f.w->start(3) == "seat: not at HOME", "seat not ready: refused");
    f.seat_problem.clear();
    check(f.w->go_on() == "not waiting for Continue" && f.w->back_home() == "nothing to bring back", "Continue / Back to HOME with no wave: refused");
    check(!f.moving(), "nothing moved");
    check(f.w->start(9).empty() && f.w->status().cycles == W::kMaxCycles, "cycles capped");
  }

  std::printf("[stops and Back to HOME]\n");
  {
    Fake f; // console goes silent during nose-up
    f.speed = 40; // slow enough to still be on the way up
    f.w->start(1);
    f.run(150ms);
    auto s = f.run(4000ms, false);
    check(s.state == W::State::Stopped && f.stops == 1 && !f.moving(), "console silent for 1.5 s while moving: STOP (" + s.reason + ")");
    check(f.w->go_on() != "" && f.w->start(1).find("Back to HOME") != std::string::npos, "stopped: only Back to HOME is offered");
    check(f.w->back_home().empty(), "Back to HOME");
    s = f.run();
    check(s.state == W::State::Done && std::fabs(f.q[0] - W::kHomeS) < 0.01 && std::fabs(f.tilt) < 0.01, "back at HOME from part-way up, seat level");
  }
  {
    Fake f; // FL stalls: the others would run on, the watchdog (here: the runner) stops all
    f.w->start(1);
    f.run(100ms);
    f.stall_fl = true;
    auto s = f.run(6000ms);
    check(s.state == W::State::Stopped && f.stops == 1, "a front that stops short: STOP (" + s.reason + ")");
    check(std::fabs(f.tilt) < 10.4, "the seat did not run on to full tilt");
  }
  {
    Fake f; // stopped with the hand up: FR comes down beside FL first
    f.w->start(2);
    f.run();
    f.w->go_on();
    while (f.w->status().stage != W::Stage::Wave) { f.w->ping(); f.w->tick(); std::this_thread::sleep_for(2ms); }
    f.w->abort("console STOP");
    f.goal = f.q; // what the console's STOP does
    check(f.w->status().state == W::State::Stopped && f.stops == 0, "an outside STOP: Stopped, no second stop sent");
    const double fr = f.q[1];
    check(f.w->back_home().empty() && f.w->status().stage == W::Stage::Match, "Back to HOME with FR at " + std::to_string(static_cast<int>(fr)) + ": FR beside FL first");
    auto s = f.run();
    check(s.state == W::State::Done && std::fabs(f.q[1] - W::kHomeS) < 0.01 && std::fabs(f.q[0] - W::kHomeS) < 0.01 && std::fabs(f.tilt) < 0.01, "then nose down to HOME");
  }
  {
    Fake f; // the seat refuses a tilt
    f.tilt_error = "brakes engaged";
    f.w->start(1);
    auto s = f.run(3000ms);
    check(s.state == W::State::Stopped && f.stops == 1 && s.reason.find("seat tilt") != std::string::npos, "seat tilt refused: STOP of everything (" + s.reason + ")");
  }
  {
    Fake f; // the chair shifts when FR lifts
    f.w->start(1);
    f.run();
    f.w->go_on();
    while (f.w->status().stage != W::Stage::LiftOff) { f.w->ping(); f.w->tick(); }
    f.q[6] -= 3; f.goal[6] = f.q[6]; // MR front crank pushed 3 deg
    auto s = f.run(5000ms);
    check(s.state == W::State::Stopped && s.reason.find("moved when") != std::string::npos, "a linkage that gives when FR lifts: STOP before the hand goes up (" + s.reason + ")");
  }

  if (failures == 0) std::printf("wave_host_test: all checks passed\n");
  else std::printf("wave_host_test: %d FAILED\n", failures);
  return failures ? 1 : 0;
}

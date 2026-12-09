// Host test: StemController's pose-move streaming on six simulated drives (sim_motor/), real
// time. Checks the default streaming (0.35 s lead, the plan's own speed at the plan clock)
// against the Nov baseline (0.2 s, step / tick) under the chair's late / uneven ticks, that every
// move settles (no creep on the last set-point), and the optional velocity streaming's gates.
// SEAT_SIM_JITTER=<s> widens the tick spread, SEAT_SIM_DUMP=<dir> writes speed traces,
// SEAT_SIM_TRACE=1 prints the last set-points. No ESP-IDF; stubs/ for the logger, sim_motor/ for the drives and CAN.
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <thread>

#include "paired_eyou_actuator.hpp"
#include "stem_controller.hpp"

int g_dump_no = 0;
namespace {
int failures = 0;
void check(bool ok, const char *what) {
  std::printf("%s %s\n", ok ? "  ok  " : "  FAIL", what);
  if (!ok) ++failures;
}
using Clock = std::chrono::steady_clock;

struct Rig {
  CanBus bus;
  std::array<EyouMotor, 6> m{EyouMotor(bus, 92), EyouMotor(bus, 91), EyouMotor(bus, 94),
                             EyouMotor(bus, 93), EyouMotor(bus, 106), EyouMotor(bus, 105)};
  PairedEyouActuator p1{m[0], m[1], "M1"}, p2{m[2], m[3], "M2"}, p3{m[4], m[5], "M3"};
  std::unique_ptr<stem::StemController> c;
  std::atomic<bool> run{true};
  std::thread ticker;
  Rig() {
    stem::StemController::Config cfg{.m1_seat = p1, .m2_seat = p2, .m3_seat = p3, .motors = std::span<EyouMotor>(m)};
    cfg.log_level = espp::Logger::Verbosity::WARN;
    c = std::make_unique<stem::StemController>(cfg);
    ticker = std::thread([this] {
      while (run) { for (auto &x : m) x.tick(); std::this_thread::sleep_for(std::chrono::milliseconds(1)); }
    });
  }
  ~Rig() { run = false; ticker.join(); }
  // put the pairs where the IK puts M3 (x, y), seat level
  bool place(float x, float y) {
    stem::PoseCommand pc{};
    if (!c->solve(x - 170.0f, y - 230.0f, pc)) return false;
    for (int i = 0; i < 3; ++i) { m[2 * i].set_raw(pc.pair_deg[i]); m[2 * i + 1].set_raw(-pc.pair_deg[i]); }
    return true;
  }
  struct Result { bool ok; double secs, peak, rms_acc; int stops; float end_err; };
  // one move, the motion task's loop: service(), then wait period() (the chair's uneven ticks)
  template <typename Period> Result move(float x, float y, Period period) {
    for (auto &x : m) { x.samples.clear(); x.sent.clear(); x.record = true; }
    const auto t0 = Clock::now();
    const auto r = c->move_to(x - 170.0f, y - 230.0f, 0.0f);
    if (r != stem::StemController::Result::Ok) { std::printf("    move refused: %s\n", stem::StemController::to_string(r)); return {false, 0, 0, 0, 0, 0}; }
    while (c->moving() && Clock::now() - t0 < std::chrono::seconds(30)) {
      c->service();
      std::this_thread::sleep_for(std::chrono::microseconds(static_cast<int>(period() * 1e6)));
    }
    const double secs = std::chrono::duration<double>(Clock::now() - t0).count();
    for (auto &x : m) x.record = false;
    if (getenv("SEAT_SIM_TRACE")) for (int k = 0; k < 6; k += 2) { auto &v = m[k].sent; for (size_t q = v.size() > 4 ? v.size() - 4 : 0; q < v.size(); ++q) std::printf("      m%d sent: at %.2f -> %.2f @ %.2f\n", k, v[q].pos_at_send, v[q].target, v[q].vel); }
    // the primary with the longest travel: peak speed, RMS acceleration (50 ms windows) and full
    // stops between 10 % and 90 % of its travel (a stop there is the "choppy" motion)
    size_t k = 0; double travel = 0;
    for (size_t q = 0; q < 6; q += 2) {
      const auto &ss = m[q].samples;
      if (ss.empty()) continue;
      double pos = 0; for (size_t i = 1; i < ss.size(); ++i) pos += ss[i].vel * (ss[i].t - ss[i - 1].t);
      if (std::fabs(pos) > travel) { travel = std::fabs(pos); k = q; }
    }
    auto &s = m[k].samples;
    if (const char *dir = getenv("SEAT_SIM_DUMP")) {
      int &no = g_dump_no;
      char fn[256]; std::snprintf(fn, sizeof fn, "%s/move%d.csv", dir, no++);
      if (FILE *f = std::fopen(fn, "w")) { for (auto &q : s) std::fprintf(f, "%.4f,%.3f\n", q.t - s[0].t, q.vel); std::fclose(f); }
    }
    double peak = 0, acc2 = 0, pos = 0; int n = 0, stops = 0; bool was_moving = false;
    for (size_t i = 0, j = 0; i < s.size(); ++i) {
      if (i) pos += s[i].vel * (s[i].t - s[i - 1].t);
      peak = std::max(peak, std::fabs(s[i].vel));
      while (j < i && s[i].t - s[j].t > 0.05) ++j;
      const double f = travel > 0 ? std::fabs(pos) / travel : 0;
      if (f > 0.1 && f < 0.9 && s[i].t - s[j].t > 0.04) { const double a = (s[i].vel - s[j].vel) / (s[i].t - s[j].t); acc2 += a * a; ++n; }
      const bool mov = std::fabs(s[i].vel) > 0.5;
      if (was_moving && !mov && f > 0.1 && f < 0.9) ++stops;
      was_moving = mov;
    }
    stem::PoseCommand pc{};
    c->solve(x - 170.0f, y - 230.0f, pc);
    float err = 0;
    for (int i = 0; i < 3; ++i) err = std::max(err, std::fabs(static_cast<float>(m[2 * i].raw()) - pc.pair_deg[i]));
    return {true, secs, peak, n ? std::sqrt(acc2 / n) : 0.0, stops, err};
  }
};
} // namespace

int main() {
  espp::Logger::quiet = true;
  std::mt19937 rng(5);
  std::uniform_real_distribution<double> jitter(0.0, getenv("SEAT_SIM_JITTER") ? atof(getenv("SEAT_SIM_JITTER")) : 0.13);
  auto chair = [&] { return 0.10 + jitter(rng); };             // ticks 0.12 .. 0.25 s apart
  auto stem_alone = [] { return 0.10; };

  std::printf("seat motion host test (simulated drives, real time; ~1 min)\n");
  Rig rig;
  check(rig.place(120.0f, 290.0f), "start pose at home (120, 290)");
  check(rig.c->release_brakes(), "brakes released");
  check(rig.c->stream_lead_s() > 0.34f && rig.c->stream_plan_speed(), "defaults: 0.35 s lead, the plan's speed");

  // the same move (home -> up 150 mm), new and old streaming, on the chair's uneven ticks
  auto newr = rig.move(120.0f, 440.0f, chair);
  check(newr.ok && newr.end_err < 0.15f, "new streaming: reaches the target");
  rig.c->set_stream_tuning(0.2f, 1);
  rig.c->set_stream_plan_speed(false);
  auto oldr = rig.move(120.0f, 290.0f, chair);
  check(oldr.ok && oldr.end_err < 0.15f, "old streaming: reaches the target");
  std::printf("    chair ticks: new peak %.1f deg/s, rms accel %.1f, mid-move stops %d, %.1f s | old peak %.1f, rms accel %.1f, stops %d, %.1f s\n",
              newr.peak, newr.rms_acc, newr.stops, newr.secs, oldr.peak, oldr.rms_acc, oldr.stops, oldr.secs);
  check(newr.peak <= oldr.peak * 1.05, "new: no start surge (peak within 5 % of the old)");
  check(newr.rms_acc < oldr.rms_acc, "new: smoother (lower rms acceleration)");
  check(newr.stops == 0, "new: never stops mid-move on 0.12-0.25 s ticks");

  // STEM-alone ticks, new settings: as good
  rig.c->set_stream_tuning(0.35f, 1);
  rig.c->set_stream_plan_speed(true);
  auto even = rig.move(200.0f, 350.0f, stem_alone);
  std::printf("    even ticks: ok %d peak %.1f rms %.1f stops %d err %.2f %.1f s\n", even.ok, even.peak, even.rms_acc, even.stops, even.end_err, even.secs);
  check(even.ok && even.end_err < 0.15f && even.stops == 0, "new streaming on even ticks: clean move forward");

  // a set-point every 2nd tick still works (the tuning knob)
  rig.c->set_stream_tuning(0.45f, 2);
  auto every2 = rig.move(120.0f, 290.0f, stem_alone);
  std::printf("    every 2: ok %d peak %.1f stops %d err %.2f %.1f s\n", every2.ok, every2.peak, every2.stops, every2.end_err, every2.secs);
  check(every2.ok && every2.end_err < 0.15f, "every 2nd tick: reaches the target");
  rig.c->set_stream_tuning(0.35f, 1);
  check(!rig.c->set_stream_tuning(0.05f, 1) && !rig.c->set_stream_tuning(0.35f, 0) && !rig.c->set_stream_tuning(0.35f, 5),
        "stream_tuning refuses lead < 0.1 s and every outside 1..4");

  // velocity streaming: refused without the build option / the heartbeat test
  const auto why = rig.c->set_stream_mode(stem::StemController::StreamMode::Velocity);
  if (stem::StemController::kVelocityStreamingBuilt) {
    check(!why.empty(), "velocity refused before heartbeat_test");
    rig.c->set_heartbeat_verified(true);
    check(rig.c->set_stream_mode(stem::StemController::StreamMode::Velocity).empty(), "velocity allowed after heartbeat_test");
    auto v = rig.move(120.0f, 440.0f, chair);
    std::printf("    velocity streaming: peak %.1f deg/s, rms accel %.1f, end error %.2f deg, %.1f s\n", v.peak, v.rms_acc, v.end_err, v.secs);
    check(v.ok && v.end_err < 0.15f, "velocity streaming: reaches the target");
    check(rig.m[0].mode() == 1, "velocity streaming: back in profile position, holding, after the move");
    // a hung motion loop: the heartbeat must stop (velocity_loop_stale)
    check(rig.c->move_to(120.0f - 170.0f, 290.0f - 230.0f, 0.0f) == stem::StemController::Result::Ok, "velocity move started");
    rig.c->service();
    std::this_thread::sleep_for(std::chrono::milliseconds(400));
    check(rig.c->velocity_loop_stale(), "no service() for 400 ms during a velocity move: loop stale (heartbeat stops)");
    rig.c->stop();
    check(!rig.c->velocity_loop_stale() && !rig.c->moving() && rig.m[0].mode() == 1, "STOP: not stale, stopped, profile position again");
  } else {
    check(!why.empty(), "velocity streaming refused: not built in");
    check(!rig.c->velocity_loop_stale(), "position streaming: the loop check never stops the heartbeat");
  }
  // the chair wave's seat tilt: ONE smooth planned move (tilt_move) against the 4 jumps before
  {
    rig.c->stop();
    rig.c->set_stream_mode(stem::StemController::StreamMode::Position);
    auto back = rig.move(120.0f, 290.0f, chair);
    check(back.ok, "back at home for the tilt test");
    const double m1_0 = rig.m[0].raw(), m2_0 = rig.m[2].raw(), seat_0 = rig.m[4].raw();
    auto stats = [&](const char *name) {
      auto &s = rig.m[4].samples;
      double peak = 0, pos = 0, travel = 0; int stops = 0; bool was = false;
      for (size_t i = 1; i < s.size(); ++i) travel += std::fabs(s[i].vel * (s[i].t - s[i - 1].t));
      for (size_t i = 1; i < s.size(); ++i) {
        pos += std::fabs(s[i].vel * (s[i].t - s[i - 1].t));
        peak = std::max(peak, std::fabs(s[i].vel));
        const double f = travel > 0 ? pos / travel : 0;
        const bool mov = std::fabs(s[i].vel) > 0.15;
        if (was && !mov && f > 0.05 && f < 0.95) ++stops;
        was = mov;
      }
      std::printf("    %s: seat pair peak %.1f deg/s, stops on the way %d, %.1f s\n", name, peak, stops, s.empty() ? 0.0 : s.back().t - s.front().t);
      return std::pair<double, int>{peak, stops};
    };
    // before: four quarter steps, each the drive's own quick jump
    for (auto &x : rig.m) { x.samples.clear(); x.record = true; }
    for (float t : {-3.2f, -5.9f, -8.1f, -10.5f}) {
      rig.c->set_seat_tilt(t, 0.0f);
      const auto t0 = Clock::now();
      while (Clock::now() - t0 < std::chrono::milliseconds(1400)) { rig.c->service(); std::this_thread::sleep_for(std::chrono::milliseconds(100)); }
    }
    for (auto &x : rig.m) x.record = false;
    const auto old_way = stats("4 steps (before)");
    rig.c->set_seat_tilt(0.0f, 0.0f);
    std::this_thread::sleep_for(std::chrono::milliseconds(2500));
    // now: one move, 10.5 deg in about 6 s
    for (auto &x : rig.m) { x.samples.clear(); x.record = true; }
    const auto r = rig.c->tilt_move(-10.5f, 1.75f);
    check(r == stem::StemController::Result::Ok, "tilt_move accepted at home");
    const auto t0 = Clock::now();
    while (rig.c->moving() && Clock::now() - t0 < std::chrono::seconds(15)) { rig.c->service(); std::this_thread::sleep_for(std::chrono::microseconds(static_cast<int>(chair() * 1e6))); }
    const double secs = std::chrono::duration<double>(Clock::now() - t0).count();
    for (auto &x : rig.m) x.record = false;
    const auto one = stats("one move (now)");
    check(!rig.c->moving() && secs > 5.0 && secs < 9.0, "tilt_move: done in about the time asked for (6 s)");
    check(std::fabs(rig.m[4].raw() - (seat_0 - 10.5)) < 0.2, "tilt_move: the seat pair ends 10.5 deg from level");
    check(std::fabs(rig.m[0].raw() - m1_0) < 0.1 && std::fabs(rig.m[2].raw() - m2_0) < 0.1, "tilt_move: M1 and M2 do not move (the seat stays where it is)");
    check(one.second == 0 && one.first < 3.0, "tilt_move: no stop on the way, never faster than 3 deg/s");
    check(old_way.second >= 2 && old_way.first > 2.0 * one.first, "the 4 steps it replaces: stops between them and far higher peaks");
    check(std::fabs(rig.c->seat_tilt() + 10.5f) < 1e-3, "the controller knows the new tilt");
    check(rig.c->tilt_move(0.0f, 1.75f) == stem::StemController::Result::Ok, "and back");
    while (rig.c->moving()) { rig.c->service(); std::this_thread::sleep_for(std::chrono::milliseconds(100)); }
    check(std::fabs(rig.m[4].raw() - seat_0) < 0.2, "level again");
  }
  if (failures == 0) std::printf("seat motion host test: all checks passed\n");
  return failures == 0 ? 0 : 1;
}

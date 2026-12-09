#pragma once

// The chair "Wave" (project doc claude/chair_wave_plan.md Rev C; first firmware version
// 2026-12-08): from HOME the chair lifts its nose on both front corners, pauses for the operator,
// lifts the front-right wheel (FR, 107), waves it, and comes back down to HOME. The seat tilt
// follows the nose so the seat stays level to the floor.
//
// First version, on purpose (Jon, 2026-12-08):
//   - every move at the base's normal speed (the plan's 55 deg/s wave needs its own stop
//     deceleration first);
//   - after nose-up it PAUSES: the operator checks both middle wheels are on the floor and
//     presses Continue (the plan's torque load gate has no measured threshold yet). With the
//     middles unloaded the chair tips toward FR when FR lifts.
//
// Safety, all in here:
//   - start only from HOME, idle, brakes released, drive off, seat ready (hook), and only if the
//     whole nose-up path and the whole FR sweep pass the firmware's own check_side;
//   - every move is one of the base's own checked commands (move_group / move_corner): the
//     controller checks limits again and its watchdog follows every motor;
//   - a move that ends short, a seat tilt that is refused, a blocked base, or a silent console
//     (kKeepAlive) = STOP of base and seat, state Stopped; nothing returns by itself;
//   - after a stop (or from the pause) the only move offered is back_home(): FR is brought
//     down beside FL first, then both come up together, the seat tilt following back to 0.
//
// Host-testable: no ESP-IDF, hooks for everything (test/wave_host_test.cpp).

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>

#include "base_geometry.hpp"

namespace base {

class WaveRunner {
public:
  enum class State : uint8_t { Idle = 0, Running = 1, Paused = 2, Stopped = 3, Done = 4, Refused = 5 };
  enum class Stage : uint8_t {
    None = 0,
    NoseUp = 1,    ///< both fronts down to the prop pose, middles follow, seat tilts front-down
    Check = 2,     ///< paused: operator checks the middle wheels, then Continue
    LiftOff = 3,   ///< FR 20 deg up (wheel ~20 mm off the floor), then a 0.5 s hold
    HandUp = 4,    ///< FR to the top
    Wave = 5,      ///< FR top <-> bottom, `cycles` times
    HandDown = 6,  ///< FR back to just above the floor
    Touchdown = 7, ///< FR onto the floor beside FL
    NoseDown = 8,  ///< both fronts back to HOME, seat tilt back to 0
    Match = 9,     ///< back_home only: FR brought beside FL first
  };

  // the stance (plan Rev C, firmware units: corner s, middle crank angles, deg)
  static constexpr float kHomeS = 1.17f, kPropS = -145.0f;
  static constexpr std::array<float, 2> kMidHome{198.18f, -18.18f}, kMidStance{216.66f, -36.66f};
  static constexpr float kLiftS = -125.0f, kTopS = 40.0f, kBotS = -38.0f;
  /// seat tilt (deg, - = front down) at nose-up progress 0, 1/4, 1/2, 3/4, 1 (the plan's pitch)
  static constexpr std::array<float, 5> kTilt{0.0f, -3.2f, -5.9f, -8.1f, -10.5f};
  /// 2026-12-08 (Jon, after the first runs): nose up / down 1.5x the speed setting (20 -> 30 deg/s,
  /// the cap for loaded linkages); with the wheel in the air, raising and lowering the hand at
  /// 50 deg/s and the wave swings at 80 (65 ran well first). Lift-off and touchdown, where the
  /// wheel meets the floor, stay at the speed setting.
  static constexpr float kNoseBoost = 1.5f, kNoseMaxDegS = 30.0f, kHandDegS = 50.0f, kWaveDegS = 80.0f;
  static constexpr float kTiltGuardDeg = 2.5f; ///< seat this far from the base's pitch = out of step: STOP
  static constexpr float kAtDeg = 1.0f;       ///< "there": within this of the target
  static constexpr float kHomeTolDeg = 2.0f;  ///< start: this close to HOME
  static constexpr float kMatchDeg = 3.0f;    ///< fronts count as together within this
  static constexpr float kTiltAtDeg = 0.7f;   ///< seat tilt "there"
  static constexpr auto kKeepAlive = std::chrono::milliseconds(1500);
  static constexpr auto kStartGrace = std::chrono::milliseconds(1500);
  static constexpr auto kLiftHold = std::chrono::milliseconds(500);
  static constexpr uint8_t kMaxCycles = 5;

  struct Live {
    std::optional<SidePose> left, right; ///< nullopt = not known
    bool moving{false};
  };
  struct Group {
    std::array<std::optional<float>, 4> corner_s{}; ///< FL, FR, RL, RR
    std::array<float, 4> corner_scale{1, 1, 1, 1};
    std::array<std::optional<std::array<float, 2>>, 2> mid{}; ///< left, right
    std::array<float, 2> mid_scale{1, 1};
    float boost{1.0f}; ///< the whole group this much faster than the speed setting
  };
  struct Config {
    std::function<Live()> pose;
    std::function<std::string()> blocked;                         ///< "" = the base may move
    std::function<std::string(const Group &)> move_group;         ///< "" = started
    std::function<std::string(int corner, float s)> move_corner;  ///< corner 1 = FR; "" = started
    std::function<std::string(int corner, float s, float deg_s)> move_corner_free; ///< wheel in the air, own speed
    std::function<void(const char *why)> stop;                    ///< base AND seat
    std::function<float()> speed_deg_s;
    std::function<std::string()> seat_ready;                      ///< "" = at HOME, tilt 0, idle, released
    std::function<std::string(float tilt_deg, float deg_s)> seat_tilt; ///< ONE smooth move to the tilt; "" = started
    std::function<std::optional<float>()> seat_tilt_now;          ///< measured tilt, deg
    std::function<void(const std::string &)> log;
  };
  struct Status {
    State state{State::Idle};
    Stage stage{Stage::None};
    uint8_t done{0}, cycles{0};
    std::string reason; ///< why it was refused / stopped
  };
  using Clock = std::chrono::steady_clock;

  explicit WaveRunner(Config config) : config_(std::move(config)) {}

  Status status() const {
    std::lock_guard l(mutex_);
    return {state_, stage_, done_, cycles_, reason_};
  }
  bool active() const {
    std::lock_guard l(mutex_);
    return state_ == State::Running || state_ == State::Paused || state_ == State::Stopped;
  }
  /// The console is still there (call at least every ~0.5 s while a wave runs).
  void ping() {
    std::lock_guard l(mutex_);
    last_ping_ = Clock::now();
  }

  /// Start from HOME. "" = started; otherwise why not (state Refused).
  std::string start(uint8_t cycles) {
    std::lock_guard l(mutex_);
    if (state_ == State::Running || state_ == State::Paused)
      return "a wave is already running";
    if (state_ == State::Stopped)
      return "stopped part way: Back to HOME first";
    last_ping_ = Clock::now();
    pending_fail_.clear();
    cycles_ = std::clamp<uint8_t>(cycles, 1, kMaxCycles);
    done_ = 0;
    const Live live = config_.pose();
    std::string why = precheck_unlocked(live);
    if (why.empty()) {
      Group g;
      g.corner_s[0] = g.corner_s[1] = kPropS;
      g.mid[0] = g.mid[1] = kMidStance;
      why = start_group_unlocked(g, live, Stage::NoseUp);
    }
    if (!why.empty()) {
      state_ = State::Refused;
      stage_ = Stage::None;
      reason_ = why;
      say("wave refused: " + why);
      return why;
    }
    last_ping_ = Clock::now(); // the checks above take seconds on the board: not console silence
    state_ = State::Running;
    reason_.clear();
    say("wave: nose up (" + std::to_string(cycles_) + " waves to come)");
    return "";
  }

  /// From the pause after nose-up: the operator has checked the middle wheels. "" = going on.
  std::string go_on() {
    std::lock_guard l(mutex_);
    if (state_ != State::Paused || stage_ != Stage::Check)
      return "not waiting for Continue";
    last_ping_ = Clock::now();
    const Live live = config_.pose();
    if (const std::string b = config_.blocked(); !b.empty())
      return b;
    if (!live.left || !live.right || live.moving || !at_stance(live))
      return "the base is not in the nose-up stance any more: Back to HOME";
    if (const std::string err = corner_unlocked(kLiftS, Stage::LiftOff); !err.empty())
      return err;
    last_ping_ = Clock::now();
    state_ = State::Running;
    say("wave: front-right wheel lifting");
    return "";
  }

  /// After a stop, or from the pause: back down to HOME. "" = started (or already there).
  std::string back_home() {
    std::lock_guard l(mutex_);
    if (state_ != State::Stopped && state_ != State::Paused)
      return "nothing to bring back";
    last_ping_ = Clock::now();
    if (const std::string b = config_.blocked(); !b.empty())
      return b;
    const Live live = config_.pose();
    if (!live.left || !live.right)
      return "a linkage is not reading";
    if (live.moving)
      return "the base is still moving";
    returning_ = true;
    std::string err;
    if (std::fabs(live.right->front_s - live.left->front_s) > kMatchDeg)
      err = corner_unlocked(static_cast<float>(live.left->front_s), Stage::Match);
    else
      err = nose_down_unlocked(live);
    if (!err.empty()) {
      returning_ = false;
      reason_ = "Back to HOME refused: " + err;
      say(reason_);
      return err;
    }
    last_ping_ = Clock::now();
    state_ = State::Running;
    say("wave: back to HOME");
    return "";
  }

  /// Something else stopped the chair (console STOP, brake, e-stop): no stop is sent from here.
  void abort(const std::string &why) {
    std::lock_guard l(mutex_);
    if (state_ != State::Running && state_ != State::Paused)
      return;
    state_ = State::Stopped;
    reason_ = why;
    say("wave stopped: " + why);
  }
  /// Stopped, and someone brought the chair home another way: forget the wave.
  void reset() {
    std::lock_guard l(mutex_);
    if (state_ == State::Running || state_ == State::Paused)
      return;
    state_ = State::Idle;
    stage_ = Stage::None;
    reason_.clear();
    returning_ = false;
  }

  /// Every ~100 ms.
  void tick() {
    std::lock_guard l(mutex_);
    if (state_ != State::Running)
      return;
    const auto now = Clock::now();
    if (now - last_ping_ > kKeepAlive)
      return fail_unlocked("the console went silent");
    if (const std::string b = config_.blocked(); !b.empty())
      return fail_unlocked(b);
    const Live live = config_.pose();
    if (!live.left || !live.right)
      return fail_unlocked("a linkage stopped reading");

    if (!pending_fail_.empty()) {
      const std::string why = pending_fail_;
      pending_fail_.clear();
      return fail_unlocked(why);
    }
    if (stage_ == Stage::NoseUp || stage_ == Stage::NoseDown) {
      if (const std::string err = tilt_guard_unlocked(live); !err.empty())
        return fail_unlocked("seat tilt: " + err);
    }
    const bool there = arrived_unlocked(live);
    if (!there) {
      if (!live.moving && now - step_start_ > kStartGrace)
        return fail_unlocked("a linkage stopped short of its target (see the device log)");
      if (now - step_start_ > step_timeout_)
        return fail_unlocked("a move took too long");
      return;
    }
    if (live.moving)
      return;
    // the step is done: the next one
    std::string err;
    switch (stage_) {
    case Stage::NoseUp: {
      const auto tilt = config_.seat_tilt_now();
      if (!tilt || std::fabs(*tilt - kTilt[4]) > kTiltAtDeg) {
        if (now - step_start_ > step_timeout_)
          return fail_unlocked("the seat did not reach its tilt");
        return; // the seat is still arriving
      }
      state_ = State::Paused;
      stage_ = Stage::Check;
      say("wave: nose up. CHECK both middle wheels are on the floor, then Continue");
      return;
    }
    case Stage::LiftOff:
      if (!hold_started_) {
        hold_started_ = true;
        hold_since_ = now;
        return;
      }
      if (now - hold_since_ < kLiftHold)
        return;
      if (!others_at_stance(live))
        return fail_unlocked("the chair moved when the front-right wheel lifted");
      err = corner_unlocked(kTopS, Stage::HandUp, kHandDegS);
      break;
    case Stage::HandUp:
      err = corner_unlocked(kBotS, Stage::Wave, kWaveDegS);
      wave_down_ = true;
      break;
    case Stage::Wave:
      if (wave_down_) {
        wave_down_ = false;
        err = corner_unlocked(kTopS, Stage::Wave, kWaveDegS);
      } else if (++done_ < cycles_) {
        wave_down_ = true;
        err = corner_unlocked(kBotS, Stage::Wave, kWaveDegS);
      } else {
        err = corner_unlocked(kLiftS, Stage::HandDown, kHandDegS);
      }
      break;
    case Stage::HandDown:
      err = corner_unlocked(kPropS, Stage::Touchdown);
      break;
    case Stage::Touchdown:
    case Stage::Match:
      err = nose_down_unlocked(live);
      break;
    case Stage::NoseDown: {
      const auto tilt = config_.seat_tilt_now();
      if (!tilt || std::fabs(*tilt - kTilt[0]) > kTiltAtDeg) {
        if (now - step_start_ > step_timeout_)
          return fail_unlocked("the seat did not come back level");
        return;
      }
      state_ = State::Done;
      stage_ = Stage::None;
      returning_ = false;
      reason_.clear();
      say("wave: done, at HOME");
      return;
    }
    default:
      return;
    }
    if (!err.empty())
      fail_unlocked(err);
  }

  /// The whole nose-up line and the whole FR sweep in the stance, against check_side.
  /// "" = allowed. Static: the host test and the console preview use it too.
  static std::string path_problem(const SidePose &left0, const SidePose &right0) {
    const auto lerp = [](double a, double b, double u) { return a + (b - a) * u; };
    for (int j = 0; j <= 50; ++j) {
      const double u = j / 50.0;
      for (const SidePose *s0 : {&left0, &right0}) {
        SidePose p = *s0;
        p.front_s = lerp(s0->front_s, kPropS, u);
        p.a1 = lerp(s0->a1, kMidStance[0], u);
        p.a2 = lerp(s0->a2, kMidStance[1], u);
        const auto bad = j < 50 ? check_side(p, kCornerGraceDeg, kSettleSlackDeg, kSettleSlackMm) : check_side(p);
        if (bad)
          return std::string(s0->right ? "right" : "left") + " side at " + std::to_string(j * 2) +
                 "% of nose-up: " + std::string(*bad);
      }
    }
    SidePose r = right0;
    r.a1 = kMidStance[0];
    r.a2 = kMidStance[1];
    for (double s = kPropS; s <= kTopS + 1e-6; s += 2.5) {
      r.front_s = s;
      if (const auto bad = check_side(r))
        return "front-right wheel at s " + std::to_string(static_cast<int>(s)) + ": " + std::string(*bad);
    }
    return "";
  }

private:
  void say(const std::string &s) const {
    if (config_.log)
      config_.log(s);
  }
  static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }
  bool at_stance(const Live &l) const {
    return near(l.left->front_s, kPropS, kAtDeg) && near(l.right->front_s, kPropS, kAtDeg) && others_at_stance(l);
  }
  /// everything but FR where the stance puts it
  bool others_at_stance(const Live &l) const {
    return near(l.left->front_s, kPropS, kAtDeg) && near(l.left->a1, kMidStance[0], kAtDeg) &&
           near(l.left->a2, kMidStance[1], kAtDeg) && near(l.right->a1, kMidStance[0], kAtDeg) &&
           near(l.right->a2, kMidStance[1], kAtDeg) && near(l.left->rear_s, rear0_[0], kAtDeg) &&
           near(l.right->rear_s, rear0_[1], kAtDeg);
  }
  std::string precheck_unlocked(const Live &live) {
    if (const std::string b = config_.blocked(); !b.empty())
      return b;
    if (!live.left || !live.right)
      return "a linkage is not reading (calibration / CAN)";
    if (live.moving)
      return "the base is moving";
    for (const SidePose *s : {&*live.left, &*live.right}) {
      if (!near(s->front_s, kHomeS, kHomeTolDeg) || !near(s->rear_s, kHomeS, kHomeTolDeg) ||
          !near(s->a1, kMidHome[0], kHomeTolDeg) || !near(s->a2, kMidHome[1], kHomeTolDeg))
        return "the base is not at HOME (3 in, the joystick's HOME): go there first";
    }
    if (const std::string s = config_.seat_ready(); !s.empty())
      return "seat: " + s;
    if (const std::string p = path_problem(*live.left, *live.right); !p.empty())
      return p;
    rear0_ = {live.left->rear_s, live.right->rear_s};
    return "";
  }
  /// A call that blocks (arming drives): the console's pings cannot come in meanwhile, so that
  /// time is not counted as silence.
  template <typename F> std::string blocking(F &&f) {
    const auto t0 = Clock::now();
    std::string r = f();
    last_ping_ = std::min(Clock::now(), last_ping_ + (Clock::now() - t0));
    return r;
  }
  void begin_step_unlocked(Stage stage, double longest_deg) {
    stage_ = stage;
    step_start_ = Clock::now();
    const double v = std::max(1.0f, config_.speed_deg_s ? config_.speed_deg_s() : 20.0f);
    step_timeout_ = std::chrono::milliseconds(8000 + static_cast<int>(2000.0 * longest_deg / v));
    hold_started_ = false;
  }
  /// Both fronts and both middles in one synchronized move (all arrive together).
  std::string start_group_unlocked(Group g, const Live &live, Stage stage) {
    const double d_front = std::max(std::fabs(*g.corner_s[0] - live.left->front_s),
                                    std::fabs(*g.corner_s[1] - live.right->front_s));
    double d_mid = 0;
    for (const SidePose *s : {&*live.left, &*live.right})
      d_mid = std::max({d_mid, std::fabs((*g.mid[0])[0] - s->a1), std::fabs((*g.mid[0])[1] - s->a2)});
    const double longest = std::max(d_front, d_mid);
    if (longest < 0.05) {
      begin_step_unlocked(stage, 0);
      target_ = g;
      return "";
    }
    g.corner_scale[0] = g.corner_scale[1] = static_cast<float>(std::clamp(d_front / longest, 0.05, 1.0));
    g.mid_scale[0] = g.mid_scale[1] = static_cast<float>(std::clamp(d_mid / longest, 0.05, 1.0));
    const double v0 = std::max(1.0f, config_.speed_deg_s ? config_.speed_deg_s() : 20.0f);
    g.boost = static_cast<float>(std::clamp(static_cast<double>(kNoseMaxDegS) / v0, 1.0, static_cast<double>(kNoseBoost)));
    const std::string err = blocking([&] { return config_.move_group(g); });
    if (!err.empty())
      return err;
    target_ = g;
    begin_step_unlocked(stage, longest);
    // The seat: ONE smooth tilt move that takes as long as the base move (before: four steps, each
    // a quick jump and a wait). Its speed from the base's own time: travel / speed + the ramps
    // (acceleration = 2 x speed per second, so 0.5 s). The seat no longer follows the measured
    // base; tilt_guard_unlocked() stops both if they get out of step.
    const float tilt_to = stage == Stage::NoseDown ? kTilt[0] : kTilt[4];
    const auto tilt_now = config_.seat_tilt_now();
    if (!tilt_now) {
      pending_fail_ = "seat tilt: the seat tilt cannot be read";
      return "";
    }
    const double secs = std::max(1.0, longest / (v0 * g.boost) + 0.5 - 0.1);
    const float rate = static_cast<float>(std::clamp(std::fabs(tilt_to - *tilt_now) / secs, 0.3, 6.0));
    tilt_dev0_ = std::fabs(*tilt_now - pitch_tilt(live.left->front_s));
    tilt_off_ = 0;
    if (std::fabs(tilt_to - *tilt_now) > 0.05f) {
      const std::string terr = blocking([&] { return config_.seat_tilt(tilt_to, rate); });
      if (!terr.empty())
        pending_fail_ = "seat tilt: " + terr; // the base has started: the next tick stops both
    }
    return "";
  }
  /// The seat tilt that keeps the seat level at this front-corner angle (the plan's pitch table).
  static float pitch_tilt(double front_s) {
    const double x = std::clamp((kHomeS - front_s) / (kHomeS - kPropS), 0.0, 1.0) * 4.0;
    const int i = std::min(3, static_cast<int>(x));
    return static_cast<float>(kTilt[i] + (kTilt[i + 1] - kTilt[i]) * (x - i));
  }
  std::string nose_down_unlocked(const Live &live) {
    // the line back, checked like the way up (from where the chair is now)
    for (int j = 0; j <= 50; ++j) {
      const double u = j / 50.0;
      for (const SidePose *s0 : {&*live.left, &*live.right}) {
        SidePose p = *s0;
        p.front_s = s0->front_s + (kHomeS - s0->front_s) * u;
        p.a1 = s0->a1 + (kMidHome[0] - s0->a1) * u;
        p.a2 = s0->a2 + (kMidHome[1] - s0->a2) * u;
        if (const auto bad = j < 50 ? check_side(p, kCornerGraceDeg, kSettleSlackDeg, kSettleSlackMm) : check_side(p))
          return std::string(s0->right ? "right" : "left") + " side on the way down: " + std::string(*bad);
      }
    }
    Group g;
    g.corner_s[0] = g.corner_s[1] = kHomeS;
    g.mid[0] = g.mid[1] = kMidHome;
    return start_group_unlocked(g, live, Stage::NoseDown);
  }
  /// free_deg_s > 0: the move at its own speed, only with the wheel off the floor at both ends
  /// (at or above the lift-off height, 19 mm up); otherwise the speed setting.
  std::string corner_unlocked(float s, Stage stage, float free_deg_s = 0.0f) {
    const Live live = config_.pose();
    const double from = live.right ? live.right->front_s : s;
    const bool fast = free_deg_s > 0.0f && config_.move_corner_free && from >= kLiftS - 1.0 && s >= kLiftS - 0.01f;
    const std::string err = blocking([&] { return fast ? config_.move_corner_free(1, s, free_deg_s) : config_.move_corner(1, s); });
    if (!err.empty())
      return err;
    target_ = Group{};
    target_.corner_s[1] = s;
    begin_step_unlocked(stage, std::fabs(s - from));
    return "";
  }
  bool arrived_unlocked(const Live &l) const {
    bool ok = true;
    if (target_.corner_s[0])
      ok = ok && near(l.left->front_s, *target_.corner_s[0], kAtDeg);
    if (target_.corner_s[1])
      ok = ok && near(l.right->front_s, *target_.corner_s[1], kAtDeg);
    if (target_.mid[0])
      ok = ok && near(l.left->a1, (*target_.mid[0])[0], kAtDeg) && near(l.left->a2, (*target_.mid[0])[1], kAtDeg);
    if (target_.mid[1])
      ok = ok && near(l.right->a1, (*target_.mid[1])[0], kAtDeg) && near(l.right->a2, (*target_.mid[1])[1], kAtDeg);
    return ok;
  }
  /// The seat's one tilt move and the base's move run side by side: if the measured seat tilt and
  /// the tilt the measured base pitch calls for drift apart (one of them stalled or slow), STOP.
  /// Allowed: kTiltGuardDeg, or what they were apart when the move started plus 1 deg (a return
  /// from a stop part way), for 3 ticks in a row.
  std::string tilt_guard_unlocked(const Live &l) {
    const auto now_tilt = config_.seat_tilt_now();
    if (!now_tilt)
      return "the seat tilt cannot be read";
    const float off = std::fabs(*now_tilt - pitch_tilt(l.left->front_s));
    tilt_off_ = off > std::max(kTiltGuardDeg, tilt_dev0_ + 1.0f) ? tilt_off_ + 1 : 0;
    if (tilt_off_ >= 3)
      return "the seat and the base went out of step";
    return "";
  }
  void fail_unlocked(const std::string &why) {
    state_ = State::Stopped;
    reason_ = why;
    returning_ = false;
    say("wave STOPPED: " + why);
    if (config_.stop)
      config_.stop(("wave: " + why).c_str());
  }

  Config config_;
  mutable std::mutex mutex_;
  State state_{State::Idle};
  Stage stage_{Stage::None};
  uint8_t cycles_{0}, done_{0};
  bool wave_down_{false}, returning_{false}, hold_started_{false};
  int tilt_off_{0};
  float tilt_dev0_{0};
  std::string pending_fail_;
  std::string reason_;
  Group target_{};
  std::array<double, 2> rear0_{kHomeS, kHomeS};
  Clock::time_point last_ping_{}, step_start_{}, hold_since_{};
  std::chrono::milliseconds step_timeout_{10000};
};

} // namespace base

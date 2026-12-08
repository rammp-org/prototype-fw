#pragma once
// Joystick jog of the seat linkage (STEM 5-bar) from an RTPS XYTwist stream.
//
// Staged 2026-12-02 for the combined base + STEM build; OFF at every boot. Only an
// explicit command (CLI `seat_joy 1`) turns it on, and it then also gates the swivel
// stick (see main.cpp).
//
// How it moves the seat: a RATE jog. The stick (after a deadband) sets a seat
// velocity in mm/s; every service() tick (the 10 Hz motion task) the jog point
// advances by v * dt and the controller is sent a MOVE to that point plus a short
// lead (v * kLead), the same re-planning MOVE the web console's live drag uses, so
// the planner keeps moving instead of arriving and stopping between ticks. When
// the stick is released, or the samples stop (dead man), the controller is sent
// the jog point itself (no lead) once and the seat settles there.
//
// It never fights another source of motion:
//   - a console / CLI move (the controller's target is no longer the jog's), STOP,
//     or the brakes engaging -> PAUSED: nothing more is sent until the stick
//     returns to centre (or the samples stop);
//   - brakes engaged, measure mode or a pair zero mismatch -> refused (blocked);
//   - a jog does not start while another move is running.
// A refused target (outside the operable range / unreachable) is not an error:
// the jog tries each axis alone (slides along the edge), else holds at the last
// accepted point and warns (rate limited).
//
// Host-testable: everything outside this file comes in through Hooks.

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>

namespace stem {

// ---- tuning (first guesses: check on the bench) ---------------------------
inline constexpr float kSeatJogDeadband = 0.2f;       ///< stick fraction ignored around centre
inline constexpr float kSeatJogSpeedMmS = 15.0f;      ///< seat speed at full stick (each axis)
inline constexpr float kSeatJogLeadS = 0.3f;          ///< target lead while jogging (smoothness)
inline constexpr float kSeatJogMaxDtS = 0.1f;         ///< longest step integrated per tick
inline constexpr uint32_t kSeatJogTimeoutMs = 300;    ///< dead man: no sample for this long = release
inline constexpr uint32_t kSeatJogWarnPeriodMs = 2000; ///< rate limit for repeated warnings
inline constexpr float kSeatJogTargetSlackMm = 0.5f;  ///< controller target != jog's -> someone else moved

// ---- mapping (DECISION for Jon: which stick axis moves which seat axis) ----
// XYTwist: x + = stick right, y + = stick forward. Seat: x_rel + = forward,
// y_rel + = up (relative to the calibration reference, as MOVE_TO).
inline constexpr float kSeatJogXRelPerStickX = +1.0f; ///< stick right -> seat forward
inline constexpr float kSeatJogYRelPerStickY = +1.0f; ///< stick forward -> seat up
inline constexpr float kSeatJogXRelPerStickY = 0.0f;
inline constexpr float kSeatJogYRelPerStickX = 0.0f;

/// One stick axis after the deadband, rescaled so the edge of the deadband is 0
/// and full deflection is +-1.
inline float seat_jog_axis(float v) {
  if (!std::isfinite(v)) {
    return 0.0f;
  }
  v = std::clamp(v, -1.0f, 1.0f);
  const float a = std::fabs(v);
  if (a <= kSeatJogDeadband) {
    return 0.0f;
  }
  return std::copysign((a - kSeatJogDeadband) / (1.0f - kSeatJogDeadband), v);
}

class SeatJoystick {
public:
  struct Xy {
    float x{0.0f};
    float y{0.0f};
  };
  enum class MoveResult : uint8_t {
    Ok,
    Refused, ///< outside the operable range / unreachable: try another point
    Blocked, ///< brakes / measure mode / zero mismatch: stop jogging
    Failed,  ///< actuator / CAN failure: stop jogging
  };
  enum class State : uint8_t { Off, Idle, Jogging, Paused, Blocked };
  static const char *to_string(State s) {
    switch (s) {
    case State::Off:
      return "off";
    case State::Idle:
      return "idle (stick centred)";
    case State::Jogging:
      return "jogging";
    case State::Paused:
      return "paused (return the stick to centre)";
    case State::Blocked:
      return "blocked";
    }
    return "?";
  }

  struct Hooks {
    std::function<const char *()> blocked;     ///< nullptr = may move, else why not
    std::function<bool()> moving;              ///< a controller move is running
    std::function<std::optional<Xy>()> target; ///< the controller's target, if valid (cheap)
    std::function<std::optional<Xy>()> pose;   ///< measured pose (CAN reads: jog start only)
    std::function<uint32_t()> stop_count;      ///< bumps on every STOP / brakes engage
    std::function<MoveResult(float x_rel, float y_rel)> move;
    std::function<void(const char *)> warn;
  };

  explicit SeatJoystick(Hooks hooks) : h_(std::move(hooks)) {}

  void set_enabled(bool on) { enabled_.store(on); }
  bool enabled() const { return enabled_.load(); }
  State state() const { return state_.load(); }

  /// From the RTPS subscriber (any task).
  void on_sample(float x, float y, uint32_t now_ms) {
    std::lock_guard<std::mutex> lock(sample_mutex_);
    sample_x_ = x;
    sample_y_ = y;
    sample_ms_ = now_ms;
    have_sample_ = true;
  }

  /// From the motion task, every tick.
  void service(uint32_t now_ms) {
    float sx = 0.0f, sy = 0.0f;
    bool fresh = false;
    {
      std::lock_guard<std::mutex> lock(sample_mutex_);
      fresh = have_sample_ && (now_ms - sample_ms_) <= kSeatJogTimeoutMs;
      if (fresh) {
        sx = seat_jog_axis(sample_x_);
        sy = seat_jog_axis(sample_y_);
      }
    }
    const bool deflected = fresh && (sx != 0.0f || sy != 0.0f);

    if (!enabled_.load()) {
      finish();
      paused_ = false;
      state_.store(State::Off);
      return;
    }
    if (paused_) {
      if (deflected) {
        return; // stays Paused / Blocked until the stick is centred
      }
      paused_ = false;
    }
    if (jogging_ && interfered()) {
      return;
    }
    if (!deflected) {
      finish();
      state_.store(State::Idle);
      return;
    }
    if (const char *why = h_.blocked ? h_.blocked() : nullptr) {
      jogging_ = false; // the controller refuses anyway; nothing to settle
      pause(State::Blocked, why, now_ms);
      return;
    }
    if (!jogging_ && !start(now_ms)) {
      return;
    }

    const float dt =
        std::clamp(static_cast<float>(now_ms - last_ms_) * 0.001f, 0.0f, kSeatJogMaxDtS);
    last_ms_ = now_ms;
    const float vx = (kSeatJogXRelPerStickX * sx + kSeatJogXRelPerStickY * sy) * kSeatJogSpeedMmS;
    const float vy = (kSeatJogYRelPerStickX * sx + kSeatJogYRelPerStickY * sy) * kSeatJogSpeedMmS;
    const Xy dirs[3] = {{vx, vy}, {vx, 0.0f}, {0.0f, vy}};
    for (int d = 0; d < 3; ++d) {
      const Xy v = dirs[d];
      if ((v.x == 0.0f && v.y == 0.0f) || (d > 0 && (dirs[0].x == 0.0f || dirs[0].y == 0.0f))) {
        continue; // nothing to slide along when only one axis was asked for
      }
      const Xy next{point_.x + v.x * dt, point_.y + v.y * dt};
      const Xy ahead{next.x + v.x * kSeatJogLeadS, next.y + v.y * kSeatJogLeadS};
      for (const Xy &cmd : {ahead, next}) {
        const MoveResult r = h_.move(cmd.x, cmd.y);
        if (r == MoveResult::Ok) {
          own_ = true;
          point_ = next;
          last_cmd_ = cmd;
          state_.store(State::Jogging);
          return;
        }
        if (r != MoveResult::Refused) {
          jogging_ = false;
          pause(State::Blocked,
                r == MoveResult::Blocked ? "seat joystick: move refused (brakes / measure / zero)"
                                         : "seat joystick: move failed (actuator / CAN)",
                now_ms);
          return;
        }
      }
    }
    // every direction refused: hold at the last accepted point
    if (!same(last_cmd_, point_) && h_.move(point_.x, point_.y) == MoveResult::Ok) {
      last_cmd_ = point_;
    }
    state_.store(State::Jogging);
    warn("seat joystick: at the edge of the operable range, holding", now_ms);
  }

  /// The jog point (tests / status).
  Xy point() const { return point_; }

private:
  static bool same(const Xy &a, const Xy &b) {
    return std::hypot(a.x - b.x, a.y - b.y) <= kSeatJogTargetSlackMm;
  }

  bool start(uint32_t now_ms) {
    std::optional<Xy> from = h_.target ? h_.target() : std::nullopt;
    if (h_.moving && h_.moving()) {
      // Only the jog's own settle move may still be running (re-pressed quickly).
      const bool own = own_ && from && same(*from, last_cmd_) && h_.stop_count &&
                       h_.stop_count() == stop_seen_;
      if (!own) {
        pause(State::Paused, "seat joystick: another move is running; centre the stick and retry",
              now_ms);
        return false;
      }
      from = point_;
    }
    if (!from && h_.pose) {
      from = h_.pose();
    }
    if (!from) {
      pause(State::Blocked, "seat joystick: the seat pose is unknown (no target, no reading)",
            now_ms);
      return false;
    }
    point_ = *from;
    last_cmd_ = *from;
    stop_seen_ = h_.stop_count ? h_.stop_count() : 0;
    last_ms_ = now_ms - static_cast<uint32_t>(kSeatJogMaxDtS * 1000.0f); // first tick: one step
    jogging_ = true;
    return true;
  }

  /// A STOP / brakes, or a console / CLI move, since the jog's last command.
  bool interfered() {
    const bool stopped = h_.stop_count && h_.stop_count() != stop_seen_;
    const auto t = h_.target ? h_.target() : std::nullopt;
    if (!stopped && t && same(*t, last_cmd_)) {
      return false;
    }
    jogging_ = false; // the other source owns the seat now: send nothing
    own_ = false;
    pause(State::Paused,
          stopped ? "seat joystick: STOP / brakes; centre the stick to jog again"
                  : "seat joystick: another move took over; centre the stick to jog again",
          last_ms_);
    return true;
  }

  /// Release: settle on the jog point (drop the lead) once.
  void finish() {
    if (!jogging_) {
      return;
    }
    jogging_ = false;
    if (!same(last_cmd_, point_)) {
      if (h_.move(point_.x, point_.y) == MoveResult::Ok) {
        last_cmd_ = point_;
      }
    }
  }

  void pause(State s, const char *why, uint32_t now_ms) {
    paused_ = true;
    state_.store(s);
    warn(why, now_ms);
  }

  void warn(const char *why, uint32_t now_ms) {
    if (!h_.warn) {
      return;
    }
    if (why == last_warn_ && (now_ms - last_warn_ms_) < kSeatJogWarnPeriodMs) {
      return;
    }
    last_warn_ = why;
    last_warn_ms_ = now_ms;
    h_.warn(why);
  }

  Hooks h_;
  std::atomic<bool> enabled_{false}; // off at every boot
  std::atomic<State> state_{State::Off};

  std::mutex sample_mutex_;
  float sample_x_{0.0f}, sample_y_{0.0f};
  uint32_t sample_ms_{0};
  bool have_sample_{false};

  // motion-task only
  bool jogging_{false};
  bool paused_{false};
  bool own_{false}; ///< the controller's current target is the jog's own
  Xy point_{};
  Xy last_cmd_{};
  uint32_t stop_seen_{0};
  uint32_t last_ms_{0};
  const char *last_warn_{nullptr};
  uint32_t last_warn_ms_{0};
};

} // namespace stem

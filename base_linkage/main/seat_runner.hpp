#pragma once
// The joystick's seat moves (base_message.hpp Rev C, the ProtoBOB screen's seat page): the
// seat to a point of its 2D map, the swivel to an angle. Dead-man, as PoseRunner: the HMI
// resends SeatMoveCommand at least every 100 ms while the move runs (since 2026-12-04 the
// ProtoBOB screen starts it on a 1.5 s press and hold and then resends it by itself until this
// reports its end); 300 ms without one stops the move, STOP stops it now, a new seq is a new
// press. Driving does not block a seat move (JoystickLogic Rev L).
//
// The seat itself is behind Hooks (the chair build wires them to stem::StemSeat; the host test
// to a fake), so this file has no seat code and builds anywhere. Frames: the wire's, mm from
// the seat's CAD home (the STEM console's x_rel / y_rel), +x forward, +y up; the swivel in
// degrees, + = seat turned left (CCW from above). The hooks convert to the firmware's own.
//
// Thread use: command() from the RTPS task, tick() from the link's timer, status() from its
// publish timer. One mutex; hooks that move or stop the seat are called under it (they only
// start or stop a move and return), pose() is called without it (CAN reads).
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <mutex>
#include <optional>
#include <string>

#include "base_message.hpp"

namespace base {

class SeatRunner {
public:
  using Clock = std::chrono::steady_clock;
  static constexpr auto kKeepAlive = std::chrono::milliseconds(300); ///< hold-to-run
  static constexpr auto kPosePeriod = std::chrono::milliseconds(500); ///< seat pose reads (CAN load)
  static constexpr float kReachedMm = 6.0f;
  static constexpr float kReachedDeg = 2.0f;
  static constexpr float kMaxJogDeg = 2.0f; ///< SWIVEL_JOG: one press moves the seat no further

  struct Point {
    float x{0}, y{0};
  };
  struct Hooks {
    /// "" when a move may start now, else why not (brakes on, ...). Set by the link.
    std::function<std::string()> blocked;
    /// Start the seat toward (x, y) (wire frame). "" or why not (the seat's own refusal).
    std::function<std::string(Point)> start_point;
    /// Start the swivel toward `deg`. "" or why not.
    std::function<std::string(float)> start_swivel;
    /// Rev D, one shots: the swivel's zero = here; the swivel by `deg` from where it is (no zero
    /// needed). "" or why not.
    std::function<std::string()> zero_swivel;
    std::function<std::string(float)> jog_swivel;
    /// Stop the seat and the swivel now.
    std::function<void()> stop;
    /// A seat (5-bar) move / a swivel move is running.
    std::function<bool()> point_moving;
    std::function<bool()> swivel_moving;
    /// Where they are: nullopt = not known (no reading, no zero). pose() may read the CAN bus.
    std::function<std::optional<Point>()> pose;
    std::function<std::optional<float>()> swivel;
    /// Inside the seat's route region (operable_region.hpp kVisibility, wire frame).
    std::function<bool(Point)> point_ok;
  };

  explicit SeatRunner(Hooks hooks) : hooks_(std::move(hooks)) {}

  /// The `blocked` hook, set by whoever knows (JoystickLink: brakes, driving). Before any command.
  void set_blocked(std::function<std::string()> blocked) {
    std::lock_guard l(mutex_);
    hooks_.blocked = std::move(blocked);
  }

  /// One SeatMoveCommand. Returns a line for the log on a new press or a stop, else "".
  std::string command(const rammp::SeatMoveCommand &c) {
    std::lock_guard l(mutex_);
    const auto now = Clock::now();
    if (c.kind == rammp::SeatMoveKind::STOP) {
      if (move_ != rammp::BaseMoveState::MOVING)
        return "";
      stop_unlocked("released");
      return "SeatMoveCommand STOP: seat stopped (GO let go)";
    }
    if (c.kind == rammp::SeatMoveKind::SWIVEL_ZERO || c.kind == rammp::SeatMoveKind::SWIVEL_JOG) {
      // one shot per press: the HMI sends it a few times (best-effort link), the first one counts
      if (have_shot_ && c.seq == shot_seq_ && c.kind == shot_kind_)
        return "";
      have_shot_ = true;
      shot_seq_ = c.seq;
      shot_kind_ = c.kind;
      const bool zero = c.kind == rammp::SeatMoveKind::SWIVEL_ZERO;
      const float deg = c.swivel_ddeg / 10.0f;
      std::string why;
      if (move_ == rammp::BaseMoveState::MOVING)
        return std::string(zero ? "swivel zero" : "swivel jog") + " ignored: a seat move is running";
      why = hooks_.blocked ? hooks_.blocked() : std::string();
      if (why.empty() && !zero && (deg == 0.0f || std::fabs(deg) > kMaxJogDeg))
        why = "JOG TOO LARGE";
      if (why.empty())
        why = zero ? (hooks_.zero_swivel ? hooks_.zero_swivel() : "NO SEAT")
                   : (hooks_.jog_swivel ? hooks_.jog_swivel(deg) : "NO SEAT");
      kind_ = c.kind;
      have_seq_ = false; // a later POINT / SWIVEL is a new press whatever its seq
      reason_ = why;
      move_ = why.empty() ? rammp::BaseMoveState::IDLE : rammp::BaseMoveState::REFUSED;
      char what[48];
      if (zero)
        std::snprintf(what, sizeof(what), "swivel zero set here");
      else
        std::snprintf(what, sizeof(what), "swivel jog %+.1f deg", deg);
      return std::string("SeatMoveCommand ") + what + (why.empty() ? "" : " refused: " + why);
    }
    if (c.kind != rammp::SeatMoveKind::POINT && c.kind != rammp::SeatMoveKind::SWIVEL)
      return "";
    if (have_seq_ && c.seq == seq_ && c.kind == kind_ && move_ != rammp::BaseMoveState::IDLE) {
      last_ = now; // the same press, held
      return "";
    }
    // a new press: whatever was running stops first
    if (move_ == rammp::BaseMoveState::MOVING && hooks_.stop)
      hooks_.stop();
    have_seq_ = true;
    seq_ = c.seq;
    kind_ = c.kind;
    last_ = now;
    reason_.clear();
    const bool point = c.kind == rammp::SeatMoveKind::POINT;
    if (point)
      target_ = {static_cast<float>(c.x_mm), static_cast<float>(c.y_mm)};
    else
      target_deg_ = c.swivel_ddeg / 10.0f;
    std::string why = hooks_.blocked ? hooks_.blocked() : std::string();
    if (why.empty() && point && hooks_.point_ok && !hooks_.point_ok(target_))
      why = "OUTSIDE THE SEAT'S RANGE";
    if (why.empty() && !point && std::fabs(target_deg_) > 90.0f)
      why = "PAST THE SWIVEL LIMIT";
    if (why.empty()) {
      if (point)
        why = hooks_.start_point ? hooks_.start_point(target_) : "NO SEAT";
      else
        why = hooks_.start_swivel ? hooks_.start_swivel(target_deg_) : "NO SEAT";
    }
    char what[64];
    if (point)
      std::snprintf(what, sizeof(what), "seat to (%+d, %+d) mm", c.x_mm, c.y_mm);
    else
      std::snprintf(what, sizeof(what), "swivel to %.1f deg", target_deg_);
    if (!why.empty()) {
      move_ = rammp::BaseMoveState::REFUSED;
      reason_ = why;
      return std::string("SeatMoveCommand ") + what + " refused: " + why;
    }
    move_ = rammp::BaseMoveState::MOVING;
    start_ = pose_;
    start_deg_ = swivel_;
    started_at_ = now;
    return std::string("SeatMoveCommand ") + what + ": moving (resent while it runs)";
  }

  /// Stop a running move for a reason of the base's own (DISABLE, ENGAGE_BRAKES, ENABLE ...).
  /// Returns true if one was running.
  bool stop(const std::string &why) {
    std::lock_guard l(mutex_);
    if (move_ != rammp::BaseMoveState::MOVING)
      return false;
    stop_unlocked(why);
    return true;
  }

  /// Every ~100 ms: the keep-alive, and whether the move has ended. Returns a log line or "".
  std::string tick() {
    const auto now = Clock::now();
    // the pose: read without the lock (CAN), not too often -- but fresh when a seat move has
    // just ended, so "reached" is judged on where the seat is, not where it was
    bool read_pose = hooks_.pose && now - pose_read_at_ >= kPosePeriod;
    {
      std::lock_guard l(mutex_);
      if (move_ == rammp::BaseMoveState::MOVING && kind_ == rammp::SeatMoveKind::POINT &&
          now - started_at_ >= std::chrono::milliseconds(300) && hooks_.point_moving && !hooks_.point_moving())
        read_pose = hooks_.pose != nullptr;
    }
    if (read_pose) {
      pose_read_at_ = now;
      const auto p = hooks_.pose();
      std::lock_guard l(mutex_);
      pose_ = p;
    }
    std::lock_guard l(mutex_);
    if (hooks_.swivel)
      swivel_ = hooks_.swivel();
    if (move_ != rammp::BaseMoveState::MOVING)
      return "";
    if (now - last_ > kKeepAlive) {
      stop_unlocked("no command for 300 ms");
      return "seat move stopped: no command for 300 ms (released, or the link)";
    }
    // give the move a moment to show up as running before reading "not moving" as the end
    if (now - started_at_ < std::chrono::milliseconds(300))
      return "";
    const bool point = kind_ == rammp::SeatMoveKind::POINT;
    const bool running = point ? (hooks_.point_moving && hooks_.point_moving())
                               : (hooks_.swivel_moving && hooks_.swivel_moving());
    if (running)
      return "";
    bool there = true; // without a reading, the seat's own "done" is taken as reached
    if (point && pose_)
      there = std::hypot(pose_->x - target_.x, pose_->y - target_.y) <= kReachedMm;
    if (!point && swivel_)
      there = std::fabs(*swivel_ - target_deg_) <= kReachedDeg;
    move_ = there ? rammp::BaseMoveState::REACHED : rammp::BaseMoveState::STOPPED;
    if (!there)
      reason_ = "STOPPED SHORT (see the log)";
    return there ? (point ? "seat reached its target" : "swivel reached its target")
                 : (point ? "seat stopped short of its target" : "swivel stopped short of its target");
  }

  rammp::SeatMoveStatus status() {
    std::lock_guard l(mutex_);
    rammp::SeatMoveStatus s;
    s.flags = rammp::kSeatPresent;
    if (pose_) {
      s.flags |= rammp::kSeatPoseValid;
      s.x_mm = static_cast<int16_t>(std::lround(pose_->x));
      s.y_mm = static_cast<int16_t>(std::lround(pose_->y));
    }
    if (swivel_) {
      s.flags |= rammp::kSwivelValid;
      s.swivel_ddeg = static_cast<int16_t>(std::lround(*swivel_ * 10.0f));
    }
    s.kind = kind_;
    s.move = move_;
    s.target_x_mm = static_cast<int16_t>(std::lround(target_.x));
    s.target_y_mm = static_cast<int16_t>(std::lround(target_.y));
    s.target_swivel_ddeg = static_cast<int16_t>(std::lround(target_deg_ * 10.0f));
    s.progress_pct = progress_unlocked();
    s.seq = status_seq_++;
    if (move_ == rammp::BaseMoveState::REFUSED || move_ == rammp::BaseMoveState::STOPPED)
      s.reason = reason_;
    return s;
  }

  bool moving() const {
    std::lock_guard l(mutex_);
    return move_ == rammp::BaseMoveState::MOVING;
  }

private:
  void stop_unlocked(const std::string &why) {
    if (hooks_.stop)
      hooks_.stop();
    move_ = rammp::BaseMoveState::STOPPED;
    reason_ = why;
  }

  uint8_t progress_unlocked() const {
    if (move_ == rammp::BaseMoveState::REACHED)
      return 100;
    if (move_ != rammp::BaseMoveState::MOVING)
      return 0;
    double total = 0, left = 0;
    if (kind_ == rammp::SeatMoveKind::POINT) {
      if (!start_ || !pose_)
        return 0;
      total = std::hypot(target_.x - start_->x, target_.y - start_->y);
      left = std::hypot(target_.x - pose_->x, target_.y - pose_->y);
    } else {
      if (!start_deg_ || !swivel_)
        return 0;
      total = std::fabs(target_deg_ - *start_deg_);
      left = std::fabs(target_deg_ - *swivel_);
    }
    if (total < 1e-3)
      return 100;
    const double pct = 100.0 * (1.0 - left / total);
    return static_cast<uint8_t>(std::lround(pct < 0 ? 0 : pct > 99 ? 99 : pct));
  }

  Hooks hooks_;
  mutable std::mutex mutex_;
  bool have_seq_{false};
  bool have_shot_{false}; ///< the last one shot (SWIVEL_ZERO / SWIVEL_JOG) done
  uint8_t shot_seq_{0};
  rammp::SeatMoveKind shot_kind_{rammp::SeatMoveKind::STOP};
  uint8_t seq_{0};
  uint8_t status_seq_{0};
  rammp::SeatMoveKind kind_{rammp::SeatMoveKind::STOP};
  rammp::BaseMoveState move_{rammp::BaseMoveState::IDLE};
  std::string reason_;
  Point target_{};
  float target_deg_{0};
  std::optional<Point> pose_, start_;
  std::optional<float> swivel_, start_deg_;
  Clock::time_point last_{}, started_at_{}, pose_read_at_{};
};

} // namespace base

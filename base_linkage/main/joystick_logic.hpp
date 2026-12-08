#pragma once
// The joystick HMI's drive logic, without the network (Rev K): JoystickLink feeds it the HMI's
// messages from RTPS; the host test feeds it directly. See joystick_link.hpp for the behaviour.
// Rev K (2026-12-03, ProtoBOB, base_message.hpp Rev C): BaseCommand (release / engage the
// brakes), SeatMoveCommand (through a SeatRunner), BaseStatus.brakes, MibStatus "BRAKES ON".
// Rev L (2026-12-04, Jon): the seat may move while driving -- a seat move starts with drive on,
// and ENABLE no longer stops one (DISABLE, the brakes and anything else still do). The HMI has
// the switch (Skunk Works > Seat while driving) and keeps its seat page shut when it is off.
#include <chrono>
#include <cstdint>
#include <cmath>
#include <functional>
#include <mutex>
#include <string>

#include "messages.hpp" // rammp-rtps (main, eee8b44): XYTwist, DriveCommand, MibStatus
#include "base_message.hpp" // BasePoseCommand, BaseStatus: local copy until it is in rammp-rtps (see the file)

#include "drive_controller.hpp"
#include "pose_runner.hpp"
#include "seat_runner.hpp"


namespace base {

class JoystickLogic {
public:
  static constexpr auto kLinkLost = std::chrono::milliseconds(2000);
  static constexpr float kCentered = 0.05f; ///< |x|, |y|, |twist| below this = stick at rest
  static constexpr auto kReasonHold = std::chrono::seconds(10); ///< a refusal / stop reason stays this long

  /// `pose`: the preset-pose runner, or null (no pose requests: BaseStatus stays idle).
  /// `on_disable`: run when a DISABLE ends joystick driving that was enabled (the chair
  /// build stops the seat with it: one STOP stops everything). Not on a repeated DISABLE.
  explicit JoystickLogic(DriveController &drive, PoseRunner *pose = nullptr,
                         std::function<void()> on_disable = nullptr, SeatRunner *seat = nullptr)
      : drive_(drive), pose_(pose), seat_(seat), on_disable_(std::move(on_disable)) {}

  /// What a BaseCommand asks the link to do (the link does it: a release blocks for as long
  /// as every drive takes to switch on, so it runs on the link's own task, not the RTPS one).
  enum class BrakeAction : uint8_t { None, Release, Engage };

  /// One BaseCommand (each press is sent 3 times with one seq: acted on once). The answer
  /// says what the link must now do; `line` gets a line for the log ("" for a repeat).
  BrakeAction base_command(const rammp::BaseCommand &msg, std::string &line) {
    std::lock_guard l(mutex_);
    last_message_ = std::chrono::steady_clock::now();
    have_message_ = true;
    line.clear();
    if (have_brake_seq_ && msg.seq == brake_seq_)
      return BrakeAction::None; // the same press, again
    have_brake_seq_ = true;
    brake_seq_ = msg.seq;
    if (msg.action == rammp::BaseAction::ENGAGE_BRAKES) {
      // as a DISABLE, then the brakes: the link stops the pose, the seat and the drive
      enabled_ = false;
      line = "BaseCommand ENGAGE_BRAKES: stop everything, brakes on";
      return BrakeAction::Engage;
    }
    if (msg.action != rammp::BaseAction::RELEASE_BRAKES)
      return BrakeAction::None;
    if (!ready_) {
      set_error_unlocked("base not ready (CAN bus)");
      line = "BaseCommand RELEASE_BRAKES refused: " + error_;
      return BrakeAction::None;
    }
    if (drive_.allowed()) {
      line = "BaseCommand RELEASE_BRAKES: already off";
      return BrakeAction::None;
    }
    if (releasing_)
      return BrakeAction::None;
    releasing_ = true;
    line = "BaseCommand RELEASE_BRAKES: every drive switching on";
    return BrakeAction::Release;
  }
  /// The link's release finished (ok: every drive on, holding).
  void release_done(bool ok, const std::string &why) {
    std::lock_guard l(mutex_);
    releasing_ = false;
    if (!ok)
      set_error_unlocked("brake release failed: " + (why.empty() ? std::string("see the console log") : why));
  }
  /// The brakes went on (ENGAGE_BRAKES done by the link).
  void engaged() {
    std::lock_guard l(mutex_);
    releasing_ = false;
    enabled_ = false;
  }
  /// For the SeatRunner's hooks: why a seat move may not start now ("" = it may).
  std::string seat_blocked() {
    std::lock_guard l(mutex_);
    if (!ready_)
      return "BASE NOT READY";
    if (!drive_.allowed())
      return "BRAKES ON";
    return ""; // driving or not (Rev L)
  }

  void set_ready(bool ready) { std::lock_guard l(mutex_); ready_ = ready; }

  /// LOW / NORMAL / HIGH = 50 / 75 / 100 % of the caps.
  static double profile_scale(rammp::DriveProfile p) {
    switch (p) {
    case rammp::DriveProfile::LOW: return 0.5;
    case rammp::DriveProfile::HIGH: return 1.0;
    default: return 0.75;
    }
  }

  /// One XYTwist sample. Returns "" or what went wrong (for the log).
  std::string twist(const rammp::XYTwist &msg) {
    if (!std::isfinite(msg.x) || !std::isfinite(msg.y) || !std::isfinite(msg.twist))
      return "XYTwist with non-finite values rejected";
    // any stick deflection stops a preset-pose move (hold-to-run has a second dead-man here)
    if (pose_ && (std::fabs(msg.x) >= kCentered || std::fabs(msg.y) >= kCentered || std::fabs(msg.twist) >= kCentered))
      pose_->stop("stick moved");
    bool pass = false, centre = false;
    {
      std::lock_guard l(mutex_);
      last_message_ = std::chrono::steady_clock::now();
      have_message_ = true;
      if (enabled_) {
        if (need_center_ && std::fabs(msg.x) < kCentered && std::fabs(msg.y) < kCentered && std::fabs(msg.twist) < kCentered)
          need_center_ = false;
        pass = true;
        centre = need_center_;
      }
    }
    if (!pass)
      return ""; // the HMI streams the stick all the time: it drives only after its ENABLE
    const auto err = centre ? drive_.command(0, 0, 0, DriveController::Source::Joystick)
                            : drive_.command(msg.x, msg.y, msg.twist, DriveController::Source::Joystick);
    if (!err.empty()) {
      std::lock_guard l(mutex_);
      if (enabled_) {
        enabled_ = false; // stopped or switched off elsewhere: the HMI must ENABLE again
        set_error_unlocked(err);
        return "joystick drive ended: " + err;
      }
    }
    return "";
  }

  /// One DriveCommand. Returns a line for the log.
  std::string drive_command(const rammp::DriveCommand &msg) {
    {
      std::lock_guard l(mutex_);
      last_message_ = std::chrono::steady_clock::now();
      have_message_ = true;
      profile_ = msg.profile;
    }
    drive_.set_profile_scale(profile_scale(msg.profile));
    if (pose_) // DISABLE and every other request stop a preset-pose move first
      pose_->stop(msg.request == rammp::DriveRequest::DISABLE ? "DISABLE" : "drive requested");
    // and a seat move, except on ENABLE: the seat may move while driving (Rev L)
    if (seat_ && !(msg.request == rammp::DriveRequest::ENABLE && !msg.push_assist))
      seat_->stop(msg.request == rammp::DriveRequest::DISABLE ? "DISABLE" : "DRIVE REQUESTED");
    if (msg.request == rammp::DriveRequest::DISABLE) {
      drive_.stop("joystick DISABLE");
      bool was_enabled = false;
      {
        std::lock_guard l(mutex_);
        was_enabled = enabled_;
        enabled_ = false;
      }
      if (was_enabled && on_disable_)
        on_disable_(); // outside the lock
      return "DriveCommand DISABLE: stop (zero held)";
    }
    // this base drives only from the stick: autonomous / shared driving and push assist are
    // refused (and stop anything running), with the reason on the HMI
    const char *unsupported = msg.request == rammp::DriveRequest::AUTONOMOUS ? "autonomous driving"
                              : msg.request == rammp::DriveRequest::SHARED  ? "shared driving"
                              : msg.request != rammp::DriveRequest::ENABLE  ? "this drive request"
                              : msg.push_assist                             ? "push assist"
                                                                            : nullptr;
    if (unsupported) {
      drive_.stop("joystick request not available on this base");
      std::lock_guard l(mutex_);
      enabled_ = false;
      set_error_unlocked(std::string(unsupported) + " is not available on this base");
      return "DriveCommand refused: " + error_;
    }
    {
      std::lock_guard l(mutex_);
      if (!ready_) {
        set_error_unlocked("base not ready (CAN bus)");
        return "DriveCommand ENABLE refused: " + error_;
      }
    }
    const auto err = drive_.set_mode(std::nullopt, DriveController::Source::Joystick);
    std::lock_guard l(mutex_);
    if (!err.empty()) {
      enabled_ = false;
      set_error_unlocked(err);
      return "DriveCommand ENABLE refused: " + err;
    }
    enabled_ = true;
    need_center_ = true;
    error_.clear();
    return std::string("DriveCommand ENABLE: ") + drive::mode_name(drive_.mode());
  }

  /// The MibStatus to publish now. A refusal or a stop is not a fault: the state goes back to
  /// IDLE (the HMI shows "not granted" / "driving stopped" with our error_message as the reason)
  /// so the HMI may ask again. ERROR only while something stands in the way of any request (the
  /// brakes latched): the HMI does not ask while the MIB reports ERROR.
  rammp::MibStatus status() {
    const auto d = drive_.snapshot();
    const bool brakes = !drive_.allowed();
    rammp::MibStatus st;
    std::lock_guard l(mutex_);
    const auto now = std::chrono::steady_clock::now();
    if (enabled_ && d.state != DriveController::State::Driving) {
      enabled_ = false;
      set_error_unlocked(d.last_stop.empty() ? std::string("drive switched off") : d.last_stop);
    }
    if (!error_.empty() && now - error_time_ > kReasonHold)
      error_.clear(); // the reason has been on the HMI long enough
    st.active_profile = profile_;
    std::string reason = error_;
    if (!ready_) {
      st.system_state = rammp::MibSystemState::INITIALIZING;
    } else if (enabled_) {
      st.system_state = rammp::MibSystemState::ENABLED;
    } else if (brakes) {
      // ERROR while latched: the regular drive screen asks nothing; ProtoBOB's hold releases them
      st.system_state = rammp::MibSystemState::ERROR;
      if (reason.empty())
        reason = releasing_ ? "brakes releasing: every drive switching on"
                            : "brakes engaged: hold the stick forward (ProtoBOB) or Release brakes in the console";
    } else {
      st.system_state = rammp::MibSystemState::IDLE;
    }
    st.error_message = reason.empty() ? std::string("No error") : reason;
    st.error_footer = reason.empty() ? std::string() : std::string("Fix it, then enable driving again");
    st.status_text = enabled_ ? std::string(drive::mode_name(d.mode))
                     : brakes  ? std::string(releasing_ ? "RELEASING" : "BRAKES ON")
                               : std::string();
    st.seq = seq_++;
    st.speed = static_cast<float>(std::hypot(d.twist.vx, d.twist.vy));
    return st;
  }

  /// One BasePoseCommand (hold-to-run). Returns a line for the log on a new press, else "".
  std::string pose_command(const rammp::BasePoseCommand &msg) {
    {
      std::lock_guard l(mutex_);
      last_message_ = std::chrono::steady_clock::now();
      have_message_ = true;
    }
    if (!pose_)
      return "BasePoseCommand ignored: no pose runner";
    using T = PoseRunner::Target;
    std::optional<T> p;
    switch (msg.pose) {
    case rammp::BasePose::HOLONOMIC: p = T{T::Kind::Holo, 0}; break;
    case rammp::BasePose::FORWARD: p = T{T::Kind::Fwd, 0}; break;
    case rammp::BasePose::HOME: p = T{T::Kind::Height, static_cast<uint8_t>(poses::kHomeHeightIn)}; break;
    case rammp::BasePose::HEIGHT:
      if (msg.height_in < poses::kHomeHeightIn || msg.height_in > poses::kMaxHeightIn)
        return "BasePoseCommand HEIGHT " + std::to_string(msg.height_in) + " in ignored (3 .. 9)";
      p = T{T::Kind::Height, msg.height_in};
      break;
    default: break; // NONE (or unknown): stop now
    }
    // A drive mode left on after the joystick's DISABLE (stopped, zero held) locks the linkages
    // and the runner would refuse "drive mode is on": a pose press switches it off first. Not
    // while anything is driving (the console's driving stays the console's).
    bool off = false;
    if (p) {
      std::lock_guard l(mutex_);
      off = !enabled_ && drive_.mode() != drive::Mode::Off && drive_.state() != DriveController::State::Driving;
    }
    if (off)
      drive_.off("pose asked for (the drive was stopped)");
    pose_->request(p, msg.seq);
    return off ? "BasePoseCommand: the stopped drive mode switched off for the pose move" : "";
  }

  /// The BaseStatus to publish now.
  rammp::BaseStatus base_status() {
    rammp::BaseStatus st;
    {
      std::lock_guard l(mutex_);
      st.seq = base_seq_++;
      st.brakes = releasing_           ? rammp::BaseBrakes::RELEASING
                  : !drive_.allowed() ? rammp::BaseBrakes::ENGAGED
                                      : rammp::BaseBrakes::RELEASED;
    }
    using T = PoseRunner::Target;
    const auto wire = [](std::optional<T> p) {
      if (!p) return rammp::BasePose::NONE;
      switch (p->kind) {
      case T::Kind::Holo: return rammp::BasePose::HOLONOMIC;
      case T::Kind::Fwd: return rammp::BasePose::FORWARD;
      default: return p->inches == poses::kHomeHeightIn ? rammp::BasePose::HOME : rammp::BasePose::HEIGHT;
      }
    };
    const auto inches = [](std::optional<T> p) -> uint8_t { return p && p->kind == T::Kind::Height ? p->inches : 0; };
    const auto mode_of = [](const std::string &holo, const std::string &fwd) {
      return holo.empty() ? rammp::BaseDriveMode::HOLONOMIC
             : fwd.empty() ? rammp::BaseDriveMode::FORWARD
                           : rammp::BaseDriveMode::NONE;
    };
    if (!pose_) {
      st.drive_mode = mode_of(drive_.ready(drive::Mode::Holonomic), drive_.ready(drive::Mode::ForwardDrive));
      return st;
    }
    // one pose read (8 SDO reads on the CAN bus) for the whole status: it was three, every 200 ms,
    // and that load delayed the wheel commands while driving (Rev E)
    const auto live = pose_->live();
    const DriveController::LinkagePose lp{{live.sides[0], live.sides[1]}, live.moving};
    st.drive_mode = mode_of(DriveController::why_not(drive::Mode::Holonomic, lp),
                            DriveController::why_not(drive::Mode::ForwardDrive, lp));
    const auto s = pose_->status(live);
    st.pose = wire(s.at);
    st.target = wire(s.target);
    st.target_height_in = inches(s.target);
    st.height_in = s.height_in;
    st.allowed = s.allowed;
    st.progress_pct = s.progress_pct;
    st.reason = s.reason;
    st.move = static_cast<rammp::BaseMoveState>(s.move); // same numbers (PoseRunner::Move)
    return st;
  }

  /// 0 no link, 1 HMI heard (within 2 s), 2 HMI driving on the stick.
  uint8_t state() const {
    std::lock_guard l(mutex_);
    if (!have_message_ || std::chrono::steady_clock::now() - last_message_ > kLinkLost)
      return 0;
    return enabled_ && drive_.state() == DriveController::State::Driving ? 2 : 1;
  }

private:
  void set_error_unlocked(std::string e) { error_ = std::move(e); error_time_ = std::chrono::steady_clock::now(); }
  DriveController &drive_;
  PoseRunner *pose_{nullptr};
  SeatRunner *seat_{nullptr};
  std::function<void()> on_disable_;
  mutable std::mutex mutex_;
  bool ready_{false};
  bool enabled_{false};     ///< the HMI enabled driving and the controller took it
  bool need_center_{false}; ///< after ENABLE: the stick is ignored until it is centred once
  rammp::DriveProfile profile_{rammp::DriveProfile::NORMAL};
  std::string error_;       ///< last refusal / stop: error_message for kReasonHold (state IDLE)
  std::chrono::steady_clock::time_point error_time_{};
  std::chrono::steady_clock::time_point last_message_{};
  bool have_message_{false};
  uint8_t seq_{0};
  uint8_t base_seq_{0};
  bool releasing_{false};     ///< a RELEASE_BRAKES is running on the link's task
  bool have_brake_seq_{false};
  uint8_t brake_seq_{0};      ///< the last BaseCommand acted on
};

} // namespace base

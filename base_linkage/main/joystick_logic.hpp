#pragma once
// The joystick HMI's drive logic, without the network (Rev J): JoystickLink feeds it the HMI's
// messages from RTPS; the host test feeds it directly. See joystick_link.hpp for the behaviour.
#include <chrono>
#include <cstdint>
#include <cmath>
#include <mutex>
#include <string>

#include "messages.hpp" // rammp-rtps (main, eee8b44): XYTwist, DriveCommand, MibStatus

#include "drive_controller.hpp"


namespace base {

class JoystickLogic {
public:
  static constexpr auto kLinkLost = std::chrono::milliseconds(2000);
  static constexpr float kCentered = 0.05f; ///< |x|, |y|, |twist| below this = stick at rest
  static constexpr auto kReasonHold = std::chrono::seconds(10); ///< a refusal / stop reason stays this long

  explicit JoystickLogic(DriveController &drive) : drive_(drive) {}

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
    if (msg.request == rammp::DriveRequest::DISABLE) {
      drive_.stop("joystick DISABLE");
      std::lock_guard l(mutex_);
      enabled_ = false;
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
      st.system_state = rammp::MibSystemState::ERROR;
      reason = "brakes engaged: Release brakes in the console";
    } else {
      st.system_state = rammp::MibSystemState::IDLE;
    }
    st.error_message = reason.empty() ? std::string("No error") : reason;
    st.error_footer = reason.empty() ? std::string() : std::string("Fix it, then enable driving again");
    st.status_text = enabled_ ? std::string(drive::mode_name(d.mode)) : std::string();
    st.seq = seq_++;
    st.speed = static_cast<float>(std::hypot(d.twist.vx, d.twist.vy));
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
};

} // namespace base

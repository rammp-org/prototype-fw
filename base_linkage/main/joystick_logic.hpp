#pragma once
// The joystick HMI's drive logic, without the network (Rev J): JoystickLink feeds it the HMI's
// messages from RTPS; the host test feeds it directly. See joystick_link.hpp for the behaviour.
#include <chrono>
#include <cstdint>
#include <cmath>
#include <mutex>
#include <string>

#include "messages.hpp" // rammp-rtps: XYTwist, DriveCommand, MibStatus (plain C++ structs)

#include "drive_controller.hpp"

namespace base::wire {
/// MibStatus as the joystick HMIs in use decode it: rammp-rtps c7db102 (main up to eee8b44 has the
/// same layout). prototype-fw's rammp-rtps is on feat/pear-base-spec-rows (4426e4d), which adds
/// four PEAR linkage floats inside seatState and shifts every later field, so an HMI that is
/// not built from that branch drops every status sample ("NO MibStatus IN 2000 MS"). This board
/// publishes this layout on the same topic / type names instead. Field order = wire order: do
/// not reorder. Drop it once the HMI and this board share one rammp-rtps revision.
struct SeatStateV0 {
  float front_back_tilt{0.0f};
  float lateral_tilt{0.0f};
  float elevation{0.0f};
  float translation{0.0f};
};
struct MibStatusV0 {
  MIB::MibSystemState systemState{MIB::MibSystemState::INITIALIZING};
  MIB::DriveProfile activeProfile{MIB::DriveProfile::NORMAL};
  SeatStateV0 currentSeatState{};
  std::string error_message{"No error"};
  int64_t epoch_s{0};
  float speed{0.0f};
  int16_t utc_offset_min{0};
  uint8_t seq{0};
  std::string status_text{};
  std::string error_footer{};
};
} // namespace base::wire

namespace base {

class JoystickLogic {
public:
  static constexpr auto kLinkLost = std::chrono::milliseconds(2000);
  static constexpr float kCentered = 0.05f; ///< |x|, |y|, |twist| below this = stick at rest

  explicit JoystickLogic(DriveController &drive) : drive_(drive) {}

  void set_ready(bool ready) { std::lock_guard l(mutex_); ready_ = ready; }

  /// LOW / NORMAL / HIGH = 50 / 75 / 100 % of the caps.
  static double profile_scale(MIB::DriveProfile p) {
    switch (p) {
    case MIB::DriveProfile::LOW: return 0.5;
    case MIB::DriveProfile::HIGH: return 1.0;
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
        error_ = err;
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
    if (msg.request != rammp::DriveRequest::ENABLE) {
      drive_.stop("joystick DISABLE");
      std::lock_guard l(mutex_);
      enabled_ = false;
      return "DriveCommand DISABLE: stop (zero held)";
    }
    {
      std::lock_guard l(mutex_);
      if (!ready_) {
        error_ = "base not ready (CAN bus)";
        return "DriveCommand ENABLE refused: " + error_;
      }
    }
    const auto err = drive_.set_mode(std::nullopt, DriveController::Source::Joystick);
    std::lock_guard l(mutex_);
    if (!err.empty()) {
      enabled_ = false;
      error_ = err;
      return "DriveCommand ENABLE refused: " + err;
    }
    enabled_ = true;
    need_center_ = true;
    error_.clear();
    return std::string("DriveCommand ENABLE: ") + drive::mode_name(drive_.mode());
  }

  /// The MibStatus to publish now.
  wire::MibStatusV0 status() {
    const auto d = drive_.snapshot();
    wire::MibStatusV0 st;
    std::lock_guard l(mutex_);
    if (enabled_ && d.state != DriveController::State::Driving) {
      enabled_ = false;
      error_ = d.last_stop.empty() ? std::string("drive switched off") : d.last_stop;
    }
    st.activeProfile = profile_;
    if (!ready_)
      st.systemState = MIB::MibSystemState::INITIALIZING;
    else if (enabled_)
      st.systemState = MIB::MibSystemState::ENABLED;
    else if (!error_.empty())
      st.systemState = MIB::MibSystemState::ERROR;
    else
      st.systemState = MIB::MibSystemState::IDLE;
    st.error_message = error_.empty() ? std::string("No error") : error_;
    st.error_footer = error_.empty() ? std::string() : std::string("Fix it, then enable driving again");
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
  DriveController &drive_;
  mutable std::mutex mutex_;
  bool ready_{false};
  bool enabled_{false};     ///< the HMI enabled driving and the controller took it
  bool need_center_{false}; ///< after ENABLE: the stick is ignored until it is centred once
  MIB::DriveProfile profile_{MIB::DriveProfile::NORMAL};
  std::string error_;       ///< last refusal / stop, shown as ERROR until the next ENABLE
  std::chrono::steady_clock::time_point last_message_{};
  bool have_message_{false};
  uint8_t seq_{0};
};

} // namespace base

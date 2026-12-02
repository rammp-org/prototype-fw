#pragma once
// Driving the base: one controller for the console's drive pad and the joystick HMI (Rev J).
//
// - A mode (holonomic / forward drive) can only be switched on when the linkages are really in
//   that pose and nothing moves (ready()): holonomic = the four corners level on the ground and both
//   middle wheels lifted; forward drive = rear corners and both middles level on the ground, the
//   middle axles concentric, front corners lifted. Auto picks whichever pose the robot is in.
// - While a mode is on the linkages are locked (every linkage command is refused), bench wheel
//   spins are refused, and the wheels the mode does not power are switched off (shaft free).
// - Commands are joystick-shaped (x + = right, y + = forward, twist + = clockwise, -1..1) and are
//   scaled to the mode's speed caps (x profile). No command for kHoldTimeout: zero speed. None
//   for kLostTimeout: STOPPED (zero held, wheels powered) until a mode is set again. STOP: the same.
// - Every tick the pose is checked again; leaving it (a linkage moved, a reading lost) STOPs.
//
// No ESP-IDF: the wheels, the linkage pose and the lock are hooks, so the sim test drives it.
#include <array>
#include <chrono>
#include <functional>
#include <mutex>
#include <optional>
#include <string>

#include "base_geometry.hpp"
#include "drive_kinematics.hpp"

namespace base {

class DriveController {
public:
  enum class State : uint8_t { Off = 0, Driving = 1, Stopped = 2 };
  enum class Source : uint8_t { None = 0, Console = 1, Joystick = 2 };

  /// What the controller needs to see of the linkages.
  struct LinkagePose {
    std::array<std::optional<SidePose>, 2> sides; ///< left, right; nullopt = not known
    bool moving{false};                           ///< any linkage motor moving / settling
  };
  struct Caps {
    double v_mps, w_deg_s;
  };
  struct Config {
    std::function<LinkagePose()> pose;
    /// Wheel set-points (rpm, + = forward) for the powered wheels; nullopt = switch that drive off.
    /// Returns an error message, empty = ok.
    std::function<std::string(const std::array<std::optional<float>, drive::kWheels> &)> wheels;
    std::function<void(bool)> lock_linkages;
    std::function<bool()> allowed; ///< false while the brakes are latched
    double max_wheel_rpm{40.0};
  };

  /// Speed caps (first-test values agreed 2026-12-01). The joystick's profile takes a fraction.
  static constexpr Caps kHoloCaps{0.15, 15.0};
  static constexpr Caps kFwdCaps{0.25, 20.0};
  static constexpr std::chrono::milliseconds kHoldTimeout{500};
  static constexpr std::chrono::milliseconds kLostTimeout{2000};
  /// Pose tolerances.
  static constexpr double kLevelTolMm = 6.0;     ///< wheels on the ground: bottoms within this
  static constexpr double kLiftedMinMm = 10.0;   ///< a lifted wheel: at least this above the ground plane
  static constexpr double kCornerSRangeDeg = 20; ///< driving corners within +-this of the CAD pose
  static constexpr double kConcentricMm = 5.0;   ///< forward drive: middle axles fore/aft difference

  explicit DriveController(Config config) : config_(std::move(config)) {}

  /// Why a mode cannot be switched on now ("" = ready).
  std::string ready(drive::Mode m) const { return why_not(m, config_.pose()); }
  /// Switch a mode on (or Off). Auto (nullopt): the mode whose pose the robot is in.
  /// Returns "" or the reason it was refused.
  std::string set_mode(std::optional<drive::Mode> mode, Source source);
  /// A joystick-shaped command (fractions of the caps). Refused unless Driving.
  std::string command(double x, double y, double twist, Source source);
  /// Zero and hold (STOPPED). Safe from any context.
  void stop(const char *why);
  /// Every wheel off (shaft free) and the mode off, the reason kept for snapshot().last_stop.
  void off(const char *why);
  /// Fraction of the caps (joystick profile LOW / NORMAL / HIGH).
  void set_profile_scale(double s);
  /// Call at ~20 Hz: timeouts, pose re-check, wheel set-points.
  void tick();

  struct Snapshot {
    drive::Mode mode{drive::Mode::Off};
    State state{State::Off};
    Source source{Source::None};
    std::string holo_why, fwd_why, last_stop;
    drive::Twist twist{}; ///< commanded now (after caps), m/s, m/s, rad/s
    double scale{1.0};    ///< wheel cap scaling of the last command
    Caps caps{0, 0};      ///< of the mode, times the profile
    std::array<float, drive::kWheels> rpm{};
  };
  Snapshot snapshot() const;
  drive::Mode mode() const { std::lock_guard l(mutex_); return mode_; }
  State state() const { std::lock_guard l(mutex_); return state_; }
  /// false while the brakes are latched (no mode can be switched on)
  bool allowed() const { return !config_.allowed || config_.allowed(); }

  static std::string why_not(drive::Mode m, const LinkagePose &p);

private:
  void apply_unlocked(bool zero);
  void off_unlocked(const std::string &why);
  Config config_;
  mutable std::mutex mutex_;
  drive::Mode mode_{drive::Mode::Off};
  State state_{State::Off};
  Source source_{Source::None};
  double profile_{1.0};
  double x_{0}, y_{0}, twist_{0};
  drive::Twist last_twist_{};
  double last_scale_{1.0};
  std::array<float, drive::kWheels> last_rpm_{};
  std::chrono::steady_clock::time_point last_cmd_{};
  std::string last_stop_;
};

} // namespace base

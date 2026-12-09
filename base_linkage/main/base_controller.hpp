#pragma once

// The one place that turns linkage commands into motor commands for the 6 wheel
// linkages (4 corner 4-bars, 2 middle 5-bars, 8 Eyou PHU-25H-110 actuators).
// Shared by the console CLI and the USB module, so both see the same limits,
// calibration and state. Every public method is serialized by an internal mutex.
//
// Safety model (README.md, "Safety"):
//   - the torque limit (0x6072) is written before any drive is enabled;
//   - every command is checked against the WHOLE side it touches (front corner,
//     middle, rear corner: travel, 5-bar rules, the middle collision grid and the
//     corner-drive-link-to-5-bar clearance) and REFUSED, never clamped;
//   - a corner whose direction is not confirmed only accepts the small
//     direction-test jog, and only if BOTH possible directions stay allowed;
//   - a watchdog follows every move: overshoot, wrong way, fault, timeout or a
//     side leaving its allowed region -> STOP;
//   - STOP halts the drives and holds (a hanging wheel does not drop); a drive
//     that does not confirm the halt is disabled.

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <span>
#include <string>

#include "base_calibration.hpp"
#include "base_component.hpp"
#include "can_bus.hpp"
#include "eyou_motor.hpp"

namespace base {

struct MotorTelemetry {
  uint8_t node{0};
  bool ok{false};            ///< the status poll was answered
  uint16_t statusword{0};
  uint16_t error_code{0};
  float raw_deg{NAN};        ///< absolute output angle (0x6064), no software zero
  float model_deg{NAN};      ///< corner s or middle crank angle; NaN = not calibrated
  int16_t torque_permille{0}; ///< 0x6077
  float velocity_deg_s{0};   ///< 0x606C
  bool sensor_ok{false};
  float sensor_torque_nm{0}; ///< output torque sensor (0x27BD, -F joints)
  bool moving{false};        ///< a watched move is in progress on this motor
};

struct SideTelemetry {
  bool pose_valid{false}; ///< every motor of the side is calibrated and answered
  SidePose pose{};
  float front_gap_mm{NAN}, rear_gap_mm{NAN}; ///< estimated corner-to-5-bar clearance, worst within the corner grace
  bool allowed{false};    ///< check_side passed
  std::string reason;     ///< why not, when !allowed
};

/// The CAN controller as CanBus::get_status() reports it (as in STEM_V3): tells a wiring /
/// bitrate problem apart from motors that are simply off.
struct CanTelemetry {
  bool started{false};
  bool bus_off{false};
  const char *state{"not started"};
  uint16_t tec{0}, rec{0};
  uint32_t bus_errors{0}, bus_off_count{0};
  uint32_t signal_errors{0}; ///< stuff + form + bit errors: termination, ground, bitrate
  uint32_t ack_errors{0};    ///< frames nobody acknowledged: bus open / every node off
};

struct State {
  bool can_ok{false};
  bool brakes_engaged{false}; ///< brakes latched: boot / Engage brakes, until Release brakes
  bool motors_ok{false};
  bool any_moving{false};
  std::array<MotorTelemetry, kMotorCount> motors{};
  std::array<SideTelemetry, kSideCount> sides{};
  CanTelemetry can{};
};

class BaseController : public espp::BaseComponent {
public:
  enum class Result : uint8_t {
    Ok,
    InvalidArgument,
    OutOfLimits,     ///< the check_side rules refused it
    NotCalibrated,   ///< corner direction not confirmed / middle zero missing
    StepTooLarge,    ///< unused since 2026-12-01 (kept so result codes stay the same)
    Busy,            ///< a watched move is still running on that motor
    ActuatorFailed,
    BrakesEngaged,   ///< brakes engaged (boot / Engage brakes): Release brakes first
  };
  static const char *to_string(Result result);

  /// One command moves any motor at most this far (keeps a 5-bar's two cranks,
  /// which move at the same speed, close to the straight path between poses).
  static constexpr double kMaxStepDeg = 0.0;      ///< 0 = no per-command step limit (removed 2026-12-01)
  static constexpr double kMinSpeedScale = 0.05;   ///< slowest 5-bar crank: 5% of the profile speed
  static constexpr double kOverspeedFactor = 1.5;     ///< STOP when a move runs faster than 1.5x its profile
  static constexpr double kOverspeedMarginDegS = 3.0; ///< ... plus 3 deg/s (noise between ticks)
  /// Lag guard (after STEM_V3's level guard): every moving motor is compared with its own
  /// trapezoid plan; more than kLagBaseDeg + kLagPerDegS x speed behind for two ticks = STOP.
  /// Linkages started together arrive together, so one that stalls (torque limit, a jam)
  /// stops them all before the chassis twists.
  static constexpr double kLevelStartTolMm = 3.0;     ///< wheels must start this close to one plane
  static constexpr double kLevelSpreadMarginMm = 8.0; ///< STOP past the predicted spread plus this
  static constexpr double kLagBaseDeg = 3.0;
  static constexpr double kLagPerDegS = 0.25;
  /// Direction-test jog limit (raw output degrees).
  static constexpr double kMaxJogDeg = 3.0;

  struct Config {
    std::span<EyouMotor, kMotorCount> motors; ///< in kMotors order
    bool can_ok{false};
    CanBus *can_bus{nullptr};
    std::array<int8_t, kMotorCount> corner_sign{}; ///< menuconfig defaults, see Kconfig.projbuild
    /// Corner directions saved on the board (set from the console / CLI after the jog
    /// test); a saved value overrides the menuconfig default. Empty = not available.
    std::function<std::optional<int8_t>(uint8_t node)> load_sign{};
    std::function<bool(uint8_t node, int8_t sign)> save_sign{};
    /// Corner references set on the bench (raw deg at s = kCornerSRef), same storage.
    std::function<std::optional<double>(uint8_t node)> load_ref{};
    std::function<bool(uint8_t node, double raw_ref_deg)> save_ref{};
    uint16_t boot_torque_permille{187};
    uint16_t max_torque_permille{300};
    EyouMotor::ProfilePositionConfig profile{10.0f, 20.0f, 20.0f};
    /// Highest move speed the console / CLI may set (deg/s at the output); the boot speed is
    /// profile.velocity_degrees_per_second.
    float max_speed_deg_s{30.0f};
    espp::Logger::Verbosity log_level{espp::Logger::Verbosity::INFO};
  };

  explicit BaseController(const Config &config);

  /// Boot: read the middle zeros from NVS, put every drive in profile position
  /// WITHOUT enabling it, write + verify the boot torque limit.
  bool initialize();

  /// Live readings of every motor and the derived side poses / checks.
  State snapshot();

  Result jog(uint8_t node, float raw_deg, std::string &why);
  /// Corner index 0 FL, 1 FR, 2 RL, 3 RR; s = slider (deg from CAD, + = wheel up).
  /// speed_scale (0..1] slows the move so several linkages started together arrive together
  Result move_corner(uint8_t corner_index, float s, std::string &why, float speed_scale = 1.0f);
  /// The same move at its own speed (deg/s, up to kFreeCornerMaxDegS; acceleration scales with it),
  /// for a corner whose wheel is OFF the floor and carries nothing (the chair wave). The caller
  /// answers for that; every limit check and the watchdog are the same. A STOP brakes it at least
  /// as hard as its own profile.
  Result move_corner_free(uint8_t corner_index, float s, float deg_s, std::string &why);
  static constexpr float kFreeCornerMaxDegS = 80.0f;
  Result move_mid(Side side, float a1, float a2, std::string &why, float speed_scale = 1.0f);
  /// Several linkages started together (pose runner, 2026-12-02): every target is applied to
  /// its side FIRST and the whole side is checked with check_command (as move_corner / move_mid
  /// each do for one), then every move starts. One command alone may be refused where the group
  /// is allowed: the middle at its goal with its corners not yet moved is a pose the group never
  /// passes through. The caller checks the straight line between (pose_planner path_problem);
  /// the watchdog follows every move as usual. All or nothing: refused = nothing started.
  struct GroupMove {
    std::array<std::optional<float>, 4> corner_s{};                 ///< FL, FR, RL, RR
    std::array<float, 4> corner_scale{1, 1, 1, 1};
    std::array<std::optional<std::array<float, 2>>, 2> mid{};      ///< left, right: a1, a2
    std::array<float, 2> mid_scale{1, 1};
    float boost{1.0f}; ///< >= 1: the whole group this much faster than the speed setting (to kBoostMaxDegS)
  };
  static constexpr float kBoostMaxDegS = 30.0f; ///< loaded linkages: a boosted group no faster than this
  Result move_group(const GroupMove &g, std::string &why);
  /// Check a whole side without moving (console preview / CLI).
  Result check(Side side, const SidePose &pose, std::string &why) const;

  bool stop();          ///< halt + hold every enabled drive (disable those that do not confirm)
  bool disable_all();   ///< every drive off (shafts free / brakes)
  /// STOP, then every drive off at once: the actuator brakes engage and hold every
  /// linkage with no power. The safe state to leave the base in.
  bool engage_brakes();
  /// Move speed for every following move / jog (deg/s at the output, (0, max]); the
  /// acceleration scales with it. Refused above Config::max_speed_deg_s (OutOfLimits).
  Result set_speed(float deg_s);
  /// Level move: all six wheels from a level pose (within kLevelStartTolMm) to the level
  /// y = bottom_y (CAD frame, mm). The middle axles keep their fore/aft position, so they go
  /// straight up / down (hx_left / hx_right are ignored, kept for the protocol). One smooth profile move per motor, armed first and then
  /// started back to back with speeds scaled so all arrive together; plane ~speed_mm_s, the longest
  /// motor no faster than the speed setting. Watchdog: the per-motor lag / overspeed guards, plus a
  /// STOP if the wheels spread more than the predicted spread + kLevelSpreadMarginMm.
  Result move_level(float bottom_y, float speed_mm_s, float hx_left, float hx_right, std::string &why);
  bool level_running() const { return level_.has_value(); }
  float speed() const { return speed_deg_s_; }
  bool brakes_latched() const { return brakes_latched_.load(); }
  /// While driving (DriveController) every linkage command is refused (Busy).
  void set_drive_lock(bool on) { drive_lock_ = on; }
  bool drive_locked() const { return drive_lock_.load(); }
  /// The two sides' poses (nullopt = not known) and whether a linkage moves: for the drive modes.
  struct DrivePose {
    std::array<std::optional<SidePose>, kSideCount> sides{};
    bool moving{false};
  };
  DrivePose drive_pose();
  float max_speed() const { return config_.max_speed_deg_s; }
  /// Every drive on, holding where it is (profile position, target = actual), under the
  /// confirmed torque limit; each one watched for drift. All or nothing: if any motor
  /// fails, the brakes are engaged again on every motor.
  bool release_brakes();
  /// The same in halves, so the chair (main.cpp) can switch the base's and the seat's drives
  /// in the same instant (EyouMotor::disable_together / enable_together over both):
  /// engage_prepare: latch the brakes, STOP (to rest, holding); then every drive off; then
  /// engage_done(all drives confirmed off). release_prepare: every motor's position and torque
  /// limit checked, the brakes stay latched (false: do not switch on); then every drive on;
  /// then release_done(all on) - false latches the brakes (the caller switched them off again).
  bool engage_prepare();
  void engage_done(bool ok);
  bool release_prepare();
  void release_done(bool ok);
  /// Every motor, for the group switching above (kMotors order).
  std::array<EyouMotor *, kMotorCount> motor_ptrs() const;
  bool disable(uint8_t node);
  /// One motor on, holding where it is, under the confirmed torque limit (a fault is reset on
  /// the way); the others are left as they are (2026-12-08: to get a stuck pose out one motor at
  /// a time - a motor in a fault no longer blocks the rest). Pose moves still need every brake
  /// released (release_brakes); jogs need only the jogged motor on. disable(node) = its brake on.
  Result release_motor(uint8_t node, std::string &why);
  bool reset_fault();

  /// Record a corner's direction (+1 / -1, 0 = clear) from the jog test and save it on
  /// the board. Refused while that corner moves.
  Result set_corner_sign(uint8_t node, int8_t sign, std::string &why);

  /// "This corner is now at slider s_here": re-reference it from its current reading
  /// and save that on the board. Needs its direction. Refused while it moves.
  Result set_corner_reference(uint8_t node, float s_here, std::string &why);

  Result set_torque_limit(uint16_t permille);
  uint16_t torque_limit() const { return torque_limit_.load(); }
  uint16_t torque_ceiling() const { return config_.max_torque_permille; }
  uint32_t rated_torque_mnm() const { return rated_torque_mnm_.load(); }
  const Calibration &calibration() const { return cal_; }

  /// Called every ~50 ms by the watchdog task.
  void watchdog_tick();
  /// Called by the watchdog task too: while the torque limit is not confirmed (motors
  /// unpowered at boot), probe one motor every 2 s; once all 8 answer, finish the
  /// setup with the boot torque limit by itself. Returns true when it completed it.
  bool auto_setup_tick();

private:
  struct Watch {
    bool active{false};  ///< a move is in progress
    bool holding{false}; ///< arrived; the drive holds target_raw
    double start_raw{0}, target_raw{0};
    std::chrono::steady_clock::time_point deadline{};
    double speed_limit{0};   ///< deg/s: faster than this = overspeed
    std::chrono::steady_clock::time_point t0{}; ///< when the move was handed to the drive
    double v{0}, a{0};       ///< the move's profile speed / acceleration (deg/s, deg/s^2)
    double max_lag{0};       ///< worst lag behind the plan seen (deg), logged on arrival
    int lagging{0};          ///< consecutive ticks over the lag limit
    double last_raw{0};
    std::chrono::steady_clock::time_point last_t{};
    int over{0};             ///< consecutive overspeed ticks
  };

  std::optional<double> read_raw(size_t i);
  std::optional<SidePose> side_pose_from(Side side, const std::array<std::optional<double>, kMotorCount> &model) const;
  std::array<std::optional<double>, kMotorCount> read_models();
  bool prepare_to_move(size_t i);
  /// prepare_to_move's checks without the enable: the torque limit confirmed on the drive.
  bool torque_ready(size_t i);
  std::array<double, kMotorCount> release_raw_{}; ///< release_prepare's positions (hold points)
  bool start_move(size_t i, double target_raw, double current_raw, double speed_scale = 1.0,
                  bool single_motor = false);
  bool stop_unlocked(const char *why);
  static size_t corner_motor(uint8_t corner_index);

  Config config_;
  Calibration cal_{};
  std::array<Watch, kMotorCount> watch_{};
  /// Corner recovery bounds (Rev N): a corner read outside its travel may sit up to its own
  /// reading + kRecoverMarginDeg; the bound only tightens as it comes back, and resets to the
  /// travel once it is inside. Updated by read_models(); used by side_pose_from().
  static constexpr double kRecoverMarginDeg = 0.5;
  std::array<double, kMotorCount> recover_lo_{}, recover_hi_{};
  std::array<bool, kMotorCount> recovering_lo_{}, recovering_hi_{};
  std::array<bool, kMotorCount> configured_{}; ///< profile set up since boot
  std::array<double, kMotorCount> profile_scale_{1, 1, 1, 1, 1, 1, 1, 1}; ///< speed scale last written (-1 unknown)
  /// Brakes latched on: set at boot and by engage_brakes() (or a failed release), cleared only by
  /// release_brakes(). While set, no move / jog is accepted, so nothing moves with the brakes "on".
  std::atomic<bool> brakes_latched_{true};
  std::atomic<bool> drive_lock_{false};
  float speed_deg_s_{NAN}; ///< current move speed (set at construction from the profile)
  bool verify_profile(size_t i, double speed_scale);
  Result move_corner_unlocked(uint8_t corner_index, float s, std::string &why, float speed_scale);
  /// A running level move (see move_level()).
  struct LevelGuard {
    double allowed{0}; ///< spread (mm) that STOPs it
    double worst{0};
    double h1{0};
  };
  std::optional<LevelGuard> level_;
  /// every motor's model target with all wheel bottoms at h, the middle axles at hx
  std::optional<std::array<double, kMotorCount>> level_models(double h, std::array<double, 2> hx) const;
  void level_check(const std::array<std::optional<double>, kMotorCount> &model);
  std::chrono::steady_clock::time_point next_probe_{};
  bool waiting_logged_{false};
  std::atomic<uint16_t> torque_limit_{0};
  std::atomic<uint32_t> rated_torque_mnm_{0};
  mutable std::recursive_mutex mutex_;
};

} // namespace base

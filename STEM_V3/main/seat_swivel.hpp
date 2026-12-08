#pragma once

// Seat swivel: the MyActuator RMD X6-40 (CAN id 6) that turns the seat on the
// lazy-Susan ring gear. Replaces the old raw MotorActuator use in main.cpp
// (velocity jogs with no limits, no STOP, units unchecked). Everything moves
// as absolute position commands (0xA4) so a board that dies mid-move leaves the
// seat at a set-point instead of spinning.
//
// Before anything moves, three things must be known (each one is a console
// button or a CLI command, see the README):
//   1. the protocol (V2 / V3: they differ by 36x in units). Detected at boot,
//      confirmed once by a person, the confirmation saved in NVS;
//   2. the direction (+ = seat turns left, CCW from above). Jog test, saved;
//   3. the zero (seat facing forward). The motor's multi-turn angle does not
//      survive its own power cycle, so the zero is confirmed EVERY boot: either
//      "set zero here" (seat faces forward now) or "keep saved zero" after
//      checking the 3D view matches the real seat.
// Small relative jogs (<= kMaxUnzeroedJogDeg) only need 1., for the direction
// test and to bring the seat round to forward before zeroing.
//
// Guards (service(), every motion tick, ~120 ms): seat outside the limits by
// more than kLimitSlackDeg, a move not following its plan, a move not arriving,
// a holding seat drifting, a jump in the reading (the motor rebooted: zero
// lost), or the motor not answering -> stop and latch a fault (cleared by
// clear_fault(); a lost zero needs a new zero).
//
// Thread-safe: every public method takes the internal mutex.

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>

#include "base_component.hpp"
#include "motor_actuator.hpp" // MotorCanBus, MotorPacket
#include "swivel_math.hpp"

namespace stem {

class SeatSwivel : public espp::BaseComponent {
public:
  struct Config {
    MotorCanBus &bus;
    uint8_t motor_id{6};
    float min_deg{-90.0f}; ///< seat angle limits (the v3.1 viewer's swS range)
    float max_deg{90.0f};
    float default_speed_dps{20.0f}; ///< seat deg/s when a command passes 0 (2x since 2026-12-04, was 10)
    float max_speed_dps{30.0f};     ///< requested speeds are clamped to this
    /// Optional: asked before every motion command; return false (and a reason)
    /// to refuse it. main wires it to the linkage state (brakes engaged,
    /// measure mode), so the swivel cannot move while the linkage is locked out.
    std::function<bool(std::string &reason)> motion_allowed{nullptr};
    espp::Logger::Verbosity log_level{espp::Logger::Verbosity::INFO};
  };

  enum class Result : uint8_t {
    Ok,
    NoMotor,             ///< never answered / not answering
    ProtocolUnconfirmed, ///< V2 / V3 not confirmed (or detection disagrees with it)
    NoDirection,         ///< direction test not done
    NoZero,              ///< zero not confirmed this boot
    OutOfLimits,
    Refused,             ///< motion_allowed() said no (brakes engaged, measuring, ...)
    Fault,               ///< a guard tripped: clear_fault() first
    CommFailed,
    InvalidArgument,
  };
  static const char *to_string(Result result);

  /// Guard / fault codes reported in telemetry.
  enum class FaultCode : uint8_t {
    None = 0,
    OutOfLimits = 1,
    NotFollowing = 2,
    NotArriving = 3,
    Drift = 4,
    Jump = 5,  ///< reading jumped: motor rebooted or slipped, zero lost
    NoReply = 6,
  };

  struct Snapshot {
    bool answered{false};       ///< the last poll got a reply
    bool probed{false};         ///< the boot probe got any reply at all
    swivel::Protocol detected{swivel::Protocol::Unknown};
    swivel::Protocol confirmed{swivel::Protocol::Unknown}; ///< saved in NVS
    std::array<char, 8> model{};  ///< 0xB5 (V3 only)
    uint32_t firmware_date{0};    ///< 0xB2 (V3 only), YYYYMMDD
    int8_t direction{0};          ///< +1 / -1 / 0 unknown
    bool zero_valid{false};       ///< zero confirmed this boot
    bool saved_zero{false};       ///< a zero exists in NVS
    bool moving{false};
    bool rate_mode{false};        ///< joystick-style rate command active
    FaultCode fault{FaultCode::None};
    float seat_deg{NAN};          ///< measured, NAN without a valid zero
    float saved_zero_seat_deg{NAN}; ///< where the seat would be with the saved zero (for "keep")
    float target_deg{NAN};
    double output_deg{NAN};       ///< raw actuator output angle (diagnostics)
    int8_t temperature_c{0};
    float current_a{0.0f};
    float seat_speed_dps{0.0f};
  };

  explicit SeatSwivel(const Config &config);

  const Config &config() const { return config_; }

  /// Boot: detect the protocol (0xB5 / 0xB2), read the first angle, load the
  /// saved protocol / direction / zero from NVS. Moves nothing.
  bool probe();

  // ---- setup (each saved where noted) ----
  /// A person checked the label / the MyActuator tool: 2 or 3. Saved. Refused
  /// when the motor identified itself as the other one, unless `force` (CLI
  /// only: for a driver that answers the V3 identity commands but is not V3).
  Result confirm_protocol(swivel::Protocol protocol, bool force = false);
  /// +1: a + jog turned the seat LEFT (CCW from above); -1: it turned right. Saved.
  Result set_direction(int8_t sign);
  /// The seat faces forward now: this reading is seat 0. Saved.
  Result set_zero_here();
  /// Use the saved zero (after checking the 3D view agrees with the real seat).
  Result keep_saved_zero();
  void clear_fault();

  // ---- motion ----
  Result move_to(float seat_deg, float speed_dps);
  Result jog(float delta_deg, float speed_dps);
  /// Joystick-style: turn at rate_dps (signed seat deg/s) until rate 0, or until
  /// no new call for kRateTimeout (dead man). Streams position set-points.
  Result set_rate(float rate_dps);
  /// Stop and hold where it is (0xA4 to the measured angle; 0x81 if unread).
  bool stop();

  /// Poll + guards + rate streaming. Call from the motion task (~100 ms).
  void service();
  Snapshot snapshot() const;

  static constexpr float kMaxUnzeroedJogDeg = 10.0f;
  static constexpr float kMaxJogDeg = 30.0f;
  static constexpr float kLimitSlackDeg = 3.0f;
  static constexpr float kArriveTolDeg = 0.5f;
  static constexpr float kDriftDeg = 2.0f;
  static constexpr auto kRateTimeout = std::chrono::milliseconds(300);
  static constexpr uint8_t kMaxMissedPolls = 3;

private:
  using Clock = std::chrono::steady_clock;
  // Moves and holds are kept in actuator output degrees, so an un-zeroed jog
  // (no seat frame yet) is guarded exactly like a zeroed move.
  struct Move {
    double start_out{0.0};
    double target_out{0.0};
    float speed_dps{0.0f}; ///< seat deg/s
    Clock::time_point started{};
  };

  Result check_ready_unlocked(bool need_zero);
  Result start_move_unlocked(double target_out, float speed_dps);
  bool send_position_unlocked(double output_deg, float seat_speed_dps);
  int8_t sign_or_plus() const { return s_.direction == 0 ? 1 : s_.direction; }
  bool stop_unlocked();
  void trip_unlocked(FaultCode code, const char *why);
  bool probe_unlocked();
  bool read_angle_unlocked(double &output_deg);
  bool request_unlocked(uint8_t command, swivel::Frame &reply, uint32_t timeout_ms = 20);
  float speed_or_default(float speed_dps) const;
  float seat_now_unlocked() const; ///< measured seat angle; NAN without a valid zero
  bool save_int_unlocked(const char *key, int32_t value);

  Config config_;
  mutable std::mutex mutex_;
  Snapshot s_{};
  double zero_output_deg_{0.0};      ///< output angle at seat 0 (valid when s_.zero_valid)
  std::optional<double> saved_zero_output_deg_{};
  double last_output_deg_{NAN};
  Clock::time_point last_poll_{};
  uint8_t missed_polls_{0};
  uint8_t poll_count_{0};
  std::optional<Move> move_{};
  std::optional<double> hold_out_{}; ///< output angle the seat should be holding
  // rate mode
  float rate_dps_{0.0f};
  Clock::time_point rate_until_{};
  float rate_target_deg_{NAN};
};

} // namespace stem

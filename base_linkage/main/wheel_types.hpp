#pragma once
// Wheel-drive types shared by WheelDrive (firmware) and BaseModule (also host-tested), with no
// ESP-IDF dependency.
#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace base {

inline constexpr size_t kWheelCount = 6;

struct WheelMap {
  uint8_t node;     ///< CANopen node id (the L2DB SW3 station number)
  const char *name;
  /// Drive set-point sign that rolls the robot FORWARD, until the bench confirms one (saved in
  /// NVS). PEAR's bench (2026-10-16): forward needs the right wheels positive and the left
  /// negative (mirrored hub motors), so that is the guess here.
  int8_t default_forward;
  /// Turns the DRIVE counts per real wheel turn (its feedback is set up for the WS80L). Bench
  /// 2026-12-01: corners 1.00 (one hand turn); the 10 in middles 104.56 (MR) / 104.60 (ML) drive
  /// turns for 20 hand turns = 5.23 (10 rpm commanded gave ~1.9 rpm). Jon's choice: 5.25 = 21/4
  /// (a likely pole-pair mismatch; 0.4 % from the measurement). Stopgap until the middle drives
  /// get the right motor settings; then set back to 1.
  float drive_turns_per_rev;
};

/// Linkage order (FL, FR, ML, MR, RL, RR), ids from Jon's photo of 2026-12-01.
inline constexpr std::array<WheelMap, kWheelCount> kWheels{{
    {1, "FL wheel", -1, 1.0f}, {2, "FR wheel", +1, 1.0f}, {6, "ML wheel", -1, 5.25f},
    {5, "MR wheel", +1, 5.25f}, {4, "RL wheel", -1, 1.0f}, {3, "RR wheel", +1, 1.0f},
}};

struct WheelTelemetry {
  uint8_t node{0};
  bool ok{false};       ///< the status read was answered
  bool enabled{false};  ///< enabled by this firmware
  uint16_t statusword{0};
  uint16_t error_code{0};
  float rpm{0};         ///< actual speed, output shaft, + = rolls forward
  float target_rpm{0};  ///< + = rolls forward
  float position_deg{0}; ///< drive's own position (0x6063 / 4096 counts per rev), raw sign
  int8_t forward{1};    ///< drive sign that rolls forward
  bool forward_confirmed{false}; ///< set on the bench (else the default guess)
  float current_a{0};
  float temperature_c{0};
};

struct ScanHit {
  uint8_t node{0};
  uint32_t device_type{0}; ///< 0x1000
  bool vendor_ok{false};
  uint32_t vendor{0};      ///< 0x1018:01
};

/// What BaseModule needs from the wheel drives (empty functions = no wheel drives).
struct WheelHooks {
  std::function<std::array<WheelTelemetry, kWheelCount>()> snapshot;
  /// returns an error message, empty = ok
  std::function<std::string(size_t wheel, float rpm)> spin;
  std::function<bool()> off;
  std::function<void()> stop;
  std::function<bool()> reset_fault;
  std::function<std::vector<ScanHit>(uint8_t first, uint8_t last)> scan;
  /// sign +1 / -1: that drive sign rolls the wheel forward (confirmed, saved); 0: back to the
  /// default guess. Returns an error message, empty = ok.
  std::function<std::string(size_t wheel, int8_t sign)> set_forward;
  float max_rpm{0};
};

/// The drive controller as BaseModule sees it (empty functions = no driving).
struct DriveStatus {
  uint8_t mode{0};   ///< 0 off, 1 holonomic, 2 forward drive
  uint8_t state{0};  ///< 0 off, 1 driving, 2 stopped (zero held until the mode is set again)
  uint8_t source{0}; ///< 0 none, 1 console, 2 joystick
  std::string holo_why, fwd_why, last_stop; ///< "" = ready
  float vx{0}, vy{0}, wz_deg{0};            ///< commanded now: m/s forward, m/s left, deg/s ccw
  float v_cap{0}, w_cap_deg{0};             ///< of the mode, times the joystick profile
  float scale{1};                           ///< wheel ceiling scaling (< 1 = slowed)
  uint8_t joystick{0};                      ///< 0 no link, 1 HMI heard, 2 HMI streaming the stick
};
struct DriveHooks {
  /// 0 off, 1 holonomic, 2 forward drive, 3 auto (the pose the robot is in). "" = ok.
  std::function<std::string(uint8_t mode)> set_mode;
  /// joystick-shaped: x + = right, y + = forward, twist + = clockwise, -1..1. "" = ok.
  std::function<std::string(float x, float y, float twist)> command;
  std::function<void(const char *why)> stop;
  /// the mode off, every wheel shaft free; the reason shows as the last stop
  std::function<void(const char *why)> off;
  std::function<DriveStatus()> status;
  float holo_v{0}, holo_w_deg{0}, fwd_v{0}, fwd_w_deg{0}; ///< caps, for INFO
};

} // namespace base

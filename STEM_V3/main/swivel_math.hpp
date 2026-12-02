#pragma once

// Seat swivel (MyActuator RMD X6-40 on CAN id 6, driving the lazy-Susan ring
// gear): the unit conversions and CAN payloads, kept free of ESP-IDF so the
// host tests can check them (test/swivel_host_test.cpp).
//
// Two MyActuator protocols exist and they disagree on units:
//   V2 (driver MC-X-300-O, "Servo Motor Control Protocol V2.0"): every angle /
//      speed is on the MOTOR shaft, i.e. 36x the output shaft of the 36:1 X6.
//      0x92 replies an int56 multi-turn angle in DATA[1..7], 0.01 deg/LSB.
//   V3 (protocol V3.x / V4.x): every angle / speed is on the OUTPUT shaft.
//      0x92 replies an int32 in DATA[4..7], 0.01 deg/LSB.
// Both: 0xA4 = absolute multi-turn position, DATA[2..3] u16 max speed 1 dps/LSB,
// DATA[4..7] i32 angle 0.01 deg/LSB; 0x81 stop. Only V3 answers 0xB2 (firmware
// date) and 0xB5 (model string), which is how SeatSwivel::probe() tells them
// apart. Getting this wrong scales every command by 36, so the firmware also
// refuses to move until the protocol has been confirmed by a person (console /
// CLI) and remembers that confirmation in NVS.
//
// Gearing: the actuator output carries a 12-tooth pinion in the 100-tooth
// internal ring gear under the seat (counted from the v3.1 CAD meshes, Dec 2026),
// so the actuator output turns 100/12 = 8.33 deg per seat degree.
//
// Seat angle convention (same as the 3D viewer's swS): + = the seat turns to its
// LEFT, i.e. counter-clockwise seen from above. Which motor direction that is
// depends on how the actuator is mounted, so it is a saved sign (+1 / -1) found
// with the console's direction test.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>

namespace stem::swivel {

enum class Protocol : uint8_t { Unknown = 0, V2 = 2, V3 = 3 };

inline constexpr float kActuatorGearRatio = 36.0f;          ///< X6-40 planetary (V2 units only)
inline constexpr float kRingTeeth = 100.0f;                 ///< seat ring gear (internal)
inline constexpr float kPinionTeeth = 12.0f;                ///< pinion on the actuator output
inline constexpr float kSeatGearRatio = kRingTeeth / kPinionTeeth; ///< output deg per seat deg

using Frame = std::array<uint8_t, 8>;

inline const char *to_string(Protocol protocol) {
  switch (protocol) {
  case Protocol::V2:
    return "V2 (motor-shaft units)";
  case Protocol::V3:
    return "V3 (output-shaft units)";
  case Protocol::Unknown:
    break;
  }
  return "unknown";
}

/// Motor units per output-shaft unit for this protocol (1 for V3, 36 for V2).
inline float motor_units_per_output(Protocol protocol) {
  return protocol == Protocol::V2 ? kActuatorGearRatio : 1.0f;
}

inline int32_t read_i32_le(const Frame &d, size_t at) {
  return static_cast<int32_t>(static_cast<uint32_t>(d[at]) | (static_cast<uint32_t>(d[at + 1]) << 8) |
                              (static_cast<uint32_t>(d[at + 2]) << 16) |
                              (static_cast<uint32_t>(d[at + 3]) << 24));
}

inline int16_t read_i16_le(const Frame &d, size_t at) {
  return static_cast<int16_t>(static_cast<uint16_t>(d[at]) | (static_cast<uint16_t>(d[at + 1]) << 8));
}

/// 0x92 (multi-turn angle) reply -> output-shaft degrees. nullopt for an
/// unknown protocol or a frame that is not a 0x92 reply.
inline std::optional<double> output_deg_from_angle_reply(Protocol protocol, const Frame &d) {
  if (d[0] != 0x92) {
    return std::nullopt;
  }
  if (protocol == Protocol::V3) {
    return read_i32_le(d, 4) * 0.01;
  }
  if (protocol == Protocol::V2) {
    // int56 little-endian in DATA[1..7], sign-extended
    uint64_t raw = 0;
    for (int i = 7; i >= 1; --i) {
      raw = (raw << 8) | d[static_cast<size_t>(i)];
    }
    if (raw & (uint64_t{1} << 55)) {
      raw |= ~((uint64_t{1} << 56) - 1);
    }
    const auto motor_centideg = static_cast<int64_t>(raw);
    return static_cast<double>(motor_centideg) * 0.01 / kActuatorGearRatio;
  }
  return std::nullopt;
}

/// 0xA4 absolute position command for an output-shaft target. nullopt when the
/// numbers do not fit the frame (or the protocol is unknown).
inline std::optional<Frame> absolute_position_frame(Protocol protocol, double output_deg,
                                                    float output_speed_dps) {
  if (protocol == Protocol::Unknown || !std::isfinite(output_deg) || !std::isfinite(output_speed_dps) ||
      output_speed_dps <= 0.0f) {
    return std::nullopt;
  }
  const double scale = motor_units_per_output(protocol);
  const double angle = std::round(output_deg * scale * 100.0);
  const double speed = std::round(static_cast<double>(output_speed_dps) * scale);
  if (angle < static_cast<double>(INT32_MIN) || angle > static_cast<double>(INT32_MAX) || speed < 1.0 ||
      speed > 65535.0) {
    return std::nullopt;
  }
  Frame f{};
  f[0] = 0xA4;
  const auto s = static_cast<uint16_t>(speed);
  f[2] = static_cast<uint8_t>(s & 0xFF);
  f[3] = static_cast<uint8_t>(s >> 8);
  const auto a = static_cast<uint32_t>(static_cast<int32_t>(angle));
  for (int i = 0; i < 4; ++i) {
    f[4 + static_cast<size_t>(i)] = static_cast<uint8_t>((a >> (8 * i)) & 0xFF);
  }
  return f;
}

/// 0x9C (status 2) reply, in output-shaft / physical units.
struct Status2 {
  int8_t temperature_c{0};
  float current_a{0.0f};       ///< torque current
  float output_speed_dps{0.0f};
};
inline std::optional<Status2> decode_status2(Protocol protocol, const Frame &d) {
  if (d[0] != 0x9C || protocol == Protocol::Unknown) {
    return std::nullopt;
  }
  Status2 s{};
  s.temperature_c = static_cast<int8_t>(d[1]);
  const int16_t iq = read_i16_le(d, 2);
  // V3: 0.01 A/LSB. V2: -2048..2048 maps to -33..33 A.
  s.current_a = protocol == Protocol::V3 ? iq * 0.01f : iq * (33.0f / 2048.0f);
  s.output_speed_dps = read_i16_le(d, 4) / motor_units_per_output(protocol);
  return s;
}

/// 0xB5 reply -> model string (V3 only), e.g. "X6S2V3".
inline std::array<char, 8> model_from_reply(const Frame &d) {
  std::array<char, 8> out{};
  size_t n = 0;
  for (size_t i = 1; i < 8; ++i) {
    const char c = static_cast<char>(d[i]);
    if (c >= 0x20 && c < 0x7F) {
      out[n++] = c;
    }
  }
  return out;
}

/// Seat angle <-> actuator output angle, with the saved zero (output deg at
/// seat 0) and direction sign (+1 / -1).
inline double output_from_seat(float seat_deg, double zero_output_deg, int8_t sign) {
  return zero_output_deg + static_cast<double>(sign) * seat_deg * kSeatGearRatio;
}
inline float seat_from_output(double output_deg, double zero_output_deg, int8_t sign) {
  return static_cast<float>(static_cast<double>(sign) * (output_deg - zero_output_deg) / kSeatGearRatio);
}

/// Where a constant-speed move from `start` to `target` should be after `t`
/// seconds (the drive's own acceleration makes the real seat lag this; the
/// guard's slack covers it).
inline float planned_seat_deg(float start, float target, float speed_dps, float t) {
  const float span = target - start;
  const float travelled = std::min(std::fabs(span), std::max(0.0f, speed_dps * t));
  return start + std::copysign(travelled, span);
}

/// Follow guard: how far behind (or ahead of) the plan the seat may be before
/// the move is stopped. Generous on purpose: it is there to catch a seat that
/// is not following at all (wrong units, jammed, slipping), not to tune.
inline float follow_slack_deg(float speed_dps) { return 4.0f + 0.5f * speed_dps; }

} // namespace stem::swivel

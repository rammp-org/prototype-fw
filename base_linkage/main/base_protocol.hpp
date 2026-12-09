#pragma once

// Base-linkage USB protocol -- message ids + payload helpers layered on the espp
// `stream_frame` codec (magic "OT" + flags u8 + module u8 + type u8 + len u32 +
// payload + CRC-32, all little-endian). Same design as STEM_V3/main/stem_protocol.hpp.
// Host-testable: no ESP-IDF dependencies.
//
// The protocol occupies dispatcher MODULE 8 (STEM is 7). OTA (module 0) and core
// dump (module 4) are the standard espp ones on the same streams. Request types
// (host->device) clear the frame reply flag; reply / telemetry types (high bit set)
// set it -- build() derives the flag from the type. One command in flight per
// transport; every generic reply starts with the request type it answers.
//
//   0x10..0x2F  host -> device  commands
//   0x81..0x8F  device -> host  generic replies (OK / ERROR)
//   0x90..0xAF  device -> host  replies + telemetry
//
// Units: degrees and millimetres in the CAD frame of base_geometry.hpp. Corner
// coordinate = slider s (deg from the CAD pose, + = wheel up); middle = absolute
// crank angles a1 (front) / a2 (rear).

#include <algorithm>
#include <bit>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

#include "stream_frame.hpp"

namespace base_proto {

namespace stream = espp::stream_frame;

static constexpr uint8_t kModule = 8;
/// v1 (2026-11-30): first version.
/// v2 (2026-12-01): SetSpeed; MOVE_* may carry a speed scale; INFO ends with the speed and its
///   ceiling; STATE / TELEMETRY end with a CAN block (a v1 host stops before both). MoveLevel.
/// v3 (2026-12-01): wheel drives: Scan, WheelSpin, WheelsOff; INFO ends with the wheel rpm
///   ceiling; STATE / TELEMETRY end with a wheel block.
/// v4 (2026-12-01): WheelForward; STATE / TELEMETRY end with a wheel-forward block; wheel rpm
///   (spin, actual, target) is + = rolls forward.
/// v5 (2026-12-01): STATE / TELEMETRY end with a wheel-position block (the drive's own count).
/// v6 (2026-12-01): driving: DriveMode, DriveCmd; INFO ends with the drive caps; STATE /
///   TELEMETRY end with a drive block.
static constexpr uint8_t kProtocolVersion = 6;

static constexpr uint16_t kMinStreamPeriodMs = 50;
static constexpr uint16_t kMaxStreamPeriodMs = 5000;
static constexpr uint16_t kDefaultStreamPeriodMs = 200;

enum class Msg : uint8_t {
  // --- Commands (host -> device) --------------------------------------------
  GetInfo = 0x10,        ///< no payload -> Info
  GetState = 0x11,       ///< no payload -> State
  Stop = 0x12,           ///< no payload: halt + hold every enabled drive -> Ok | Error
  DisableAll = 0x13,     ///< no payload: every drive off -> Ok | Error
  Disable = 0x14,        ///< u8 node -> Ok | Error
  Jog = 0x15,            ///< u8 node, f32 raw deg (|deg| <= 3) -> Ok | Error
  MoveCorner = 0x16,     ///< u8 corner (0 FL, 1 FR, 2 RL, 3 RR), f32 s deg -> Ok | Error
  MoveMid = 0x17,        ///< u8 side (0 left, 1 right), f32 a1 deg, f32 a2 deg -> Ok | Error
  SetStreaming = 0x18,   ///< u8 enable, u16 period_ms -> Ok(period_ms)
  SetTorqueLimit = 0x19, ///< u16 permille of rated (<= INFO ceiling) -> Ok(permille) | Error
  ResetFault = 0x1A,     ///< no payload -> Ok | Error
  CheckSide = 0x1B,      ///< u8 side, f32 front_s, f32 a1, f32 a2, f32 rear_s -> Ok(0) | Error(reason)
  SetCornerSign = 0x1C,  ///< u8 node, i8 sign (+1 raw up = wheel up, -1, 0 clear); saved in NVS -> Ok | Error
  EngageBrakes = 0x1E,   ///< no payload: STOP, then every drive off at once (brakes hold) -> Ok | Error
                         ///< payload u8 1 (2026-12-08): the whole chair, base + seat, in the same instant
  ReleaseBrakes = 0x1F,  ///< no payload: every drive on, holding where it is -> Ok | Error (brakes re-engaged)
                         ///< payload u8 1 (2026-12-08): the whole chair, base + seat, in the same instant
  SetCornerRef = 0x1D,   ///< u8 node, f32 s at the current pose (normally the calibrated 30.53); saved in NVS -> Ok | Error
  Scan = 0x22,           ///< u8 first, u8 last node: read-only SDO scan -> ScanResult
  WheelSpin = 0x23,      ///< u8 wheel (0 FL 1 FR 2 ML 3 MR 4 RL 5 RR), f32 rpm; refresh within 500 ms -> Ok | Error
  WheelsOff = 0x24,      ///< no payload: every wheel drive off -> Ok | Error
  DriveMode = 0x26,      ///< u8 0 off / 1 holonomic / 2 forward drive / 3 auto -> Ok | Error
  DriveCmd = 0x27,       ///< f32 x (+ right), f32 y (+ forward), f32 twist (+ clockwise), -1..1; refresh < 0.5 s -> (Error only)
  Wave = 0x29,           ///< u8 action (0 stop, 1 start, 2 ping / status, 3 continue, 4 back to HOME, 5 clear), u8 waves
                         ///< -> Ok(state | stage << 8 | waves done << 16 | waves << 24) | Error(reason) (2026-12-08)
  ReleaseOne = 0x28,     ///< u8 node: that motor on, holding; the others unchanged (2026-12-08) -> Ok | Error
  WheelForward = 0x25,   ///< u8 wheel, i8 sign (+1 / -1 = drive sign that rolls forward, saved; 0 = default) -> Ok | Error
  MoveLevel = 0x21,      ///< f32 wheel-bottom y mm (CAD), f32 plane mm/s, f32 middle axle x left, right mm -> Ok | Error
  SetSpeed = 0x20,       ///< f32 deg/s at the output (<= INFO ceiling), every following move -> Ok(centi-deg/s) | Error
  // --- Generic replies (device -> host) --------------------------------------
  Ok = 0x81,    ///< u8 request type, u32 value
  Error = 0x82, ///< u8 request type, u32 code (std::errc), utf8 message
  // --- Replies / telemetry ----------------------------------------------------
  Info = 0x90,      ///< see Info layout below
  State = 0x91,     ///< see State layout below (answer to GetState)
  Telemetry = 0x94, ///< same layout as State (periodic while streaming)
  ScanResult = 0x95, ///< u8 count; per node: u8 node, u32 device type (0x1000), u8 vendor ok, u32 vendor (0x1018:01)
};

// Info payload:
//   u8  protocol version
//   str project, str version, str build (date time), str idf version
//   u8  motor count; per motor: u8 node, str name, u8 role (0 corner, 1 mid front,
//       2 mid rear), u8 linkage (0 FL 1 FR 2 ML 3 MR 4 RL 5 RR), u8 side (0 L, 1 R),
//       u8 rear corner, i8 corner sign (0 = not confirmed; middles 0),
//       f32 corner raw reference deg (bench-set or default) | middle NVS zero deg (NaN = none)
//   f32 corner s at the reference reading, f32 corner min s, f32 corner max s,
//   f32 clearance min gap mm, f32 max step deg, f32 max jog deg
//   u16 torque limit permille, u16 torque ceiling permille, u32 rated torque mNm
//   u16 stream period ms, u8 streaming
//   v2: f32 move speed deg/s, f32 speed ceiling deg/s
//   v3: f32 wheel rpm ceiling
//   u16 stream period ms, u8 streaming (on this transport)
//
// State / Telemetry payload:
//   u32 uptime ms, u8 flags (see flags::)
//   u8  motor count; per motor: u8 node, u8 ok, u16 statusword, u16 error_code,
//       f32 raw deg, f32 model deg (NaN = not calibrated), i16 torque permille,
//       f32 velocity deg/s, u8 sensor ok, f32 sensor Nm, u8 moving
//   u8  side count; per side: u8 pose valid, f32 front_s, f32 a1, f32 a2, f32 rear_s,
//       f32 front gap mm, f32 rear gap mm, u8 allowed, str reason
//   v2 CAN block: u8 can state (can_state::), u16 TEC, u16 REC, u32 bus errors, u32 bus-off
//       count, u32 stuff+form+bit errors (signal integrity), u32 ack errors (nobody heard us)
//   v3 wheel block: u8 count; per wheel (FL FR ML MR RL RR): u8 node, u8 ok, u8 enabled,
//       u16 statusword, u16 error bits, f32 rpm, f32 target rpm, f32 current A, f32 temperature C
//   v4 wheel-forward block: u8 count; per wheel: i8 forward sign, u8 confirmed
//   v5 wheel-position block: u8 count; per wheel: f32 drive position deg (0x6063 at 4096 / rev)
//   v6 drive block: u8 present; u8 mode, u8 state, u8 source, u8 joystick, f32 vx, f32 vy, f32 wz deg/s,
//       f32 v cap, f32 w cap deg/s, f32 scale, str holonomic why-not, str forward why-not, str last stop

namespace flags {
static constexpr uint8_t kStreaming = 1 << 0;
static constexpr uint8_t kCanOk = 1 << 1;
static constexpr uint8_t kMotorsOk = 1 << 2;
static constexpr uint8_t kMoving = 1 << 3;
static constexpr uint8_t kBrakes = 1 << 4; ///< brakes latched (boot / Engage brakes, until Release)
} // namespace flags

namespace can_state { // as STEM_V3
static constexpr uint8_t kNotStarted = 0;
static constexpr uint8_t kErrorActive = 1;  ///< normal
static constexpr uint8_t kErrorWarning = 2; ///< TEC or REC above 96
static constexpr uint8_t kErrorPassive = 3; ///< above 127
static constexpr uint8_t kBusOff = 4;
static constexpr uint8_t kUnknown = 0xFF;
} // namespace can_state

using stream::get_u32;
using stream::put_u16;
using stream::put_u32;

inline void put_i16(std::vector<uint8_t> &out, int16_t value) {
  put_u16(out, static_cast<uint16_t>(value));
}
inline void put_f32(std::vector<uint8_t> &out, float value) {
  put_u32(out, std::bit_cast<uint32_t>(value));
}
inline void put_str(std::vector<uint8_t> &out, std::string_view str) {
  const size_t count = std::min<size_t>(str.size(), 0xFF);
  out.push_back(static_cast<uint8_t>(count));
  out.insert(out.end(), str.begin(), str.begin() + count);
}
inline std::optional<uint8_t> get_u8_at(std::span<const uint8_t> bytes, size_t offset) {
  if (bytes.size() < offset + 1)
    return std::nullopt;
  return bytes[offset];
}
inline std::optional<uint16_t> get_u16_at(std::span<const uint8_t> bytes, size_t offset) {
  if (bytes.size() < offset + 2)
    return std::nullopt;
  return static_cast<uint16_t>(bytes[offset]) | (static_cast<uint16_t>(bytes[offset + 1]) << 8);
}
inline std::optional<float> get_f32_at(std::span<const uint8_t> bytes, size_t offset) {
  if (bytes.size() < offset + 4)
    return std::nullopt;
  return std::bit_cast<float>(get_u32(bytes.subspan(offset)));
}

inline std::vector<uint8_t> build(Msg type, std::span<const uint8_t> payload = {}) {
  const bool reply = (static_cast<uint8_t>(type) & 0x80) != 0;
  return stream::build_frame(reply, kModule, static_cast<uint8_t>(type), payload);
}
inline std::vector<uint8_t> make_ok(Msg request, uint32_t value) {
  std::vector<uint8_t> payload;
  payload.push_back(static_cast<uint8_t>(request));
  put_u32(payload, value);
  return build(Msg::Ok, payload);
}
inline std::vector<uint8_t> make_error(Msg request, uint32_t code, std::string_view message) {
  std::vector<uint8_t> payload;
  payload.push_back(static_cast<uint8_t>(request));
  put_u32(payload, code);
  payload.insert(payload.end(), message.begin(), message.end());
  return build(Msg::Error, payload);
}

} // namespace base_proto

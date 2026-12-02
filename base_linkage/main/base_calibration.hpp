#pragma once

// Motor map and calibration: how each motor's raw encoder angle (CANopen 0x6064,
// absolute output degrees, NO software zero applied) maps to the linkage state in
// base_geometry.hpp. Host-testable: no ESP-IDF. Values and their sources are in
// Geometry.md, section 5 (and the handoff, Rev B).

#include <array>
#include <cmath>
#include <cstdint>
#include <optional>

#include "base_geometry.hpp"

namespace base {

inline constexpr size_t kMotorCount = 8;
inline constexpr size_t kSideCount = 2;

enum class Role : uint8_t { Corner = 0, MidFront = 1, MidRear = 2 };
/// Linkage index used on the wire: 0 FL, 1 FR, 2 ML, 3 MR, 4 RL, 5 RR.
enum class Linkage : uint8_t { FL = 0, FR = 1, ML = 2, MR = 3, RL = 4, RR = 5 };
enum class Side : uint8_t { Left = 0, Right = 1 };

struct MotorMap {
  uint8_t node;
  const char *name;
  Role role;
  Linkage linkage;
  Side side;
  bool rear;          ///< rear corner (mirrored x); false for the middles
  float raw_ref_deg;  ///< corners: raw reading at the as-calibrated pose (s = kCornerSRef)
};

/// Even node ids are on the left (port) side, low ids at the front (Rev A).
inline constexpr std::array<MotorMap, kMotorCount> kMotors{{
    {108, "FL corner", Role::Corner, Linkage::FL, Side::Left, false, -120.0f},
    {107, "FR corner", Role::Corner, Linkage::FR, Side::Right, false, 5.0f},
    {110, "ML front", Role::MidFront, Linkage::ML, Side::Left, false, 0.0f},
    {112, "ML rear", Role::MidRear, Linkage::ML, Side::Left, false, 0.0f},
    {109, "MR front", Role::MidFront, Linkage::MR, Side::Right, false, 0.0f},
    {111, "MR rear", Role::MidRear, Linkage::MR, Side::Right, false, 0.0f},
    {114, "RL corner", Role::Corner, Linkage::RL, Side::Left, true, -120.0f},
    {113, "RR corner", Role::Corner, Linkage::RR, Side::Right, true, 5.0f},
}};

/// Corner slider at the as-calibrated pose: crank 78.73 deg in Jon's STEP of
/// 2026-11-30 (CAD 109.26), so s = +30.53. Jon: calibration error < 2 deg.
inline constexpr double kCornerSRef = 30.53;

inline std::optional<size_t> motor_index(uint8_t node) {
  for (size_t i = 0; i < kMotors.size(); ++i)
    if (kMotors[i].node == node)
      return i;
  return std::nullopt;
}

/// Per-motor calibration that is not a compile-time constant.
struct Calibration {
  /// Corners: +1 = raw increasing raises the wheel, -1 = lowers it, 0 = NOT
  /// CONFIRMED (moves refused, only the direction-test jog allowed). Index = motor index.
  std::array<int8_t, kMotorCount> corner_sign{};
  /// Middles: Ken's software zero (raw deg at "crank hanging straight down"),
  /// read from this board's NVS; nullopt = none saved (moves refused).
  std::array<std::optional<double>, kMotorCount> mid_zero_deg{};
  /// Corners: raw reading at s = kCornerSRef. Defaults to kMotors[i].raw_ref_deg;
  /// replaced by a reference set on the bench ("set reference here", saved in NVS).
  std::array<double, kMotorCount> corner_raw_ref{kMotors[0].raw_ref_deg, kMotors[1].raw_ref_deg,
                                                 kMotors[2].raw_ref_deg, kMotors[3].raw_ref_deg,
                                                 kMotors[4].raw_ref_deg, kMotors[5].raw_ref_deg,
                                                 kMotors[6].raw_ref_deg, kMotors[7].raw_ref_deg};
};

/// Middles: rel = raw - zero, crank angle a = -90 + side_sign * rel, with the
/// left side + = CCW in the CAD xy view and the right side reversed (Rev A).
inline double mid_side_sign(Side side) { return side == Side::Left ? 1.0 : -1.0; }

/// The linkage coordinate of motor i (corner s, or middle crank a1 / a2) from
/// its raw reading; nullopt if it is not calibrated.
/// centre of the corner reading window, +-180 around it. Fixed at the middle of the Rev I travel
/// (-151.7 .. +50): narrowing the top limit (Rev M) must not move where a reading wraps.
inline constexpr double kCornerWrapCenter = -50.85;

inline std::optional<double> model_from_raw(size_t i, double raw_deg, const Calibration &cal) {
  const auto &m = kMotors[i];
  if (m.role == Role::Corner) {
    if (cal.corner_sign[i] == 0)
      return std::nullopt;
    // The reading is unwrapped onto a 360 deg window centred on the corner travel (-151.7 .. +33),
    // not on the reference: centred on s 30.53 the window ended at s -149.5, so a corner driven
    // lower read as s +210 ("outside its travel") and every move on that side was refused.
    const double s = kCornerSRef + cal.corner_sign[i] * (raw_deg - cal.corner_raw_ref[i]);
    return kCornerWrapCenter + wrap180(s - kCornerWrapCenter);
  }
  if (!cal.mid_zero_deg[i])
    return std::nullopt;
  const double rel = wrap180(raw_deg - *cal.mid_zero_deg[i]);
  const double a = -90.0 + mid_side_sign(m.side) * rel;
  if (m.role == Role::MidFront) { // front crank lives in 90 .. 270
    double r = std::fmod(a, 360.0);
    return r < 0 ? r + 360.0 : r;
  }
  return wrap180(a); // rear crank lives in -90 .. 90
}

/// The raw-angle change that moves motor i's linkage coordinate by `model_delta`.
inline std::optional<double> raw_delta_for(size_t i, double model_delta, const Calibration &cal) {
  const auto &m = kMotors[i];
  if (m.role == Role::Corner) {
    if (cal.corner_sign[i] == 0)
      return std::nullopt;
    return model_delta * cal.corner_sign[i];
  }
  return model_delta * mid_side_sign(m.side);
}

} // namespace base

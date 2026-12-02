#pragma once
// Wheel kinematics of the Lift Drive - Holonomic base (Geometry.md section 7, Rev J). Pure math,
// host-testable, no ESP-IDF.
//
// Robot frame: x forward, y left (mm), origin = the chassis centre (CAD x 0, z 0), rotation w
// counter-clockwise seen from above (+ = turn left). A wheel's forward direction is the way its
// "forward" roll (top of the tire toward the front: the bench-confirmed sign) pushes the robot;
// its surface speed is direction . (v + w x r) at the contact point.
//
// From Jon's CAD (Lift_Drive_-_Holonomic_-_HOLONOMIC.STEP / _FWD_MODE.STEP, 2026-12-01):
// - Corner omnis (8 in, rollers at 90 deg): contact (+-483.6, +-261.1), radius 107.0 (mesh), axles
//   horizontal at 60 deg to the fore-aft line, so each rolls 30 deg off forward: FL and RR toward
//   forward-right, FR and RL toward forward-left (an X). A turn in place uses a 468 mm lever on
//   every corner (PEAR's model had FL forward-LEFT, which left it 28 mm: its x20 turn fudge).
// - Middle wheels (10 in, regular): roll straight forward, contact y +-276.7, radius 119.7 (mesh;
//   the drawing says 242 mm OD). Forward-drive pose: axles 100 mm forward of centre.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace base::drive {

inline constexpr size_t kWheels = 6; ///< kWheels order: FL FR ML MR RL RR

enum class Mode : uint8_t {
  Off = 0,
  Holonomic = 1,    ///< 4 corner omnis drive; middles lifted, drives off
  ForwardDrive = 2, ///< 2 middles drive (differential); rear omnis unpowered, front omnis raised
};
inline const char *mode_name(Mode m) {
  switch (m) {
  case Mode::Off: return "off";
  case Mode::Holonomic: return "holonomic";
  case Mode::ForwardDrive: return "forward drive";
  }
  return "?";
}

struct Wheel {
  double x_mm, y_mm;   ///< contact point
  double dx, dy;       ///< unit forward-roll direction
  double radius_mm;
};

inline constexpr double kOmniRadiusMm = 107.0;
inline constexpr double kMidRadiusMm = 119.7;
inline constexpr double kC30 = 0.8660254037844386, kS30 = 0.5;

/// Holonomic pose (corners at the CAD pose): the four omnis. Middles unused.
inline constexpr std::array<Wheel, kWheels> kHoloWheels{{
    {483.6, 261.1, kC30, -kS30, kOmniRadiusMm},  // FL
    {483.6, -261.1, kC30, kS30, kOmniRadiusMm},  // FR
    {0.0, 276.7, 1.0, 0.0, kMidRadiusMm},        // ML (lifted)
    {0.0, -276.7, 1.0, 0.0, kMidRadiusMm},       // MR (lifted)
    {-483.6, 261.1, kC30, kS30, kOmniRadiusMm},  // RL
    {-483.6, -261.1, kC30, -kS30, kOmniRadiusMm} // RR
}};
/// Forward-drive pose: middles 100 mm forward, on the ground. Turning centre = between them.
inline constexpr double kFwdMidXmm = 100.0;
inline constexpr std::array<Wheel, kWheels> kFwdWheels{{
    {448.7, 261.1, kC30, -kS30, kOmniRadiusMm},  // FL (raised)
    {448.7, -261.1, kC30, kS30, kOmniRadiusMm},  // FR (raised)
    {kFwdMidXmm, 276.7, 1.0, 0.0, kMidRadiusMm}, // ML
    {kFwdMidXmm, -276.7, 1.0, 0.0, kMidRadiusMm},// MR
    {-483.6, 261.1, kC30, kS30, kOmniRadiusMm},  // RL (free)
    {-483.6, -261.1, kC30, -kS30, kOmniRadiusMm} // RR (free)
}};

/// Which wheels a mode powers. The others are switched OFF (shaft free), never held at zero:
/// a held omni would drag (forward drive) and a held lifted wheel does nothing useful.
inline constexpr std::array<bool, kWheels> powered(Mode m) {
  switch (m) {
  case Mode::Holonomic: return {true, true, false, false, true, true};
  case Mode::ForwardDrive: return {false, false, true, true, false, false};
  default: return {};
  }
}

/// Body velocity: m/s forward, m/s left, rad/s counter-clockwise.
struct Twist {
  double vx{0}, vy{0}, wz{0};
};

struct WheelCmd {
  std::array<double, kWheels> rpm{}; ///< + = rolls forward; 0 for unpowered wheels
  double scale{1.0};                  ///< < 1 when scaled down to keep every wheel under the cap
};

/// Wheel speeds for a body twist. Forward drive: vy is ignored (regular wheels cannot slide),
/// the turn is about the middle axles' midpoint. Every powered wheel is scaled down together so
/// none exceeds max_rpm (the motion keeps its direction).
inline WheelCmd wheel_rpm(Mode m, Twist t, double max_rpm) {
  WheelCmd out;
  if (m == Mode::Off)
    return out;
  const auto &g = m == Mode::Holonomic ? kHoloWheels : kFwdWheels;
  const auto on = powered(m);
  const double cx = m == Mode::ForwardDrive ? kFwdMidXmm / 1000.0 : 0.0;
  if (m == Mode::ForwardDrive)
    t.vy = 0;
  double peak = 0;
  for (size_t i = 0; i < kWheels; ++i) {
    if (!on[i])
      continue;
    const double rx = g[i].x_mm / 1000.0 - cx, ry = g[i].y_mm / 1000.0;
    const double vx = t.vx - t.wz * ry, vy = t.vy + t.wz * rx; // contact velocity
    const double surface = g[i].dx * vx + g[i].dy * vy;        // m/s along the roll direction
    out.rpm[i] = surface / (2.0 * M_PI * g[i].radius_mm / 1000.0) * 60.0;
    peak = std::max(peak, std::fabs(out.rpm[i]));
  }
  if (max_rpm > 0 && peak > max_rpm) {
    out.scale = max_rpm / peak;
    for (auto &r : out.rpm) r *= out.scale;
  }
  return out;
}

/// Joystick to body twist. Stick x + = right, y + = forward, twist + = clockwise, each -1..1
/// (the HMI already deadzones). The stick is limited to the unit circle so a diagonal is not
/// faster than straight. Holonomic: the stick angle is the travel direction, twist turns in place.
/// Forward drive: stick y = speed, stick x and twist both turn (right = clockwise).
inline Twist from_stick(Mode m, double x, double y, double twist, double v_max_mps, double w_max_rad_s) {
  const auto clamp1 = [](double v) { return std::isfinite(v) ? std::clamp(v, -1.0, 1.0) : 0.0; };
  x = clamp1(x);
  y = clamp1(y);
  twist = clamp1(twist);
  const double r = std::hypot(x, y);
  if (r > 1.0) { x /= r; y /= r; }
  Twist t;
  if (m == Mode::Holonomic) {
    t.vx = y * v_max_mps;
    t.vy = -x * v_max_mps;
    t.wz = -twist * w_max_rad_s;
  } else if (m == Mode::ForwardDrive) {
    t.vx = y * v_max_mps;
    t.wz = -std::clamp(x + twist, -1.0, 1.0) * w_max_rad_s;
  }
  return t;
}

} // namespace base::drive

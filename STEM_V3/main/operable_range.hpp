#pragma once

// STEM v3.1 operable range: the set of poses the firmware will move the linkage
// and seat to with a pose command (MOVE / HOME / tilt). Rev E (7 Dec 2026).
//
// Three limits, all must hold:
//
// 1. Base linkage bounds (Rev C bench study, 12 Nov 2026): a collision-checked sweep
//    of the STEM alone on a 1 deg encoder grid. Encoder angles of the calibrated
//    zero (see kFullDownReference): a = enc101, b = enc103 (the odd motors; enc102 =
//    -a, enc104 = -b, enc106 = -enc105). The firmware's pair angles are the PRIMARY
//    (even) motors, so a = -M1_Seat, b = -M2_Seat.
//      6 <= a <= 90
//      max(-47, 0.6 a - 96) <= b <= min(12, 1.9 a - 34, 70 - 1.25 a)
//
// 2. Clearance region (Rev E, replaces the Rev D box x 20..220, y 216..442): the seat
//    axis M3 (analysis frame: origin M1, +x toward M2, +y up, mm) inside kRegion, the
//    whole area the linkage reaches where everything keeps its clearance. Source: a
//    collision sweep of the combined chair CAD (Lift_Drive_-_Holonomic.STEP, Dec 2026)
//    on the 1 deg encoder grid, seat level at swivel 0 / +-90, then outlined in M3
//    (2 mm raster, opened 4 mm and set 2 mm inside the raster edge), then kept 10 mm from
//    the near-singular top-front edge of the linkage's reach, where the brakes alone would
//    hold less than 150 lbf at M3 (no gas springs). Clearances (mm):
//      mid-wheel PHU motors            35  (crashed on the chair at 7.7 mm in CAD:
//                                            cables / tolerance; 1 inch past that)
//      chassis deck + controller mount 40  (the front wheel wires lie there; the front
//                                            crank end crashed at 11.5 mm in CAD)
//      battery, PoE bracket, other     25  (1 inch)
//      base wheel linkages / wheels   100  (1 inch + ~75 mm of their own travel)
//      STEM motors / mounts / links    25  (parts that share a z band only: a constant
//                                            axial gap of a planar linkage never closes)
//    The seat's lowest point is now about y 233 (Rev D: 216), and the old firmware home
//    (170, 230) is outside: HOME goes to StemController::Config::home (120, 290).
//    kRegion is also the console's and the HMI's seat map (copies, see Rev E notes there).
//
// 3. Seat tilt from level, per M3 position: from a forward limit kForwardMin[] (front
//    down, -20 almost everywhere, -15 / -17 at the lowest rear corner) up to a recline
//    limit kReclineMax[] (front up). Same sweep and clearances, the seat at swivel 0,
//    +-45, +-90, tilt bisected to 1 deg on a 3 deg encoder grid. Each cell holds the
//    worst case found in it and half a cell around it, 1 deg inside (recline: -1,
//    forward: +1), and the recline column never rises as the seat goes down.
//    Not covered: the gas springs (not in the as-built), people / cushions / things on
//    the chair, cables that are not in the CAD (other than the two crash points above).
//
// Header-only and free of ESP-IDF so the host tests can check it.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace stem {

struct OperableRange {
  struct Point {
    float x;
    float y;
  };
  float a_min_deg{6.0f};
  float a_max_deg{90.0f};
  float tilt_min_deg{-20.0f}; ///< forward tilt limit (front down), from level, where the table allows it
  float tilt_max_deg{50.0f};  ///< recline limit (front up), from level, where the table allows it
  /// Bounding box of kRegion (M3, absolute, analysis frame, mm): a quick reject, and the log.
  float m3_x_min{-41.0f};
  float m3_x_max{291.0f};
  float m3_y_min{232.6f};
  float m3_y_max{571.0f};
  /// Grows the base region outward by this many degrees on every bound (0 = the
  /// study's collision-free bounds exactly). Does not apply to the region or tilt.
  float tolerance_deg{0.0f};

  /// The clearance region (GENERATED, see above): M3 positions, analysis frame, mm.
  static constexpr std::array<Point, 36> kRegion{{
    {-40.4f, 368.2f},
    {-41.0f, 424.3f},
    {-39.0f, 427.8f},
    {-37.0f, 460.7f},
    {-28.9f, 494.9f},
    {-14.7f, 525.5f},
    {0.4f, 544.5f},
    {24.9f, 560.8f},
    {51.3f, 569.0f},
    {86.5f, 571.0f},
    {99.2f, 568.7f},
    {102.6f, 561.6f},
    {107.5f, 558.0f},
    {153.4f, 546.7f},
    {191.1f, 533.1f},
    {221.3f, 518.7f},
    {244.4f, 506.0f},
    {248.5f, 501.6f},
    {270.8f, 459.1f},
    {287.0f, 406.7f},
    {289.0f, 379.8f},
    {291.0f, 376.3f},
    {289.0f, 321.5f},
    {281.3f, 289.2f},
    {247.6f, 285.0f},
    {209.2f, 272.8f},
    {179.1f, 258.8f},
    {140.4f, 232.6f},
    {108.6f, 244.9f},
    {88.0f, 249.0f},
    {52.0f, 249.0f},
    {39.6f, 247.0f},
    {5.5f, 235.0f},
    {-19.9f, 245.2f},
    {-24.9f, 253.1f},
    {-35.0f, 307.5f}
  }};

  // Tilt tables (GENERATED from the combined-CAD sweep, see above):
  // cell [iy][ix] covers M3 x in [kGridX0 + ix*kGridStep, +kGridStep),
  // y in [kGridY0 + iy*kGridStep, +kGridStep). Cells outside kRegion repeat a neighbour.
  static constexpr float kGridX0 = -50.0f;
  static constexpr float kGridY0 = 230.0f;
  static constexpr float kGridStep = 20.0f;
  static constexpr int kGridNx = 18;
  static constexpr int kGridNy = 18;
  static constexpr std::array<std::array<int8_t, kGridNx>, kGridNy> kReclineMax{{
      {{ 32,  24,  24,  22,  22,  24,  24,  25,  20,  20,  19,  17,  17,  15,  15,  14,  14,  23}}, // y 230..250
      {{ 32,  25,  25,  23,  23,  24,  24,  25,  24,  24,  19,  17,  17,  15,  15,  14,  14,  23}}, // y 250..270
      {{ 32,  29,  28,  28,  26,  26,  27,  27,  28,  29,  23,  17,  17,  15,  15,  14,  14,  23}}, // y 270..290
      {{ 32,  33,  33,  31,  31,  30,  30,  30,  35,  32,  27,  22,  22,  15,  15,  14,  14,  23}}, // y 290..310
      {{ 35,  39,  37,  37,  35,  35,  36,  37,  37,  37,  32,  31,  26,  25,  19,  19,  19,  23}}, // y 310..330
      {{ 43,  43,  40,  40,  40,  39,  39,  40,  42,  40,  36,  35,  30,  30,  29,  23,  23,  23}}, // y 330..350
      {{ 47,  47,  45,  45,  44,  44,  45,  48,  47,  44,  44,  40,  38,  34,  32,  30,  30,  27}}, // y 350..370
      {{ 50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  44,  43,  42,  37,  35,  34,  34,  30}}, // y 370..390
      {{ 50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  47,  45,  43,  38,  36,  36,  30}}, // y 390..410
      {{ 50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  48,  46,  44,  42,  42,  30}}, // y 410..430
      {{ 50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  47,  44,  44,  30}}, // y 430..450
      {{ 50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  47,  47,  30}}, // y 450..470
      {{ 50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  47,  30}}, // y 470..490
      {{ 50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  47,  30}}, // y 490..510
      {{ 50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  47,  30}}, // y 510..530
      {{ 50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  47,  30}}, // y 530..550
      {{ 50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  47,  30}}, // y 550..570
      {{ 50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  50,  47,  30}}, // y 570..590
      // x: -50 -30 -10 10 30 50 70 90 110 130 150 170 190 210 230 250 270 290 (cell start)
  }};
  static constexpr std::array<std::array<int8_t, kGridNx>, kGridNy> kForwardMin{{
      {{-20, -15, -15, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20}}, // y 230..250
      {{-20, -17, -17, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20}}, // y 250..270
      {{-20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20}}, // y 270..290
      {{-20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20}}, // y 290..310
      {{-20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20}}, // y 310..330
      {{-20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20}}, // y 330..350
      {{-20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20}}, // y 350..370
      {{-20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20}}, // y 370..390
      {{-20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20}}, // y 390..410
      {{-20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20}}, // y 410..430
      {{-20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20}}, // y 430..450
      {{-20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20}}, // y 450..470
      {{-20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20}}, // y 470..490
      {{-20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20}}, // y 490..510
      {{-20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20}}, // y 510..530
      {{-20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20}}, // y 530..550
      {{-20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20}}, // y 550..570
      {{-20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20, -20}}, // y 570..590
      // x: -50 -30 -10 10 30 50 70 90 110 130 150 170 190 210 230 250 270 290 (cell start)
  }};

  static float b_lower(float a) { return std::max(-47.0f, 0.6f * a - 96.0f); }
  static float b_upper(float a) { return std::min({12.0f, 1.9f * a - 34.0f, 70.0f - 1.25f * a}); }

  /// Base linkage (rear + front pairs), in calibrated encoder angles a = enc101, b = enc103.
  bool base_contains(float a, float b) const {
    if (!std::isfinite(a) || !std::isfinite(b)) {
      return false;
    }
    const float t = tolerance_deg;
    return a >= a_min_deg - t && a <= a_max_deg + t && b >= b_lower(a) - t && b <= b_upper(a) + t;
  }

  /// M3 (absolute, analysis frame) inside the clearance region kRegion (edges count as
  /// inside to within float rounding). Named "window" since Rev D, when it was a box.
  bool window_contains(float m3_x, float m3_y) const {
    if (!std::isfinite(m3_x) || !std::isfinite(m3_y) || m3_x < m3_x_min || m3_x > m3_x_max ||
        m3_y < m3_y_min || m3_y > m3_y_max) {
      return false;
    }
    bool in = false;
    for (size_t i = 0, j = kRegion.size() - 1; i < kRegion.size(); j = i++) {
      const Point &p = kRegion[i];
      const Point &q = kRegion[j];
      if ((p.y > m3_y) != (q.y > m3_y) && m3_x < (q.x - p.x) * (m3_y - p.y) / (q.y - p.y) + p.x) {
        in = !in;
      }
    }
    return in;
  }

  /// Recline limit (deg from level) with M3 at (m3_x, m3_y); NAN outside the region.
  float tilt_max_at(float m3_x, float m3_y) const {
    if (!window_contains(m3_x, m3_y)) {
      return NAN;
    }
    const int ix = std::clamp(static_cast<int>((m3_x - kGridX0) / kGridStep), 0, kGridNx - 1);
    const int iy = std::clamp(static_cast<int>((m3_y - kGridY0) / kGridStep), 0, kGridNy - 1);
    return std::min(tilt_max_deg, static_cast<float>(kReclineMax[iy][ix]));
  }

  /// Forward tilt limit (deg from level, negative = front down) at (m3_x, m3_y); NAN outside.
  float tilt_min_at(float m3_x, float m3_y) const {
    if (!window_contains(m3_x, m3_y)) {
      return NAN;
    }
    const int ix = std::clamp(static_cast<int>((m3_x - kGridX0) / kGridStep), 0, kGridNx - 1);
    const int iy = std::clamp(static_cast<int>((m3_y - kGridY0) / kGridStep), 0, kGridNy - 1);
    return std::max(tilt_min_deg, static_cast<float>(kForwardMin[iy][ix]));
  }

  /// Tilt inside the global limits (-20..+50), whatever the pose: a quick pre-check only.
  bool tilt_contains(float tilt_deg) const {
    return std::isfinite(tilt_deg) && tilt_deg >= tilt_min_deg && tilt_deg <= tilt_max_deg;
  }

  /// Tilt allowed with M3 at (m3_x, m3_y).
  bool tilt_contains(float tilt_deg, float m3_x, float m3_y) const {
    const float hi = tilt_max_at(m3_x, m3_y);
    const float lo = tilt_min_at(m3_x, m3_y);
    return tilt_contains(tilt_deg) && std::isfinite(hi) && std::isfinite(lo) && tilt_deg <= hi &&
           tilt_deg >= lo;
  }

  /// The whole check: pair angles in Pair order (M1_Seat, M2_Seat, M3_Seat; primary
  /// motors 92 / 94 / 106), the seat tilt from level that the seat pair encodes,
  /// and M3 (absolute, analysis frame; IkSolution::m3 of those pairs).
  bool contains(const std::array<float, 3> &pair_deg, float tilt_deg, float m3_x,
                float m3_y) const {
    return base_contains(-pair_deg[0], -pair_deg[1]) && window_contains(m3_x, m3_y) &&
           tilt_contains(tilt_deg, m3_x, m3_y);
  }
};

} // namespace stem

#pragma once

// Lift Drive - Holonomic base: planar kinematics and limit checks of the 6 wheel
// linkages, in the CAD frame of Ken's STEP (mm, degrees; x along the chassis with
// front = -x, y up, ground at y ~ -2). See Geometry.md. Host-testable: no ESP-IDF.
//
// Corners: one 4-bar per wheel, described in the front-left (canonical) frame. Its
// state is the slider s = crank change from the CAD pose, + = wheel UP (crank angle
// = kCrankCad - s). The rear corners mirror x, the right side mirrors z, so every
// corner uses the same s convention.
//
// Middles: one 5-bar per side (same xy both sides). Its state is the two absolute
// crank angles a1 (front, 90..270) and a2 (rear, -90..90), CAD xy view.
//
// Every check here REFUSES (returns a reason); nothing clamps.

#include <algorithm>
#include <array>
#include <tuple>
#include <cmath>
#include <mutex>
#include <optional>
#include <string_view>

#include "clear3d_data.hpp"
#include "mid_clear_grid.hpp"

namespace base {

struct Vec2 {
  double x{0}, y{0};
};
inline Vec2 operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
inline Vec2 operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
inline double norm(Vec2 v) { return std::hypot(v.x, v.y); }
inline double deg_of(Vec2 v) { return std::atan2(v.y, v.x) * 180.0 / M_PI; }
inline Vec2 polar(double r, double deg) {
  const double a = deg * M_PI / 180.0;
  return {r * std::cos(a), r * std::sin(a)};
}
inline Vec2 rotate(Vec2 p, double deg, Vec2 o) {
  const double a = deg * M_PI / 180.0, c = std::cos(a), s = std::sin(a);
  const Vec2 d = p - o;
  return {o.x + c * d.x - s * d.y, o.y + s * d.x + c * d.y};
}
/// Wrap an angle (difference) into [-180, 180).
inline double wrap180(double d) { return d - 360.0 * std::floor((d + 180.0) / 360.0); }

/// The two intersections of circle (c1, r1) and circle (c2, r2), or nullopt.
inline std::optional<std::array<Vec2, 2>> circle_circle(Vec2 c1, double r1, Vec2 c2, double r2) {
  const double d = norm(c2 - c1);
  if (d > r1 + r2 || d < std::fabs(r1 - r2) || d == 0.0)
    return std::nullopt;
  const double a = (d * d + r1 * r1 - r2 * r2) / (2 * d);
  const double h = std::sqrt(std::max(r1 * r1 - a * a, 0.0));
  const Vec2 v{(c2.x - c1.x) / d, (c2.y - c1.y) / d};
  const Vec2 m{c1.x + a * v.x, c1.y + a * v.y};
  return std::array<Vec2, 2>{Vec2{m.x - h * v.y, m.y + h * v.x}, Vec2{m.x + h * v.y, m.y - h * v.x}};
}

/// Distance from p to segment a-b.
inline double point_segment(Vec2 p, Vec2 a, Vec2 b) {
  const Vec2 d = b - a;
  const double len2 = d.x * d.x + d.y * d.y;
  double t = len2 > 0 ? ((p.x - a.x) * d.x + (p.y - a.y) * d.y) / len2 : 0.0;
  t = std::clamp(t, 0.0, 1.0);
  return norm(Vec2{a.x + t * d.x, a.y + t * d.y} - p);
}
inline double segment_segment(Vec2 a, Vec2 b, Vec2 c, Vec2 d) {
  return std::min(std::min(point_segment(a, c, d), point_segment(b, c, d)),
                  std::min(point_segment(c, a, b), point_segment(d, a, b)));
}

// ---------------------------------------------------------------------------
// Corner 4-bar (front-left canonical)
// ---------------------------------------------------------------------------
namespace corner {
inline constexpr Vec2 kO{-325.0, 160.7};    ///< motor axis
inline constexpr Vec2 kA{-235.0, 110.7};    ///< rocker pivot
inline constexpr Vec2 kC0{-354.7, 245.7};   ///< crank pin, CAD pose
inline constexpr Vec2 kD0{-260.4, 278.8};   ///< rocker pin, CAD pose
inline constexpr Vec2 kF10{-393.5, 156.5};  ///< fork pin, CAD pose
inline constexpr Vec2 kW0{-483.4, 106.1};   ///< wheel center, CAD pose
inline constexpr Vec2 kP{-235.0, 155.7};    ///< lever (parallel link) pivot
/// Lower / upper slider limits (deg from the CAD pose, + = wheel up).
/// Upper: +44.0 (Rev M, 2026-12-02): at the old +49.58 FWD pose the corner hit itself near the top
/// of its travel (the mirror of the bottom contact; the front corners stalled at the torque limit).
/// Ken (CAD): 5 mm less wheel lift clears. Lift is ~1 mm/deg there: 63.5 mm at +49.58, 58.1 mm
/// at +44.0. The 3D clearance check still guards the 5-bar.
/// Lowest corner pose: s -154.70 is where the Linkage Drive Link and the Swing Arm Linkage Front
/// Plate meet (tangent in Jon's CAD, 2026-12-01; was -165, swing plate on the lever). The usable
/// minimum keeps a 3 deg guard on top of it.
inline constexpr double kAbsMinS = -154.70;
inline constexpr double kMinGuardDeg = 3.0;
inline constexpr double kMinS = kAbsMinS + kMinGuardDeg;  // -151.70
inline constexpr double kMaxS = 44.0; ///< Rev M (was +50, Jon's CAD FWD pose +49.58; before that +33)

/// The drive link's outline at the CAD pose (canonical frame), from the STEP.
inline constexpr std::array<Vec2, 30> kLinkPoly{{
    {-377.5, 234.43},  {-379.53, 240.21}, {-380.12, 246.3},  {-379.23, 252.36}, {-376.92, 258.03},
    {-373.31, 262.98}, {-368.63, 266.93}, {-363.14, 269.64}, {-268.79, 302.78}, {-263.25, 304.06},
    {-257.56, 304.06}, {-252.02, 302.81}, {-246.89, 300.34}, {-242.44, 296.8},  {-238.89, 292.36},
    {-236.41, 287.24}, {-235.14, 281.7},  {-235.13, 276.01}, {-236.39, 270.46}, {-238.85, 265.33},
    {-242.39, 260.88}, {-246.84, 257.33}, {-251.96, 254.86}, {-346.3, 221.71},  {-352.28, 220.39},
    {-358.4, 220.54},  {-364.31, 222.16}, {-369.66, 225.13}, {-374.14, 229.31}, {-377.5, 234.43},
}};

inline double crank_cad_deg() { return deg_of(kC0 - kO); } // 109.26

struct Pose {
  double s{0};
  Vec2 c, d, w; ///< crank pin, rocker pin, wheel center (canonical frame)
  double link_deg{0}; ///< drive link rotation from the CAD pose
  double rocker_deg{0}; ///< swing arm (and lever) rotation from the CAD pose
};

/// Forward kinematics; nullopt if the 4-bar cannot assemble.
inline std::optional<Pose> solve(double s) {
  const double rc = norm(kC0 - kO), rl = norm(kD0 - kC0), rr = norm(kD0 - kA);
  const auto cross = [](Vec2 d, Vec2 c) { return (d.x - kA.x) * (c.y - kA.y) - (d.y - kA.y) * (c.x - kA.x); };
  const double branch = std::copysign(1.0, cross(kD0, kC0));
  Pose p;
  p.s = s;
  p.c = kO + polar(rc, crank_cad_deg() - s);
  const auto sol = circle_circle(kA, rr, p.c, rl);
  if (!sol)
    return std::nullopt;
  p.d = std::copysign(1.0, cross((*sol)[0], p.c)) == branch ? (*sol)[0] : (*sol)[1];
  const double dph = deg_of(p.d - kA) - deg_of(kD0 - kA);
  const Vec2 f1 = rotate(kF10, dph, kA);
  p.w = kW0 + (f1 - kF10);
  p.link_deg = deg_of(p.d - p.c) - deg_of(kD0 - kC0);
  p.rocker_deg = dph;
  return p;
}

/// The drive link outline at a pose (canonical frame).
inline std::array<Vec2, 30> link_outline(const Pose &p) {
  std::array<Vec2, 30> out{};
  for (size_t i = 0; i < out.size(); ++i)
    out[i] = rotate(kLinkPoly[i], p.link_deg, kC0) + (p.c - kC0);
  return out;
}
} // namespace corner

// ---------------------------------------------------------------------------
// Middle 5-bar
// ---------------------------------------------------------------------------
namespace mid {
inline constexpr Vec2 kM1{-65.0, 260.7}; ///< front motor axis
inline constexpr Vec2 kM2{65.0, 260.7};  ///< rear motor axis
inline constexpr double kCrank = 160.01;
inline constexpr double kLink = 235.03;
inline constexpr Vec2 kH0{0.0, 118.8};     ///< axle, CAD pose
inline constexpr double kA1Cad = 198.55;   ///< front crank, CAD pose
inline constexpr double kA2Cad = -18.55;   ///< rear crank, CAD pose
inline constexpr double kWheelRadius = 120.75;
inline constexpr double kBaseUnderside = 76.0; ///< the wheel bottom stays at or below this
/// How far the axle may sit above the lower elbow (near-flat link, Jon's FWD-mode CAD has 2 mm).
inline constexpr double kOverCentreMm = 5.0;
inline constexpr double kA1Min = 90.0, kA1Max = 270.0; ///< front crank: +-90 of horizontal, outward
inline constexpr double kA2Min = -90.0, kA2Max = 90.0; ///< rear crank

struct Pose {
  double a1{0}, a2{0};
  Vec2 j1, j2, h; ///< front elbow, rear elbow, axle
};

/// Forward kinematics (wheel below the bars); nullopt if the links cannot close.
inline std::optional<Pose> solve(double a1, double a2) {
  Pose p;
  p.a1 = a1;
  p.a2 = a2;
  p.j1 = kM1 + polar(kCrank, a1);
  p.j2 = kM2 + polar(kCrank, a2);
  const auto sol = circle_circle(p.j1, kLink, p.j2, kLink);
  if (!sol)
    return std::nullopt;
  p.h = (*sol)[0].y < (*sol)[1].y ? (*sol)[0] : (*sol)[1];
  return p;
}

/// Grid lookup: '1' clear, '0' blocked, '-' outside / not assembled.
inline char grid_at(double a1, double a2) {
  const int i = static_cast<int>(std::lround(a1)) - 90, j = static_cast<int>(std::lround(a2)) + 90;
  if (i < 0 || i >= detail::kMidGridSize || j < 0 || j >= detail::kMidGridSize)
    return '-';
  return detail::kMidGrid[i * detail::kMidGridSize + j];
}
/// The grid was swept for one side; the mirror term covers the other end's hardware.
inline bool blocked(double a1, double a2) {
  return grid_at(a1, a2) == '0' || grid_at(180.0 - a2, 180.0 - a1) == '0';
}
} // namespace mid

// ---------------------------------------------------------------------------
// Corner vs same-side 5-bar clearance, from Jon's 3D CAD (Rev I, 2026-12-01)
// ---------------------------------------------------------------------------
// Every corner and middle part was sliced in z (clear3d_data.hpp); for each part pair that
// overlaps in z, both parts' outlines within that z band are kept. Planar motion: the real 3D gap
// of such a pair is the 2D distance of those outlines, here moved by each part's body
// (corner: crank, drive link, swing arm, lever, fork + wheel, fixed; middle: two cranks, two links,
// fixed). Parts that do not overlap in z (stacked in different planes) are not checked: they pass
// each other by design. The outlines are grown 0.25 mm, so the gap reads up to ~0.5 mm low.
namespace clearance {
inline constexpr double kMinGapMm = 2.0; ///< Jon, 2026-12-01 (was 3.5 with the 2D estimate)

struct Xf {
  float c{1}, s{0}, tx{0}, ty{0};
  void apply(float x, float y, float &ox, float &oy) const { ox = c * x - s * y + tx; oy = s * x + c * y + ty; }
};
inline Xf xf_rot(double deg, Vec2 o, Vec2 then = {0, 0}) { // rotate about o, then translate
  const double a = deg * M_PI / 180.0;
  Xf t{static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)), 0, 0};
  t.tx = static_cast<float>(o.x - (t.c * o.x - t.s * o.y) + then.x);
  t.ty = static_cast<float>(o.y - (t.s * o.x + t.c * o.y) + then.y);
  return t;
}
inline Xf xf_mirror_x(Xf t) { return {t.c, -t.s, -t.tx, t.ty}; } // x -> -x on both sides

/// The 6 corner body motions (canonical frame), from the CAD pose to slider s.
inline std::optional<std::array<Xf, 6>> corner_xf(double s, bool rear) {
  const auto p = corner::solve(s);
  if (!p)
    return std::nullopt;
  std::array<Xf, 6> t{xf_rot(-s, corner::kO), xf_rot(p->link_deg, corner::kC0, p->c - corner::kC0),
                      xf_rot(p->rocker_deg, corner::kA), xf_rot(p->rocker_deg, corner::kP),
                      xf_rot(0, {0, 0}, p->w - corner::kW0), Xf{}};
  if (rear)
    for (auto &x : t) x = xf_mirror_x(x);
  return t;
}
/// The 5 middle body motions, from the CAD pose (kA1Cad, kA2Cad) to (a1, a2).
inline std::optional<std::array<Xf, 5>> mid_xf(double a1, double a2) {
  const auto m = mid::solve(a1, a2), m0 = mid::solve(mid::kA1Cad, mid::kA2Cad);
  if (!m || !m0)
    return std::nullopt;
  const double l1 = deg_of(m->h - m->j1) - deg_of(m0->h - m0->j1), l2 = deg_of(m->h - m->j2) - deg_of(m0->h - m0->j2);
  return std::array<Xf, 5>{xf_rot(a1 - mid::kA1Cad, mid::kM1), xf_rot(a2 - mid::kA2Cad, mid::kM2),
                           xf_rot(l1, m0->j1, m->j1 - m0->j1), xf_rot(l2, m0->j2, m->j2 - m0->j2), Xf{}};
}

namespace detail {
inline float seg_point(float px, float py, float ax, float ay, float bx, float by) {
  const float dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
  float t = l2 > 0 ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0.0f;
  t = std::clamp(t, 0.0f, 1.0f);
  const float ex = ax + t * dx - px, ey = ay + t * dy - py;
  return std::sqrt(ex * ex + ey * ey);
}
inline bool crosses(float ax, float ay, float bx, float by, float cx, float cy, float dx, float dy) {
  const auto o = [](float px, float py, float qx, float qy, float rx, float ry) {
    return (qx - px) * (ry - py) - (qy - py) * (rx - px);
  };
  const float d1 = o(cx, cy, dx, dy, ax, ay), d2 = o(cx, cy, dx, dy, bx, by);
  const float d3 = o(ax, ay, bx, by, cx, cy), d4 = o(ax, ay, bx, by, dx, dy);
  return ((d1 > 0) != (d2 > 0)) && ((d3 > 0) != (d4 > 0));
}
inline bool inside(float px, float py, const float (*v)[2], int n) {
  bool in = false;
  for (int i = 0, j = n - 1; i < n; j = i++)
    if ((v[i][1] > py) != (v[j][1] > py) && px < (v[j][0] - v[i][0]) * (py - v[i][1]) / (v[j][1] - v[i][1]) + v[i][0])
      in = !in;
  return in;
}
/// 2D distance between two closed polygons (0 if they overlap), exact below `cap`; at or above
/// `cap` it may return any value >= cap (edges farther than cap from the other polygon's box are
/// skipped).
inline float poly_dist(const float (*a)[2], int na, const float (*b)[2], int nb, float cap) {
  float alo[2] = {1e9f, 1e9f}, ahi[2] = {-1e9f, -1e9f}, blo[2] = {1e9f, 1e9f}, bhi[2] = {-1e9f, -1e9f};
  for (int i = 0; i < na; ++i)
    for (int k = 0; k < 2; ++k) { alo[k] = std::min(alo[k], a[i][k]); ahi[k] = std::max(ahi[k], a[i][k]); }
  for (int i = 0; i < nb; ++i)
    for (int k = 0; k < 2; ++k) { blo[k] = std::min(blo[k], b[i][k]); bhi[k] = std::max(bhi[k], b[i][k]); }
  for (int k = 0; k < 2; ++k)
    if (alo[k] > bhi[k] + cap || blo[k] > ahi[k] + cap)
      return cap; // the boxes are already cap apart
  if (inside(a[0][0], a[0][1], b, nb) || inside(b[0][0], b[0][1], a, na))
    return 0.0f;
  // only the edges that come within cap of the other polygon's box can matter
  uint8_t ea[128], eb[128];
  int nea = 0, neb = 0;
  const auto near = [cap](const float *p, const float *q, const float *lo, const float *hi) {
    for (int k = 0; k < 2; ++k)
      if (std::min(p[k], q[k]) > hi[k] + cap || std::max(p[k], q[k]) < lo[k] - cap)
        return false;
    return true;
  };
  for (int i = 0; i < na; ++i)
    if (near(a[i], a[(i + 1) % na], blo, bhi)) ea[nea++] = i;
  for (int j = 0; j < nb; ++j)
    if (near(b[j], b[(j + 1) % nb], alo, ahi)) eb[neb++] = j;
  float best = cap;
  for (int u = 0; u < nea; ++u) {
    const auto *p = a[ea[u]], *q = a[(ea[u] + 1) % na];
    for (int v = 0; v < neb; ++v) {
      const auto *r = b[eb[v]], *t = b[(eb[v] + 1) % nb];
      if (crosses(p[0], p[1], q[0], q[1], r[0], r[1], t[0], t[1]))
        return 0.0f;
      best = std::min({best, seg_point(p[0], p[1], r[0], r[1], t[0], t[1]), seg_point(q[0], q[1], r[0], r[1], t[0], t[1]),
                       seg_point(r[0], r[1], p[0], p[1], q[0], q[1]), seg_point(t[0], t[1], p[0], p[1], q[0], q[1])});
    }
  }
  return best;
}
} // namespace detail

struct Gap {
  double mm{0};
  const char *pair{""}; ///< the closest part pair
};
/// Smallest 3D gap (mm) between a corner at slider s and its same-side middle at (a1, a2), or
/// nullopt if a linkage cannot assemble. `cap`: stop refining once every pair is known to be
/// at least this far (the result is then >= cap).
inline std::optional<Gap> corner_to_mid_gap(double s, double a1, double a2, bool rear, bool right, double cap = 40.0) {
  const auto ct = corner_xf(s, rear);
  const auto mt = mid_xf(a1, a2);
  if (!ct || !mt)
    return std::nullopt;
  const int g = (right ? 2 : 0) + (rear ? 1 : 0);
  Gap best{cap, ""};
  // scratch kept off the task stacks (the watchdog and module tasks call this); one at a time
  static std::mutex scratch_mutex;
  static float buf_a[128][2], buf_b[128][2];
  std::lock_guard scratch_lock(scratch_mutex);
  for (int k = c3::kGroup[g]; k < c3::kGroup[g + 1]; ++k) {
    const auto &pr = c3::kPairs[k];
    const Xf &ta = (*ct)[pr.cbody], &tb = (*mt)[pr.mbody];
    for (int ia = 0; ia < pr.an; ++ia) {
      const auto &pa = c3::kPolys[c3::kIdx[pr.a0 + ia]];
      float ax, ay;
      ta.apply(pa.cx, pa.cy, ax, ay);
      for (int ib = 0; ib < pr.bn; ++ib) {
        const auto &pb = c3::kPolys[c3::kIdx[pr.b0 + ib]];
        float bx, by;
        tb.apply(pb.cx, pb.cy, bx, by);
        if (std::hypot(ax - bx, ay - by) - pa.r - pb.r >= best.mm)
          continue; // the bounding circles are already farther than the best so far
        const int na = std::min<int>(pa.count, 128), nb = std::min<int>(pb.count, 128);
        for (int i = 0; i < na; ++i) ta.apply(c3::kPts[pa.first + i][0], c3::kPts[pa.first + i][1], buf_a[i][0], buf_a[i][1]);
        for (int i = 0; i < nb; ++i) tb.apply(c3::kPts[pb.first + i][0], c3::kPts[pb.first + i][1], buf_b[i][0], buf_b[i][1]);
        const double d = detail::poly_dist(buf_a, na, buf_b, nb, static_cast<float>(best.mm));
        if (d < best.mm)
          best = {d, pr.name};
      }
    }
  }
  return best;
}
} // namespace clearance

// ---------------------------------------------------------------------------
// Whole-side checks (a side = front corner + middle + rear corner)
// ---------------------------------------------------------------------------
struct SidePose {
  double front_s{0};
  double a1{0}, a2{0};
  double rear_s{0};
  bool right{false}; ///< right side (its 5-bar is the left one turned 180 deg: other parts face the corners)
  /// Corner travel this check uses. The travel itself unless a corner was found outside it (after a
  /// limit change, a stall, a push): then its RECOVERY bound (Rev N), its own reading +0.5 deg,
  /// tightening as it comes back, so it may move back in but never further out (BaseController).
  double front_lo{corner::kMinS}, front_hi{corner::kMaxS};
  double rear_lo{corner::kMinS}, rear_hi{corner::kMaxS};
};

/// Corner calibration grace: the corners are set up by hand to about +-3 deg, so the
/// corner-to-5-bar clearance must hold anywhere within +-this of the measured s.
inline constexpr double kCornerGraceDeg = 3.0;
/// How far a linkage that is NOT being commanded may sit past a limit without blocking a command
/// (arrival overshoot up to 0.3 deg, brake settle): angles in deg, clearance in mm. Also the
/// watchdog's margin while something moves. Without it a side parked exactly on a limit can deadlock.
inline constexpr double kSettleSlackDeg = 2.0;
inline constexpr double kSettleSlackMm = 1.0;

/// Smallest gap for a corner anywhere in s +- grace (5 samples).
inline std::optional<clearance::Gap> corner_to_mid_gap_with_grace(double s, double a1, double a2, bool rear,
                                                                  bool right, double grace, double cap = 40.0) {
  std::optional<clearance::Gap> worst;
  for (const double k : {0.0, -1.0, 1.0, -0.5, 0.5}) {
    const auto g = clearance::corner_to_mid_gap(s + k * grace, a1, a2, rear, right, worst ? worst->mm : cap);
    if (!g)
      return std::nullopt;
    if (!worst || g->mm < worst->mm)
      worst = *g;
  }
  return worst;
}

/// nullopt = allowed; otherwise the first reason it is refused. `grace` widens the
/// corner-to-5-bar clearance check to s +- grace on both corners (travel limits stay
/// on the measured s).
inline std::optional<std::string_view> check_side(const SidePose &p, double grace = kCornerGraceDeg,
                                                  double slack_deg = 0.0, double slack_mm = 0.0) {
  for (const auto &[s, lo, hi] : {std::tuple{p.front_s, p.front_lo, p.front_hi}, std::tuple{p.rear_s, p.rear_lo, p.rear_hi}}) {
    if (!(s >= lo - slack_deg && s <= hi + slack_deg))
      return "corner outside its travel (-151.7 .. +44 deg)";
    if (!corner::solve(s))
      return "corner 4-bar cannot assemble";
  }
  if (!(p.a1 >= mid::kA1Min - slack_deg && p.a1 <= mid::kA1Max + slack_deg))
    return "front 5-bar crank outside 90 .. 270 deg";
  if (!(p.a2 >= mid::kA2Min - slack_deg && p.a2 <= mid::kA2Max + slack_deg))
    return "rear 5-bar crank outside -90 .. 90 deg";
  const auto m = mid::solve(p.a1, p.a2);
  if (!m)
    return "5-bar links cannot close";
  if (m->h.y > std::min(m->j1.y, m->j2.y) + mid::kOverCentreMm)
    return "5-bar over centre (axle more than 5 mm above an elbow)";
  if (m->h.y - mid::kWheelRadius > mid::kBaseUnderside)
    return "middle wheel bottom above the base underside";
  // corner vs 5-bar (3D CAD clearance, Rev I; replaces the 2D estimate and the tire / pin grid)
  const double need = clearance::kMinGapMm - slack_mm;
  const auto gf = corner_to_mid_gap_with_grace(p.front_s, p.a1, p.a2, false, p.right, grace, need + 0.5);
  const auto gr = corner_to_mid_gap_with_grace(p.rear_s, p.a1, p.a2, true, p.right, grace, need + 0.5);
  if (!gf || !gr)
    return "clearance check failed";
  if (gf->mm < need)
    return "front corner within 2 mm of the 5-bar (3D CAD, within the +-3 deg corner grace)";
  if (gr->mm < need)
    return "rear corner within 2 mm of the 5-bar (3D CAD, within the +-3 deg corner grace)";
  return std::nullopt;
}

/// Which parts of a side a command moves.
struct Moving {
  bool front = false, mid = false, rear = false;
};

/// The check for a command. `end` = the side after the command (live values for what it does not
/// move). Strictly allowed -> ok. Otherwise it is still ok when the refusal comes only from parts the
/// command does not move sitting just past a limit: the end pose with those parts put back onto
/// their travel / crank range passes strictly, and the end pose as it is passes within the settle
/// slack. The commanded parts themselves always have to pass strictly.
inline std::optional<std::string_view> check_command(const SidePose &end, Moving mv) {
  const auto strict = check_side(end);
  if (!strict)
    return std::nullopt;
  SidePose clamped = end;
  if (!mv.front) clamped.front_s = std::clamp(clamped.front_s, end.front_lo, end.front_hi);
  if (!mv.rear) clamped.rear_s = std::clamp(clamped.rear_s, end.rear_lo, end.rear_hi);
  if (!mv.mid) {
    clamped.a1 = std::clamp(clamped.a1, mid::kA1Min, mid::kA1Max);
    clamped.a2 = std::clamp(clamped.a2, mid::kA2Min, mid::kA2Max);
  }
  if (check_side(clamped) || check_side(end, kCornerGraceDeg, kSettleSlackDeg, kSettleSlackMm))
    return strict;
  return std::nullopt;
}

// ---------------------------------------------------------------------------
// Level plane: every wheel bottom on one height (the "all 6 heights" move)
// ---------------------------------------------------------------------------
namespace level {
/// Corner tire radius: the CAD ground (y -1.95, middle tire under its axle) under the corner
/// wheel centre at the CAD pose. Derived, not measured.
inline constexpr double kCornerWheelR = corner::kW0.y - (mid::kH0.y - mid::kWheelRadius); // 108.05

inline std::optional<double> corner_bottom(double s) {
  const auto p = corner::solve(s);
  if (!p)
    return std::nullopt;
  return p->w.y - kCornerWheelR;
}
/// Corner s whose wheel bottom is at y (the bottom rises with s over the travel); searched
/// within the travel plus the settle slack.
inline std::optional<double> corner_s_for_bottom(double y) {
  double lo = corner::kMinS - kSettleSlackDeg, hi = corner::kMaxS + kSettleSlackDeg;
  const auto blo = corner_bottom(lo), bhi = corner_bottom(hi);
  if (!blo || !bhi || y < *blo || y > *bhi)
    return std::nullopt;
  for (int i = 0; i < 60; ++i) {
    const double m = 0.5 * (lo + hi);
    const auto b = corner_bottom(m);
    if (!b)
      return std::nullopt;
    (*b < y ? lo : hi) = m;
  }
  return 0.5 * (lo + hi);
}
inline std::optional<double> mid_bottom(double a1, double a2) {
  const auto p = mid::solve(a1, a2);
  if (!p)
    return std::nullopt;
  return p->h.y - mid::kWheelRadius;
}
/// 5-bar inverse kinematics: cranks (a1 in 0..360, a2 in -180..180) putting the axle at h;
/// elbows outward (front elbow on the -x side, rear on the +x side), as in the CAD.
inline std::optional<std::array<double, 2>> mid_ik(Vec2 h) {
  const auto s1 = circle_circle(mid::kM1, mid::kCrank, h, mid::kLink);
  const auto s2 = circle_circle(mid::kM2, mid::kCrank, h, mid::kLink);
  if (!s1 || !s2)
    return std::nullopt;
  const Vec2 j1 = (*s1)[0].x < (*s1)[1].x ? (*s1)[0] : (*s1)[1];
  const Vec2 j2 = (*s2)[0].x > (*s2)[1].x ? (*s2)[0] : (*s2)[1];
  double a1 = deg_of(j1 - mid::kM1);
  if (a1 < 0)
    a1 += 360.0;
  return std::array<double, 2>{a1, wrap180(deg_of(j2 - mid::kM2))};
}
} // namespace level

} // namespace base

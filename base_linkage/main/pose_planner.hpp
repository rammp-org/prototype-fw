#pragma once
// Preset poses and the Go planner, ported from the web console (web/src/app.js: presetPose,
// pathProblem, the two-step order, midRamp, rampPlan) so a pose request runs on the board
// (2026-12-02). Same rules, same numbers, same order of checks: test/pose_host_test.cpp
// compares this against the console's own code (test/pose_ref/).
//
// - A plan is a list of stages. A stage moves some linkages together, every one along the straight
//   joint-space line from where it is to the stage goal, so they arrive together. Every stage's
//   line is checked with check_side on both sides (0.25 deg samples, settle slack, recovery
//   travel), like the console before it sends a Go.
// - Order: a straight line that crosses a limit is tried as two steps (middles first, then
//   corners; or the other way round). A middle wheel that must leave or meet the ground at a
//   different fore/aft position is ramped (Geometry.md section 8): it lifts / lands vertically, as
//   high as the over-centre limit allows, then moves along that limit; wheels coming down move
//   first, wheels going up after, so four wheels stay on the ground.
// - Pure: no ESP-IDF, no motors. PoseRunner executes a plan and re-checks every stage from the
//   live pose before it sends it; BaseController re-checks every command and its watchdog
//   follows every move.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "base_geometry.hpp"

namespace base::poses {

/// The six linkages in console order: corners FL, FR, RL, RR (= move_corner's index), middles
/// L, R (= Side). Middle cranks are absolute (a1 front, a2 rear), as move_mid takes them.
struct Pose6 {
  std::array<double, 4> s{};                  ///< corner s, deg
  std::array<std::array<double, 2>, 2> a{};   ///< [L/R][a1, a2], deg
};
enum Key : uint8_t { FL = 0, FR = 1, RL = 2, RR = 3, ML = 4, MR = 5 };
inline constexpr std::array<Key, 6> kAllKeys{FL, FR, RL, RR, ML, MR};
inline bool is_mid(Key k) { return k >= ML; }
inline const char *key_name(Key k) {
  static constexpr const char *n[] = {"FL", "FR", "RL", "RR", "ML", "MR"};
  return n[k];
}
using Keys = std::vector<Key>;

struct Stage {
  Keys keys;  ///< the linkages this stage moves
  Pose6 goal; ///< the whole pose at the end of the stage
};
using Plan = std::vector<Stage>;

// ---- constants (app.js) ----
inline constexpr double kPathStepDeg = 0.25;  ///< PATH_STEP
inline constexpr double kArriveDeg = 0.5;     ///< ARRIVE_DEG: a linkage this close is not moved
inline constexpr double kRecoverMarginDeg = 0.5;
inline constexpr double kGroundBandMm = 3.0;  ///< a middle wheel this close to the corner ground is down
inline constexpr double kRampStepMm = 10.0;
inline constexpr double kRampMarginMm = 1.0;
inline constexpr double kRampMinDxMm = 2.0;
inline constexpr double kRampClearMm = 10.0;
inline constexpr double kRampDipMm = 5.0;
inline constexpr double kHomeDropMm = 127.0;  ///< console "home": wheel bottoms 5 in below the plate

// ---- helpers ----
inline double val_err(const Pose6 &a, const Pose6 &b, Key k) {
  if (!is_mid(k))
    return std::fabs(a.s[k] - b.s[k]);
  const auto &x = a.a[k - ML], &y = b.a[k - ML];
  return std::max(std::fabs(x[0] - y[0]), std::fabs(x[1] - y[1]));
}
inline void set_key(Pose6 &p, Key k, const Pose6 &from) {
  if (is_mid(k))
    p.a[k - ML] = from.a[k - ML];
  else
    p.s[k] = from.s[k];
}
inline Pose6 lerp(const Pose6 &a, const Pose6 &b, double t) {
  Pose6 p;
  for (int i = 0; i < 4; ++i)
    p.s[i] = a.s[i] + t * (b.s[i] - a.s[i]);
  for (int m = 0; m < 2; ++m)
    for (int i = 0; i < 2; ++i)
      p.a[m][i] = a.a[m][i] + t * (b.a[m][i] - a.a[m][i]);
  return p;
}

/// Corner travel used by the checks: the travel, or a recovery bound for a corner outside it
/// (app.js recoveryBounds: may come back in, never go further out).
struct Bounds {
  std::array<double, 4> lo{}, hi{};
};
inline Bounds recovery_bounds(const Pose6 &p) {
  Bounds b;
  for (int i = 0; i < 4; ++i) {
    const double s = p.s[i];
    b.lo[i] = s < corner::kMinS ? s - kRecoverMarginDeg : corner::kMinS;
    b.hi[i] = s > corner::kMaxS ? s + kRecoverMarginDeg : corner::kMaxS;
  }
  return b;
}

/// The SidePose of one side (0 left: FL, ML, RL; 1 right: FR, MR, RR).
inline SidePose side_of(const Pose6 &p, int side, const Bounds *rec) {
  const int f = side == 0 ? FL : FR, r = side == 0 ? RL : RR;
  SidePose sp;
  sp.front_s = p.s[f];
  sp.rear_s = p.s[r];
  sp.a1 = p.a[side][0];
  sp.a2 = p.a[side][1];
  sp.right = side == 1;
  if (rec) {
    sp.front_lo = rec->lo[f]; sp.front_hi = rec->hi[f];
    sp.rear_lo = rec->lo[r]; sp.rear_hi = rec->hi[r];
  }
  return sp;
}
/// Called every few side checks while planning (one check is ~15 ms on the board, a plan a
/// thousand of them): the firmware sets it to a short vTaskDelay so a long plan lets the idle
/// tasks and the task watchdog run. Empty = nothing (host tests).
inline std::function<void()> &plan_yield() {
  static std::function<void()> f;
  return f;
}

/// app.js sideStatus: nullopt = allowed.
inline std::optional<std::string> side_status(const Pose6 &p, int side, bool slack, const Bounds *rec) {
  static thread_local unsigned n = 0;
  if (++n % 8 == 0 && plan_yield())
    plan_yield()();
  const auto why = check_side(side_of(p, side, rec), kCornerGraceDeg, slack ? kSettleSlackDeg : 0.0,
                              slack ? kSettleSlackMm : 0.0);
  if (why)
    return std::string(*why);
  return std::nullopt;
}

/// app.js midIK: cranks putting the axle at h; also refused past the crank ranges.
inline std::optional<std::array<double, 2>> mid_ik_checked(Vec2 h) {
  const auto d = level::mid_ik(h);
  if (!d)
    return std::nullopt;
  const double a1 = (*d)[0], a2 = (*d)[1];
  if (a1 < mid::kA1Min || a1 > mid::kA1Max || a2 < mid::kA2Min || a2 > mid::kA2Max)
    return std::nullopt;
  return d;
}

// ---- presets (app.js presetPose) and level poses ----
enum class Preset : uint8_t { Holonomic, Forward };

/// HOLONOMIC: every corner at the CAD pose (s 0), both middle axles straight up to y 144.0
/// (tires 23 mm off the ground). FORWARD: front corners s +44, rear corners s 0, both middle
/// axles 100 mm forward on the ground (y 118.85). Both stand with the plate 78 mm (3.07 in) up.
inline std::optional<Pose6> preset(Preset which) {
  Pose6 p;
  const bool holo = which == Preset::Holonomic;
  const auto d = holo ? mid_ik_checked({mid::kH0.x, 144.0}) : mid_ik_checked({mid::kH0.x - 100.0, 118.85});
  if (!d)
    return std::nullopt;
  p.s = holo ? std::array<double, 4>{0, 0, 0, 0} : std::array<double, 4>{44, 44, 0, 0};
  p.a = {*d, *d};
  return p;
}

/// All six wheel bottoms on one plane `height_mm` below the chassis plate underside (the plate
/// that far off the floor), middle axles centred fore/aft (app.js levelPose). HOME = 3 in;
/// the joystick's heights are whole inches 4 .. 9 (10 in is past the limits: max 9.96 in).
inline constexpr int kHomeHeightIn = 3;
inline constexpr int kMaxHeightIn = 9;
inline constexpr double kInch = 25.4;
inline std::optional<Pose6> level_pose(double height_mm) {
  const double gy = mid::kBaseUnderside - height_mm;
  const auto s = level::corner_s_for_bottom(gy);
  const auto d = mid_ik_checked({mid::kH0.x, gy + mid::kWheelRadius});
  if (!s || !d)
    return std::nullopt;
  Pose6 p;
  p.s = {*s, *s, *s, *s};
  p.a = {*d, *d};
  return p;
}

// ---- the straight line (app.js pathProblem) ----
/// Why the straight joint-space line from `from` to `goal` for `keys` is refused, or nullopt.
inline std::optional<std::string> path_problem(const Pose6 &from, const Keys &keys, const Pose6 &goal) {
  Pose6 to = from;
  const Bounds rec = recovery_bounds(from);
  for (Key k : keys)
    set_key(to, k, goal);
  for (Key k : keys)
    if (!is_mid(k) && !(to.s[k] >= corner::kMinS && to.s[k] <= corner::kMaxS))
      return std::string(key_name(k)) + " target outside its travel (-151.7 .. +44 deg)";
  double span = 0;
  for (int i = 0; i < 4; ++i)
    span = std::max(span, std::fabs(to.s[i] - from.s[i]));
  for (int m = 0; m < 2; ++m)
    for (int i = 0; i < 2; ++i)
      span = std::max(span, std::fabs(to.a[m][i] - from.a[m][i]));
  const int n = std::max(1, static_cast<int>(std::ceil(span / kPathStepDeg)));
  for (int i = 0; i <= n; ++i) {
    const Pose6 p = lerp(from, to, static_cast<double>(i) / n);
    for (int side = 0; side < 2; ++side)
      if (const auto why = side_status(p, side, true, &rec)) {
        char pct[16];
        std::snprintf(pct, sizeof(pct), "%.0f", 100.0 * i / n);
        return std::string(side == 0 ? "left" : "right") + " side at " + pct + "% of the way: " + *why;
      }
  }
  return std::nullopt;
}

// ---- middle-wheel ramp (app.js cornerGround, midRamp, rampPlan) ----
/// y of the lowest corner wheel bottom (the floor).
inline std::optional<double> corner_ground(const Pose6 &p) {
  double g = INFINITY;
  for (int i = 0; i < 4; ++i) {
    const auto b = level::corner_bottom(p.s[i]);
    if (!b)
      return std::nullopt;
    g = std::min(g, *b);
  }
  return g;
}

/// Crank waypoints taking middle `side` from cur to goal (corners held as in cur). nullopt: no
/// ramp needed. A string (in `why`): a ramp is needed but none is allowed.
using Way = std::vector<std::array<double, 2>>;
inline std::optional<Way> mid_ramp(const Pose6 &cur, const Pose6 &goal, int side, std::string &why) {
  const auto a = mid::solve(cur.a[side][0], cur.a[side][1]);
  const auto b = mid::solve(goal.a[side][0], goal.a[side][1]);
  const auto g = corner_ground(cur);
  if (!a || !b || !g)
    return std::nullopt;
  const double gy = *g + mid::kWheelRadius;
  const bool a_down = a->h.y - gy <= kGroundBandMm, b_down = b->h.y - gy <= kGroundBandMm;
  if (a_down == b_down || std::fabs(b->h.x - a->h.x) < kRampMinDxMm)
    return std::nullopt;
  const Vec2 G = a_down ? a->h : b->h, U = a_down ? b->h : a->h; // planned from the grounded end up
  const Bounds rec = recovery_bounds(cur);
  const char *name = side == 0 ? "left" : "right";
  const auto ok_at = [&](double x, double y) -> std::optional<std::array<double, 2>> {
    const auto d = mid_ik_checked({x, y});
    if (!d)
      return std::nullopt;
    Pose6 p = cur;
    p.a[side] = *d;
    if (side_status(p, side, false, &rec))
      return std::nullopt;
    return d;
  };
  // highest allowed axle at fore/aft x between the ground and the lifted height (bisection)
  const auto y_max = [&](double x) -> std::optional<double> {
    if (ok_at(x, U.y))
      return U.y;
    double lo = G.y, hi = U.y;
    if (!ok_at(x, lo))
      return std::nullopt;
    for (int i = 0; i < 9; ++i) {
      const double m = (lo + hi) / 2;
      (ok_at(x, m) ? lo : hi) = m;
    }
    return lo;
  };
  std::vector<Vec2> pts;
  double x = G.x;
  const auto y0 = y_max(x);
  if (!y0 || *y0 - kRampMarginMm - G.y < 1) {
    why = std::string(name) + " middle cannot lift straight off the ground here (over-centre limit)";
    return std::nullopt;
  }
  double y = std::min(U.y, *y0 - kRampMarginMm);
  pts.push_back({x, y});
  const double dir = (U.x - G.x) > 0 ? 1.0 : (U.x - G.x) < 0 ? -1.0 : 0.0;
  // a straight crank move from axle (x0, y0) to U, allowed all the way with the wheel well clear
  const auto line_ok = [&](Vec2 p0, Vec2 p1, double min_y) {
    const auto d0 = mid_ik_checked(p0), d1 = mid_ik_checked(p1);
    if (!d0 || !d1)
      return false;
    for (int i = 0; i <= 20; ++i) {
      const double t = i / 20.0;
      const std::array<double, 2> d{(*d0)[0] + t * ((*d1)[0] - (*d0)[0]), (*d0)[1] + t * ((*d1)[1] - (*d0)[1])};
      const auto r = mid::solve(d[0], d[1]);
      if (!r || r->h.y < min_y)
        return false;
      Pose6 p = cur;
      p.a[side] = d;
      if (side_status(p, side, false, &rec))
        return false;
    }
    return true;
  };
  while (y < U.y - 1e-6) {
    if (y - G.y >= kRampClearMm && line_ok({x, y}, U, G.y + kRampDipMm))
      break; // clear of the floor: straight to the goal
    x = std::fabs(U.x - x) <= kRampStepMm ? U.x : x + dir * kRampStepMm;
    const auto ym = y_max(x);
    if (!ym) {
      char mm[16];
      std::snprintf(mm, sizeof(mm), "%.0f", x - mid::kH0.x);
      why = std::string(name) + " middle: no allowed ramp at " + mm + " mm";
      return std::nullopt;
    }
    y = std::max(y, std::min(U.y, *ym - kRampMarginMm));
    pts.push_back({x, y});
    if (x == U.x && y < U.y - 1e-6) {
      y = U.y;
      pts.push_back({x, y});
    }
  }
  const Vec2 last = pts.back();
  if (std::fabs(last.x - U.x) > 1e-6 || std::fabs(last.y - U.y) > 1e-6)
    pts.push_back(U); // then across at full height
  // fewer stops: skip a point the wheel can pass in one allowed crank move that never sinks
  // below where it started
  for (size_t i = 0; i + 2 < pts.size() - 1;) {
    if (line_ok(pts[i], pts[i + 2], pts[i].y - 0.05))
      pts.erase(pts.begin() + static_cast<long>(i) + 1);
    else
      ++i;
  }
  Way way;
  for (size_t i = 0; i + 1 < pts.size(); ++i) {
    const auto d = mid_ik_checked(pts[i]);
    if (!d) {
      why = std::string(name) + " middle ramp: axle target out of reach";
      return std::nullopt;
    }
    way.push_back(*d);
  }
  // lifting: up, then across, ending on the goal's cranks; lowering: the same path backwards
  if (!a_down)
    std::reverse(way.begin(), way.end());
  way.push_back(goal.a[side]);
  return way;
}

/// The stages of a Go that ramps the middles; nullopt = no ramp needed (plain Go). A refusal
/// is returned in `why` (with nullopt).
inline std::optional<Plan> ramp_plan(const Pose6 &from, const Keys &keys, const Pose6 &goal, std::string &why) {
  Keys ms, cs;
  for (Key k : keys)
    (is_mid(k) ? ms : cs).push_back(k);
  if (ms.empty())
    return std::nullopt;
  const auto g_goal = corner_ground(goal);
  bool mid_down = false;
  for (Key k : ms) {
    const auto r = mid::solve(goal.a[k - ML][0], goal.a[k - ML][1]);
    if (r && g_goal && r->h.y - mid::kWheelRadius - *g_goal <= kGroundBandMm)
      mid_down = true;
  }
  Plan stages;
  Pose6 cur = from;
  bool ramped = false;
  const auto corners = [&] {
    if (cs.empty())
      return;
    Pose6 p = cur;
    for (Key k : cs)
      set_key(p, k, goal);
    stages.push_back({cs, p});
    cur = p;
  };
  const auto middles = [&]() -> bool {
    std::array<Way, 2> ways;
    size_t n = 1;
    for (Key k : ms) {
      std::string w_why;
      auto w = mid_ramp(cur, goal, k - ML, w_why);
      if (!w_why.empty()) {
        why = w_why;
        return false;
      }
      if (w)
        ramped = true;
      ways[k - ML] = w ? *w : Way{goal.a[k - ML]};
      n = std::max(n, ways[k - ML].size());
    }
    for (size_t i = 0; i < n; ++i) {
      Pose6 p = cur;
      for (Key k : ms) {
        const auto &w = ways[k - ML];
        p.a[k - ML] = w[std::min(i, w.size() - 1)];
      }
      stages.push_back({ms, p});
      cur = p;
    }
    return true;
  };
  bool ok;
  if (mid_down) {
    ok = middles();
    if (ok)
      corners();
  } else {
    corners();
    ok = middles();
  }
  if (!ok) {
    why = "refused: " + why;
    return std::nullopt;
  }
  if (!ramped)
    return std::nullopt;
  Pose6 p = from;
  for (size_t i = 0; i < stages.size(); ++i) {
    if (const auto bad = path_problem(p, stages[i].keys, stages[i].goal)) {
      why = "refused: middle-wheel ramp step " + std::to_string(i + 1) + "/" + std::to_string(stages.size()) + ": " + *bad;
      return std::nullopt;
    }
    p = stages[i].goal;
  }
  return stages;
}

// ---- no sliding: a grounded middle wheel never moves fore/aft (not in app.js) ----
/// Why a plan would slide a middle wheel along the floor (on the ground at both ends of a stage,
/// fore/aft change past kRampMinDxMm), or nullopt. The ramp only handles a wheel that leaves or
/// meets the ground; on the ground at both ends, a straight crank move drags it (e.g. FWD
/// straight to a centred all-wheels-down pose: 100 mm). The web console's Go lacks this check.
inline std::optional<std::string> drag_problem(const Pose6 &from, const Plan &p) {
  Pose6 at = from;
  for (size_t i = 0; i < p.size(); ++i) {
    for (Key k : p[i].keys) {
      if (!is_mid(k))
        continue;
      const int side = k - ML;
      const auto m0 = mid::solve(at.a[side][0], at.a[side][1]);
      const auto m1 = mid::solve(p[i].goal.a[side][0], p[i].goal.a[side][1]);
      const auto g0 = corner_ground(at), g1 = corner_ground(p[i].goal);
      if (!m0 || !m1 || !g0 || !g1)
        continue;
      const bool down0 = m0->h.y - mid::kWheelRadius - *g0 <= kGroundBandMm;
      const bool down1 = m1->h.y - mid::kWheelRadius - *g1 <= kGroundBandMm;
      const double dx = std::fabs(m1->h.x - m0->h.x);
      if (down0 && down1 && dx > kRampMinDxMm) {
        char mm[16];
        std::snprintf(mm, sizeof(mm), "%.0f", dx);
        return std::string(side == 0 ? "left" : "right") + " middle wheel would slide " + mm +
               " mm along the floor (step " + std::to_string(i + 1) + ")";
      }
    }
    at = p[i].goal;
  }
  return std::nullopt;
}

// ---- the whole Go (app.js goTo's planning, without the level move) ----
/// The stages the web console's Go would send (same rules), or the reason it refuses.
inline std::variant<Plan, std::string> plan_console(const Pose6 &from, const Pose6 &goal) {
  Keys keys;
  for (Key k : kAllKeys)
    if (val_err(goal, from, k) > kArriveDeg)
      keys.push_back(k);
  if (keys.empty())
    return Plan{};
  std::string why;
  if (auto r = ramp_plan(from, keys, goal, why))
    return *r;
  if (!why.empty())
    return why;
  if (const auto bad = path_problem(from, keys, goal)) {
    // the straight way crosses a limit: middles first then corners, or the other way round
    Keys cs, ms;
    for (Key k : keys)
      (is_mid(k) ? ms : cs).push_back(k);
    for (const auto &[s1, s2] : {std::pair{ms, cs}, std::pair{cs, ms}}) {
      if (s1.empty() || s2.empty() || path_problem(from, s1, goal))
        continue;
      Pose6 mid = from;
      for (Key k : s1)
        set_key(mid, k, goal);
      if (path_problem(mid, s2, goal))
        continue;
      return Plan{{s1, mid}, {s2, goal}};
    }
    return "refused: " + *bad;
  }
  return Plan{{keys, goal}};
}

/// The stages that take the base from `from` to `goal`: the console's plan, refused if it would
/// slide a middle wheel along the floor.
inline std::variant<Plan, std::string> plan(const Pose6 &from, const Pose6 &goal) {
  auto r = plan_console(from, goal);
  if (const auto *p = std::get_if<Plan>(&r))
    if (const auto bad = drag_problem(from, *p))
      return "refused: " + *bad;
  return r;
}

} // namespace base::poses

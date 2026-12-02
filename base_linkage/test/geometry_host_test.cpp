// Host-side test for the base kinematics, limit checks and calibration
// (base_geometry.hpp, base_calibration.hpp) against the CAD numbers in
// Geometry.md: Ken's STEP (CAD pose) and Jon's as-calibrated STEP (2026-11-30).
// Run via run_host_tests.sh.

#include <string>
#include <cmath>
#include <cstdio>

#include "base_calibration.hpp"
#include "base_geometry.hpp"

namespace {
int failures = 0;
void check(bool ok, const std::string &what_s) {
  const char *what = what_s.c_str();
  if (!ok) {
    ++failures;
    std::printf("FAIL: %s\n", what);
  }
}
bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }
} // namespace

int main() {
  using namespace base;

  // --- corner 4-bar ---------------------------------------------------------
  check(near(corner::crank_cad_deg(), 109.26, 0.01), "corner CAD crank angle 109.26");
  {
    const auto p = corner::solve(0.0);
    check(p && near(p->w.x, corner::kW0.x, 1e-6) && near(p->w.y, corner::kW0.y, 1e-6),
          "corner s=0 reproduces the CAD wheel center");
  }
  { // Jon's as-calibrated STEP: crank pin (-307.4, 249.0), rocker pin (-212.1, 279.2)
    const auto p = corner::solve(kCornerSRef);
    check(p && near(p->c.x, -307.4, 0.2) && near(p->c.y, 249.0, 0.2), "as-built crank pin");
    check(p && near(p->d.x, -212.1, 0.2) && near(p->d.y, 279.2, 0.2), "as-built rocker pin");
    check(p && near(p->w.y - corner::kW0.y, 42.7, 0.5), "as-built wheel ~43 mm above CAD");
  }

  // --- middle 5-bar ---------------------------------------------------------
  {
    const auto p = mid::solve(mid::kA1Cad, mid::kA2Cad);
    check(p && near(p->h.x, 0.0, 0.2) && near(p->h.y, mid::kH0.y, 0.2), "5-bar CAD axle");
  }
  { // as-built: elbows at 195 / -15, axle y 135.5, front elbow (-219.6, 219.3)
    const auto p = mid::solve(195.0, -15.0);
    check(p && near(p->h.y, 135.5, 0.2), "as-built axle height");
    check(p && near(p->j1.x, -219.6, 0.2) && near(p->j1.y, 219.3, 0.2), "as-built front elbow");
  }

  // --- clearance: 3D CAD model (Rev I), checked against Jon's FWD / HOLONOMIC STEPs ----------
  const auto ik = [](double x, double y) { return *level::mid_ik({x, y}); };
  {
    // Jon's FWD mode, right side (the side he marked correct): nearest is the corner's double
    // clevis to the middle tire, 8 mm (the drive link passes over the 5-bar Lower Rear: the 3D gap
    // of 2.7 mm is diagonal, to the drive link's upper layer; stacked parts are not checked)
    const auto f = ik(-100.0, 118.85);
    const auto g = clearance::corner_to_mid_gap(49.58, f[0], f[1], false, true);
    check(g && g->mm > 7.0 && g->mm < 8.6, "right FWD-mode gap ~8 mm (" + std::to_string(g ? g->mm : -1) + ")");
    // as-calibrated pose (s +30.53, middle 195 / -15): drive link to Lower Rear 6.4 mm (3D: 6.45)
    const auto ga = clearance::corner_to_mid_gap(30.53, 195.0, -15.0, false, true);
    check(ga && ga->mm > 5.8 && ga->mm < 6.5, "as-calibrated right front gap ~6.4 mm (" + std::to_string(ga ? ga->mm : -1) + ")");
    // 60 % along a straight joint move from the CAD pose to FWD mode, the right drive link comes
    // within 3 mm of the Lower Rear: the move must be split (console: middles first)
    const auto c = ik(0.0, 118.8);
    const double t6 = 0.6;
    const auto gm = clearance::corner_to_mid_gap(49.58 * t6, c[0] + (f[0] - c[0]) * t6, c[1] + (f[1] - c[1]) * t6, false, true);
    check(gm && gm->mm < 3.5, "right side: straight CAD -> FWD move passes within 3.5 mm");
    // the rear corner faces the other end of the 5-bar
    const auto gr = clearance::corner_to_mid_gap(0.0, f[0], f[1], true, true);
    check(gr && gr->mm > 20.0, "right rear corner far from the 5-bar in FWD mode");
  }

  // --- whole-side checks ------------------------------------------------------
  for (const bool right : {false, true}) {
    const std::string sd = right ? "right" : "left";
    const auto f = ik(-100.0, 118.85), h = ik(0.0, 144.0), c = ik(0.0, 118.8);
    check(!check_side({44.0, f[0], f[1], 0.0, right}), sd + ": FWD mode (Rev M, front corners +44) allowed (axle 2 mm over centre)");
    check(check_side({49.58, f[0], f[1], 0.0, right}).has_value(), sd + ": Jon's CAD FWD pose +49.58 now refused (corner hits itself, Rev M)");
    check(!check_side({0.0, h[0], h[1], 0.0, right}), sd + ": Jon's HOLONOMIC pose allowed");
    check(!check_side({0.0, c[0], c[1], 0.0, right}), sd + ": CAD pose allowed");
    check(!check_side({0.0, f[0], f[1], 0.0, right}), sd + ": middle forward first, corners down: allowed");
    check(check_side({45.0, c[0], c[1], 0.0, right}).has_value(), sd + ": corner past +44 refused");
    check(check_side({0.0, 280.0, c[1], 0.0, right}).has_value(), sd + ": front crank outside 90..270 refused");
  }
  {
    const auto c = ik(0.0, 118.8), f = ik(-100.0, 118.85);
    const double t2 = 0.5;
    const SidePose half{49.58 * t2, c[0] + (f[0] - c[0]) * t2, c[1] + (f[1] - c[1]) * t2, 0.0, true};
    check(check_side(half).has_value(), "right: half way CAD -> FWD refused (drive link in the 5-bar)");
  }

  // --- calibration: the 2026-11-30 readings ------------------------------------
  {
    Calibration cal;
    cal.mid_zero_deg[2] = 9.169;    // 110 ML front
    cal.mid_zero_deg[3] = -255.691; // 112 ML rear
    cal.mid_zero_deg[4] = 103.841;  // 109 MR front
    cal.mid_zero_deg[5] = 131.056;  // 111 MR rear
    check(near(*model_from_raw(2, -65.828, cal), 195.0, 0.01), "ML front reads 195");
    check(near(*model_from_raw(3, 179.306, cal), -15.0, 0.01), "ML rear reads -15 (wrap)");
    check(near(*model_from_raw(4, 178.841, cal), 195.0, 0.01), "MR front reads 195");
    check(near(*model_from_raw(5, 56.056, cal), -15.0, 0.01), "MR rear reads -15");
    check(!model_from_raw(0, -120.0, cal), "corner with an unconfirmed sign has no model");
    cal.corner_sign[0] = 1;
    check(near(*model_from_raw(0, -120.0, cal), kCornerSRef, 1e-9), "FL reads s_ref at its reference");
    check(near(*model_from_raw(0, -118.0, cal), kCornerSRef + 2, 1e-9), "FL +2 raw = +2 s");
    check(near(*raw_delta_for(4, 3.0, cal), -3.0, 1e-9), "right middle raw is reversed");
  }

  if (failures == 0)
    std::printf("geometry_host_test: all checks passed\n");
  return failures == 0 ? 0 : 1;
}

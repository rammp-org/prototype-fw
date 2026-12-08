// Host test for operable_range.hpp (no ESP-IDF): the v3.1 reach-study bounds,
// the clearance region and the tilt limit tables (Rev E).
#include "operable_range.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {
int failures = 0;
void check(bool ok, const char *what) {
  if (!ok) {
    std::printf("FAIL: %s\n", what);
    ++failures;
  }
}
} // namespace

int main() {
  const stem::OperableRange r{};
  // Poses from the reach study (a = enc101, b = enc103), and the software-zero
  // Home pose (Set M1_Seat -11.11 / M2_Seat 25.44 on 18 Nov 2026).
  check(r.base_contains(11.11f, -25.44f), "home (software zero pose) is inside");
  check(r.base_contains(20.0f, 0.0f), "calibration build pose (101 +20, 103 0) is inside");
  check(!r.base_contains(0.0f, 0.0f), "all-zero encoders (a collision) are outside");
  check(!r.base_contains(89.5f, -40.6f), "full up is 1.3 deg outside without tolerance");
  stem::OperableRange tolerant{};
  tolerant.tolerance_deg = 1.5f;
  check(tolerant.base_contains(89.5f, -40.6f), "full up is inside with 1.5 deg tolerance");
  check(!r.base_contains(5.9f, -30.0f) && !r.base_contains(90.1f, -42.0f), "a range is 6..90");
  check(!r.base_contains(30.0f, 12.5f) && !r.base_contains(30.0f, -47.5f), "b caps 12 / -47");
  check(!r.base_contains(10.0f, -14.0f), "b <= 1.9 a - 34 near the left edge");
  // pair angles are the primary (even) motors: a = -M1_Seat, b = -M2_Seat; M3 absolute.
  // The study home (HOME since Rev E): M3 (120, 290), a = 27.55, b = -16.93.
  const float hx = 120.0f, hy = 290.0f;
  check(r.contains({-27.55f, 16.93f, 25.0f}, 0.0f, hx, hy), "pair-angle form, level seat, at home");
  check(r.contains({-27.55f, 16.93f, 25.0f}, -20.0f, hx, hy), "forward tilt -20 is inclusive at home");
  check(!r.contains({-27.55f, 16.93f, 25.0f}, -20.5f, hx, hy), "forward tilt beyond -20 is outside");
  check(!r.contains({27.55f, -16.93f, 0.0f}, 0.0f, hx, hy), "wrong sign (odd motor angles) is outside");
  // the software-zero pose (the old home, M3 (170, 230)) is now outside: 40 mm from the deck wires
  check(!r.contains({-11.11f, 25.44f, 25.0f}, 0.0f, 170.0f, 230.0f), "the old home (170, 230) is outside (Rev E)");
  // Rev E clearance region: the whole reach the clearances allow, not a box
  check(r.window_contains(280.0f, 350.0f) && r.window_contains(-30.0f, 400.0f) && r.window_contains(100.0f, 560.0f),
        "far forward, far rear and high up are inside (past the Rev D box)");
  check(!r.window_contains(120.0f, 226.0f), "bottom middle y 226 is outside (35 mm from the mid-wheel motors)");
  check(!r.window_contains(60.0f, 240.0f), "the bump over the mid-wheel motors is outside");
  check(!r.window_contains(300.0f, 300.0f) && !r.window_contains(120.0f, 600.0f), "past the linkage reach is outside");
  check(!r.contains({-11.11f, 25.44f, 25.0f}, 0.0f, 61.0f, 181.0f),
        "below the region (seat motors on the mid-wheel motors) is outside");
  check(!r.window_contains(NAN, 300.0f), "NAN M3 is outside");
  // tilt limits by M3 position
  check(r.tilt_contains(50.0f, 100.0f, 560.0f), "full recline high up");
  check(!r.tilt_contains(50.5f, 100.0f, 560.0f), "never past +50");
  check(r.tilt_contains(35.0f, hx, hy) && !r.tilt_contains(36.0f, hx, hy), "35 deg recline at home");
  check(r.tilt_contains(14.0f, 250.0f, 300.0f) && !r.tilt_contains(15.0f, 250.0f, 300.0f),
        "14 deg recline low and far forward");
  check(r.tilt_contains(-15.0f, -4.0f, 240.0f) && !r.tilt_contains(-16.0f, -4.0f, 240.0f),
        "forward tilt -15 at the lowest rear corner");
  check(r.tilt_contains(-20.0f, 250.0f, 300.0f), "forward tilt -20 elsewhere");
  check(std::isnan(r.tilt_max_at(10.0f, 600.0f)) && std::isnan(r.tilt_min_at(10.0f, 600.0f)),
        "no tilt limit outside the region");
  // the table never rises as the seat goes down (at any x)
  bool monotonic = true;
  for (int ix = 0; ix < stem::OperableRange::kGridNx; ++ix)
    for (int iy = 1; iy < stem::OperableRange::kGridNy; ++iy)
      monotonic = monotonic && stem::OperableRange::kReclineMax[iy][ix] >= stem::OperableRange::kReclineMax[iy - 1][ix];
  check(monotonic, "recline limit never rises as the seat goes down");
  if (failures == 0) {
    std::printf("operable range host test: all checks passed\n");
  }
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}

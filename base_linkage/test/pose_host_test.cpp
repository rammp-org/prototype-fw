// Host test for pose_planner.hpp (2026-12-02): the firmware planner must give the same
// plan as the web console's Go for the same start pose and preset.
//
// test/pose_ref/cases.txt + ref.txt come from the console's own code (app.js, run under Node by
// test/pose_ref/gen.mjs): random allowed starts, the presets, and poses part way along every
// preset-to-preset plan (a stopped move). For each case: refused in both, or the same number of
// stages, the same linkages per stage and the same stage goals within 0.01 deg.
// Also: every stage's straight line is allowed (path_problem), and every plan ends on the preset.
// And a way out: from every preset and every point part way along a preset-to-preset plan (where
// a released button leaves the base), HOLO or FWD can be reached.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "pose_planner.hpp"

using namespace base;
using namespace base::poses;

namespace {
int failures = 0;
void fail(const std::string &s) {
  if (++failures <= 20)
    std::printf("FAIL: %s\n", s.c_str());
}
Pose6 read_pose(std::istream &in) {
  Pose6 p;
  in >> p.s[0] >> p.s[1] >> p.s[2] >> p.s[3] >> p.a[0][0] >> p.a[0][1] >> p.a[1][0] >> p.a[1][1];
  return p;
}
std::string keys_str(const Keys &k) {
  std::string s;
  for (size_t i = 0; i < k.size(); ++i)
    s += (i ? "," : "") + std::string(key_name(k[i]));
  return s;
}
double pose_err(const Pose6 &a, const Pose6 &b) {
  double e = 0;
  for (Key k : kAllKeys)
    e = std::max(e, val_err(a, b, k));
  return e;
}
} // namespace

int main(int argc, char **argv) {
  const std::string dir = argc > 1 ? argv[1] : "pose_ref";
  std::ifstream cases(dir + "/cases.txt"), ref(dir + "/ref.txt");
  if (!cases || !ref) {
    std::printf("FAIL: %s/cases.txt or ref.txt missing (node pose_ref/gen.mjs)\n", dir.c_str());
    return 1;
  }
  // the console's "home" (5 in), not the joystick's 3 in HOME
  const auto holo = preset(Preset::Holonomic), fwd = preset(Preset::Forward), home = level_pose(127.0);
  if (!holo || !fwd || !home) {
    std::printf("FAIL: a preset cannot be reached\n");
    return 1;
  }
  int n = 0, refused = 0, staged = 0, near_limit = 0, drags = 0;
  // gen.mjs writes the starts in this order, 3 goals each: rest, the 3 presets, then the points part
  // way along every preset-to-preset plan (starts 4 .. kLastPartway), then random poses
  constexpr int kLastPartway = 45;
  std::vector<std::array<bool, 2>> way_out; // per start: HOLO plans, FWD plans
  double worst_ms = 0;
  std::string line;
  while (std::getline(cases, line)) {
    std::istringstream ls(line);
    std::string gname;
    ls >> gname;
    const Pose6 from = read_pose(ls);
    const Pose6 &goal = gname == "holo" ? *holo : gname == "fwd" ? *fwd : *home;
    const std::string tag = "case " + std::to_string(++n) + " (to " + gname + ")";
    const auto t0 = std::chrono::steady_clock::now();
    const auto got = plan_console(from, goal); // parity with the console's own Go
    const int start = (n - 1) / 3;
    if (way_out.size() <= static_cast<size_t>(start))
      way_out.push_back({false, false});
    if (gname != "home" && std::holds_alternative<Plan>(plan(from, goal))) // the firmware's, with the slide check
      way_out[start][gname == "holo" ? 0 : 1] = true;
    if (const auto *pp = std::get_if<Plan>(&got); pp && drag_problem(from, *pp))
      ++drags;
    worst_ms = std::max(worst_ms, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());

    std::string head;
    std::getline(ref, head);
    if (head == "R") {
      ++refused;
      if (!std::holds_alternative<std::string>(got))
        fail(tag + ": console refuses, firmware plans " + std::to_string(std::get<Plan>(got).size()) + " stages");
      continue;
    }
    const int want_n = std::stoi(head);
    std::vector<std::pair<std::string, Pose6>> want;
    for (int i = 0; i < want_n; ++i) {
      std::string l;
      std::getline(ref, l);
      std::istringstream s(l);
      std::string ks;
      s >> ks;
      want.push_back({ks, read_pose(s)});
    }
    if (const auto *why = std::get_if<std::string>(&got)) {
      fail(tag + ": console plans " + std::to_string(want_n) + " stages, firmware: " + *why);
      continue;
    }
    const Plan &p = std::get<Plan>(got);
    staged += p.size() > 1;
    if (static_cast<int>(p.size()) != want_n) {
      fail(tag + ": " + std::to_string(p.size()) + " stages, console " + std::to_string(want_n));
      continue;
    }
    Pose6 at = from;
    for (int i = 0; i < want_n; ++i) {
      if (keys_str(p[i].keys) != want[i].first)
        fail(tag + " stage " + std::to_string(i + 1) + ": moves " + keys_str(p[i].keys) + ", console " + want[i].first);
      // a ramp waypoint is found by bisecting against a limit: the firmware's clearance check works
      // in float, the console's in double, so a waypoint ON a limit may land a little apart.
      // Both lines are checked allowed below; the last stage (the preset) must match exactly.
      const double e = pose_err(p[i].goal, want[i].second), tol = i + 1 == want_n ? 0.01 : 0.25;
      if (e > tol)
        fail(tag + " stage " + std::to_string(i + 1) + ": goal differs by " + std::to_string(e) + " deg");
      else if (e > 0.01)
        ++near_limit;
      if (const auto bad = path_problem(at, p[i].keys, p[i].goal))
        fail(tag + " stage " + std::to_string(i + 1) + " line not allowed: " + *bad);
      at = p[i].goal;
    }
    // a linkage already within kArriveDeg is not moved (as the console)
    if (want_n && pose_err(at, goal) > kArriveDeg)
      fail(tag + ": plan does not end on the preset");
  }
  for (int st = 1; st <= kLastPartway && st < static_cast<int>(way_out.size()); ++st)
    if (!way_out[st][0] && !way_out[st][1])
      fail("start " + std::to_string(st) + " (a preset or part way along a move): neither HOLO nor FWD can go");
  std::printf("console plans that would slide a middle wheel (refused by the firmware): %d\n", drags);
  std::string extra;
  if (std::getline(ref, extra) && !extra.empty())
    fail("ref.txt has more cases than cases.txt");
  std::printf("pose planner: %d cases (%d refused, %d multi-stage, %d ramp waypoints 0.01..0.25 deg from the "
              "console's), slowest plan %.0f ms on this host\n", n, refused, staged, near_limit, worst_ms);
  if (n < 100)
    fail("too few cases");
  if (failures)
    std::printf("pose_host_test: %d FAILED\n", failures);
  else
    std::printf("pose_host_test: all ok\n");
  return failures ? 1 : 0;
}

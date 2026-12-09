// Host test of the REAL EyouMotor::disable_together / enable_together (eyou_motor.cpp) against
// simulated DS402 drives on a simulated 1 Mbit/s CAN bus: the brakes of all 14 chair drives
// (8 base + 6 seat) go on / come off together, against the old one-at-a-time way.
#include <algorithm>
#include <cstdio>
#include <memory>
#include <vector>
#include "eyou_motor.hpp"

static int failures = 0;
static void check(bool ok, const char *what) { std::printf("%s %s\n", ok ? "  ok  " : "  FAIL", what); if (!ok) ++failures; }

struct Rig {
  CanBus bus;
  std::vector<std::unique_ptr<EyouMotor>> m;
  std::vector<EyouMotor *> p;
  explicit Rig(int delay_spread_us) {
    const uint8_t ids[] = {107, 108, 109, 110, 111, 112, 113, 114, 91, 92, 93, 94, 105, 106};
    int k = 0;
    for (uint8_t id : ids) {
      bus.drives[id] = CanBus::Drive{0x0027, 1000 * id, 6000 + (delay_spread_us ? (k * 7919) % delay_spread_us : 0)};
      ++k;
    }
    for (uint8_t id : ids) { m.push_back(std::make_unique<EyouMotor>(bus, id)); p.push_back(m.back().get()); }
  }
  // brake events of one kind: spread first..last (ms), count
  std::pair<double, size_t> spread(bool brake_on) {
    std::lock_guard l(bus.log_m);
    double lo = 1e18, hi = -1e18; size_t n = 0;
    for (auto &e : bus.events) if (e.brake_on == brake_on) { lo = std::min(lo, e.t_ms); hi = std::max(hi, e.t_ms); ++n; }
    return {n ? hi - lo : 0.0, n};
  }
};

int main() {
  espp::Logger::quiet = true;
  std::printf("group brake test (real eyou_motor.cpp, simulated drives and bus)\n");
  {
    Rig r(0); // every drive takes the same 6 ms to switch
    // the old way: one drive at a time, each waited for
    r.bus.clear_log();
    double t0 = r.bus.now_ms();
    bool ok = true;
    for (auto *x : r.p) ok = x->disable_drive(300) && ok;
    double t_old = r.bus.now_ms() - t0;
    auto old_on = r.spread(true);
    std::printf("    old engage: brakes on over %.1f ms (%zu drives), call %.1f ms\n", old_on.first, old_on.second, t_old);
    check(ok && old_on.second == 14, "old engage: every drive off");
    // the old release
    r.bus.clear_log();
    t0 = r.bus.now_ms();
    ok = true;
    for (auto *x : r.p) ok = x->enable_drive(1000) && ok;
    double t_old_rel = r.bus.now_ms() - t0;
    auto old_off = r.spread(false);
    std::printf("    old release: brakes off over %.1f ms, call %.1f ms\n", old_off.first, t_old_rel);
    check(ok && old_off.second == 14, "old release: every drive on");
    // the new engage
    r.bus.clear_log();
    t0 = r.bus.now_ms();
    ok = EyouMotor::disable_together(r.p, 300);
    double t_new = r.bus.now_ms() - t0;
    auto new_on = r.spread(true);
    double first_on = 1e18;
    { std::lock_guard l(r.bus.log_m); for (auto &e : r.bus.events) first_on = std::min(first_on, e.t_ms); }
    std::printf("    new engage: brakes on over %.2f ms, first brake %.1f ms after the call, call %.1f ms\n", new_on.first, first_on - t0, t_new);
    check(ok && new_on.second == 14, "new engage: every drive off, confirmed");
    check(new_on.first < 3.0, "new engage: all 14 brakes on within 3 ms of each other (bus time ~1.8 ms)");
    check(first_on - t0 <= old_on.first + 10.0 && t_new < t_old, "new engage: no slower than the old (first brake as soon, whole call shorter)");
    // the new release
    r.bus.clear_log();
    t0 = r.bus.now_ms();
    ok = EyouMotor::enable_together(r.p, 1000);
    double t_new_rel = r.bus.now_ms() - t0;
    auto new_off = r.spread(false);
    std::printf("    new release: brakes off over %.2f ms, call %.1f ms\n", new_off.first, t_new_rel);
    check(ok && new_off.second == 14, "new release: every drive on, confirmed");
    check(new_off.first < 3.0, "new release: all 14 brakes off within 3 ms of each other");
    // releasing again with everything on changes nothing
    r.bus.clear_log();
    ok = EyouMotor::enable_together(r.p, 1000);
    check(ok && r.spread(false).second == 0 && r.spread(true).second == 0, "release when already on: no drive touched");
  }
  {
    Rig r(5000); // drives differ: 6..11 ms to switch
    r.bus.clear_log();
    bool ok = EyouMotor::disable_together(r.p, 300);
    auto s = r.spread(true);
    std::printf("    drives 6-11 ms each: brakes on over %.2f ms\n", s.first);
    check(ok && s.first < 5000 / 1000.0 + 3.0, "uneven drives: spread = the drives' own difference + bus time");
  }
  {
    // a busy / slow bus: the 14-frame burst overflows the 8-deep TX queue (the first chair
    // test, 2026-12-08: two frames dropped, release refused). The retries must get them all out.
    Rig r(0);
    r.bus.frame_us = 1500;
    r.bus.clear_log();
    bool ok = EyouMotor::disable_together(r.p, 300);
    auto s = r.spread(true);
    std::printf("    slow bus: %d frames turned away by the full TX queue, sent on a retry; brakes on over %.1f ms\n",
                r.bus.tx_full_rejects, s.first);
    check(r.bus.tx_full_rejects > 0, "slow bus: the burst does overflow the TX queue");
    check(ok && s.second == 14, "... and every drive still switches off, no fallback needed");
    check(s.first < 14 * 1.5 + 3.0, "... spread = the bus time of 14 frames");
    r.bus.clear_log();
    for (auto &[id, d] : r.bus.drives) d.state = 0x0021;
    ok = EyouMotor::enable_together(r.p, 1000);
    check(ok && r.spread(false).second == 14, "slow bus: release works too");
  }
  {
    Rig r(0);
    r.bus.drives[92].no_reply = true; // one seat motor not answering
    r.bus.clear_log();
    bool ok = EyouMotor::disable_together(r.p, 100);
    auto s = r.spread(true);
    check(!ok, "a drive not answering: engage reports it");
    check(s.second == 13 && s.first < 3.0, "... and the other 13 brakes still went on together");
  }
  {
    Rig r(0);
    for (auto &[id, d] : r.bus.drives) d.state = (id == 109) ? 0x0008 : 0x0040; // brakes on, one faulted
    r.bus.clear_log();
    bool ok = EyouMotor::enable_together(r.p, 1000);
    auto s = r.spread(false);
    check(ok && s.second == 14, "release with one drive in Fault: reset, then every drive on");
    check(s.first < 3.0, "... brakes off together");
  }
  {
    Rig r(0);
    for (auto &[id, d] : r.bus.drives) d.state = 0x0021;
    r.bus.drives[94].no_reply = true;
    r.bus.clear_log();
    bool ok = EyouMotor::enable_together(r.p, 200);
    check(!ok, "release with a drive not answering: refused");
    check(r.spread(false).second == 0, "... and no brake came off (it stopped before switching anything on)");
    ok = EyouMotor::disable_together(r.p, 100);
    check(!ok, "the caller's all-or-nothing engage reports the silent drive");
  }
  if (failures == 0) std::printf("group brake test: all checks passed\n");
  return failures ? 1 : 0;
}

#include "pose_runner.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace base {

using namespace poses;
using Kind = PoseRunner::Target::Kind;
using WKind = PoseRunner::Where::Kind;

namespace {
bool near_pose(const Pose6 &a, const Pose6 &b) {
  for (Key k : kAllKeys)
    if (val_err(a, b, k) > kArriveDeg)
      return false;
  return true;
}
std::string mm_text(double v) {
  char b[24];
  std::snprintf(b, sizeof(b), "%.1f", v);
  return b;
}
} // namespace

std::string PoseRunner::name(const Target &t) {
  switch (t.kind) {
  case Kind::Holo: return "HOLO";
  case Kind::Fwd: return "FWD";
  default: return t.inches == kHomeHeightIn ? std::string("HOME") : std::to_string(t.inches) + " in";
  }
}

std::optional<Pose6> PoseRunner::pose6(const LivePose &p) {
  if (!p.sides[0] || !p.sides[1])
    return std::nullopt;
  const SidePose &l = *p.sides[0], &r = *p.sides[1];
  Pose6 q;
  q.s[FL] = l.front_s;
  q.s[RL] = l.rear_s;
  q.s[FR] = r.front_s;
  q.s[RR] = r.rear_s;
  q.a[0] = {l.a1, l.a2};
  q.a[1] = {r.a1, r.a2};
  return q;
}

PoseRunner::Where PoseRunner::where(const LivePose &p) {
  Where w;
  const auto q = pose6(p);
  if (!q)
    return w;
  if (const auto h = preset(Preset::Holonomic); h && near_pose(*q, *h)) {
    w.kind = WKind::Holo;
    return w;
  }
  if (const auto f = preset(Preset::Forward); f && near_pose(*q, *f)) {
    w.kind = WKind::Fwd;
    return w;
  }
  // level: all six bottoms on one plane, middle axles centred
  double lo = INFINITY, hi = -INFINITY, sum = 0;
  bool centred = true;
  for (int i = 0; i < 4; ++i) {
    const auto b = level::corner_bottom(q->s[i]);
    if (!b) { w.kind = WKind::Between; return w; }
    lo = std::min(lo, *b); hi = std::max(hi, *b); sum += *b;
  }
  for (int m = 0; m < 2; ++m) {
    const auto r = mid::solve(q->a[m][0], q->a[m][1]);
    if (!r) { w.kind = WKind::Between; return w; }
    const double b = r->h.y - mid::kWheelRadius;
    lo = std::min(lo, b); hi = std::max(hi, b); sum += b;
    centred = centred && std::fabs(r->h.x - mid::kH0.x) <= kCentredMm;
  }
  if (hi - lo > kLevelTolMm || !centred) {
    w.kind = WKind::Between;
    return w;
  }
  w.kind = WKind::Level;
  w.height_mm = mid::kBaseUnderside - sum / 6.0;
  for (int in = kHomeHeightIn; in <= kMaxHeightIn; ++in)
    if (std::fabs(w.height_mm - in * kInch) <= kAtHeightMm)
      w.at_inches = static_cast<uint8_t>(in);
  return w;
}

bool PoseRunner::precomputed() const {
  std::lock_guard l(mutex_);
  return stored_.ready;
}

void PoseRunner::precompute() {
  const auto t0 = Clock::now();
  Stored s;
  const auto holo = preset(Preset::Holonomic), fwd = preset(Preset::Forward);
  const auto home = level_pose(kHomeHeightIn * kInch);
  const auto take = [&](const char *what, const Pose6 &a, const Pose6 &b, Plan &out) {
    auto r = plan(a, b);
    if (auto *p = std::get_if<Plan>(&r)) {
      out = std::move(*p);
      if (config_.log)
        config_.log(std::string("pose: stored route ") + what + ": " + std::to_string(out.size()) + " steps");
    } else if (config_.log) {
      config_.log(std::string("pose: stored route ") + what + " NOT available: " + std::get<std::string>(r));
    }
  };
  if (holo && fwd) {
    take("HOLO -> FWD", *holo, *fwd, s.holo_fwd);
    take("FWD -> HOLO", *fwd, *holo, s.fwd_holo);
  }
  if (holo && home) {
    take("HOLO -> HOME", *holo, *home, s.holo_home);
    take("HOME -> HOLO", *home, *holo, s.home_holo);
  }
  for (int in = kHomeHeightIn; in <= kMaxHeightIn; ++in) {
    const auto p = level_pose(in * kInch);
    if (p && !side_status(*p, 0, false, nullptr) && !side_status(*p, 1, false, nullptr))
      s.heights_ok |= allow_height(in);
    else if (config_.log)
      config_.log("pose: height " + std::to_string(in) + " in is outside the limits: not offered");
  }
  // every plane between HOME and the top height, 1 mm apart (move_level re-checks its own path)
  s.band_ok = true;
  for (double h = kHomeHeightIn * kInch; h <= kMaxHeightIn * kInch + 1e-9 && s.band_ok; h += 1.0) {
    const auto p = level_pose(h);
    s.band_ok = p && !side_status(*p, 0, false, nullptr) && !side_status(*p, 1, false, nullptr);
    if (!s.band_ok && config_.log)
      config_.log("pose: the level plane at " + mm_text(h) + " mm is outside the limits");
  }
  s.ready = true;
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count();
  if (config_.log)
    config_.log("pose: routes ready in " + std::to_string(ms) + " ms");
  std::lock_guard l(mutex_);
  stored_ = std::move(s);
}

uint16_t PoseRunner::allowed_from(const Where &w) const {
  // mutex_ held by the caller (stored_)
  const uint16_t heights = stored_.ready ? stored_.heights_ok : static_cast<uint16_t>(0x1FC); // 3..9 until known
  const uint16_t home = heights & allow_height(kHomeHeightIn);
  const uint16_t others = heights & static_cast<uint16_t>(~allow_height(kHomeHeightIn));
  switch (w.kind) {
  case WKind::Holo: return kAllowHolo | kAllowFwd | home;
  case WKind::Fwd: return kAllowHolo | kAllowFwd | home;
  case WKind::Level:
    if (w.at_inches && *w.at_inches == kHomeHeightIn)
      return kAllowHolo | kAllowFwd | home | others;
    return home | others;
  case WKind::Between: return kAllowHolo | kAllowFwd;
  default: return 0;
  }
}

std::variant<std::vector<PoseRunner::Step>, std::string>
PoseRunner::route(const Where &w, const Pose6 &from, const Target &t) {
  Stored st;
  {
    std::lock_guard l(mutex_);
    st = stored_;
    const uint16_t bit = t.kind == Kind::Holo ? kAllowHolo : t.kind == Kind::Fwd ? kAllowFwd : allow_height(t.inches);
    if (!(allowed_from(w) & bit)) {
      if (t.kind == Kind::Height && (w.kind == WKind::Holo || w.kind == WKind::Fwd))
        return std::string("go HOME first: a driving pose goes only to HOME");
      if (t.kind != Kind::Height && w.kind == WKind::Level)
        return std::string("go HOME first: a height goes only to HOME or another height");
      if (t.kind == Kind::Height && w.kind == WKind::Between)
        return std::string("between poses: go to HOLO or FWD first");
      if (t.kind == Kind::Height && t.inches >= kHomeHeightIn && t.inches <= kMaxHeightIn)
        return name(t) + " is outside the limits";
      return std::string("not available from here");
    }
  }
  std::vector<Step> steps;
  const auto stored = [&](const Plan &p) -> bool {
    if (p.empty())
      return false;
    for (const auto &s : p)
      steps.push_back({s, 0.0, true});
    return true;
  };
  const auto live = [&](const Pose6 &goal) -> std::optional<std::string> {
    auto r = plan(from, goal);
    if (auto *p = std::get_if<Plan>(&r)) {
      for (auto &s : *p)
        steps.push_back({std::move(s), 0.0, false});
      return std::nullopt;
    }
    return std::get<std::string>(r) + " (the other button may work)";
  };
  const auto holo = preset(Preset::Holonomic), fwd = preset(Preset::Forward);
  const auto home = level_pose(kHomeHeightIn * kInch);
  if (!holo || !fwd || !home)
    return std::string("a preset cannot be reached by these linkages");
  const bool at_home_exact = w.kind == WKind::Level && w.at_inches == kHomeHeightIn && near_pose(from, *home);

  if (t.kind == Kind::Holo || t.kind == Kind::Fwd) {
    const bool to_holo = t.kind == Kind::Holo;
    if ((w.kind == WKind::Holo && to_holo) || (w.kind == WKind::Fwd && !to_holo))
      return steps; // already there
    if (w.kind == WKind::Holo && st.ready && stored(st.holo_fwd))
      return steps;
    if (w.kind == WKind::Fwd && st.ready && stored(st.fwd_holo))
      return steps;
    if (at_home_exact && st.ready && !st.home_holo.empty() && (to_holo || !st.holo_fwd.empty())) {
      stored(st.home_holo);
      if (!to_holo)
        stored(st.holo_fwd);
      return steps;
    }
    if (w.kind == WKind::Level && !to_holo) { // HOME, not exactly: via HOLO, planned now
      if (const auto why = live(*holo))
        return *why;
      Plan rest;
      auto r = plan(*holo, *fwd);
      if (auto *p = std::get_if<Plan>(&r))
        for (auto &s : *p)
          steps.push_back({std::move(s), 0.0, false});
      else
        return std::get<std::string>(r);
      return steps;
    }
    if (const auto why = live(to_holo ? *holo : *fwd)) // between, HOME not exact, or no stored route
      return *why;
    return steps;
  }

  // a height
  const double h = t.inches * kInch;
  if (w.kind == WKind::Level) {
    if (std::fabs(w.height_mm - h) > kLevelArriveMm)
      steps.push_back({std::nullopt, h, true});
    return steps;
  }
  // HOME from HOLO or FWD (heights other than HOME were refused above)
  if (w.kind == WKind::Fwd) {
    if (st.ready && !st.fwd_holo.empty() && !st.holo_home.empty()) {
      stored(st.fwd_holo);
      stored(st.holo_home);
      return steps;
    }
    if (const auto why = live(*holo))
      return *why;
    auto r = plan(*holo, *home);
    if (auto *p = std::get_if<Plan>(&r))
      for (auto &s : *p)
        steps.push_back({std::move(s), 0.0, false});
    else
      return std::get<std::string>(r);
    return steps;
  }
  if (st.ready && stored(st.holo_home)) // from HOLO
    return steps;
  if (const auto why = live(*home))
    return *why;
  return steps;
}

void PoseRunner::finish_unlocked(Move m, std::string why) {
  phase_ = Phase::Idle;
  move_ = m;
  steps_.clear();
  keys_.clear();
  if (m == Move::Reached)
    progress_ = 100;
  reason_ = std::move(why);
  reason_time_ = Clock::now();
  if (config_.log)
    config_.log("pose " + (target_ ? name(*target_) : std::string("?")) + ": " +
                (m == Move::Reached ? "reached" : m == Move::Refused ? "REFUSED: " : "STOPPED: ") + reason_);
}

void PoseRunner::request(std::optional<Target> t, uint8_t press) {
  std::lock_guard l(mutex_);
  if (!t) {
    if (phase_ != Phase::Idle) {
      finish_unlocked(Move::Stopped, "button released");
      config_.stop("pose: button released");
    }
    return;
  }
  last_request_ = Clock::now();
  const bool new_press = !have_press_ || press != press_;
  have_press_ = true;
  press_ = press;
  if (phase_ != Phase::Idle) {
    if (target_ != t) {
      finish_unlocked(Move::Stopped, "another pose asked for");
      config_.stop("pose: another pose asked for");
    }
    return;
  }
  if (!new_press)
    return;
  phase_ = Phase::Plan;
  move_ = Move::Moving;
  target_ = t;
  progress_ = 0;
  reason_.clear();
}

void PoseRunner::stop(const std::string &why) {
  std::lock_guard l(mutex_);
  if (phase_ == Phase::Idle)
    return;
  finish_unlocked(Move::Stopped, why);
  config_.stop(("pose: " + why).c_str());
}

void PoseRunner::start_step(const LivePose &live) {
  // mutex_ held: a stop() waits until the step is sent, then halts it
  const auto at = pose6(live);
  if (!at) {
    finish_unlocked(Move::Stopped, "a linkage stopped reading");
    config_.stop("pose: linkage not reading");
    return;
  }
  while (step_ < steps_.size()) {
    const Step &s = steps_[step_];
    if (s.stage) {
      keys_.clear();
      for (Key k : s.stage->keys)
        if (val_err(s.stage->goal, *at, k) > kArriveDeg)
          keys_.push_back(k);
      if (!keys_.empty())
        break;
    } else {
      const Where w = where(live);
      if (!(w.kind == WKind::Level && std::fabs(w.height_mm - s.level_height_mm) <= kLevelArriveMm))
        break;
    }
    ++step_;
  }
  if (step_ >= steps_.size()) {
    finish_unlocked(Move::Reached, "");
    return;
  }
  const Step &s = steps_[step_];
  const std::string n = std::to_string(step_ + 1) + "/" + std::to_string(steps_.size());
  const double speed = std::max(1.0, static_cast<double>(config_.speed_deg_s ? config_.speed_deg_s() : 10.0f));
  if (!s.stage) { // level move
    const Where w = where(live);
    if (w.kind != WKind::Level) {
      finish_unlocked(Move::Stopped, "step " + n + ": the wheels are not level");
      return;
    }
    const float bottom_y = static_cast<float>(mid::kBaseUnderside - s.level_height_mm);
    if (const std::string err = config_.move_level(bottom_y, config_.level_speed_mm_s); !err.empty()) {
      finish_unlocked(Move::Stopped, "step " + n + " refused: " + err);
      return;
    }
    const double secs = std::fabs(s.level_height_mm - w.height_mm) / std::max(1.0f, config_.level_speed_mm_s);
    step_timeout_ = std::chrono::milliseconds(10000 + static_cast<int>(2000.0 * secs));
    step_start_ = Clock::now();
    if (config_.log)
      config_.log("pose " + name(*target_) + ": step " + n + ": level move " + mm_text(w.height_mm) + " -> " +
                  mm_text(s.level_height_mm) + " mm");
    return;
  }
  const Stage &st = *s.stage;
  if (!s.trusted) { // option A: the line from the live pose, checked before it is sent
    if (const auto bad = path_problem(*at, keys_, st.goal)) {
      finish_unlocked(Move::Stopped, "step " + n + ": " + *bad);
      config_.stop("pose: step refused");
      return;
    }
  }
  double longest = 0;
  for (Key k : keys_)
    longest = std::max(longest, val_err(st.goal, *at, k));
  Group g;
  for (Key k : keys_) {
    const float scale = static_cast<float>(std::max(0.05, val_err(st.goal, *at, k) / longest));
    if (is_mid(k)) {
      g.mid[k - ML] = std::array<float, 2>{static_cast<float>(st.goal.a[k - ML][0]), static_cast<float>(st.goal.a[k - ML][1])};
      g.mid_scale[k - ML] = scale;
    } else {
      g.corner_s[k] = static_cast<float>(st.goal.s[k]);
      g.corner_scale[k] = scale;
    }
  }
  if (const std::string err = config_.move_group(g); !err.empty()) {
    finish_unlocked(Move::Stopped, "step " + n + " refused: " + err);
    return;
  }
  step_timeout_ = std::chrono::milliseconds(10000 + static_cast<int>(2000.0 * longest / speed));
  step_start_ = Clock::now();
  if (config_.log) {
    std::string ks;
    for (Key k : keys_)
      ks += std::string(ks.empty() ? "" : " + ") + key_name(k);
    config_.log("pose " + name(*target_) + ": step " + n + ": " + ks + " (" + mm_text(longest) + " deg longest" +
                (s.trusted ? ", stored route" : "") + ")");
  }
}

void PoseRunner::tick() {
  std::unique_lock l(mutex_);
  if (phase_ == Phase::Idle)
    return;
  if (Clock::now() - last_request_ > kKeepAlive) {
    finish_unlocked(Move::Stopped, "button released (or link lost)");
    config_.stop("pose: keep-alive lost");
    return;
  }

  if (phase_ == Phase::Plan) {
    const Target want = *target_;
    l.unlock(); // planning can be long: request() / stop() / status() go on meanwhile
    std::string refuse;
    std::optional<std::vector<Step>> got;
    const std::string blocked = config_.blocked ? config_.blocked() : std::string();
    const LivePose live = config_.pose();
    const auto from = pose6(live);
    const auto t0 = Clock::now();
    if (!blocked.empty())
      refuse = blocked;
    else if (live.moving)
      refuse = "the base is already moving";
    else if (!from)
      refuse = "a linkage is not reading (check the console)";
    else {
      auto r = route(where(live), *from, want);
      if (auto *s = std::get_if<std::vector<Step>>(&r))
        got = std::move(*s);
      else
        refuse = std::get<std::string>(r);
    }
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count();
    l.lock();
    if (phase_ != Phase::Plan || target_ != want)
      return; // stopped or changed while planning
    if (!got) {
      finish_unlocked(Move::Refused, refuse);
      return;
    }
    if (config_.log)
      config_.log("pose " + name(want) + ": " + std::to_string(got->size()) + " steps (" + std::to_string(ms) + " ms)");
    if (Clock::now() - last_request_ > kKeepAlive) {
      finish_unlocked(Move::Stopped, "button released while planning");
      return;
    }
    const LivePose now = config_.pose();
    const auto now6 = pose6(now);
    if (!now6 || !near_pose(*now6, *from)) {
      finish_unlocked(Move::Refused, "the base moved while planning: press again");
      return;
    }
    steps_ = std::move(*got);
    step_ = 0;
    phase_ = Phase::Run;
    // Starting a step blocks (arming 8 drives, ~1 s) with the mutex held, so request() cannot
    // come in meanwhile: that time does not count as silence (2026-12-08: a level move was
    // stopped by "keep-alive lost" 0.4 s after it started). Only the blocked time is credited,
    // so a button already released still stops the move.
    const auto step_t0 = Clock::now();
    start_step(now);
    last_request_ = std::min(Clock::now(), last_request_ + (Clock::now() - step_t0));
    return;
  }

  // Run
  if (const std::string b = config_.blocked ? config_.blocked() : std::string(); !b.empty()) {
    finish_unlocked(Move::Stopped, b);
    config_.stop("pose: blocked");
    return;
  }
  const LivePose live = config_.pose();
  const auto at = pose6(live);
  if (!at) {
    finish_unlocked(Move::Stopped, "a linkage stopped reading");
    config_.stop("pose: linkage not reading");
    return;
  }
  const Step &s = steps_[step_];
  bool arrived;
  if (s.stage) {
    arrived = true;
    for (Key k : keys_)
      arrived = arrived && val_err(s.stage->goal, *at, k) <= kArriveDeg;
  } else {
    const Where w = where(live);
    arrived = w.kind == WKind::Level && std::fabs(w.height_mm - s.level_height_mm) <= kLevelArriveMm;
  }
  const auto age = Clock::now() - step_start_;
  if (arrived && !live.moving) {
    ++step_;
    progress_ = static_cast<uint8_t>(100 * step_ / steps_.size());
    // Starting a step blocks (arming 8 drives, ~1 s) with the mutex held, so request() cannot
    // come in meanwhile: that time does not count as silence (2026-12-08: a level move was
    // stopped by "keep-alive lost" 0.4 s after it started). Only the blocked time is credited,
    // so a button already released still stops the move.
    const auto step_t0 = Clock::now();
    start_step(live);
    last_request_ = std::min(Clock::now(), last_request_ + (Clock::now() - step_t0));
    return;
  }
  if (!live.moving && age > (s.stage ? kStartGrace : kLevelStartGrace)) {
    finish_unlocked(Move::Stopped, "a linkage stopped short of its target (see the console log)");
    config_.stop("pose: stopped short");
    return;
  }
  if (age > step_timeout_) {
    finish_unlocked(Move::Stopped, "a step did not arrive in time");
    config_.stop("pose: step timeout");
  }
}

PoseRunner::Status PoseRunner::status(const LivePose &live) {
  const Where w = where(live);
  std::lock_guard l(mutex_);
  Status s;
  if (w.kind == WKind::Holo)
    s.at = Target{Kind::Holo, 0};
  else if (w.kind == WKind::Fwd)
    s.at = Target{Kind::Fwd, 0};
  else if (w.at_inches)
    s.at = Target{Kind::Height, *w.at_inches};
  if (w.kind == WKind::Level)
    s.height_in = static_cast<uint8_t>(std::lround(w.height_mm / kInch));
  s.allowed = allowed_from(w);
  s.active = phase_ != Phase::Idle;
  if (!s.active && move_ != Move::Idle && move_ != Move::Reached && Clock::now() - reason_time_ > kReasonHold)
    move_ = Move::Idle;
  s.move = move_;
  s.target = target_;
  s.progress_pct = progress_;
  s.reason = s.move == Move::Refused || s.move == Move::Stopped ? reason_ : std::string();
  return s;
}

} // namespace base

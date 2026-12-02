#include "drive_controller.hpp"

#include <algorithm>
#include <cmath>

namespace base {

namespace {
struct Bottoms {
  double fl, fr, rl, rr, ml, mr; ///< wheel bottoms (CAD y, mm)
  double mlx, mrx;               ///< middle axle x (CAD)
  double fs[2], rs[2];           ///< corner slider per side (front, rear)
};
std::optional<Bottoms> bottoms(const DriveController::LinkagePose &p) {
  if (!p.sides[0] || !p.sides[1])
    return std::nullopt;
  Bottoms b{};
  for (int k = 0; k < 2; ++k) {
    const auto &s = *p.sides[k];
    const auto f = level::corner_bottom(s.front_s), r = level::corner_bottom(s.rear_s);
    const auto m = mid::solve(s.a1, s.a2);
    if (!f || !r || !m)
      return std::nullopt;
    (k == 0 ? b.fl : b.fr) = *f;
    (k == 0 ? b.rl : b.rr) = *r;
    (k == 0 ? b.ml : b.mr) = m->h.y - mid::kWheelRadius;
    (k == 0 ? b.mlx : b.mrx) = m->h.x;
    b.fs[k] = s.front_s;
    b.rs[k] = s.rear_s;
  }
  return b;
}
std::string fmt1(double v) {
  char buf[16];
  std::snprintf(buf, sizeof buf, "%.1f", v);
  return buf;
}
} // namespace

std::string DriveController::why_not(drive::Mode m, const LinkagePose &p) {
  if (m == drive::Mode::Off)
    return "";
  if (p.moving)
    return "a linkage is moving";
  const auto b = bottoms(p);
  if (!b)
    return "linkage pose not known (calibration / readings)";
  const auto in_range = [](double s) { return std::fabs(s) <= kCornerSRangeDeg; };
  if (m == drive::Mode::Holonomic) {
    for (int k = 0; k < 2; ++k)
      if (!in_range(b->fs[k]) || !in_range(b->rs[k]))
        return "corners must be within +-20 deg of the CAD pose (use Holonomic, then Go)";
    const double lo = std::min({b->fl, b->fr, b->rl, b->rr}), hi = std::max({b->fl, b->fr, b->rl, b->rr});
    if (hi - lo > kLevelTolMm)
      return "corner wheels not level (" + fmt1(hi - lo) + " mm apart)";
    const double lift = std::min(b->ml, b->mr) - hi;
    if (lift < kLiftedMinMm)
      return "middle wheels not lifted (" + fmt1(lift) + " mm above the corners, need " + fmt1(kLiftedMinMm) + ")";
    return "";
  }
  // forward drive
  for (int k = 0; k < 2; ++k)
    if (!in_range(b->rs[k]))
      return "rear corners must be within +-20 deg of the CAD pose (use Forward mode, then Go)";
  const double lo = std::min({b->rl, b->rr, b->ml, b->mr}), hi = std::max({b->rl, b->rr, b->ml, b->mr});
  if (hi - lo > kLevelTolMm)
    return "rear corners and middles not level (" + fmt1(hi - lo) + " mm apart)";
  if (std::fabs(b->mlx - b->mrx) > kConcentricMm)
    return "middle axles not concentric (" + fmt1(std::fabs(b->mlx - b->mrx)) + " mm apart fore/aft)";
  const double lift = std::min(b->fl, b->fr) - hi;
  if (lift < kLiftedMinMm)
    return "front corners not lifted (" + fmt1(lift) + " mm, need " + fmt1(kLiftedMinMm) + ")";
  return "";
}

std::string DriveController::set_mode(std::optional<drive::Mode> mode, Source source) {
  const auto pose = config_.pose();
  std::lock_guard lock(mutex_);
  if (mode && *mode == drive::Mode::Off) {
    off_unlocked(source == Source::Joystick ? "switched off by the joystick" : "switched off from the console / CLI");
    return "";
  }
  if (config_.allowed && !config_.allowed())
    return "brakes engaged: Release brakes first";
  drive::Mode m;
  if (mode) {
    m = *mode;
  } else {
    const auto h = why_not(drive::Mode::Holonomic, pose), f = why_not(drive::Mode::ForwardDrive, pose);
    if (h.empty()) m = drive::Mode::Holonomic;
    else if (f.empty()) m = drive::Mode::ForwardDrive;
    else return "not in a driving pose. Holonomic: " + h + ". Forward drive: " + f;
  }
  if (const auto why = why_not(m, pose); !why.empty())
    return std::string(drive::mode_name(m)) + ": " + why;
  if (mode_ != drive::Mode::Off && mode_ != m)
    off_unlocked(""); // switching straight from one mode to the other: the old wheels go off first
  if (config_.lock_linkages)
    config_.lock_linkages(true);
  mode_ = m;
  state_ = State::Driving;
  source_ = source;
  x_ = y_ = twist_ = 0;
  last_cmd_ = std::chrono::steady_clock::now();
  last_stop_.clear();
  apply_unlocked(true);
  return "";
}

std::string DriveController::command(double x, double y, double twist, Source source) {
  std::lock_guard lock(mutex_);
  if (mode_ == drive::Mode::Off)
    return last_stop_.empty() ? std::string("drive mode is off") : "drive mode is off (" + last_stop_ + ")";
  if (source != source_ && source_ != Source::None)
    return source_ == Source::Joystick ? "the joystick is driving: switch the mode on here to take over"
                                       : "the console is driving: enable on the joystick to take over";
  if (state_ == State::Stopped)
    return "stopped (" + last_stop_ + "): switch the mode on again";
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(twist))
    return "non-finite command";
  x_ = x;
  y_ = y;
  twist_ = twist;
  last_cmd_ = std::chrono::steady_clock::now();
  return "";
}

void DriveController::stop(const char *why) {
  std::lock_guard lock(mutex_);
  if (mode_ == drive::Mode::Off)
    return;
  state_ = State::Stopped;
  last_stop_ = why;
  x_ = y_ = twist_ = 0;
  apply_unlocked(true);
}

void DriveController::set_profile_scale(double s) {
  std::lock_guard lock(mutex_);
  profile_ = std::clamp(s, 0.1, 1.0);
}

void DriveController::off(const char *why) {
  std::lock_guard lock(mutex_);
  if (mode_ != drive::Mode::Off)
    off_unlocked(why);
}
void DriveController::off_unlocked(const std::string &why) {
  if (config_.wheels) {
    std::array<std::optional<float>, drive::kWheels> none{};
    config_.wheels(none);
  }
  if (mode_ != drive::Mode::Off && config_.lock_linkages)
    config_.lock_linkages(false);
  mode_ = drive::Mode::Off;
  state_ = State::Off;
  last_stop_ = why;
  source_ = Source::None;
  x_ = y_ = twist_ = 0;
  last_twist_ = {};
  last_rpm_ = {};
}

void DriveController::apply_unlocked(bool zero) {
  const Caps c = mode_ == drive::Mode::Holonomic ? kHoloCaps : kFwdCaps;
  const auto t = zero ? drive::Twist{} : drive::from_stick(mode_, x_, y_, twist_, c.v_mps * profile_, c.w_deg_s * profile_ * M_PI / 180.0);
  const auto w = drive::wheel_rpm(mode_, t, config_.max_wheel_rpm);
  const auto on = drive::powered(mode_);
  std::array<std::optional<float>, drive::kWheels> sp{};
  for (size_t i = 0; i < drive::kWheels; ++i)
    if (on[i]) sp[i] = static_cast<float>(w.rpm[i]);
  last_twist_ = t;
  last_scale_ = w.scale;
  for (size_t i = 0; i < drive::kWheels; ++i) last_rpm_[i] = static_cast<float>(w.rpm[i]);
  if (config_.wheels) {
    const auto err = config_.wheels(sp);
    if (!err.empty() && state_ == State::Driving) {
      state_ = State::Stopped;
      last_stop_ = "wheel drive: " + err;
    }
  }
}

void DriveController::tick() {
  {
    std::lock_guard lock(mutex_);
    if (mode_ == drive::Mode::Off)
      return; // nothing to do: no pose read (8 SDO reads) while not driving
  }
  const auto pose = config_.pose();
  std::lock_guard lock(mutex_);
  if (mode_ == drive::Mode::Off)
    return;
  if (config_.allowed && !config_.allowed()) {
    off_unlocked("brakes engaged"); // everything off
    return;
  }
  if (state_ == State::Driving) {
    if (const auto why = why_not(mode_, pose); !why.empty()) {
      state_ = State::Stopped;
      last_stop_ = "left the " + std::string(drive::mode_name(mode_)) + " pose: " + why;
    }
  }
  const auto age = std::chrono::steady_clock::now() - last_cmd_;
  if (state_ == State::Driving && age > kLostTimeout) {
    state_ = State::Stopped;
    last_stop_ = source_ == Source::Joystick ? "joystick lost (no command for 2 s)" : "no drive command for 2 s";
  }
  const bool zero = state_ != State::Driving || age > kHoldTimeout;
  apply_unlocked(zero);
}

DriveController::Snapshot DriveController::snapshot() const {
  const auto pose = config_.pose();
  Snapshot s;
  s.holo_why = why_not(drive::Mode::Holonomic, pose);
  s.fwd_why = why_not(drive::Mode::ForwardDrive, pose);
  std::lock_guard lock(mutex_);
  s.mode = mode_;
  s.state = state_;
  s.source = source_;
  s.last_stop = last_stop_;
  s.twist = last_twist_;
  s.scale = last_scale_;
  const Caps c = mode_ == drive::Mode::ForwardDrive ? kFwdCaps : kHoloCaps;
  s.caps = {c.v_mps * profile_, c.w_deg_s * profile_};
  s.rpm = last_rpm_;
  // while a mode is on the pose is locked by design; report the active mode as ready
  if (mode_ == drive::Mode::Holonomic && s.holo_why == "a linkage is moving") s.holo_why.clear();
  if (mode_ == drive::Mode::ForwardDrive && s.fwd_why == "a linkage is moving") s.fwd_why.clear();
  return s;
}

} // namespace base

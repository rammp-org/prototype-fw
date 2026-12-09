#include "base_controller.hpp"

#include <algorithm>
#include <vector>
#include <cmath>

namespace base {

namespace {
constexpr float kStopDecelDegS2 = 60.0f;
constexpr double kOvershootDeg = 1.0;  ///< watchdog: past the target / the wrong way by this much
constexpr double kArrivedDeg = 0.3;  ///< within this of the target = arrived
constexpr double kHoldDriftDeg = 1.0; ///< a holding drive that drifts this far from its target -> STOP
constexpr auto kTimeoutSlack = std::chrono::seconds(3);
constexpr uint16_t kEnabledMask = 0x006F, kOperationEnabled = 0x0027;

bool is_enabled(uint16_t sw) { return (sw & kEnabledMask) == kOperationEnabled; }
} // namespace

const char *BaseController::to_string(Result result) {
  switch (result) {
  case Result::Ok:
    return "ok";
  case Result::InvalidArgument:
    return "invalid argument";
  case Result::OutOfLimits:
    return "refused by the limit checks";
  case Result::NotCalibrated:
    return "not calibrated (corner direction not confirmed, or middle zero missing)";
  case Result::StepTooLarge:
    return "step too large (unused: no step limit)";
  case Result::BrakesEngaged:
    return "brakes engaged: click Release brakes first";
  case Result::Busy:
    return "a move is still running on that motor";
  case Result::ActuatorFailed:
    return "actuator command failed";
  }
  return "?";
}

BaseController::BaseController(const Config &config)
    : espp::BaseComponent("BaseController", config.log_level)
    , config_(config) {
  cal_.corner_sign = config.corner_sign;
  speed_deg_s_ = config.profile.velocity_degrees_per_second;
}

BaseController::Result BaseController::set_speed(float deg_s) {
  std::lock_guard lock(mutex_);
  if (!std::isfinite(deg_s) || deg_s <= 0.0f)
    return Result::InvalidArgument;
  if (deg_s > config_.max_speed_deg_s)
    return Result::OutOfLimits;
  speed_deg_s_ = deg_s;
  logger_.info("move speed {:.1f} deg/s", deg_s);
  return Result::Ok;
}

// ======================= level move =======================
// All six wheels together, as ONE smooth profile move per motor (no streaming): every motor
// gets its end target (5-bars symmetric, so their axles go straight up / down), all are armed
// first (profile with a speed scaled to its own travel, drive on) and then started back to
// back, so they share one normalized trapezoid and arrive together. Between two level poses the
// wheels then stay within a few mm of one plane by geometry alone (127 -> 200 mm: 2.6 mm; the
// full 49 -> 253 mm: 11 mm); the expected spread is computed first and the watchdog STOPs if the
// real spread exceeds it by kLevelSpreadMarginMm.

std::optional<std::array<double, kMotorCount>> BaseController::level_models(double h,
                                                                           std::array<double, 2> hx) const {
  const auto s = level::corner_s_for_bottom(h);
  if (!s)
    return std::nullopt;
  std::array<double, kMotorCount> out{};
  for (size_t k = 0; k < kSideCount; ++k) {
    const auto c = level::mid_ik({hx[k], h + mid::kWheelRadius});
    if (!c)
      return std::nullopt;
    for (size_t i = 0; i < kMotors.size(); ++i) {
      if (static_cast<size_t>(kMotors[i].side) != k)
        continue;
      if (kMotors[i].role == Role::Corner) out[i] = *s;
      else if (kMotors[i].role == Role::MidFront) out[i] = (*c)[0];
      else out[i] = (*c)[1];
    }
  }
  return out;
}

// spread (max - min) of the six wheel bottoms for per-motor model values; false if unsolvable
static bool wheel_spread(const std::array<double, kMotorCount> &q, double &lo, double &hi) {
  lo = 1e9;
  hi = -1e9;
  for (size_t k = 0; k < kSideCount; ++k) {
    double fs = 0, rs = 0, a1 = 0, a2 = 0;
    for (size_t i = 0; i < kMotors.size(); ++i) {
      if (static_cast<size_t>(kMotors[i].side) != k) continue;
      if (kMotors[i].role == Role::Corner) (kMotors[i].rear ? rs : fs) = q[i];
      else if (kMotors[i].role == Role::MidFront) a1 = q[i];
      else a2 = q[i];
    }
    const auto m = mid::solve(a1, a2);
    const auto bf = level::corner_bottom(fs), br = level::corner_bottom(rs);
    if (!m || !bf || !br)
      return false;
    for (const double b : {*bf, *br, m->h.y - mid::kWheelRadius}) { lo = std::min(lo, b); hi = std::max(hi, b); }
  }
  return true;
}

BaseController::Result BaseController::move_level(float bottom_y, float speed_mm_s, float hx_left,
                                                  float hx_right, std::string &why) {
  std::lock_guard lock(mutex_);
  if (drive_lock_) {
    why = "drive mode is on: switch driving off first";
    return Result::Busy;
  }
  why.clear();
  if (!std::isfinite(bottom_y) || !(speed_mm_s > 0.0f) || !std::isfinite(hx_left) || !std::isfinite(hx_right))
    return Result::InvalidArgument;
  if (brakes_latched_)
    return Result::BrakesEngaged;
  if (level_)
    return Result::Busy;
  for (const auto &w : watch_)
    if (w.active)
      return Result::Busy;
  // where every wheel is now: level, and both sides known
  const auto model = read_models();
  std::array<double, kMotorCount> q0{};
  for (size_t i = 0; i < kMotors.size(); ++i) {
    if (!model[i] || (kMotors[i].role == Role::Corner && cal_.corner_sign[i] == 0)) {
      why = "every motor must answer and every corner direction be confirmed";
      return Result::NotCalibrated;
    }
    q0[i] = *model[i];
  }
  double lo, hi;
  if (!wheel_spread(q0, lo, hi)) {
    why = "a linkage pose cannot be solved";
    return Result::OutOfLimits;
  }
  if (hi - lo > kLevelStartTolMm) {
    why = "the wheels are " + std::to_string(hi - lo).substr(0, 4) + " mm apart now, not level (use a joint Go first)";
    return Result::OutOfLimits;
  }
  const double h0 = 0.5 * (lo + hi), h1 = bottom_y;
  std::array<double, 2> hx0{};
  for (size_t k = 0; k < kSideCount; ++k) {
    double a1 = 0, a2 = 0;
    for (size_t i = 0; i < kMotors.size(); ++i)
      if (static_cast<size_t>(kMotors[i].side) == k && kMotors[i].role != Role::Corner)
        (kMotors[i].role == Role::MidFront ? a1 : a2) = q0[i];
    hx0[k] = mid::solve(a1, a2)->h.x;
  }
  // the middle axles keep their fore/aft position: straight up / down (the console's hx is ignored)
  (void)hx_left;
  (void)hx_right;
  const std::array<double, 2> hx1 = hx0;
  const auto q1 = level_models(h1, hx1);
  if (!q1) {
    why = "that plane cannot be reached";
    return Result::OutOfLimits;
  }
  // every motor moves linearly in its own angle, all on one normalized trapezoid: check that
  // path and the spread it gives (geometry only)
  std::array<double, kMotorCount> dq{};
  double longest = 0;
  for (size_t i = 0; i < kMotors.size(); ++i) {
    dq[i] = wrap180((*q1)[i] - q0[i]);
    longest = std::max(longest, std::fabs(dq[i]));
  }
  double expected = 0;
  for (int j = 0; j <= 50; ++j) {
    std::array<double, kMotorCount> q{};
    for (size_t i = 0; i < kMotors.size(); ++i) q[i] = q0[i] + dq[i] * j / 50.0;
    double l, h;
    if (!wheel_spread(q, l, h)) { why = "the path cannot be solved"; return Result::OutOfLimits; }
    expected = std::max(expected, h - l);
    for (size_t k = 0; k < kSideCount; ++k) {
      SidePose sp;
      sp.right = k == 1;
      for (size_t i = 0; i < kMotors.size(); ++i) {
        if (static_cast<size_t>(kMotors[i].side) != k) continue;
        if (kMotors[i].role == Role::Corner) (kMotors[i].rear ? sp.rear_s : sp.front_s) = q[i];
        else if (kMotors[i].role == Role::MidFront) sp.a1 = q[i];
        else sp.a2 = q[i];
      }
      const auto bad = j < 50 ? check_side(sp, kCornerGraceDeg, kSettleSlackDeg, kSettleSlackMm) : check_side(sp);
      if (bad) {
        why = std::string(k == 0 ? "left" : "right") + " side at " + std::to_string(j * 2) + "% of the way: " + std::string(*bad);
        return Result::OutOfLimits;
      }
    }
  }
  if (longest < 0.05) {
    why = "already there";
    return Result::Ok;
  }
  // speeds: the plane at speed_mm_s, the longest motor no faster than the speed setting
  const double secs = std::fabs(h1 - h0) / speed_mm_s;
  const double v_long = std::min<double>(speed_deg_s_, longest / std::max(secs, 1e-3));
  // arm every motor first (profile + drive on), then start them back to back
  std::array<double, kMotorCount> raw0{}, target{}, scale{};
  for (size_t i = 0; i < kMotors.size(); ++i) {
    const auto raw = read_raw(i);
    const auto d = raw_delta_for(i, dq[i], cal_);
    if (!raw || !d) { why = std::string(kMotors[i].name) + ": no reading"; return Result::ActuatorFailed; }
    raw0[i] = *raw;
    target[i] = *raw + *d;
    scale[i] = std::clamp(v_long / speed_deg_s_ * std::fabs(dq[i]) / longest, kMinSpeedScale, 1.0);
    if (!verify_profile(i, scale[i]) || !prepare_to_move(i)) {
      stop_unlocked("level move could not arm a motor");
      why = std::string(kMotors[i].name) + " could not be armed";
      return Result::ActuatorFailed;
    }
  }
  const auto t_start = std::chrono::steady_clock::now();
  for (size_t i = 0; i < kMotors.size(); ++i) {
    if (!config_.motors[i].move_absolute(static_cast<float>(target[i]), true)) {
      stop_unlocked("level move: a motor did not start");
      why = std::string(kMotors[i].name) + " did not start";
      return Result::ActuatorFailed;
    }
    const auto now = std::chrono::steady_clock::now();
    const double speed = speed_deg_s_ * scale[i];
    const double accel = config_.profile.acceleration_degrees_per_second_squared *
                         (speed_deg_s_ / config_.profile.velocity_degrees_per_second) * scale[i];
    const double secs_i = std::fabs(target[i] - raw0[i]) / speed + speed / accel;
    watch_[i] = {.active = true,
                 .holding = false,
                 .start_raw = raw0[i],
                 .target_raw = target[i],
                 .deadline = now + std::chrono::milliseconds(static_cast<int>(secs_i * 1000)) + kTimeoutSlack,
                 .speed_limit = kOverspeedFactor * speed + kOverspeedMarginDegS,
                 .t0 = now,
                 .v = speed,
                 .a = accel,
                 .last_raw = raw0[i],
                 .last_t = now};
  }
  const double skew_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
  level_ = LevelGuard{.allowed = expected + kLevelSpreadMarginMm, .h1 = h1};
  logger_.info("LEVEL {:.1f} -> {:.1f} mm: longest motor {:.1f} deg at {:.1f} deg/s, expected spread {:.2f} mm, "
               "all started within {:.0f} ms",
               h0, h1, longest, v_long, expected, skew_ms);
  return Result::Ok;
}

void BaseController::level_check(const std::array<std::optional<double>, kMotorCount> &model) {
  bool any = false;
  for (const auto &w : watch_) any = any || w.active;
  std::array<double, kMotorCount> q{};
  for (size_t i = 0; i < kMotors.size(); ++i) {
    if (!model[i]) { stop_unlocked("level move lost a reading"); return; }
    q[i] = *model[i];
  }
  double lo, hi;
  if (!wheel_spread(q, lo, hi)) { stop_unlocked("level move: pose unsolvable"); return; }
  level_->worst = std::max(level_->worst, hi - lo);
  if (hi - lo > level_->allowed) {
    logger_.error("WATCHDOG LEVEL: wheels {:.1f} mm apart (expected at most {:.1f}): STOP", hi - lo, level_->allowed);
    stop_unlocked("level move: wheels apart");
    return;
  }
  if (!any) {
    logger_.info("LEVEL done at {:.1f} mm (worst spread {:.2f} mm)", 0.5 * (lo + hi), level_->worst);
    level_.reset();
  }
}

size_t BaseController::corner_motor(uint8_t corner_index) {
  static constexpr Linkage kCorners[] = {Linkage::FL, Linkage::FR, Linkage::RL, Linkage::RR};
  for (size_t i = 0; i < kMotors.size(); ++i)
    if (kMotors[i].role == Role::Corner && kMotors[i].linkage == kCorners[corner_index])
      return i;
  return 0;
}

bool BaseController::initialize() {
  std::lock_guard lock(mutex_);
  for (size_t i = 0; i < kMotors.size(); ++i) {
    if (kMotors[i].role == Role::Corner)
      continue;
    int32_t pulses = 0;
    if (config_.motors[i].read_saved_zero(pulses)) {
      cal_.mid_zero_deg[i] = static_cast<double>(pulses) * EyouMotor::kDegreesPerOutputTurn /
                             EyouMotor::kPulsesPerOutputTurn;
      logger_.info("{} ({}): middle zero {:.3f} deg from NVS", kMotors[i].name, kMotors[i].node,
                   *cal_.mid_zero_deg[i]);
    } else {
      logger_.warn("{} ({}): no middle zero in NVS - this 5-bar cannot move", kMotors[i].name,
                   kMotors[i].node);
    }
  }
  for (size_t i = 0; i < kMotors.size(); ++i) {
    if (kMotors[i].role != Role::Corner || !config_.load_sign)
      continue;
    if (const auto saved = config_.load_sign(kMotors[i].node)) {
      if (*saved >= -1 && *saved <= 1) {
        cal_.corner_sign[i] = *saved;
        logger_.info("{} ({}): direction {} from the board's NVS (overrides menuconfig)",
                     kMotors[i].name, kMotors[i].node, *saved);
      }
    }
  }
  for (size_t i = 0; i < kMotors.size(); ++i) {
    if (kMotors[i].role != Role::Corner || !config_.load_ref)
      continue;
    if (const auto ref = config_.load_ref(kMotors[i].node); ref && std::isfinite(*ref)) {
      cal_.corner_raw_ref[i] = *ref;
      logger_.info("{} ({}): reference raw {:.2f} deg = s {:.2f}, set on the bench (NVS)",
                   kMotors[i].name, kMotors[i].node, *ref, kCornerSRef);
    }
  }
  for (size_t i = 0; i < kMotors.size(); ++i) {
    if (kMotors[i].role == Role::Corner)
      logger_.info("{} ({}): direction {}", kMotors[i].name, kMotors[i].node,
                   cal_.corner_sign[i] == 0 ? "NOT CONFIRMED (jog test only)"
                                            : (cal_.corner_sign[i] > 0 ? "+raw = wheel up"
                                                                       : "+raw = wheel down"));
  }
  if (!config_.can_ok)
    return false;
  bool ok = true;
  for (size_t i = 0; i < kMotors.size(); ++i) {
    // node reset + profile position, drive NOT enabled
    configured_[i] = config_.motors[i].configure_profile_position(config_.profile, false);
    profile_scale_[i] = 1.0;
    if (!configured_[i]) {
      logger_.error("{} ({}): profile setup failed - this motor will not move", kMotors[i].name,
                    kMotors[i].node);
      ok = false;
    }
  }
  return set_torque_limit(config_.boot_torque_permille) == Result::Ok && ok;
}

BaseController::Result BaseController::set_torque_limit(uint16_t permille) {
  std::lock_guard lock(mutex_);
  if (permille == 0 || permille > config_.max_torque_permille)
    return Result::OutOfLimits;
  bool ok = true;
  for (size_t i = 0; i < kMotors.size(); ++i) {
    auto &m = config_.motors[i];
    if (!configured_[i]) { // retry the profile setup a failed boot left out
      configured_[i] = m.configure_profile_position(config_.profile, false);
      profile_scale_[i] = 1.0;
      logger_.info("{} ({}): profile setup retry: {}", kMotors[i].name, kMotors[i].node,
                   configured_[i] ? "ok" : "FAILED");
      ok = ok && configured_[i];
    }
    if (rated_torque_mnm_.load() == 0) {
      uint32_t rated = 0;
      if (m.get_rated_torque(rated, 50) && rated != 0)
        rated_torque_mnm_.store(rated);
    }
    uint16_t back = 0;
    if (!m.set_max_torque(permille) || !m.get_max_torque(back) || back != permille) {
      logger_.error("{} ({}): torque limit {} not confirmed (read {})", kMotors[i].name,
                    kMotors[i].node, permille, back);
      ok = false;
    }
  }
  torque_limit_.store(ok ? permille : 0); // partial success = no confirmed limit: moves refused
  logger_.info("torque limit {} permille of rated ({} mNm) on every motor: {}", permille,
               rated_torque_mnm_.load(), ok ? "ok" : "FAILED");
  return ok ? Result::Ok : Result::ActuatorFailed;
}

BaseController::Result BaseController::set_corner_sign(uint8_t node, int8_t sign,
                                                       std::string &why) {
  std::lock_guard lock(mutex_);
  why.clear();
  why.clear();
  const auto i = motor_index(node);
  if (!i || kMotors[*i].role != Role::Corner || sign < -1 || sign > 1) {
    why = "node must be a corner (107, 108, 113, 114) and sign -1, 0 or 1";
    return Result::InvalidArgument;
  }
  if (watch_[*i].active)
    return Result::Busy;
  if (config_.save_sign && !config_.save_sign(node, sign)) {
    why = "could not save it on the board (NVS)";
    return Result::ActuatorFailed;
  }
  cal_.corner_sign[*i] = sign;
  logger_.warn("{} ({}): direction set to {} ({}){}", kMotors[*i].name, node, sign,
               sign == 0 ? "not confirmed" : (sign > 0 ? "+raw = wheel up" : "+raw = wheel down"),
               config_.save_sign ? ", saved" : " (NOT saved: no NVS)");
  return Result::Ok;
}

BaseController::Result BaseController::set_corner_reference(uint8_t node, float s_here,
                                                            std::string &why) {
  std::lock_guard lock(mutex_);
  if (drive_lock_) {
    why = "drive mode is on: switch driving off first";
    return Result::Busy;
  }
  why.clear();
  const auto i = motor_index(node);
  if (!i || kMotors[*i].role != Role::Corner || !std::isfinite(s_here) ||
      s_here < corner::kMinS || s_here > corner::kMaxS) {
    why = "node must be a corner (107, 108, 113, 114) and s within -151.7 .. +33";
    return Result::InvalidArgument;
  }
  if (cal_.corner_sign[*i] == 0) {
    why = "save its direction first (direction test)";
    return Result::NotCalibrated;
  }
  if (watch_[*i].active)
    return Result::Busy;
  const auto raw = read_raw(*i);
  if (!raw) {
    why = "position unreadable";
    return Result::ActuatorFailed;
  }
  // s = s_ref + sign * (raw - ref)  ->  ref = raw - (s_here - s_ref) / sign
  const double ref = *raw - (s_here - kCornerSRef) / cal_.corner_sign[*i];
  if (config_.save_ref && !config_.save_ref(node, ref)) {
    why = "could not save it on the board (NVS)";
    return Result::ActuatorFailed;
  }
  const double old = cal_.corner_raw_ref[*i];
  cal_.corner_raw_ref[*i] = ref;
  watch_[*i].holding = false; // its hold point is unchanged, but re-arm on the next move
  logger_.warn("{} ({}): reference set: raw {:.2f} is now s {:.2f} (reference raw {:.2f} -> {:.2f}){}",
               kMotors[*i].name, node, *raw, s_here, old, ref, config_.save_ref ? ", saved" : " (NOT saved)");
  return Result::Ok;
}

std::optional<double> BaseController::read_raw(size_t i) {
  float raw = 0.0f;
  if (!config_.motors[i].get_position(raw))
    return std::nullopt;
  return raw;
}

std::array<std::optional<double>, kMotorCount> BaseController::read_models() {
  std::array<std::optional<double>, kMotorCount> out{};
  for (size_t i = 0; i < kMotors.size(); ++i) {
    const auto raw = read_raw(i);
    if (raw)
      out[i] = model_from_raw(i, *raw, cal_);
    // corner recovery bounds (Rev N): outside the travel -> its own reading is its bound, tightening
    if (kMotors[i].role != Role::Corner || !out[i])
      continue;
    const double s = *out[i];
    if (s > corner::kMaxS) {
      const double b = s + kRecoverMarginDeg;
      if (!recovering_hi_[i]) logger_.warn("{}: s {:.2f} is above the travel (+{:.0f}): it may only move back down", kMotors[i].name, s, corner::kMaxS);
      recover_hi_[i] = recovering_hi_[i] ? std::min(recover_hi_[i], b) : b;
      recovering_hi_[i] = true;
    } else {
      recovering_hi_[i] = false;
    }
    if (s < corner::kMinS) {
      const double b = s - kRecoverMarginDeg;
      if (!recovering_lo_[i]) logger_.warn("{}: s {:.2f} is below the travel ({:.1f}): it may only move back up", kMotors[i].name, s, corner::kMinS);
      recover_lo_[i] = recovering_lo_[i] ? std::max(recover_lo_[i], b) : b;
      recovering_lo_[i] = true;
    } else {
      recovering_lo_[i] = false;
    }
  }
  return out;
}

std::optional<SidePose>
BaseController::side_pose_from(Side side,
                               const std::array<std::optional<double>, kMotorCount> &model) const {
  SidePose p;
  p.right = side == Side::Right;
  bool have[4] = {};
  for (size_t i = 0; i < kMotors.size(); ++i) {
    const auto &m = kMotors[i];
    if (m.side != side || !model[i])
      continue;
    if (m.role == Role::Corner && !m.rear) {
      p.front_s = *model[i]; have[0] = true;
      if (recovering_lo_[i]) p.front_lo = recover_lo_[i];
      if (recovering_hi_[i]) p.front_hi = recover_hi_[i];
    }
    if (m.role == Role::Corner && m.rear) {
      p.rear_s = *model[i]; have[3] = true;
      if (recovering_lo_[i]) p.rear_lo = recover_lo_[i];
      if (recovering_hi_[i]) p.rear_hi = recover_hi_[i];
    }
    if (m.role == Role::MidFront) { p.a1 = *model[i]; have[1] = true; }
    if (m.role == Role::MidRear) { p.a2 = *model[i]; have[2] = true; }
  }
  if (!(have[0] && have[1] && have[2] && have[3]))
    return std::nullopt;
  return p;
}

BaseController::DrivePose BaseController::drive_pose() {
  std::lock_guard lock(mutex_);
  DrivePose p;
  const auto model = read_models();
  for (size_t k = 0; k < kSideCount; ++k)
    p.sides[k] = side_pose_from(static_cast<Side>(k), model);
  for (const auto &w : watch_)
    p.moving = p.moving || w.active;
  p.moving = p.moving || level_.has_value();
  return p;
}

State BaseController::snapshot() {
  std::lock_guard lock(mutex_);
  State s;
  s.can_ok = config_.can_ok;
  s.motors_ok = true;
  std::array<std::optional<double>, kMotorCount> model{};
  for (size_t i = 0; i < kMotors.size(); ++i) {
    auto &m = config_.motors[i];
    auto &t = s.motors[i];
    t.node = kMotors[i].node;
    float raw = 0.0f;
    const bool pos_ok = m.get_position(raw);
    t.ok = pos_ok && m.get_statusword(t.statusword);
    m.get_error_code(t.error_code);
    if (pos_ok) {
      t.raw_deg = raw;
      model[i] = model_from_raw(i, raw, cal_);
      if (model[i])
        t.model_deg = static_cast<float>(*model[i]);
    }
    m.get_torque(t.torque_permille);
    m.get_velocity(t.velocity_deg_s);
    t.sensor_ok = m.get_sensor_torque(t.sensor_torque_nm);
    t.moving = watch_[i].active;
    s.any_moving = s.any_moving || t.moving;
    s.motors_ok = s.motors_ok && t.ok;
  }
  s.brakes_engaged = brakes_latched_; // the latch, not "every drive off"
  for (size_t k = 0; k < kSideCount; ++k) {
    auto &st = s.sides[k];
    const auto pose = side_pose_from(static_cast<Side>(k), model);
    if (!pose) {
      st.reason = "side not fully calibrated / not answering";
      continue;
    }
    st.pose_valid = true;
    st.pose = *pose;
    if (const auto g = corner_to_mid_gap_with_grace(pose->front_s, pose->a1, pose->a2, false, pose->right, kCornerGraceDeg))
      st.front_gap_mm = static_cast<float>(g->mm);
    if (const auto g = corner_to_mid_gap_with_grace(pose->rear_s, pose->a1, pose->a2, true, pose->right, kCornerGraceDeg))
      st.rear_gap_mm = static_cast<float>(g->mm);
    SidePose strict = *pose; // the real travel: the error shows until a recovering corner is back
    strict.front_lo = strict.rear_lo = corner::kMinS;
    strict.front_hi = strict.rear_hi = corner::kMaxS;
    const auto why = check_side(strict);
    st.allowed = !why;
    if (why)
      st.reason = std::string(*why);
  }
  if (config_.can_bus != nullptr && config_.can_ok) {
    const auto c = config_.can_bus->get_status();
    s.can = {.started = true,
             .bus_off = c.bus_off,
             .state = c.state,
             .tec = c.tx_error_count,
             .rec = c.rx_error_count,
             .bus_errors = c.bus_error_count,
             .bus_off_count = c.bus_off_count,
             .signal_errors = c.stuff_errors + c.form_errors + c.bit_errors,
             .ack_errors = c.ack_errors};
  }
  return s;
}

BaseController::Result BaseController::check(Side side, const SidePose &pose,
                                             std::string &why) const {
  why.clear();
  SidePose p = pose;
  p.right = side == Side::Right;
  if (const auto reason = check_side(p)) {
    why = std::string(*reason);
    return Result::OutOfLimits;
  }
  return Result::Ok;
}

bool BaseController::prepare_to_move(size_t i) {
  if (!torque_ready(i))
    return false;
  auto &m = config_.motors[i];
  uint16_t sw = 0;
  if (m.get_statusword(sw) && is_enabled(sw))
    return true;
  return m.enable_drive(); // profile position, target = actual: no jump
}

bool BaseController::torque_ready(size_t i) {
  auto &m = config_.motors[i];
  const uint16_t limit = torque_limit_.load();
  if (limit == 0 || limit > config_.max_torque_permille || !configured_[i]) {
    // boot setup did not complete (torque limit / profile unknown): never enable
    logger_.error("{}: refused - torque limit or profile not confirmed since boot "
                  "(power the motors, then reset the board or set torque_limit_permille)",
                  kMotors[i].name);
    return false;
  }
  uint16_t cap = 0;
  if (!m.get_max_torque(cap) || cap == 0 || cap > config_.max_torque_permille) {
    // a node reset can restore the drive default: write it back before enabling
    if (!m.set_max_torque(limit) || !m.get_max_torque(cap) || cap != limit) {
      logger_.error("{}: torque limit not confirmed, move refused", kMotors[i].name);
      return false;
    }
  }
  return true;
}

bool BaseController::verify_profile(size_t i, double speed_scale) {
  // Read the drive's profile back before every move: a drive that lost it (node reset, power
  // cycle) runs at its own default speed. Rewrite it if it is off; refuse if that fails.
  auto &m = config_.motors[i];
  const auto &p = config_.profile;
  const double k = speed_deg_s_ / p.velocity_degrees_per_second * speed_scale; // ramps scale with speed
  const EyouMotor::ProfilePositionConfig want{static_cast<float>(p.velocity_degrees_per_second * k),
                                              static_cast<float>(p.acceleration_degrees_per_second_squared * k),
                                              static_cast<float>(p.deceleration_degrees_per_second_squared * k)};
  const auto close = [](double a, double b) { return std::fabs(a - b) <= 0.05 * std::fabs(b) + 0.05; };
  const auto matches = [&](const EyouMotor::ProfilePositionConfig &c) {
    return close(c.velocity_degrees_per_second, want.velocity_degrees_per_second) &&
           close(c.acceleration_degrees_per_second_squared, want.acceleration_degrees_per_second_squared) &&
           close(c.deceleration_degrees_per_second_squared, want.deceleration_degrees_per_second_squared);
  };
  EyouMotor::ProfilePositionConfig now{};
  if (m.get_profile_position_config(now) && matches(now)) {
    profile_scale_[i] = speed_scale;
    return true;
  }
  logger_.warn("{}: drive profile was {:.2f} deg/s, {:.1f} / {:.1f} deg/s^2 (want {:.2f} deg/s): rewriting",
               kMotors[i].name, now.velocity_degrees_per_second, now.acceleration_degrees_per_second_squared,
               now.deceleration_degrees_per_second_squared, want.velocity_degrees_per_second);
  if (m.set_profile_position_config(want) && m.get_profile_position_config(now) && matches(now)) {
    profile_scale_[i] = speed_scale;
    return true;
  }
  profile_scale_[i] = -1.0;
  logger_.error("{}: profile speed not confirmed, move refused", kMotors[i].name);
  return false;
}

bool BaseController::start_move(size_t i, double target_raw, double current_raw, double speed_scale,
                                bool single_motor) {
  auto &m = config_.motors[i];
  // a single-motor jog may run with the other brakes on (the caller checked this motor is on)
  if (brakes_latched_ && !single_motor) {
    logger_.error("{}: brakes engaged, move refused (Release brakes first)", kMotors[i].name);
    return false;
  }
  // a 5-bar move runs both cranks on scaled profiles so they start and arrive together (the
  // crank angles then move along a straight line, the path the console checked). Everything
  // else runs at the full profile.
  // above 1 only from move_corner_free (a wheel in the air) and a group's boost, both checked there
  speed_scale = std::clamp(speed_scale, kMinSpeedScale, std::max(1.0, static_cast<double>(kFreeCornerMaxDegS) / speed_deg_s_));
  if (!verify_profile(i, speed_scale))
    return false;
  if (!prepare_to_move(i) || !m.move_absolute(static_cast<float>(target_raw), true)) {
    logger_.error("{}: move to raw {:.2f} failed; disabling it", kMotors[i].name, target_raw);
    m.disable_drive(300);
    return false;
  }
  const double speed = speed_deg_s_ * speed_scale;
  const double accel = config_.profile.acceleration_degrees_per_second_squared *
                       (speed_deg_s_ / config_.profile.velocity_degrees_per_second) * speed_scale;
  const double secs = std::fabs(target_raw - current_raw) / speed + speed / accel;
  const auto now = std::chrono::steady_clock::now();
  watch_[i] = {.active = true,
               .holding = false,
               .start_raw = current_raw,
               .target_raw = target_raw,
               .deadline = now + std::chrono::milliseconds(static_cast<int>(secs * 1000)) + kTimeoutSlack,
               .speed_limit = kOverspeedFactor * speed + kOverspeedMarginDegS,
               .t0 = now,
               .v = speed,
               .a = accel,
               .last_raw = current_raw,
               .last_t = now};
  return true;
}

BaseController::Result BaseController::jog(uint8_t node, float raw_deg, std::string &why) {
  std::lock_guard lock(mutex_);
  if (drive_lock_) {
    why = "drive mode is on: switch driving off first";
    return Result::Busy;
  }
  why.clear();
  const auto i = motor_index(node);
  if (!i || !std::isfinite(raw_deg) || raw_deg == 0.0f || std::fabs(raw_deg) > kMaxJogDeg) {
    why = "node 107..114 and 0 < |deg| <= 3";
    return Result::InvalidArgument;
  }
  if (level_)
    return Result::Busy;
  if (watch_[*i].active)
    return Result::Busy;
  // This motor must be on (2026-12-08: per motor, not "every brake released"): a jog only needs
  // the motor that moves, so one motor in a fault, or braked, does not block jogging the others
  // (Release one / Release brakes). The geometry check below still covers the whole side.
  {
    uint16_t sw = 0;
    if (!config_.motors[*i].get_statusword(sw) || !is_enabled(sw)) {
      why = "this motor's brake is on: release it (Release brakes, or Release one in its card)";
      return Result::BrakesEngaged;
    }
  }
  const auto raw = read_raw(*i);
  if (!raw) {
    why = "position unreadable";
    return Result::ActuatorFailed;
  }
  const auto &mm = kMotors[*i];
  auto model = read_models();
  const auto pose = side_pose_from(mm.side, model);
  // Check every possible outcome against the whole side. A corner whose direction
  // is not confirmed is assumed to sit at its calibrated pose +- its offset from
  // the reference reading, and BOTH directions must stay allowed.
  auto side = pose;
  if (!side) {
    // fill unknown corners with their two hypotheses below; middles must be known
    SidePose p;
    p.right = mm.side == Side::Right;
    p.front_s = p.rear_s = kCornerSRef;
    bool mids = false, a1 = false, a2 = false;
    for (size_t k = 0; k < kMotors.size(); ++k) {
      if (kMotors[k].side != mm.side || !model[k])
        continue;
      if (kMotors[k].role == Role::MidFront) { p.a1 = *model[k]; a1 = true; }
      if (kMotors[k].role == Role::MidRear) { p.a2 = *model[k]; a2 = true; }
      if (kMotors[k].role == Role::Corner) (kMotors[k].rear ? p.rear_s : p.front_s) = *model[k];
    }
    mids = a1 && a2;
    if (!mids) {
      why = "the middle 5-bar on this side is not calibrated";
      return Result::NotCalibrated;
    }
    side = p;
  }
  // the side after the jog (middles and confirmed corners move by the jog)
  SidePose after = *side;
  if (mm.role == Role::Corner && cal_.corner_sign[*i] != 0)
    (mm.rear ? after.rear_s : after.front_s) += cal_.corner_sign[*i] * raw_deg;
  else if (mm.role == Role::MidFront)
    after.a1 += mid_side_sign(mm.side) * raw_deg;
  else if (mm.role == Role::MidRear)
    after.a2 += mid_side_sign(mm.side) * raw_deg;
  // every unconfirmed corner on this side: both direction hypotheses (for the
  // jogged one, including the jog), every combination
  std::array<std::pair<size_t, std::array<double, 2>>, 2> unknown{};
  size_t n_unknown = 0;
  for (size_t k = 0; k < kMotors.size(); ++k) {
    if (kMotors[k].side != mm.side || kMotors[k].role != Role::Corner || cal_.corner_sign[k] != 0)
      continue;
    const auto rk = read_raw(k);
    if (!rk) {
      why = "position unreadable";
      return Result::ActuatorFailed;
    }
    const double off = wrap180(*rk - cal_.corner_raw_ref[k]) + (k == *i ? raw_deg : 0.0);
    unknown[n_unknown++] = {k, {kCornerSRef + off, kCornerSRef - off}};
  }
  std::optional<std::string_view> refused;
  const int combos = 1 << n_unknown;
  for (int c = 0; c < combos && !refused; ++c) {
    SidePose p = after;
    for (size_t u = 0; u < n_unknown; ++u) {
      const auto &[k, hyp] = unknown[u];
      (kMotors[k].rear ? p.rear_s : p.front_s) = hyp[(c >> u) & 1];
    }
    // the jogged part, and an unconfirmed corner (it may be anywhere in its hypotheses), must pass
    Moving mv{};
    if (mm.role == Role::Corner) (mm.rear ? mv.rear : mv.front) = true; else mv.mid = true;
    for (size_t u = 0; u < n_unknown; ++u) (kMotors[unknown[u].first].rear ? mv.rear : mv.front) = true;
    refused = check_command(p, mv);
  }
  // Recovery (2026-12-08): a side already past a limit (a stall, a dropped command) refuses
  // every jog of the part that is out - even one that brings it back - and the chair is stuck.
  // So a jog of a part the check refuses is still allowed when the side is ALREADY refused
  // before it and the jog makes the violation strictly smaller (violation = the smallest slack,
  // deg / mm, at which check_side passes). Only with every corner's direction confirmed.
  bool recovery = false;
  if (refused && n_unknown == 0) {
    const auto violation = [](const SidePose &p) {
      if (!check_side(p, 0.0))
        return 0.0;
      double lo = 0.0, hi = 30.0;
      if (check_side(p, 0.0, hi, hi))
        return 1e9; // not a slack-type limit (over centre, assembly): never "better"
      for (int k = 0; k < 24; ++k) {
        const double m = 0.5 * (lo + hi);
        (check_side(p, 0.0, m, m) ? lo : hi) = m;
      }
      return hi;
    };
    const double before = violation(*side), now_after = violation(after);
    if (before > 0.0 && before < 1e9 && now_after < before - 0.05) {
      recovery = true;
      logger_.warn("RECOVERY jog {} ({}) by {:+.2f} deg: side past a limit by {:.2f}, after {:.2f} ({})",
                   mm.name, node, raw_deg, before, now_after, *refused);
    }
  }
  if (refused && !recovery) {
    why = std::string(*refused);
    return Result::OutOfLimits;
  }
  logger_.info("JOG {} ({}) by {:+.2f} deg raw", mm.name, node, raw_deg);
  return start_move(*i, *raw + raw_deg, *raw, 1.0, true) ? Result::Ok : Result::ActuatorFailed;
}

BaseController::Result BaseController::move_corner(uint8_t corner_index, float s,
                                                   std::string &why, float speed_scale) {
  std::lock_guard lock(mutex_);
  if (!(speed_scale > 0.0f && speed_scale <= 1.0f))
    return Result::InvalidArgument;
  return move_corner_unlocked(corner_index, s, why, speed_scale);
}

BaseController::Result BaseController::move_corner_free(uint8_t corner_index, float s, float deg_s,
                                                        std::string &why) {
  std::lock_guard lock(mutex_);
  if (!std::isfinite(deg_s) || deg_s <= 0.0f || deg_s > kFreeCornerMaxDegS) {
    why = "free-wheel speed must be within (0, 80] deg/s";
    return Result::InvalidArgument;
  }
  return move_corner_unlocked(corner_index, s, why, deg_s / speed_deg_s_);
}

BaseController::Result BaseController::move_corner_unlocked(uint8_t corner_index, float s,
                                                            std::string &why, float speed_scale) {
  if (drive_lock_) {
    why = "drive mode is on: switch driving off first";
    return Result::Busy;
  }
  if (corner_index > 3 || !std::isfinite(s) || !(speed_scale > 0.0f))
    return Result::InvalidArgument;
  const size_t i = corner_motor(corner_index);
  if (cal_.corner_sign[i] == 0) {
    why = "direction not confirmed: run the direction test (console) or `sign " + std::to_string(kMotors[i].node) + " <1|-1>`";
    return Result::NotCalibrated;
  }
  if (brakes_latched_)
    return Result::BrakesEngaged;
  if (level_)
    return Result::Busy;
  if (watch_[i].active)
    return Result::Busy;
  const auto model = read_models();
  auto pose = side_pose_from(kMotors[i].side, model);
  if (!pose) {
    why = "the rest of this side is not calibrated / not answering";
    return Result::NotCalibrated;
  }
  if (s < corner::kMinS || s > corner::kMaxS) { // a recovering corner may move back, but must end inside
    why = "corner outside its travel: the target must be within -151.7 .. +44 deg";
    return Result::OutOfLimits;
  }
  double &cur = kMotors[i].rear ? pose->rear_s : pose->front_s;
  const double delta = s - cur;  // no per-command step limit (removed 2026-12-01): the watchdog
  cur = s;                        // and the limit check of the end pose still apply
  if (const auto reason = check_command(*pose, kMotors[i].rear ? Moving{.rear = true} : Moving{.front = true})) {
    why = std::string(*reason);
    return Result::OutOfLimits;
  }
  const auto raw = read_raw(i);
  const auto d = raw_delta_for(i, delta, cal_);
  if (!raw || !d)
    return Result::ActuatorFailed;
  logger_.info("MOVE {} s {:.2f} -> {:.2f}", kMotors[i].name, s - delta, s);
  return start_move(i, *raw + *d, *raw, speed_scale) ? Result::Ok : Result::ActuatorFailed;
}

BaseController::Result BaseController::move_mid(Side side, float a1, float a2, std::string &why,
                                                float speed_scale) {
  std::lock_guard lock(mutex_);
  if (drive_lock_) {
    why = "drive mode is on: switch driving off first";
    return Result::Busy;
  }
  why.clear();
  if (!std::isfinite(a1) || !std::isfinite(a2) || !(speed_scale > 0.0f && speed_scale <= 1.0f))
    return Result::InvalidArgument;
  std::optional<size_t> fi, ri;
  for (size_t i = 0; i < kMotors.size(); ++i) {
    if (kMotors[i].side != side)
      continue;
    if (kMotors[i].role == Role::MidFront) fi = i;
    if (kMotors[i].role == Role::MidRear) ri = i;
  }
  if (!fi || !ri)
    return Result::InvalidArgument;
  if (brakes_latched_)
    return Result::BrakesEngaged;
  if (level_)
    return Result::Busy;
  if (watch_[*fi].active || watch_[*ri].active)
    return Result::Busy;
  const auto model = read_models();
  auto pose = side_pose_from(side, model);
  if (!pose) {
    why = "this side is not fully calibrated (corner directions confirmed + middle zeros)";
    return Result::NotCalibrated;
  }
  const double d1 = a1 - pose->a1, d2 = a2 - pose->a2;  // no per-command step limit (2026-12-01)
  pose->a1 = a1;
  pose->a2 = a2;
  if (const auto reason = check_command(*pose, Moving{.mid = true})) {
    why = std::string(*reason);
    return Result::OutOfLimits;
  }
  const auto r1 = read_raw(*fi), r2 = read_raw(*ri);
  const auto q1 = raw_delta_for(*fi, d1, cal_), q2 = raw_delta_for(*ri, d2, cal_);
  if (!r1 || !r2 || !q1 || !q2)
    return Result::ActuatorFailed;
  logger_.info("MOVE {} 5-bar a1 {:.2f} -> {:.2f}, a2 {:.2f} -> {:.2f}",
               side == Side::Left ? "left" : "right", a1 - d1, a1, a2 - d2, a2);
  const double dmax = std::max({std::fabs(d1), std::fabs(d2), 1e-6});
  const bool ok1 = start_move(*fi, *r1 + *q1, *r1, speed_scale * std::fabs(d1) / dmax);
  const bool ok2 = ok1 && start_move(*ri, *r2 + *q2, *r2, speed_scale * std::fabs(d2) / dmax);
  if (!ok1 || !ok2) {
    stop_unlocked("5-bar move did not start on both cranks");
    return Result::ActuatorFailed;
  }
  return Result::Ok;
}

BaseController::Result BaseController::move_group(const GroupMove &g, std::string &why) {
  std::lock_guard lock(mutex_);
  why.clear();
  if (drive_lock_) {
    why = "drive mode is on: switch driving off first";
    return Result::Busy;
  }
  if (brakes_latched_)
    return Result::BrakesEngaged;
  if (level_)
    return Result::Busy;
  if (!(g.boost >= 1.0f) || (g.boost > 1.0f && speed_deg_s_ * g.boost > kBoostMaxDegS + 1e-3f)) {
    why = "group boost above 30 deg/s";
    return Result::InvalidArgument;
  }
  // the motors each target moves, and every argument checked before anything else
  struct One {
    size_t i;
    double target_model; ///< corner s or crank angle
    float scale;
  };
  std::vector<One> ones;
  std::array<std::optional<size_t>, 2> mf{}, mr{};
  for (size_t i = 0; i < kMotors.size(); ++i) {
    const size_t sd = static_cast<size_t>(kMotors[i].side);
    if (kMotors[i].role == Role::MidFront) mf[sd] = i;
    if (kMotors[i].role == Role::MidRear) mr[sd] = i;
  }
  for (uint8_t c = 0; c < 4; ++c) {
    if (!g.corner_s[c])
      continue;
    const float s = *g.corner_s[c], k = g.corner_scale[c];
    if (!std::isfinite(s) || !(k > 0.0f && k <= 1.0f))
      return Result::InvalidArgument;
    const size_t i = corner_motor(c);
    if (cal_.corner_sign[i] == 0) {
      why = std::string(kMotors[i].name) + ": direction not confirmed";
      return Result::NotCalibrated;
    }
    if (s < corner::kMinS || s > corner::kMaxS) {
      why = std::string(kMotors[i].name) + " target outside its travel (-151.7 .. +44 deg)";
      return Result::OutOfLimits;
    }
    ones.push_back({i, s, k});
  }
  for (size_t sd = 0; sd < 2; ++sd) {
    if (!g.mid[sd])
      continue;
    const auto [a1, a2] = *g.mid[sd];
    const float k = g.mid_scale[sd];
    if (!std::isfinite(a1) || !std::isfinite(a2) || !(k > 0.0f && k <= 1.0f) || !mf[sd] || !mr[sd])
      return Result::InvalidArgument;
    ones.push_back({*mf[sd], a1, k});
    ones.push_back({*mr[sd], a2, k});
  }
  if (ones.empty())
    return Result::InvalidArgument;
  for (const auto &o : ones)
    if (watch_[o.i].active)
      return Result::Busy;
  // every touched side with all of its targets applied, checked as one command
  const auto model = read_models();
  for (size_t sd = 0; sd < kSideCount; ++sd) {
    auto pose = side_pose_from(static_cast<Side>(sd), model);
    Moving mv;
    for (const auto &o : ones) {
      if (static_cast<size_t>(kMotors[o.i].side) != sd)
        continue;
      if (!pose) {
        why = "a side is not fully calibrated / not answering";
        return Result::NotCalibrated;
      }
      switch (kMotors[o.i].role) {
      case Role::Corner:
        (kMotors[o.i].rear ? pose->rear_s : pose->front_s) = o.target_model;
        (kMotors[o.i].rear ? mv.rear : mv.front) = true;
        break;
      case Role::MidFront: pose->a1 = o.target_model; mv.mid = true; break;
      case Role::MidRear: pose->a2 = o.target_model; mv.mid = true; break;
      default: break;
      }
    }
    if (!(mv.front || mv.mid || mv.rear))
      continue;
    if (const auto reason = check_command(*pose, mv)) {
      why = std::string(sd == 0 ? "left" : "right") + " side: " + std::string(*reason);
      return Result::OutOfLimits;
    }
  }
  // raw targets for all, then start all; per 5-bar the two cranks share the time as in move_mid
  struct Go {
    size_t i;
    double raw, target_raw, scale;
  };
  std::vector<Go> go;
  for (size_t n = 0; n < ones.size(); ++n) {
    const auto &o = ones[n];
    const auto raw = read_raw(o.i);
    if (!raw || !model[o.i])
      return Result::ActuatorFailed;
    const auto d = raw_delta_for(o.i, o.target_model - *model[o.i], cal_);
    if (!d)
      return Result::ActuatorFailed;
    go.push_back({o.i, *raw, *raw + *d, o.scale * g.boost});
  }
  for (size_t sd = 0; sd < 2; ++sd) { // the two cranks of one 5-bar: the longer runs at the scale
    if (!g.mid[sd])
      continue;
    double d1 = 0, d2 = 0;
    for (const auto &o : ones) {
      if (o.i == *mf[sd]) d1 = std::fabs(o.target_model - *model[o.i]);
      if (o.i == *mr[sd]) d2 = std::fabs(o.target_model - *model[o.i]);
    }
    const double dmax = std::max({d1, d2, 1e-6});
    for (auto &x : go) {
      if (x.i == *mf[sd]) x.scale *= std::max(d1 / dmax, 1e-3);
      if (x.i == *mr[sd]) x.scale *= std::max(d2 / dmax, 1e-3);
    }
  }
  std::string names;
  for (const auto &x : go)
    names += std::string(names.empty() ? "" : " + ") + kMotors[x.i].name;
  logger_.info("MOVE group: {}", names);
  for (const auto &x : go)
    if (!start_move(x.i, x.target_raw, x.raw, x.scale)) {
      stop_unlocked("group move did not start on every motor");
      return Result::ActuatorFailed;
    }
  return Result::Ok;
}

void BaseController::watchdog_tick() {
  std::lock_guard lock(mutex_);
  bool any = false;
  for (const auto &w : watch_)
    any = any || w.active || w.holding;
  if (!any)
    return;
  const auto now = std::chrono::steady_clock::now();
  // drives holding after a move: they must stay where they stopped
  for (size_t i = 0; i < kMotors.size(); ++i) {
    auto &w = watch_[i];
    if (!w.holding || w.active)
      continue;
    uint16_t sw = 0;
    if (config_.motors[i].get_statusword(sw, 50) && !is_enabled(sw)) {
      w.holding = false; // disabled (by someone, or a fault): nothing to hold
      continue;
    }
    const auto raw = read_raw(i);
    if (raw && std::fabs(*raw - w.target_raw) > kHoldDriftDeg) {
      logger_.error("WATCHDOG {}: drifted {:.2f} deg while holding", kMotors[i].name, *raw - w.target_raw);
      stop_unlocked("drift while holding");
      return;
    }
  }
  for (size_t i = 0; i < kMotors.size(); ++i) {
    auto &w = watch_[i];
    if (!w.active)
      continue;
    const auto raw = read_raw(i);
    const char *problem = nullptr;
    if (!raw)
      problem = "position lost";
    else if (config_.motors[i].is_faulted(50))
      problem = "drive faulted";
    else {
      const double span = w.target_raw - w.start_raw, moved = *raw - w.start_raw;
      const double dir = span >= 0 ? 1.0 : -1.0;
      const double dt = std::chrono::duration<double>(now - w.last_t).count();
      if (dt > 0.02) {  // speed from the position change between watchdog ticks
        const double v = std::fabs(*raw - w.last_raw) / dt;
        w.over = v > w.speed_limit ? w.over + 1 : 0;
        if (w.over >= 2)
          logger_.error("{}: {:.1f} deg/s, limit {:.1f}", kMotors[i].name, v, w.speed_limit);
        w.last_raw = *raw;
        w.last_t = now;
      }
      // lag guard: how far the trapezoid plan says it should have moved by now
      {
        const double dist = std::fabs(span), t = std::chrono::duration<double>(now - w.t0).count();
        double ta = w.v / w.a, vp = w.v;
        if (w.a * ta * ta > dist) { ta = std::sqrt(dist / w.a); vp = w.a * ta; } // never reaches speed
        const double da = 0.5 * w.a * ta * ta, tc = (dist - 2 * da) / std::max(vp, 1e-9);
        double plan = 0;
        if (t < ta) plan = 0.5 * w.a * t * t;
        else if (t < ta + tc) plan = da + vp * (t - ta);
        else { const double td = std::min(t - ta - tc, ta); plan = da + vp * tc + vp * td - 0.5 * w.a * td * td; }
        const double lag = std::min(plan, dist) - dir * moved;
        w.max_lag = std::max(w.max_lag, lag);
        w.lagging = lag > kLagBaseDeg + kLagPerDegS * w.v ? w.lagging + 1 : 0;
      }
      if (w.over >= 2)
        problem = "overspeed (faster than its profile)";
      else if (w.lagging >= 2)
        problem = "fell behind its plan (stalled or at the torque limit?)";
      else if (dir * moved > std::fabs(span) + kOvershootDeg)
        problem = "overshoot";
      else if (dir * moved < -kOvershootDeg)
        problem = "moving the wrong way";
      else if (std::fabs(*raw - w.target_raw) < kArrivedDeg) {
        w.active = false;
        w.holding = true; // keep watching it while it holds
        logger_.info("{}: arrived (raw {:.2f}, worst lag {:.2f} deg)", kMotors[i].name, *raw, w.max_lag);
        continue;
      } else if (now > w.deadline)
        problem = "timeout (at the torque limit?)";
    }
    if (problem) {
      logger_.error("WATCHDOG {}: {}", kMotors[i].name, problem);
      stop_unlocked(problem);
      return;
    }
  }
  // the whole side must stay allowed while anything moves on it (within the settle slack, so a
  // part parked just past a limit does not stop a move that heads back)
  const auto model = read_models();
  for (size_t k = 0; k < kSideCount; ++k) {
    const auto pose = side_pose_from(static_cast<Side>(k), model);
    if (!pose)
      continue;
    if (const auto reason = check_side(*pose, kCornerGraceDeg, kSettleSlackDeg, kSettleSlackMm)) {
      bool moving_here = false;
      for (size_t i = 0; i < kMotors.size(); ++i)
        moving_here = moving_here || (watch_[i].active && kMotors[i].side == static_cast<Side>(k));
      if (moving_here) {
        logger_.error("WATCHDOG {} side left the allowed region: {}", k == 0 ? "left" : "right",
                      *reason);
        stop_unlocked("side left the allowed region");
        return;
      }
    }
  }
  if (level_)
    level_check(model);
}

bool BaseController::auto_setup_tick() {
  if (torque_limit_.load() != 0 || !config_.can_ok)
    return false;
  const auto now = std::chrono::steady_clock::now();
  if (now < next_probe_)
    return false;
  next_probe_ = now + std::chrono::seconds(2);
  std::lock_guard lock(mutex_);
  for (size_t i = 0; i < kMotors.size(); ++i) {
    uint16_t sw = 0;
    if (!config_.motors[i].get_statusword(sw, 50)) {
      if (config_.can_bus)
        config_.can_bus->flush_pending(); // drop the frame nobody acknowledged
      if (!waiting_logged_)
        logger_.warn("waiting for motor power ({} does not answer); the setup finishes by itself "
                     "once all 8 motors answer",
                     kMotors[i].name);
      waiting_logged_ = true;
      return false;
    }
  }
  logger_.info("all 8 motors answer: finishing the setup (profile, torque limit {} permille)",
               config_.boot_torque_permille);
  const bool ok = set_torque_limit(config_.boot_torque_permille) == Result::Ok;
  waiting_logged_ = false;
  return ok;
}

bool BaseController::stop() {
  std::lock_guard lock(mutex_);
  return stop_unlocked("STOP requested");
}

bool BaseController::stop_unlocked(const char *why) {
  level_.reset();
  // a move faster than the usual ones (a free wheel waving) must stop at least as hard as its own
  // profile brakes, or a STOP near the end of its travel would carry it past its target
  std::array<float, kMotorCount> decel{};
  for (size_t i = 0; i < kMotors.size(); ++i)
    decel[i] = std::max(kStopDecelDegS2, watch_[i].active ? static_cast<float>(watch_[i].a) : 0.0f);
  for (auto &w : watch_)
    w = {}; // after a STOP nothing is watched: the halt itself makes the new hold point
  if (config_.can_bus)
    config_.can_bus->flush_pending(); // a stuck set-point must not delay the halts
  std::array<bool, kMotorCount> enabled{};
  for (size_t i = 0; i < kMotors.size(); ++i) {
    uint16_t sw = 0;
    enabled[i] = config_.motors[i].get_statusword(sw, 50) && is_enabled(sw);
    if (enabled[i])
      config_.motors[i].request_halt(decel[i]); // all start decelerating now
  }
  bool all_ok = true;
  for (size_t i = 0; i < kMotors.size(); ++i) {
    if (!enabled[i])
      continue;
    auto &m = config_.motors[i];
    if (!m.halt()) {
      const bool off = m.disable_drive(300);
      logger_.error("STOP: {} did not confirm the halt, drive {}", kMotors[i].name,
                    off ? "disabled" : "NOT disabled either - cut power");
      all_ok = false;
    }
    if (m.set_profile_position_config(config_.profile)) // back from the stop deceleration
      profile_scale_[i] = 1.0;
    else
      profile_scale_[i] = -1.0; // unknown: the next move writes it again
  }
  logger_.warn("STOP ({}): {}", why, all_ok ? "every enabled drive halted and holding" : "see errors");
  return all_ok;
}

std::array<EyouMotor *, kMotorCount> BaseController::motor_ptrs() const {
  std::array<EyouMotor *, kMotorCount> p{};
  for (size_t i = 0; i < kMotors.size(); ++i)
    p[i] = &config_.motors[i];
  return p;
}

// Every drive on / off in the same instant (EyouMotor::*_together, 2026-12-08): before, one
// motor at a time, each waited for, so the brakes went on and came off in series.
bool BaseController::disable_all() {
  brakes_latched_ = true; // every drive off = brakes engaged: Release brakes before moving again
  std::lock_guard lock(mutex_);
  for (auto &w : watch_)
    w = {};
  const auto motors = motor_ptrs();
  const bool ok = EyouMotor::disable_together(motors, 300);
  logger_.warn("all drives disabled: {}", ok ? "ok" : "some did not confirm");
  return ok;
}

bool BaseController::engage_prepare() {
  std::lock_guard lock(mutex_);
  brakes_latched_ = true;                          // nothing moves until Release brakes
  const bool ok = stop_unlocked("engage brakes"); // halt anything moving first
  for (auto &w : watch_)
    w = {};
  return ok;
}

void BaseController::engage_done(bool ok) {
  logger_.warn("BRAKES ENGAGED: every drive off: {}", ok ? "ok" : "some did not confirm - cut power");
}

bool BaseController::engage_brakes() {
  engage_prepare();
  bool ok = false;
  {
    std::lock_guard lock(mutex_);
    const auto motors = motor_ptrs();
    ok = EyouMotor::disable_together(motors, 300);
  }
  engage_done(ok);
  return ok;
}

bool BaseController::release_prepare() {
  std::lock_guard lock(mutex_);
  for (size_t i = 0; i < kMotors.size(); ++i) {
    const auto raw = read_raw(i);
    if (!raw || !torque_ready(i)) {
      logger_.error("release brakes refused: {} {}", kMotors[i].name,
                    raw ? "torque limit not confirmed" : "did not answer");
      return false;
    }
    release_raw_[i] = *raw;
  }
  return true;
}

void BaseController::release_done(bool ok) {
  std::lock_guard lock(mutex_);
  if (!ok) {
    brakes_latched_ = true;
    for (auto &w : watch_)
      w = {};
    logger_.error("release brakes failed on a motor: every brake engaged again");
    return;
  }
  for (size_t i = 0; i < kMotors.size(); ++i)
    watch_[i] = {.active = false, .holding = true, .start_raw = release_raw_[i], .target_raw = release_raw_[i]};
  brakes_latched_ = false;
  logger_.warn("BRAKES RELEASED: every drive on, holding at {} permille", torque_limit_.load());
}

bool BaseController::release_brakes() {
  if (!release_prepare()) {
    release_done(false);
    return false;
  }
  bool ok = false;
  {
    std::lock_guard lock(mutex_);
    const auto motors = motor_ptrs();
    ok = EyouMotor::enable_together(motors, 1000);
    if (!ok)
      EyouMotor::disable_together(motors, 300); // all or nothing
  }
  release_done(ok);
  return ok;
}

BaseController::Result BaseController::release_motor(uint8_t node, std::string &why) {
  std::lock_guard lock(mutex_);
  why.clear();
  if (drive_lock_) {
    why = "drive mode is on: switch driving off first";
    return Result::Busy;
  }
  const auto i = motor_index(node);
  if (!i) {
    why = "node 107..114";
    return Result::InvalidArgument;
  }
  if (level_ || watch_[*i].active)
    return Result::Busy;
  const auto raw = read_raw(*i);
  if (!raw) {
    why = "position unreadable";
    return Result::ActuatorFailed;
  }
  if (!torque_ready(*i)) {
    why = "torque limit not confirmed on this motor";
    return Result::ActuatorFailed;
  }
  if (!config_.motors[*i].enable_drive()) { // profile position, target = actual: no jump
    config_.motors[*i].disable_drive(300);
    why = "did not switch on (see the log); its brake is on";
    return Result::ActuatorFailed;
  }
  watch_[*i] = {.active = false, .holding = true, .start_raw = *raw, .target_raw = *raw};
  logger_.warn("RELEASE {} ({}) only: on, holding at {:.2f} raw ({} permille); the others unchanged",
               kMotors[*i].name, node, *raw, torque_limit_.load());
  return Result::Ok;
}

bool BaseController::disable(uint8_t node) {
  std::lock_guard lock(mutex_);
  const auto i = motor_index(node);
  if (!i)
    return false;
  watch_[*i] = {};
  return config_.motors[*i].disable_drive(300);
}

bool BaseController::reset_fault() {
  std::lock_guard lock(mutex_);
  bool ok = true;
  for (size_t i = 0; i < kMotors.size(); ++i) {
    auto &m = config_.motors[i];
    if (m.is_faulted(50))
      ok = m.reset_fault() && ok; // left disabled: the next move enables it
  }
  return ok;
}

} // namespace base

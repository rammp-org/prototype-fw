#pragma once
// Host-test stand-in for components/eyou_motor (seat_motion_host_test only): the subset of
// EyouMotor that PairedEyouActuator and StemController use, on a simulated drive.
//
// Physics (stepped on every call and by the test's 1 kHz thread, real time):
// - profile position (mode 1) with "change set immediately": every new set-point re-plans
//   from the present speed toward the new target at the profile velocity, accelerating /
//   braking at the profile acceleration / deceleration (a DS402 trapezoid, no restart);
// - profile velocity (mode 3): the speed ramps toward the target velocity at the profile
//   acceleration;
// - halt: brakes to rest at the profile deceleration and holds.
// Speed samples are kept for the smoothness checks.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <span>
#include <thread>
#include <vector>

#include "can_bus.hpp"

class EyouMotor {
public:
  struct ProfilePositionConfig {
    float velocity_degrees_per_second;
    float acceleration_degrees_per_second_squared;
    float deceleration_degrees_per_second_squared;
  };
  EyouMotor(CanBus &, uint8_t node) : node_(node) {}
  EyouMotor(const EyouMotor &) = delete;
  EyouMotor(EyouMotor &&o) noexcept : node_(o.node_) {}

  // --- simulation ---
  void set_raw(double deg) { std::lock_guard l(m_); pos_ = target_ = deg; vel_ = 0; }
  double raw() { std::lock_guard l(m_); step_unlocked(); return pos_; }
  double speed() { std::lock_guard l(m_); step_unlocked(); return vel_; }
  int8_t mode() const { return mode_; }
  void tick() { std::lock_guard l(m_); step_unlocked(); }
  struct Sample { double t, vel; };
  std::vector<Sample> samples; ///< speed every tick() (the test's 1 kHz thread)
  bool record{false};
  int setpoints{0};
  struct Sent { double pos_at_send, target, vel; };
  std::vector<Sent> sent;

  // --- the API ---
  uint8_t node_id() const { return node_; }
  bool configure_profile_position(const ProfilePositionConfig &c, bool enable = true) {
    std::lock_guard l(m_); cfg_ = c; target_ = pos_; vel_ = 0; mode_ = 1; enabled_ = enable; return true;
  }
  bool enable_drive(uint32_t = 1000) { std::lock_guard l(m_); if (!enabled_) { target_ = pos_; vel_ = 0; } enabled_ = true; halted_ = false; return true; }
  bool disable_drive(uint32_t = 1000) { std::lock_guard l(m_); enabled_ = false; vel_ = 0; return true; }
  // EyouMotor::disable_together / enable_together (group switching, 2026-12-08): the sim
  // switches each drive in turn
  static bool disable_together(std::span<EyouMotor *const> ms, uint32_t t = 300) {
    bool ok = true;
    for (EyouMotor *m : ms) if (m) ok = m->disable_drive(t) && ok;
    return ok;
  }
  static bool enable_together(std::span<EyouMotor *const> ms, uint32_t t = 1000) {
    for (EyouMotor *m : ms) if (m && !m->enable_drive(t)) return false;
    return true;
  }
  bool halt(uint32_t = 2000) {
    { std::lock_guard l(m_); halted_ = true; }
    for (int i = 0; i < 400; ++i) { if (std::fabs(speed()) < 1e-3) break; std::this_thread::sleep_for(std::chrono::milliseconds(5)); }
    std::lock_guard l(m_); target_ = pos_; vel_ = 0; halted_ = false; return true;
  }
  bool request_halt(float decel) { std::lock_guard l(m_); step_unlocked(); cfg_.deceleration_degrees_per_second_squared = decel; halted_ = true; return true; }
  bool hold_position(uint32_t = 200) { std::lock_guard l(m_); step_unlocked(); vel_ = 0; target_ = pos_; target_vel_ = 0; mode_ = 1; halted_ = false; return enabled_; }
  bool set_profile_position_config(const ProfilePositionConfig &c, uint32_t = 100) { std::lock_guard l(m_); cfg_ = c; return true; }
  bool get_profile_position_config(ProfilePositionConfig &c, uint32_t = 100) { std::lock_guard l(m_); c = cfg_; return true; }
  bool set_position_limits(float lo, float hi) { lo_ = lo; hi_ = hi; return true; }
  bool move_absolute(float t, bool = true) { std::lock_guard l(m_); step_unlocked(); target_ = std::clamp<double>(t, lo_, hi_); return enabled_; }
  bool setpoint_ready(bool &ready, uint32_t = 50) { ready = true; return true; }
  bool stream_setpoint(float t, float v) {
    std::lock_guard l(m_); step_unlocked(); if (!enabled_ || mode_ != 1) return false;
    target_ = std::clamp<double>(t, lo_, hi_); cfg_.velocity_degrees_per_second = v; ++setpoints; sent.push_back({pos_, target_, v}); return true;
  }
  bool enter_velocity_mode(float ramp, uint32_t = 200) {
    std::lock_guard l(m_); step_unlocked(); if (!enabled_) return false;
    cfg_.acceleration_degrees_per_second_squared = cfg_.deceleration_degrees_per_second_squared = ramp;
    target_vel_ = 0; mode_ = 3; return true;
  }
  bool set_target_velocity(float v) { std::lock_guard l(m_); step_unlocked(); if (mode_ != 3) return false; target_vel_ = v; ++setpoints; return true; }
  bool get_position(float &d, uint32_t = 100) { std::lock_guard l(m_); step_unlocked(); d = static_cast<float>(pos_); return true; }
  bool get_velocity(float &v, uint32_t = 100) { std::lock_guard l(m_); step_unlocked(); v = static_cast<float>(vel_); return true; }
  bool get_statusword(uint16_t &sw, uint32_t = 100) { sw = enabled_ ? 0x1237 : 0x0231; return true; }
  bool get_error_code(uint16_t &e, uint32_t = 100) { e = 0; return true; }
  bool is_faulted(uint32_t = 100) { return false; }
  bool reset_fault(uint32_t = 1000) { return true; }
  bool get_torque(int16_t &t, uint32_t = 100) { t = 0; return true; }
  bool get_sensor_torque(float &t, uint32_t = 100) { t = 0; return true; }
  bool get_rated_torque(uint32_t &r, uint32_t = 100) { r = 1600; return true; }
  bool set_max_torque(uint16_t p, uint32_t = 100) { max_torque_ = p; return true; }
  bool get_max_torque(uint16_t &p, uint32_t = 100) { p = max_torque_; return true; }
  bool get_operating_mode(int8_t &m, uint32_t = 100) { m = mode_; return true; }
  bool set_operating_mode(int8_t m, uint32_t = 100) { mode_ = m; return true; }
  bool zero(uint32_t = 1000) { return true; }
  bool zero_at(float, uint32_t = 1000) { return true; }
  bool get_target_position(float &t, uint32_t = 100) { std::lock_guard l(m_); t = static_cast<float>(target_); return true; }
  bool save_zero() { return true; }
  bool load_zero() { return true; }
  bool read_saved_zero(int32_t &z) { z = 0; return true; }
  static const char *ds402_state_name(uint16_t) { return "sim"; }

private:
  using clock = std::chrono::steady_clock;
  void step_unlocked() {
    const auto now = clock::now();
    double dt = std::chrono::duration<double>(now - last_).count();
    last_ = now;
    while (dt > 0) { // 1 ms sub-steps
      const double h = std::min(dt, 0.001);
      dt -= h;
      sub(h);
    }
    if (record) samples.push_back({std::chrono::duration<double>(now.time_since_epoch()).count(), vel_});
  }
  void sub(double h) {
    if (!enabled_) { vel_ = 0; return; }
    const double a = cfg_.acceleration_degrees_per_second_squared, d = cfg_.deceleration_degrees_per_second_squared;
    double want;
    if (halted_) want = 0;
    else if (mode_ == 3) want = target_vel_;
    else {
      const double err = target_ - pos_;
      const double vmax = cfg_.velocity_degrees_per_second;
      want = std::copysign(std::min(vmax, std::sqrt(2.0 * d * std::fabs(err))), err);
      if (std::fabs(err) < 1e-6) want = 0;
    }
    const double lim = (std::fabs(want) < std::fabs(vel_) ? d : a) * h;
    vel_ += std::clamp(want - vel_, -lim, lim);
    pos_ += vel_ * h;
    if (mode_ == 1 && !halted_ && ((vel_ >= 0 && pos_ > target_ && target_ >= pos_ - vel_ * h) ||
                                   (vel_ < 0 && pos_ < target_ && target_ <= pos_ - vel_ * h)) &&
        std::fabs(vel_) < 0.05) { pos_ = target_; vel_ = 0; }
  }
  uint8_t node_;
  std::mutex m_;
  ProfilePositionConfig cfg_{60, 20, 20};
  double pos_{0}, vel_{0}, target_{0}, target_vel_{0};
  float lo_{-std::numeric_limits<float>::infinity()}, hi_{std::numeric_limits<float>::infinity()};
  int8_t mode_{1};
  bool enabled_{false}, halted_{false};
  uint16_t max_torque_{1000};
  clock::time_point last_{clock::now()};
};

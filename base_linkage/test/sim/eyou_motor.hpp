#pragma once
// Simulated Eyou PHU actuator with the subset of the real EyouMotor API that
// BaseController uses. Physics: in profile position it moves toward its target at
// the profile velocity (real time), only while enabled. Faults can be injected.
#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <span>
#include <optional>

struct CanBus;

class EyouMotor {
public:
  struct ProfilePositionConfig {
    float velocity_degrees_per_second;
    float acceleration_degrees_per_second_squared;
    float deceleration_degrees_per_second_squared;
  };
  static constexpr float kPulsesPerOutputTurn = static_cast<float>((1U << 19) * 100U);
  static constexpr float kDegreesPerOutputTurn = 360.0f;

  enum class Fault { None, NoReply, Stuck, WrongWay, Runaway, DriveFault, IgnoreHalt, TorqueNotSaved };

  EyouMotor(CanBus &, uint8_t node) : node_(node) {}
  EyouMotor(const EyouMotor &) = delete;
  EyouMotor(EyouMotor &&o) noexcept : node_(o.node_) {}

  // --- simulation controls ---
  double pos{0};                       ///< raw output degrees
  std::optional<int32_t> nvs_zero;     ///< saved software zero (pulses)
  Fault fault{Fault::None};
  int enable_calls{0}, move_calls{0}, halt_calls{0};
  void set_raw(double deg) { std::lock_guard l(m_); pos = deg; target_ = deg; }
  bool enabled() const { return enabled_; }
  double target() const { return target_; }

  // --- the API BaseController uses ---
  uint8_t node_id() const { return node_; }
  bool read_saved_zero(int32_t &z) { if (!nvs_zero) return false; z = *nvs_zero; return true; }
  bool configure_profile_position(const ProfilePositionConfig &c, bool enable = true) {
    if (fault == Fault::NoReply) return false;
    std::lock_guard l(m_); cfg_ = c; target_ = pos; enabled_ = enable;
    if (fault != Fault::TorqueNotSaved) {} else max_torque_ = 1000; // a node reset restores the default
    return true;
  }
  bool get_rated_torque(uint32_t &r, uint32_t = 100) { if (fault == Fault::NoReply) return false; r = 1600; return true; }
  bool set_max_torque(uint16_t p, uint32_t = 100) { if (fault == Fault::NoReply) return false; if (fault != Fault::TorqueNotSaved) max_torque_ = p; return true; }
  bool get_max_torque(uint16_t &p, uint32_t = 100) { if (fault == Fault::NoReply) return false; p = max_torque_; return true; }
  bool get_position(float &d, uint32_t = 100) { if (fault == Fault::NoReply) return false; step(); d = static_cast<float>(pos); return true; }
  bool get_statusword(uint16_t &sw, uint32_t = 100) {
    if (fault == Fault::NoReply) return false;
    sw = fault == Fault::DriveFault ? 0x0008 : (enabled_ ? 0x0237 : 0x0231); return true;
  }
  bool get_error_code(uint16_t &e, uint32_t = 100) { e = fault == Fault::DriveFault ? 0x2310 : 0; return fault != Fault::NoReply; }
  bool get_torque(int16_t &t, uint32_t = 100) { t = 0; return fault != Fault::NoReply; }
  bool get_velocity(float &v, uint32_t = 100) { v = 0; return fault != Fault::NoReply; }
  bool get_sensor_torque(float &t, uint32_t = 100) { t = 0; return fault != Fault::NoReply; }
  bool is_faulted(uint32_t = 100) { return fault == Fault::DriveFault || fault == Fault::NoReply; }
  bool enable_drive(uint32_t = 1000) {
    if (fault == Fault::NoReply || fault == Fault::DriveFault) return false;
    std::lock_guard l(m_); ++enable_calls; if (!enabled_) target_ = pos; enabled_ = true; last_ = clock::now(); return true;
  }
  bool disable_drive(uint32_t = 1000) { if (fault == Fault::NoReply) return false; std::lock_guard l(m_); enabled_ = false; return true; }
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
  bool reset_fault(uint32_t = 1000) { if (fault == Fault::DriveFault) fault = Fault::None; enabled_ = false; return true; }
  bool move_absolute(float t, bool = true) {
    if (fault == Fault::NoReply || !enabled_) return false;
    std::lock_guard l(m_); step_unlocked(); ++move_calls; target_ = t; dir_ = t >= pos ? 1.0 : -1.0; return true;
  }
  float last_halt_decel{0};
  bool request_halt(float decel) { last_halt_decel = decel; ++halt_calls; if (fault != Fault::IgnoreHalt) { std::lock_guard l(m_); halted_ = true; } return true; }
  bool halt(uint32_t = 2000) {
    if (fault == Fault::IgnoreHalt || fault == Fault::NoReply) return false;
    std::lock_guard l(m_); step_unlocked(); target_ = pos; halted_ = false; return true;
  }
  bool set_profile_position_config(const ProfilePositionConfig &c, uint32_t = 100) { cfg_ = c; return true; }
  bool stream_setpoint(float t, float v) {
    if (fault == Fault::NoReply || !enabled_) return false;
    std::lock_guard l(m_); step_unlocked(); ++move_calls; target_ = t; dir_ = t >= pos ? 1.0 : -1.0;
    cfg_.velocity_degrees_per_second = v; return true;
  }
  bool get_profile_position_config(ProfilePositionConfig &c, uint32_t = 100) { if (fault == Fault::NoReply) return false; c = cfg_; return true; }
  // simulation: a node reset puts the drive back on its own (fast) default profile
  void reset_profile_to_default() { std::lock_guard l(m_); cfg_ = {120, 400, 400}; }
  double speed_factor{1.0};            ///< simulation: runs this much faster than its profile
  static const char *ds402_state_name(uint16_t sw) { return (sw & 0x6F) == 0x27 ? "Operation enabled" : (sw & 0x6F) == 0x08 ? "Fault" : "Switched on"; }

private:
  using clock = std::chrono::steady_clock;
  void step() { std::lock_guard l(m_); step_unlocked(); }
  void step_unlocked() {
    const auto now = clock::now();
    const double dt = std::chrono::duration<double>(now - last_).count();
    last_ = now;
    if (!enabled_ || halted_ || fault == Fault::Stuck) return;
    const double v = cfg_.velocity_degrees_per_second * speed_factor;
    double err = target_ - pos;
    if (fault == Fault::WrongWay) { pos -= dir_ * v * dt; return; }
    if (fault == Fault::Runaway) { pos += dir_ * v * dt; return; } // keeps going past the target
    if (std::fabs(err) <= v * dt) pos = target_; else pos += std::copysign(v * dt, err);
  }
  uint8_t node_;
  std::mutex m_;
  ProfilePositionConfig cfg_{10, 20, 20};
  double target_{0}, dir_{1};
  bool enabled_{false}, halted_{false};
  uint16_t max_torque_{1000};
  clock::time_point last_{clock::now()};
};

#include "wheel_drive.hpp"

#include "base_calibration.hpp"

#include <cmath>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

namespace base {

const char *WheelDrive::to_string(Result r) {
  switch (r) {
  case Result::Ok: return "ok";
  case Result::InvalidArgument: return "invalid argument";
  case Result::OutOfLimits: return "above the wheel speed ceiling";
  case Result::NotAllowed: return "not allowed now";
  case Result::ActuatorFailed: return "wheel drive did not enable (see the device log)";
  }
  return "?";
}

WheelDrive::WheelDrive(const Config &config)
    : espp::BaseComponent("WheelDrive", config.log_level)
    , config_(config) {
  for (size_t i = 0; i < kWheelCount; ++i) {
    wheels_[i].forward = kWheels[i].default_forward;
    if (config_.load_forward)
      if (const auto s = config_.load_forward(kWheels[i].node); s && (*s == 1 || *s == -1)) {
        wheels_[i].forward = *s;
        wheels_[i].confirmed = true;
      }
  }
}

WheelDrive::Result WheelDrive::set_forward(size_t wheel, int8_t sign, std::string &why) {
  why.clear();
  if (wheel >= kWheelCount || (sign != 1 && sign != -1 && sign != 0))
    return Result::InvalidArgument;
  std::lock_guard lock(mutex_);
  auto &w = wheels_[wheel];
  if (w.target_rpm != 0) {
    why = "let go of the wheel first";
    return Result::NotAllowed;
  }
  const int8_t s = sign == 0 ? kWheels[wheel].default_forward : sign;
  if (config_.save_forward && !config_.save_forward(kWheels[wheel].node, sign)) {
    why = "could not save to NVS";
    return Result::ActuatorFailed;
  }
  w.forward = s;
  w.confirmed = sign != 0;
  logger_.info("{}: forward = drive {} ({})", kWheels[wheel].name, s > 0 ? "+" : "-",
               w.confirmed ? "confirmed on the bench" : "default guess");
  return Result::Ok;
}

WheelDrive::Result WheelDrive::spin(size_t wheel, float rpm, std::string &why) {
  why.clear();
  if (wheel >= kWheelCount || wheel >= config_.motors.size() || !std::isfinite(rpm))
    return Result::InvalidArgument;
  if (std::fabs(rpm) > config_.max_rpm) {
    why = "ceiling " + std::to_string(static_cast<int>(config_.max_rpm)) + " rpm";
    return Result::OutOfLimits;
  }
  if (config_.allowed && !config_.allowed()) {
    why = "brakes engaged: click Release brakes first";
    return Result::NotAllowed;
  }
  std::lock_guard lock(mutex_);
  if (drive_active_) {
    why = "drive mode is on: switch driving off first";
    return Result::NotAllowed;
  }
  auto &w = wheels_[wheel];
  if (!w.enabled) {
    if (!config_.motors[wheel].enable_drive()) {
      logger_.error("{} (node {}): enable failed", kWheels[wheel].name, kWheels[wheel].node);
      return Result::ActuatorFailed;
    }
    w.enabled = true;
    logger_.info("{} (node {}) enabled", kWheels[wheel].name, kWheels[wheel].node);
  }
  w.target_rpm = rpm;
  w.last_cmd = std::chrono::steady_clock::now();
  config_.motors[wheel].send_velocity_rpm(rpm * w.forward);
  return Result::Ok;
}

std::string WheelDrive::drive_set(const std::array<std::optional<float>, kWheelCount> &rpm) {
  std::lock_guard lock(mutex_);
  bool any = false;
  std::string err;
  const auto now = std::chrono::steady_clock::now();
  for (size_t i = 0; i < kWheelCount && i < config_.motors.size(); ++i) {
    auto &w = wheels_[i];
    if (!rpm[i]) { // not powered in this mode: off, shaft free
      if (w.enabled) {
        config_.motors[i].stop();
        config_.motors[i].disable_drive(300);
        w.enabled = false;
        logger_.info("{}: off (not powered in this drive mode)", kWheels[i].name);
      }
      w.target_rpm = 0;
      continue;
    }
    any = true;
    if (!std::isfinite(*rpm[i]) || std::fabs(*rpm[i]) > config_.max_rpm) {
      err = std::string(kWheels[i].name) + ": set-point above the ceiling";
      w.target_rpm = 0;
      continue;
    }
    if (!w.enabled) {
      if (config_.allowed && !config_.allowed()) {
        err = "brakes engaged";
        continue;
      }
      if (!config_.motors[i].enable_drive()) {
        err = std::string(kWheels[i].name) + " did not enable";
        continue;
      }
      w.enabled = true;
      logger_.info("{} (node {}) enabled for driving", kWheels[i].name, kWheels[i].node);
    }
    w.target_rpm = *rpm[i];
    w.last_cmd = now;
    config_.motors[i].send_velocity_rpm(w.target_rpm * w.forward);
  }
  drive_active_ = any;
  return err;
}

void WheelDrive::stop_all() {
  std::lock_guard lock(mutex_);
  for (size_t i = 0; i < kWheelCount && i < config_.motors.size(); ++i) {
    wheels_[i].target_rpm = 0;
    if (wheels_[i].enabled)
      config_.motors[i].stop();
  }
}

bool WheelDrive::disable_all() {
  std::lock_guard lock(mutex_);
  drive_active_ = false;
  bool ok = true;
  for (size_t i = 0; i < kWheelCount && i < config_.motors.size(); ++i) {
    wheels_[i].target_rpm = 0;
    if (wheels_[i].enabled) {
      config_.motors[i].stop();
      ok = config_.motors[i].disable_drive(300) && ok;
    }
    wheels_[i].enabled = false;
  }
  return ok;
}

bool WheelDrive::reset_fault() {
  std::lock_guard lock(mutex_);
  bool ok = true;
  for (size_t i = 0; i < kWheelCount && i < config_.motors.size(); ++i) {
    Ds402VelocityMotor::Status st;
    if (config_.motors[i].read_status(st, 50) && st.faulted) {
      ok = config_.motors[i].reset_fault() && ok;
      wheels_[i].enabled = false; // the next spin enables it again
    }
  }
  return ok;
}

void WheelDrive::tick() {
  std::lock_guard lock(mutex_);
  const auto now = std::chrono::steady_clock::now();
  for (size_t i = 0; i < kWheelCount && i < config_.motors.size(); ++i) {
    auto &w = wheels_[i];
    if (!w.enabled)
      continue;
    if (w.target_rpm != 0 && now - w.last_cmd > kDeadman) {
      logger_.info("{}: no command for {} ms, 0 rpm", kWheels[i].name, kDeadman.count());
      w.target_rpm = 0;
    }
    // keep the stream going (zeros too): the L2DB releases the shaft when it stops
    config_.motors[i].send_velocity_rpm(w.target_rpm * w.forward);
  }
}

std::array<WheelTelemetry, kWheelCount> WheelDrive::snapshot() {
  std::array<WheelTelemetry, kWheelCount> out{};
  for (size_t i = 0; i < kWheelCount && i < config_.motors.size(); ++i) {
    auto &t = out[i];
    t.node = kWheels[i].node;
    {
      std::lock_guard lock(mutex_);
      t.enabled = wheels_[i].enabled;
      t.target_rpm = wheels_[i].target_rpm;
      t.forward = wheels_[i].forward;
      t.forward_confirmed = wheels_[i].confirmed;
    }
    Ds402VelocityMotor::Status st;
    t.ok = config_.motors[i].read_status(st, 20);
    if (t.ok) {
      t.statusword = st.statusword;
      t.error_code = st.error_code;
      t.rpm = st.velocity_rpm * t.forward;
      t.position_deg = st.position_degrees;
      t.current_a = st.current_a;
      t.temperature_c = st.temperature_c;
    }
  }
  return out;
}

bool WheelDrive::sdo_read_u32(QueueHandle_t q, uint8_t node, uint16_t index, uint8_t sub, uint32_t &value) {
  xQueueReset(q);
  CanFrame req{.id = 0x600u + node, .dlc = 8};
  req.data = {0x40, static_cast<uint8_t>(index & 0xFF), static_cast<uint8_t>(index >> 8), sub, 0, 0, 0, 0};
  if (!config_.bus->send(req))
    return false;
  const TickType_t until = xTaskGetTickCount() + pdMS_TO_TICKS(15);
  CanFrame rx;
  while (xTaskGetTickCount() < until) {
    if (xQueueReceive(q, &rx, until - xTaskGetTickCount()) != pdTRUE)
      return false;
    if (rx.dlc < 8 || rx.data[1] != (index & 0xFF) || rx.data[2] != (index >> 8) || rx.data[3] != sub)
      continue;
    if (rx.data[0] == 0x80) // abort: the node exists but has no such object
      return false;
    if ((rx.data[0] & 0xE0) != 0x40)
      continue;
    value = rx.data[4] | (rx.data[5] << 8) | (rx.data[6] << 16) | (static_cast<uint32_t>(rx.data[7]) << 24);
    return true;
  }
  return false;
}

std::vector<ScanHit> WheelDrive::scan(uint8_t first, uint8_t last) {
  std::vector<ScanHit> hits;
  if (config_.bus == nullptr)
    return hits;
  QueueHandle_t q = xQueueCreate(8, sizeof(CanFrame));
  if (q == nullptr)
    return hits;
  for (unsigned node = first; node <= last && node <= 127; ++node) {
    if (node == 0)
      continue;
    bool linkage = false; // the Eyou nodes are read by the controller already; a second reader
    for (const auto &m : kMotors) linkage = linkage || m.node == node; // would race its replies
    if (linkage)
      continue;
    if (!config_.bus->register_receiver(0x580 + node, q))
      break;
    ScanHit h{.node = static_cast<uint8_t>(node)};
    if (sdo_read_u32(q, h.node, 0x1000, 0, h.device_type)) {
      h.vendor_ok = sdo_read_u32(q, h.node, 0x1018, 1, h.vendor);
      hits.push_back(h);
      logger_.info("scan: node {} answers, device type 0x{:08X}, vendor 0x{:08X}", node, h.device_type,
                   h.vendor_ok ? h.vendor : 0);
    }
    config_.bus->unregister_receiver(q);
  }
  vQueueDelete(q);
  logger_.info("scan {}..{}: {} node(s) answered", first, last, hits.size());
  return hits;
}

} // namespace base

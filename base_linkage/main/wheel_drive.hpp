#pragma once

// The six hub-wheel drives of the Lift Drive - Holonomic base: three AMPS L2DB48xx dual
// drives ("1 & 2" front, "3 & 4" rear, "5 & 6" middle), one CANopen node per wheel on the
// same 1 Mbit/s bus as the linkage motors, driven in speed mode by Ds402VelocityMotor
// (components/ds402_velocity_motor, written for the PEAR base).
//
// Bench stage (2026-12-01): spin one wheel at a time from the console, hold-to-run. Every
// spin command refreshes a dead-man; without one for kDeadman the wheel is told 0 rpm. The
// tick streams every enabled wheel's set-point at 20 Hz, because the L2DB lets its shaft go
// when the set-point stream stops (communication-loss protection, 600 ms by default).
// Driving (all six together, joystick) comes after the IDs and directions are confirmed.

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <span>
#include <string>
#include <vector>

#include "base_component.hpp"
#include "can_bus.hpp"
#include <optional>

#include "ds402_velocity_motor.hpp"
#include "wheel_types.hpp"

namespace base {

class WheelDrive : public espp::BaseComponent {
public:
  enum class Result : uint8_t { Ok, InvalidArgument, OutOfLimits, NotAllowed, ActuatorFailed };
  static const char *to_string(Result r);

  struct Config {
    std::span<Ds402VelocityMotor> motors; ///< kWheels order
    CanBus *bus{nullptr};
    float max_rpm{60.0f};                 ///< bench ceiling for spin()
    /// False while motion is not allowed (the brakes latch): spin() is refused.
    std::function<bool()> allowed;
    /// Saved forward signs (NVS), by node: empty / nullopt = not confirmed yet.
    std::function<std::optional<int8_t>(uint8_t node)> load_forward;
    std::function<bool(uint8_t node, int8_t sign)> save_forward;
    espp::Logger::Verbosity log_level{espp::Logger::Verbosity::INFO};
  };
  static constexpr std::chrono::milliseconds kDeadman{500};

  explicit WheelDrive(const Config &config);

  /// Run one wheel at rpm (output shaft, + = rolls the robot FORWARD, by its forward sign) until
  /// the next command; the first one enables the drive. Must be refreshed within kDeadman.
  Result spin(size_t wheel, float rpm, std::string &why);
  /// Drive mode (DriveController): set-points for the powered wheels (rpm, + = forward), nullopt =
  /// that drive off (shaft free). All-nullopt ends drive mode. While in drive mode spin() is
  /// refused. Must be refreshed within kDeadman like spin(). Returns "" or an error message.
  std::string drive_set(const std::array<std::optional<float>, kWheelCount> &rpm);
  bool drive_active() const { return drive_active_; }
  /// Every wheel to 0 rpm (the drives stay enabled and hold zero).
  void stop_all();
  /// Every wheel drive off (shaft loose).
  bool disable_all();
  bool reset_fault();
  /// 20 Hz: dead-man, then stream every enabled wheel's set-point.
  void tick();
  std::array<WheelTelemetry, kWheelCount> snapshot();
  /// Set a wheel's forward sign from the bench (+1 / -1, saved), or 0 = back to the default.
  Result set_forward(size_t wheel, int8_t sign, std::string &why);
  float max_rpm() const { return config_.max_rpm; }

  /// Read-only bus scan: SDO upload of 0x1000 (and 0x1018:01) from every node in [first, last],
  /// skipping the linkage motors (107..114, reported by the controller). Nothing is written;
  /// ~15 ms per silent node.
  std::vector<ScanHit> scan(uint8_t first, uint8_t last);

private:
  struct Wheel {
    int8_t forward{1};
    bool confirmed{false};
    bool enabled{false};
    float target_rpm{0};
    std::chrono::steady_clock::time_point last_cmd{};
  };
  bool sdo_read_u32(QueueHandle_t q, uint8_t node, uint16_t index, uint8_t sub, uint32_t &value);

  Config config_;
  std::mutex mutex_;
  bool drive_active_{false};
  std::array<Wheel, kWheelCount> wheels_{};
};

} // namespace base

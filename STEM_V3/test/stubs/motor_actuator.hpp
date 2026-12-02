#pragma once
// Host-test stand-in: the MotorCanBus surface SeatSwivel uses, backed by a
// callback so a test can play the motor.
#include <array>
#include <cstdint>
#include <functional>
struct MotorPacket {
  uint32_t id{0};
  uint16_t length{0};
  std::array<uint8_t, 8> data{};
};
class MotorCanBus {
public:
  // returns true + fills reply when the "motor" answers
  std::function<bool(const MotorPacket &, MotorPacket &)> on_frame;
  bool send(const MotorPacket &p) { MotorPacket r{}; if (on_frame) on_frame(p, r); return true; }
  bool request(const MotorPacket &p, MotorPacket &r, uint32_t = 100) { return on_frame && on_frame(p, r); }
};

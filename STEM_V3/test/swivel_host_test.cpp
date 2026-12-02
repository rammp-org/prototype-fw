// Host test for the seat swivel: the unit conversions (swivel_math.hpp) and the
// SeatSwivel state machine / guards against a simulated MyActuator motor, in
// both protocols (V2 = motor-shaft units, V3 = output-shaft units). Uses the
// stand-ins in test/stubs for espp's logger / NVS and the CAN adapter. Runs in
// real time (a few seconds). Run via run_host_tests.sh.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>

#include "nvs.hpp"
#include "seat_swivel.hpp"

using namespace stem;
namespace sw = stem::swivel;
using Clock = std::chrono::steady_clock;

namespace {

int failures = 0;
void check(bool ok, const char *what) {
  if (!ok) {
    ++failures;
    std::printf("FAIL: %s\n", what);
  }
}
bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

// A MyActuator on the bus: answers 0xB5 / 0xB2 only in V3, moves toward the last
// 0xA4 target at its max speed, replies in its protocol's units.
struct SimMotor {
  sw::Protocol protocol{sw::Protocol::V3};
  bool powered{true};
  bool stuck{false};     // ignores motion (jammed / wrong units test)
  double out{1234.5};    // output-shaft angle, deg (arbitrary multi-turn start)
  double target{1234.5};
  double speed{0};       // output deg/s
  Clock::time_point last{Clock::now()};
  int a4_count{0};

  void advance() {
    const auto now = Clock::now();
    const double dt = std::chrono::duration<double>(now - last).count();
    last = now;
    if (stuck) return;
    const double step = speed * dt;
    if (std::fabs(target - out) <= step) out = target;
    else out += std::copysign(step, target - out);
  }
  bool on_frame(const MotorPacket &p, MotorPacket &r) {
    advance();
    if (!powered) return false;
    const double k = sw::motor_units_per_output(protocol);
    r = p;
    r.data = {};
    r.data[0] = p.data[0];
    switch (p.data[0]) {
    case 0xB5:
      if (protocol != sw::Protocol::V3) return false;
      r.data = {0xB5, 'X', '6', 'S', '2', 'V', '3', 0};
      return true;
    case 0xB2:
      if (protocol != sw::Protocol::V3) return false;
      r.data = {0xB2, 0, 0, 0, 0x2E, 0x89, 0x34, 0x01}; // 20220206
      return true;
    case 0x92: {
      if (protocol == sw::Protocol::V3) {
        const auto v = static_cast<int32_t>(std::lround(out * 100.0));
        for (int i = 0; i < 4; ++i) r.data[4 + i] = static_cast<uint8_t>((static_cast<uint32_t>(v) >> (8 * i)) & 0xFF);
      } else {
        const auto v = static_cast<int64_t>(std::llround(out * k * 100.0));
        for (int i = 0; i < 7; ++i) r.data[1 + i] = static_cast<uint8_t>((static_cast<uint64_t>(v) >> (8 * i)) & 0xFF);
      }
      return true;
    }
    case 0x9C:
      r.data[1] = 30;
      return true;
    case 0xA4: {
      const int32_t a = sw::read_i32_le(p.data, 4);
      const uint16_t s = static_cast<uint16_t>(p.data[2] | (p.data[3] << 8));
      target = a / (100.0 * k);
      speed = s / k;
      ++a4_count;
      return true;
    }
    case 0x81:
      target = out;
      return true;
    default:
      return false;
    }
  }
};

void wait_until(SeatSwivel &swivel, double seconds, bool until_still = true) {
  const auto end = Clock::now() + std::chrono::duration<double>(seconds);
  while (Clock::now() < end) {
    swivel.service();
    if (until_still && !swivel.snapshot().moving) return;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
}

void test_math() {
  // V3 0x92: int32 in DATA[4..7], output units
  sw::Frame f{0x92, 0, 0, 0, 0x10, 0x27, 0, 0}; // 10000 -> 100.00 deg
  check(near(*sw::output_deg_from_angle_reply(sw::Protocol::V3, f), 100.0, 1e-9), "V3 angle decode");
  // V2 0x92: int56, motor units (/36). -3600 motor centideg... use -360000 = -3600 deg motor = -100 out
  const int64_t v = -360000;
  sw::Frame g{0x92};
  for (int i = 0; i < 7; ++i) g[1 + i] = static_cast<uint8_t>((static_cast<uint64_t>(v) >> (8 * i)) & 0xFF);
  check(near(*sw::output_deg_from_angle_reply(sw::Protocol::V2, g), -100.0, 1e-9), "V2 int56 sign-extended decode");
  // 0xA4 encode: V3 100 deg at 50 dps -> 10000, 50 ; V2 -> x36
  const auto a3 = sw::absolute_position_frame(sw::Protocol::V3, 100.0, 50.0f);
  check(a3 && sw::read_i32_le(*a3, 4) == 10000 && (*a3)[2] == 50 && (*a3)[3] == 0, "V3 0xA4 encode");
  const auto a2 = sw::absolute_position_frame(sw::Protocol::V2, 100.0, 50.0f);
  check(a2 && sw::read_i32_le(*a2, 4) == 360000 && ((*a2)[2] | ((*a2)[3] << 8)) == 1800, "V2 0xA4 encode x36");
  check(!sw::absolute_position_frame(sw::Protocol::Unknown, 1.0, 1.0f), "unknown protocol: no command");
  check(!sw::absolute_position_frame(sw::Protocol::V2, 1.0, 2000.0f), "V2 speed overflow refused");
  // gearing: 100/12, sign, zero
  check(near(sw::kSeatGearRatio, 100.0 / 12.0, 1e-6), "ring 100 / pinion 12");
  check(near(sw::output_from_seat(10.0f, 5.0, -1), 5.0 - 10.0 * 100.0 / 12.0, 1e-4), "seat -> output");
  check(near(sw::seat_from_output(sw::output_from_seat(-37.5f, 123.0, 1), 123.0, 1), -37.5, 1e-4), "round trip");
  check(near(sw::planned_seat_deg(0, -10, 5, 1), -5, 1e-6) && near(sw::planned_seat_deg(0, -10, 5, 9), -10, 1e-6),
        "planned position");
}

struct Rig {
  SimMotor motor;
  MotorCanBus bus;
  bool allowed{true};
  SeatSwivel swivel;
  explicit Rig(sw::Protocol p)
      : swivel({.bus = bus,
                .motion_allowed = [this](std::string &why) {
                  why = "brakes engaged";
                  return allowed;
                }}) {
    motor.protocol = p;
    bus.on_frame = [this](const MotorPacket &a, MotorPacket &b) { return motor.on_frame(a, b); };
  }
};

void test_flow(sw::Protocol protocol) {
  std::printf("-- %s\n", sw::to_string(protocol));
  espp::Nvs::store.clear();
  Rig rig(protocol);
  auto &s = rig.swivel;
  check(s.probe(), "probe answers");
  auto snap = s.snapshot();
  check(snap.detected == (protocol == sw::Protocol::V3 ? sw::Protocol::V3 : sw::Protocol::Unknown),
        "V3 identifies itself, V2 does not");
  // nothing moves before the protocol is confirmed
  check(s.jog(2, 5) == SeatSwivel::Result::ProtocolUnconfirmed, "jog refused before protocol confirm");
  check(rig.motor.a4_count == 0, "no position command sent");
  if (protocol == sw::Protocol::V3) {
    check(s.confirm_protocol(sw::Protocol::V2) == SeatSwivel::Result::ProtocolUnconfirmed,
          "cannot confirm V2 on a motor that says V3");
  }
  check(s.confirm_protocol(protocol) == SeatSwivel::Result::Ok, "confirm protocol");
  // absolute moves need direction + zero; a small relative jog does not
  check(s.move_to(10, 10) == SeatSwivel::Result::NoDirection, "move refused without direction");
  check(s.jog(20, 5) == SeatSwivel::Result::OutOfLimits, "un-zeroed jog limited to 10 deg");
  const double before = rig.motor.out;
  check(s.jog(2, 5) == SeatSwivel::Result::Ok, "direction-test jog");
  wait_until(s, 3);
  std::this_thread::sleep_for(std::chrono::milliseconds(400)); // the drive finishes its last bit
  rig.motor.advance();
  check(near(rig.motor.out - before, 2 * sw::kSeatGearRatio, 0.05), "jog moved the output 2 x 8.33 deg (units right)");
  check(s.set_direction(-1) == SeatSwivel::Result::Ok, "direction saved");
  check(s.move_to(10, 10) == SeatSwivel::Result::NoZero, "move refused without zero");
  check(s.set_zero_here() == SeatSwivel::Result::Ok, "zero here");
  snap = s.snapshot();
  check(snap.zero_valid, "zero valid");
  // brakes engaged -> refused
  rig.allowed = false;
  check(s.move_to(10, 10) == SeatSwivel::Result::Refused, "refused while the linkage is locked out");
  rig.allowed = true;
  check(s.move_to(120, 10) == SeatSwivel::Result::OutOfLimits, "beyond +90 refused");
  const double zero_out = rig.motor.out;
  check(s.move_to(6, 12) == SeatSwivel::Result::Ok, "move to +6");
  wait_until(s, 3);
  snap = s.snapshot();
  check(!snap.moving && snap.fault == SeatSwivel::FaultCode::None, "arrived, no fault");
  check(near(snap.seat_deg, 6, 0.1), "seat reads +6");
  check(near(rig.motor.out, zero_out - 6 * sw::kSeatGearRatio, 0.05), "direction -1: output went negative");
  // keep-saved-zero after a reboot of the board (same motor)
  {
    SeatSwivel again({.bus = rig.bus});
    again.probe();
    auto a = again.snapshot();
    check(a.confirmed == protocol && a.direction == -1 && a.saved_zero, "settings reloaded from NVS");
    check(!a.zero_valid, "zero must be confirmed again every boot");
    check(near(a.saved_zero_seat_deg, 6, 0.1), "saved zero would read +6 (shown to the user before keeping it)");
    check(again.keep_saved_zero() == SeatSwivel::Result::Ok && again.snapshot().zero_valid, "keep saved zero");
  }
  // guard: a jammed seat trips NotFollowing and holds
  rig.motor.stuck = true;
  check(s.move_to(-20, 20) == SeatSwivel::Result::Ok, "move started");
  wait_until(s, 3);
  snap = s.snapshot();
  check(snap.fault == SeatSwivel::FaultCode::NotFollowing, "jammed seat -> NotFollowing");
  check(s.move_to(0, 10) == SeatSwivel::Result::Fault, "latched until cleared");
  rig.motor.stuck = false;
  s.clear_fault();
  check(s.move_to(0, 15) == SeatSwivel::Result::Ok, "moves again after clear");
  wait_until(s, 3);
  check(near(s.snapshot().seat_deg, 0, 0.1), "back at 0");
  // guard: holding seat pushed by hand
  rig.motor.out += 5 * sw::kSeatGearRatio;
  rig.motor.target = rig.motor.out;
  s.service();
  check(s.snapshot().fault == SeatSwivel::FaultCode::Drift, "pushed seat -> Drift");
  s.clear_fault();
  // guard: motor reboot = big jump -> zero lost
  s.stop();
  rig.motor.out = 3.0;
  rig.motor.target = 3.0;
  s.service();
  snap = s.snapshot();
  check(snap.fault == SeatSwivel::FaultCode::Jump && !snap.zero_valid, "jump -> zero lost");
  check(s.move_to(0, 10) == SeatSwivel::Result::Fault, "no motion after a jump");
  s.clear_fault();
  check(s.move_to(0, 10) == SeatSwivel::Result::NoZero, "needs a new zero");
  check(s.set_zero_here() == SeatSwivel::Result::Ok, "re-zero");
  // rate mode: dead man stops it
  check(s.set_rate(10) == SeatSwivel::Result::Ok, "rate on");
  for (int i = 0; i < 6; ++i) {
    s.set_rate(10);
    s.service();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  const float moved = s.snapshot().seat_deg;
  check(moved > 2.0f && moved < 9.0f, "rate mode turned the seat ~0.6 s x 10 deg/s");
  std::this_thread::sleep_for(std::chrono::milliseconds(400)); // no new samples
  s.service();
  check(!s.snapshot().rate_mode && !s.snapshot().moving, "dead man stopped the rate mode");
  // motor goes away while holding -> NoReply, and STOP still returns
  rig.motor.powered = false;
  for (int i = 0; i < 4; ++i) s.service();
  check(s.snapshot().fault == SeatSwivel::FaultCode::NoReply, "silent motor -> NoReply");
}

} // namespace

int main() {
  espp::Logger::quiet = true;
  test_math();
  test_flow(sw::Protocol::V3);
  test_flow(sw::Protocol::V2);
  if (failures) {
    std::printf("swivel host test: %d FAILED\n", failures);
    return 1;
  }
  std::printf("swivel host test: all checks passed\n");
  return 0;
}

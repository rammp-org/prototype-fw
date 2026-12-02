// Host test of the joystick HMI logic (main/joystick_logic.hpp) with the real rammp-rtps message
// structs and a DriveController on fake hooks.
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>

#include "joystick_logic.hpp"

using namespace base;
namespace {
int failures = 0;
void check(bool ok, const std::string &what) {
  if (!ok) {
    ++failures;
    std::printf("FAIL: %s\n", what.c_str());
  }
}
} // namespace

int main() {
  const auto ik = [](double x, double y) { return *level::mid_ik({x, y}); };
  const auto holo = ik(0, 144.0), cad = ik(0, 118.8);
  DriveController::LinkagePose pose;
  const auto set_pose = [&](std::array<double, 2> m) {
    pose.sides[0] = SidePose{0, m[0], m[1], 0, false};
    pose.sides[1] = SidePose{0, m[0], m[1], 0, true};
  };
  set_pose(cad);
  std::array<std::optional<float>, drive::kWheels> last{};
  DriveController dc({.pose = [&] { return pose; },
                      .wheels = [&](const auto &sp) { last = sp; return std::string(); },
                      .lock_linkages = [](bool) {},
                      .allowed = [] { return true; },
                      .max_wheel_rpm = 40.0});
  JoystickLogic j(dc);
  using rammp::DriveRequest;
  check(j.state() == 0, "no HMI yet");
  check(j.status().systemState == MIB::MibSystemState::INITIALIZING, "not ready: INITIALIZING");
  j.set_ready(true);
  check(j.status().systemState == MIB::MibSystemState::IDLE, "ready: IDLE");
  j.twist({0, 1, 0, rammp::Buttons::NONE});
  check(j.state() == 1 && dc.mode() == drive::Mode::Off, "stick before ENABLE: heard, nothing drives");
  // ENABLE in the CAD pose (middles down): refused, the reason shown as ERROR
  j.drive_command({DriveRequest::ENABLE, MIB::DriveProfile::NORMAL});
  auto st = j.status();
  check(st.systemState == MIB::MibSystemState::ERROR && st.error_message.find("not in a driving pose") != std::string::npos,
        "ENABLE in no driving pose: ERROR with the reason (" + st.error_message + ")");
  set_pose(holo);
  j.drive_command({DriveRequest::ENABLE, MIB::DriveProfile::HIGH});
  st = j.status();
  check(st.systemState == MIB::MibSystemState::ENABLED && dc.mode() == drive::Mode::Holonomic && st.activeProfile == MIB::DriveProfile::HIGH,
        "ENABLE in the holonomic pose: ENABLED, holonomic, HIGH");
  // stick held forward through the ENABLE: ignored until it comes back to centre
  j.twist({0, 1, 0, rammp::Buttons::NONE});
  dc.tick();
  check(last[0] && *last[0] == 0.0f, "stick not centred after ENABLE: zero (no lurch)");
  j.twist({0, 0, 0, rammp::Buttons::NONE});
  j.twist({0, 1, 0, rammp::Buttons::NONE});
  dc.tick();
  check(last[0] && *last[0] > 0, "after centring: stick forward drives");
  check(j.state() == 2, "state: HMI driving");
  // NaN rejected
  check(!j.twist({NAN, 0, 0, rammp::Buttons::NONE}).empty(), "non-finite sample rejected");
  // DISABLE: stop, zero held, IDLE
  j.drive_command({DriveRequest::DISABLE, MIB::DriveProfile::HIGH});
  dc.tick();
  st = j.status();
  check(st.systemState == MIB::MibSystemState::IDLE && dc.state() == DriveController::State::Stopped && *last[0] == 0.0f,
        "DISABLE: stopped at zero, IDLE");
  // ENABLE again, then the stream stops: the controller stops after 2 s, the HMI sees ERROR
  j.drive_command({DriveRequest::ENABLE, MIB::DriveProfile::LOW});
  j.twist({0, 0, 0, rammp::Buttons::NONE});
  std::this_thread::sleep_for(std::chrono::milliseconds(2100));
  dc.tick();
  st = j.status();
  check(st.systemState == MIB::MibSystemState::ERROR && st.error_message.find("joystick lost") != std::string::npos,
        "stream stopped: ERROR joystick lost (" + st.error_message + ")");
  check(j.state() == 0, "nothing heard for 2 s: no link");
  if (failures == 0) std::printf("joystick_host_test: all checks passed\n");
  return failures ? 1 : 0;
}

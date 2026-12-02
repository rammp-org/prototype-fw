// Host test of the wheel kinematics (main/drive_kinematics.hpp).
#include <cmath>
#include <cstdio>
#include <string>

#include "drive_kinematics.hpp"
#include "drive_controller.hpp"
#include <thread>

using namespace base::drive;
namespace {
int failures = 0;
void check(bool ok, const std::string &what) {
  if (!ok) {
    ++failures;
    std::printf("FAIL: %s\n", what.c_str());
  }
}
bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }
enum { FL, FR, ML, MR, RL, RR };
const double kOmniRpmPerMps = 60.0 / (2 * M_PI * kOmniRadiusMm / 1000.0);
} // namespace

int main() {
  { // holonomic forward: every corner forward at cos 30, middles off
    const auto c = wheel_rpm(Mode::Holonomic, {0.1, 0, 0}, 100);
    for (int i : {FL, FR, RL, RR}) check(near(c.rpm[i], 0.1 * kC30 * kOmniRpmPerMps, 1e-9), "holonomic forward: corner forward");
    check(c.rpm[ML] == 0 && c.rpm[MR] == 0, "holonomic: middles not driven");
  }
  { // strafe right: FL and RR forward, FR and RL back, at sin 30
    const auto c = wheel_rpm(Mode::Holonomic, {0, -0.1, 0}, 100);
    const double v = 0.1 * kS30 * kOmniRpmPerMps;
    check(near(c.rpm[FL], v, 1e-9) && near(c.rpm[RR], v, 1e-9), "strafe right: FL, RR forward");
    check(near(c.rpm[FR], -v, 1e-9) && near(c.rpm[RL], -v, 1e-9), "strafe right: FR, RL back");
  }
  { // turn left in place: left side back, right side forward, lever 468 mm
    const auto c = wheel_rpm(Mode::Holonomic, {0, 0, 1.0}, 1000);
    const double lever = 483.6 * kS30 + 261.1 * kC30; // mm
    check(near(c.rpm[FL], -lever / 1000 * kOmniRpmPerMps, 1e-6) && c.rpm[RL] < 0, "turn left: left corners back");
    check(c.rpm[FR] > 0 && c.rpm[RR] > 0, "turn left: right corners forward");
    check(near(lever, 467.9, 0.2), "turn lever 468 mm");
    // no net translation: forward and left components of the four wheel forces cancel
    double fx = 0, fy = 0;
    for (int i : {FL, FR, RL, RR}) { fx += c.rpm[i] * kHoloWheels[i].dx; fy += c.rpm[i] * kHoloWheels[i].dy; }
    check(near(fx, 0, 1e-6) && near(fy, 0, 1e-6), "turn in place: no net push");
  }
  { // any stick angle = that travel direction (diagonal forward-right)
    const auto t = from_stick(Mode::Holonomic, 1.0, 1.0, 0.0, 0.15, 0.26);
    check(near(std::hypot(t.vx, t.vy), 0.15, 1e-9) && t.vx > 0 && t.vy < 0 && near(t.vx, -t.vy, 1e-9),
          "stick 45 deg: forward-right at the cap, not faster");
    const auto w = from_stick(Mode::Holonomic, 0, 0, 1.0, 0.15, 0.26);
    check(w.vx == 0 && w.vy == 0 && near(w.wz, -0.26, 1e-12), "twist clockwise: turn right in place");
  }
  { // scaling keeps the direction
    const auto c = wheel_rpm(Mode::Holonomic, {1.0, 0.5, 0.0}, 20);
    double peak = 0;
    for (double r : c.rpm) peak = std::max(peak, std::fabs(r));
    const auto u = wheel_rpm(Mode::Holonomic, {1.0, 0.5, 0.0}, 0);
    check(near(peak, 20, 1e-9) && c.scale < 1 && near(c.rpm[FL] / c.rpm[FR], u.rpm[FL] / u.rpm[FR], 1e-9), "scaled to the cap, same direction");
  }
  { // forward drive: middles only, differential about their midpoint, no sideways
    const double midRpm = 60.0 / (2 * M_PI * kMidRadiusMm / 1000.0);
    const auto f = wheel_rpm(Mode::ForwardDrive, {0.2, 0.3, 0}, 100);
    check(near(f.rpm[ML], 0.2 * midRpm, 1e-9) && near(f.rpm[MR], 0.2 * midRpm, 1e-9), "forward drive: both middles forward, sideways ignored");
    for (int i : {FL, FR, RL, RR}) check(f.rpm[i] == 0, "forward drive: corners unpowered");
    const auto w = wheel_rpm(Mode::ForwardDrive, {0, 0, 0.5}, 100);
    check(near(w.rpm[ML], -0.5 * 0.2767 * midRpm, 1e-9) && near(w.rpm[MR], 0.5 * 0.2767 * midRpm, 1e-9), "forward drive turn left: left back, right forward");
    const auto s = from_stick(Mode::ForwardDrive, 1.0, 0.0, 0.0, 0.25, 0.35);
    check(s.vx == 0 && s.vy == 0 && near(s.wz, -0.35, 1e-12), "forward drive: stick right = turn right");
    check(powered(Mode::ForwardDrive)[RL] == false && powered(Mode::Holonomic)[ML] == false, "powered wheel sets");
  }
  check(wheel_rpm(Mode::Off, {1, 1, 1}, 10).rpm[FL] == 0, "off: nothing");

  // --- DriveController with fake hooks ---------------------------------------------------
  {
    using base::DriveController;
    using base::SidePose;
    const auto ik = [](double x, double y) { return *base::level::mid_ik({x, y}); };
    const auto holo = ik(0, 144.0), cad = ik(0, 118.8), fwd = ik(-100, 118.85);
    DriveController::LinkagePose pose;
    const auto set_pose = [&](double fs, double rs, std::array<double, 2> m) {
      pose.sides[0] = SidePose{fs, m[0], m[1], rs, false};
      pose.sides[1] = SidePose{fs, m[0], m[1], rs, true};
    };
    set_pose(0, 0, holo);
    std::array<std::optional<float>, kWheels> last{};
    int calls = 0;
    bool locked = false, allowed = true;
    DriveController dc({.pose = [&] { return pose; },
                        .wheels = [&](const std::array<std::optional<float>, kWheels> &sp) { last = sp; ++calls; return std::string(); },
                        .lock_linkages = [&](bool on) { locked = on; },
                        .allowed = [&] { return allowed; },
                        .max_wheel_rpm = 40.0});
    using S = DriveController::Source;
    check(dc.ready(Mode::Holonomic).empty(), "holonomic pose ready: " + dc.ready(Mode::Holonomic));
    check(!dc.ready(Mode::ForwardDrive).empty(), "holonomic pose is not forward drive");
    set_pose(0, 0, cad);
    check(dc.ready(Mode::Holonomic).find("not lifted") != std::string::npos, "middles down: holonomic refused (" + dc.ready(Mode::Holonomic) + ")");
    check(!dc.set_mode(std::nullopt, S::Console).empty(), "CAD pose: auto refused");
    set_pose(0, 0, holo);
    check(dc.command(0, 1, 0, S::Console) == "drive mode is off", "command refused while off");
    check(dc.set_mode(std::nullopt, S::Joystick).empty() && dc.mode() == Mode::Holonomic && locked, "auto picks holonomic, linkages locked");
    check(dc.command(0, 1, 0, S::Console).find("joystick is driving") != std::string::npos, "joystick drives: the console's stick is refused");
    check(last[FL] && *last[FL] == 0.0f && !last[ML] && !last[MR], "holonomic on: corners held at zero, middles off");
    check(dc.command(0, 1, 0, S::Joystick).empty(), "stick forward accepted");
    dc.tick();
    check(last[FL] && *last[FL] > 0 && *last[RR] > 0, "stick forward: corners forward");
    const double expect = 0.15 * kC30 * kOmniRpmPerMps;
    check(near(*last[FL], expect, 0.01), "forward at the 0.15 m/s cap (" + std::to_string(*last[FL]) + " rpm)");
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    dc.tick();
    check(*last[FL] == 0.0f && dc.state() == DriveController::State::Driving, "no command for 0.6 s: zero, still driving");
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    dc.tick();
    check(dc.state() == DriveController::State::Stopped && dc.snapshot().last_stop.find("joystick lost") != std::string::npos, "2 s: joystick lost, stopped");
    check(!dc.command(0, 1, 0, S::Joystick).empty(), "stopped: commands refused");
    check(dc.set_mode(Mode::Holonomic, S::Console).empty() && dc.state() == DriveController::State::Driving, "mode again: driving");
    dc.command(1, 0, 0, S::Console);
    set_pose(0, 0, cad); // a middle came down
    dc.tick();
    check(dc.state() == DriveController::State::Stopped && *last[FL] == 0.0f, "left the pose: stopped at zero");
    check(dc.set_mode(Mode::Off, S::Console).empty() && !locked && !last[FL] && dc.mode() == Mode::Off, "off: unlocked, every drive off");
    check(dc.command(0, 1, 0, S::Joystick).find("switched off from the console") != std::string::npos, "off: a stick command says who switched it off");
    set_pose(0, 0, holo);
    check(dc.set_mode(Mode::Holonomic, S::Console).empty(), "holonomic again");
    dc.off("Wheels off (console)");
    check(dc.mode() == Mode::Off && dc.snapshot().last_stop == "Wheels off (console)", "off(why): the reason is kept");
    // forward drive
    set_pose(44.0, 0, fwd);
    check(dc.ready(Mode::ForwardDrive).empty(), "forward-drive pose ready: " + dc.ready(Mode::ForwardDrive));
    check(dc.set_mode(std::nullopt, S::Joystick).empty() && dc.mode() == Mode::ForwardDrive, "auto picks forward drive");
    dc.command(0, 1, 0, S::Joystick);
    dc.tick();
    check(last[ML] && *last[ML] > 0 && *last[MR] > 0 && !last[FL] && !last[RL], "forward drive: middles forward, corners off (free)");
    dc.command(1, 0, 0, S::Joystick);
    dc.tick();
    check(*last[ML] > 0 && *last[MR] < 0, "forward drive, stick right: turn right (left forward, right back)");
    allowed = false;
    dc.tick();
    check(dc.mode() == Mode::Off && !locked, "brakes engaged: drive off");
    allowed = true;
    pose.moving = true;
    check(dc.set_mode(std::nullopt, S::Console).find("moving") != std::string::npos, "refused while a linkage moves");
    (void)calls;
  }
  if (failures == 0) std::printf("drive_host_test: all checks passed\n");
  return failures ? 1 : 0;
}

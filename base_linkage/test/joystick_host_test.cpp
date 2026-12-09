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
  bool brakes = false;
  DriveController dc({.pose = [&] { return pose; },
                      .wheels = [&](const auto &sp) { last = sp; return std::string(); },
                      .lock_linkages = [](bool) {},
                      .allowed = [&] { return !brakes; },
                      .max_wheel_rpm = 40.0});
  JoystickLogic j(dc);
  using rammp::DriveRequest;
  check(j.state() == 0, "no HMI yet");
  check(j.status().system_state == rammp::MibSystemState::INITIALIZING, "not ready: INITIALIZING");
  j.set_ready(true);
  check(j.status().system_state == rammp::MibSystemState::IDLE, "ready: IDLE");
  j.twist({0, 1, 0, rammp::Buttons::NONE});
  check(j.state() == 1 && dc.mode() == drive::Mode::Off, "stick before ENABLE: heard, nothing drives");
  // ENABLE in the CAD pose (middles down): refused: IDLE (the HMI may ask again), the reason in error_message
  j.drive_command({DriveRequest::ENABLE, rammp::DriveProfile::NORMAL, false});
  auto st = j.status();
  check(st.system_state == rammp::MibSystemState::IDLE && st.error_message.find("not in a driving pose") != std::string::npos,
        "ENABLE in no driving pose: IDLE with the reason (" + st.error_message + ")");
  set_pose(holo);
  j.drive_command({DriveRequest::ENABLE, rammp::DriveProfile::HIGH, false});
  st = j.status();
  check(st.system_state == rammp::MibSystemState::ENABLED && dc.mode() == drive::Mode::Holonomic && st.active_profile == rammp::DriveProfile::HIGH,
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
  j.drive_command({DriveRequest::DISABLE, rammp::DriveProfile::HIGH, false});
  dc.tick();
  st = j.status();
  check(st.system_state == rammp::MibSystemState::IDLE && dc.state() == DriveController::State::Stopped && *last[0] == 0.0f,
        "DISABLE: stopped at zero, IDLE");
  // AUTONOMOUS / SHARED / push assist: refused with the reason, nothing drives
  j.drive_command({DriveRequest::ENABLE, rammp::DriveProfile::LOW, false});
  check(dc.state() == DriveController::State::Driving, "ENABLE again: driving");
  j.drive_command({DriveRequest::AUTONOMOUS, rammp::DriveProfile::LOW, false});
  st = j.status();
  check(st.system_state == rammp::MibSystemState::IDLE && st.error_message.find("autonomous") != std::string::npos &&
            dc.state() == DriveController::State::Stopped,
        "AUTONOMOUS: refused, stopped (" + st.error_message + ")");
  j.drive_command({DriveRequest::ENABLE, rammp::DriveProfile::LOW, true});
  st = j.status();
  check(st.system_state == rammp::MibSystemState::IDLE && st.error_message.find("push assist") != std::string::npos,
        "ENABLE with push_assist: refused (" + st.error_message + ")");
  j.drive_command({DriveRequest::SHARED, rammp::DriveProfile::LOW, false});
  check(j.status().error_message.find("shared") != std::string::npos, "SHARED: refused");
  // the bench case: the joystick drives, the console switches the mode off (to change pose) and
  // on again; the HMI must be able to enable again (not stuck in ERROR)
  j.drive_command({DriveRequest::ENABLE, rammp::DriveProfile::LOW, false});
  j.twist({0, 0, 0, rammp::Buttons::NONE});
  dc.set_mode(drive::Mode::Off, DriveController::Source::Console);
  st = j.status();
  check(st.system_state == rammp::MibSystemState::IDLE && st.error_message.find("console") != std::string::npos,
        "console switched it off: IDLE, the reason shown (" + st.error_message + ")");
  dc.set_mode(drive::Mode::Holonomic, DriveController::Source::Console);
  j.drive_command({DriveRequest::ENABLE, rammp::DriveProfile::LOW, false});
  st = j.status();
  check(st.system_state == rammp::MibSystemState::ENABLED && st.error_message == "No error", "ENABLE again: the joystick takes over");
  // brakes latched: ERROR (a standing condition), the HMI does not ask
  brakes = true;
  dc.tick();
  st = j.status();
  check(st.system_state == rammp::MibSystemState::ERROR && st.error_message.find("brakes") != std::string::npos,
        "brakes engaged: ERROR (" + st.error_message + ")");
  brakes = false;
  // ENABLE again, then the stream stops: the controller stops after 2 s, IDLE with the reason
  j.drive_command({DriveRequest::ENABLE, rammp::DriveProfile::LOW, false});
  j.twist({0, 0, 0, rammp::Buttons::NONE});
  std::this_thread::sleep_for(std::chrono::milliseconds(2100));
  dc.tick();
  st = j.status();
  check(st.system_state == rammp::MibSystemState::IDLE && st.error_message.find("joystick lost") != std::string::npos,
        "stream stopped: IDLE, reason joystick lost (" + st.error_message + ")");
  check(j.state() == 0, "nothing heard for 2 s: no link");

  // ---- preset poses: the HMI glue around a PoseRunner on fake hooks ----
  {
    DriveController::LinkagePose lp;
    lp.sides[0] = SidePose{0, holo[0], holo[1], 0, false};
    lp.sides[1] = SidePose{0, holo[0], holo[1], 0, true};
    DriveController dc2({.pose = [&] { return lp; },
                         .wheels = [](const auto &) { return std::string(); },
                         .lock_linkages = [](bool) {},
                         .allowed = [] { return true; },
                         .max_wheel_rpm = 40.0});
    int stops = 0, groups = 0;
    PoseRunner pr({.pose = [&] { return PoseRunner::LivePose{lp.sides, false}; },
                   .blocked = [] { return std::string(); },
                   .move_group = [&](const PoseRunner::Group &) { ++groups; return std::string(); },
                   .move_level = [](float, float) { return std::string(); },
                   .stop = [&](const char *) { ++stops; },
                   .speed_deg_s = [] { return 10.0f; },
                   .log = {}});
    // the stored routes first, as on the board: a live plan here took longer than the 300 ms
    // keep-alive on a slow run and failed the hold checks at random (nothing re-sends mid-plan)
    pr.precompute();
    // the stored routes first, as on the board: a live plan here took longer than the 300 ms
    // keep-alive on a slow run and failed the hold checks at random (nothing re-sends mid-plan)
    pr.precompute();
    JoystickLogic jp(dc2, &pr);
    jp.set_ready(true);
    auto bs = jp.base_status();
    check(bs.pose == rammp::BasePose::HOLONOMIC && bs.move == rammp::BaseMoveState::IDLE &&
              bs.drive_mode == rammp::BaseDriveMode::HOLONOMIC,
          "BaseStatus at the HOLO preset: pose HOLONOMIC, drive mode HOLONOMIC, IDLE");
    // FWD pressed (hold): the plan starts on the next tick
    jp.pose_command({rammp::BasePose::FORWARD, 0, 7});
    pr.tick();
    bs = jp.base_status();
    check(bs.move == rammp::BaseMoveState::MOVING && bs.target == rammp::BasePose::FORWARD && groups == 1,
          "FWD held: MOVING to FORWARD, first step sent");
    jp.twist({0, 0, 0, rammp::Buttons::NONE});
    check(pr.status().active, "a centred stick does not stop it");
    jp.twist({0.3f, 0, 0, rammp::Buttons::NONE});
    bs = jp.base_status();
    check(bs.move == rammp::BaseMoveState::STOPPED && bs.reason == "stick moved" && stops == 1,
          "stick deflected: STOPPED, reason 'stick moved' (" + bs.reason + ")");
    jp.pose_command({rammp::BasePose::FORWARD, 0, 7});
    pr.tick();
    check(!pr.status().active, "the same press resent: nothing restarts");
    jp.pose_command({rammp::BasePose::FORWARD, 0, 8});
    pr.tick();
    check(pr.status().active, "a new press: runs again");
    jp.drive_command({DriveRequest::DISABLE, rammp::DriveProfile::NORMAL, false});
    bs = jp.base_status();
    check(bs.move == rammp::BaseMoveState::STOPPED && bs.reason == "DISABLE", "DISABLE stops it (" + bs.reason + ")");
    jp.pose_command({rammp::BasePose::FORWARD, 0, 9});
    pr.tick();
    jp.drive_command({DriveRequest::ENABLE, rammp::DriveProfile::NORMAL, false});
    check(!pr.status().active && pr.status().reason == "drive requested", "ENABLE stops it too");
    jp.pose_command({rammp::BasePose::HOLONOMIC, 0, 10});
    pr.tick();
    jp.pose_command({rammp::BasePose::NONE, 0, 10});
    check(!pr.status().active, "NONE stops it");
    jp.pose_command({rammp::BasePose::FORWARD, 0, 11});
    pr.tick();
    std::this_thread::sleep_for(std::chrono::milliseconds(650));
    pr.tick();
    check(!pr.status().active && pr.status().reason.find("released") != std::string::npos, "no resend for 600 ms (PoseRunner::kKeepAlive): stopped");
    check(jp.base_status().seq != jp.base_status().seq, "BaseStatus seq counts");
    // heights on the wire: HOME = HEIGHT 3, out of range ignored, allowed bits as the runner's
    check(!jp.pose_command({rammp::BasePose::HEIGHT, 12, 12}).empty(), "HEIGHT 12 in ignored (3 .. 9)");
    bs = jp.base_status();
    check(bs.allowed == (rammp::kBaseAllowHolonomic | rammp::kBaseAllowForward | rammp::base_allow_height(3)),
          "at HOLO: allowed HOLO, FWD, HOME on the wire");
    check(PoseRunner::allow_height(7) == rammp::base_allow_height(7) && PoseRunner::kAllowFwd == rammp::kBaseAllowForward,
          "allowed bits: the runner's and the spec's are the same");
    jp.pose_command({rammp::BasePose::HEIGHT, 6, 13});
    pr.tick();
    check(pr.status().move == PoseRunner::Move::Refused && pr.status().reason.find("HOME first") != std::string::npos,
          "HEIGHT 6 from HOLO: refused, HOME first (" + pr.status().reason + ")");
    jp.pose_command({rammp::BasePose::HOME, 0, 14});
    pr.tick();
    bs = jp.base_status();
    check(bs.target == rammp::BasePose::HOME && bs.target_height_in == 3 && bs.move == rammp::BaseMoveState::MOVING,
          "HOME from HOLO: MOVING to HOME (3 in)");
  }

  // ---- ProtoBOB (Rev K, base_message.hpp Rev C): the brakes and the seat moves ----
  {
    bool latched = true;
    DriveController db({.pose = [&] { return pose; },
                        .wheels = [&](const auto &sp) { last = sp; return std::string(); },
                        .lock_linkages = [](bool) {},
                        .allowed = [&] { return !latched; },
                        .max_wheel_rpm = 40.0});
    // a fake seat: moves start, report, finish when told
    bool seat_moving = false, swivel_moving = false;
    int stops = 0;
    std::optional<SeatRunner::Point> seat_at = SeatRunner::Point{0, 0};
    std::optional<float> swivel_at = 0.0f;
    std::string seat_refuses, zero_refuses;
    int zeros = 0, jogs = 0;
    float jogged = 0;
    SeatRunner seat({.blocked = nullptr,
                     .start_point = [&](SeatRunner::Point) { if (seat_refuses.empty()) seat_moving = true; return seat_refuses; },
                     .start_swivel = [&](float) { swivel_moving = true; return std::string(); },
                     .zero_swivel = [&] { ++zeros; return zero_refuses; },
                     .jog_swivel = [&](float d) { jogged += d; ++jogs; return std::string(); },
                     .stop = [&] { ++stops; seat_moving = swivel_moving = false; },
                     .point_moving = [&] { return seat_moving; },
                     .swivel_moving = [&] { return swivel_moving; },
                     .pose = [&] { return seat_at; },
                     .swivel = [&] { return swivel_at; },
                     .point_ok = [](SeatRunner::Point p) { return p.y < 300; }});
    JoystickLogic jb(db, nullptr, nullptr, &seat);
    seat.set_blocked([&] { return jb.seat_blocked(); });
    jb.set_ready(true);
    auto st = jb.status();
    check(st.system_state == rammp::MibSystemState::ERROR && st.status_text == "BRAKES ON" &&
              st.error_message.find("hold the stick forward") != std::string::npos,
          "brakes on: ERROR, BRAKES ON, how to release (" + st.status_text + " / " + st.error_message + ")");
    check(jb.base_status().brakes == rammp::BaseBrakes::ENGAGED, "BaseStatus.brakes ENGAGED");
    std::string line;
    check(jb.base_command({rammp::BaseAction::RELEASE_BRAKES, 1}, line) == JoystickLogic::BrakeAction::Release,
          "RELEASE_BRAKES: the link releases");
    check(jb.base_status().brakes == rammp::BaseBrakes::RELEASING && jb.status().status_text == "RELEASING",
          "while releasing: RELEASING");
    check(jb.base_command({rammp::BaseAction::RELEASE_BRAKES, 1}, line) == JoystickLogic::BrakeAction::None && line.empty(),
          "the same press again (3 sends): acted on once");
    latched = false;
    jb.release_done(true, "");
    st = jb.status();
    check(st.system_state == rammp::MibSystemState::IDLE && st.status_text.empty() &&
              jb.base_status().brakes == rammp::BaseBrakes::RELEASED,
          "released: IDLE, RELEASED");
    // a seat move: hold-to-run
    rammp::SeatMoveCommand c{};
    c.kind = rammp::SeatMoveKind::POINT;
    c.seq = 1;
    c.x_mm = 100;
    c.y_mm = 150;
    check(seat.command(c).find("moving") != std::string::npos && seat.moving() && seat_moving, "seat POINT: moving");
    check(seat.status().move == rammp::BaseMoveState::MOVING, "SeatMoveStatus MOVING");
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    seat.command(c); // held
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    seat.tick();
    check(seat.moving(), "held (resent): still moving");
    std::this_thread::sleep_for(std::chrono::milliseconds(350));
    seat.tick();
    check(!seat.moving() && seat.status().move == rammp::BaseMoveState::STOPPED && stops == 1,
          "no resend for 300 ms: stopped (" + seat.status().reason + ")");
    // a new press that finishes: REACHED with the seat at the target
    c.seq = 2;
    seat.command(c);
    std::this_thread::sleep_for(std::chrono::milliseconds(350));
    seat.command(c);
    seat_moving = false;
    seat_at = SeatRunner::Point{100, 149};
    std::this_thread::sleep_for(std::chrono::milliseconds(510)); // the pose is read every 500 ms
    seat.command(c);
    seat.tick();
    check(seat.status().move == rammp::BaseMoveState::REACHED && seat.status().progress_pct == 100, "seat there: REACHED");
    // outside the region, the seat's own refusal, swivel limit
    c.seq = 3;
    c.y_mm = 400;
    seat.command(c);
    check(seat.status().move == rammp::BaseMoveState::REFUSED && seat.status().reason.find("RANGE") != std::string::npos,
          "outside the region: REFUSED");
    c.seq = 4;
    c.y_mm = 100;
    seat_refuses = "Unreachable";
    seat.command(c);
    check(seat.status().move == rammp::BaseMoveState::REFUSED && seat.status().reason == "Unreachable",
          "the seat's own refusal passed on");
    seat_refuses.clear();
    rammp::SeatMoveCommand sw{};
    sw.kind = rammp::SeatMoveKind::SWIVEL;
    sw.seq = 5;
    sw.swivel_ddeg = 950;
    seat.command(sw);
    check(seat.status().move == rammp::BaseMoveState::REFUSED, "swivel past 90 deg: REFUSED");
    sw.seq = 6;
    sw.swivel_ddeg = 300;
    seat.command(sw);
    check(seat.moving() && swivel_moving, "swivel 30 deg L: moving");
    // STOP stops now
    rammp::SeatMoveCommand stop{};
    stop.kind = rammp::SeatMoveKind::STOP;
    check(!seat.command(stop).empty() && !seat.moving() && !swivel_moving, "STOP: stopped now");
    // Rev D one shots: the swivel jogged and zeroed from the joystick (no zero needed for the jog)
    rammp::SeatMoveCommand shot{};
    shot.kind = rammp::SeatMoveKind::SWIVEL_JOG;
    shot.seq = 20;
    shot.swivel_ddeg = 10;
    seat.command(shot);
    seat.command(shot); // the HMI's repeats of the same press
    seat.command(shot);
    check(jogs == 1 && std::fabs(jogged - 1.0f) < 1e-6 && seat.status().move == rammp::BaseMoveState::IDLE && !seat.moving(),
          "SWIVEL_JOG +1 deg: done once for three sends of one press");
    shot.seq = 21;
    shot.swivel_ddeg = -10;
    seat.command(shot);
    check(jogs == 2 && std::fabs(jogged) < 1e-6, "a new press jogs again (1 deg right)");
    shot.seq = 22;
    shot.swivel_ddeg = 50;
    seat.command(shot);
    check(jogs == 2 && seat.status().move == rammp::BaseMoveState::REFUSED, "a jog above 2 deg: REFUSED (" + seat.status().reason + ")");
    shot.kind = rammp::SeatMoveKind::SWIVEL_ZERO;
    shot.seq = 23;
    shot.swivel_ddeg = 0;
    seat.command(shot);
    seat.command(shot);
    check(zeros == 1 && seat.status().move == rammp::BaseMoveState::IDLE, "SWIVEL_ZERO: set once");
    zero_refuses = "Refused";
    shot.seq = 24;
    seat.command(shot);
    check(zeros == 2 && seat.status().move == rammp::BaseMoveState::REFUSED && seat.status().reason == "Refused", "the swivel's own refusal of a zero is passed on");
    zero_refuses.clear();
    sw.seq = 26;
    seat.command(sw);
    shot.seq = 27;
    check(seat.moving() && seat.command(shot).find("ignored") != std::string::npos && zeros == 2 && seat.moving(), "a one shot during a running move: ignored, the move goes on");
    seat.command(stop);
    // driving (Rev L): a seat move starts while driving, ENABLE does not stop one, DISABLE does
    set_pose(holo);
    jb.drive_command({DriveRequest::ENABLE, rammp::DriveProfile::NORMAL, false});
    check(jb.status().system_state == rammp::MibSystemState::ENABLED, "ENABLE with the brakes off: driving");
    sw.seq = 7;
    seat.command(sw);
    check(seat.moving() && seat.status().move == rammp::BaseMoveState::MOVING, "seat move while driving: moving (Rev L)");
    jb.drive_command({DriveRequest::DISABLE, rammp::DriveProfile::NORMAL, false});
    check(!seat.moving() && seat.status().reason == "DISABLE", "DISABLE stops the seat move");
    sw.seq = 8;
    seat.command(sw);
    check(seat.moving(), "after DISABLE: the seat moves again");
    jb.drive_command({DriveRequest::ENABLE, rammp::DriveProfile::NORMAL, false});
    check(seat.moving() && jb.status().system_state == rammp::MibSystemState::ENABLED,
          "ENABLE while the seat moves: driving, the seat keeps going (Rev L)");
    jb.drive_command({DriveRequest::AUTONOMOUS, rammp::DriveProfile::NORMAL, false});
    check(!seat.moving() && seat.status().reason == "DRIVE REQUESTED", "any other request stops the seat move");
    // ENGAGE_BRAKES: the link stops everything; the logic ends driving
    check(jb.base_command({rammp::BaseAction::ENGAGE_BRAKES, 2}, line) == JoystickLogic::BrakeAction::Engage,
          "ENGAGE_BRAKES: the link engages");
    latched = true;
    jb.engaged();
    st = jb.status();
    check(st.system_state == rammp::MibSystemState::ERROR && st.status_text == "BRAKES ON" &&
              jb.base_status().brakes == rammp::BaseBrakes::ENGAGED,
          "engaged: ERROR, BRAKES ON, ENGAGED");
    sw.seq = 9;
    seat.command(sw);
    check(seat.status().reason == "BRAKES ON", "seat move with the brakes on: REFUSED BRAKES ON");
    {
      rammp::SeatMoveCommand z{};
      z.kind = rammp::SeatMoveKind::SWIVEL_ZERO;
      z.seq = 90;
      const int before = zeros;
      seat.command(z);
      check(zeros == before && seat.status().move == rammp::BaseMoveState::REFUSED && seat.status().reason == "BRAKES ON",
            "a swivel zero with the brakes on: REFUSED BRAKES ON");
    }
    // a release that fails: the reason, the brakes stay on
    check(jb.base_command({rammp::BaseAction::RELEASE_BRAKES, 3}, line) == JoystickLogic::BrakeAction::Release, "release again");
    jb.release_done(false, "drive 108 did not switch on");
    st = jb.status();
    check(st.system_state == rammp::MibSystemState::ERROR && st.error_message.find("108") != std::string::npos &&
              jb.base_status().brakes == rammp::BaseBrakes::ENGAGED,
          "failed release: ERROR with the reason (" + st.error_message + ")");
  }

  if (failures == 0) std::printf("joystick_host_test: all checks passed\n");
  return failures ? 1 : 0;
}

#pragma once
// The joystick HMI (pace-hmi-fw on the Tab5) over Ethernet / RTPS, with the shared rammp-rtps
// messages: PEAR's link (pear/main/rtps_link.*) cut down to driving (Rev J).
//
// - XYTwist (x + = right, y + = forward, twist + = clockwise, -1..1, deadzoned on the HMI) goes to
//   the DriveController as a joystick command, ONLY after the HMI enabled driving (it streams the
//   stick all the time) and only once the stick came back to centre after that ENABLE (no lurch).
//   The controller's own timeouts hold zero after 0.5 s and stop after 2 s without one.
// - DriveCommand ENABLE: the profile (LOW / NORMAL / HIGH = 50 / 75 / 100 % of the caps), then the
//   drive mode of the pose the robot is in (holonomic or forward drive; refused otherwise, the
//   reason shown in MibStatus). DISABLE: stop (zero held, not powered off). AUTONOMOUS, SHARED
//   and push_assist: refused (and anything running stopped); this base drives from the stick only.
// - MibStatus every 500 ms (the HMI declares the link lost after 2 s without it): INITIALIZING
//   until the CAN bus is up, ENABLED while the joystick drives, ERROR only while the brakes are
//   latched (the HMI asks nothing while ERROR), IDLE otherwise. A refused ENABLE or a stop is
//   IDLE with the reason in error_message for 10 s (the HMI shows it as "not granted" /
//   "driving stopped" and may ask again). current_seat_state stays zero.
// - Spec: rammp-rtps main as pace-hmi-fw main pins it (eee8b44, ROS 2 wire names:
//   rt/rammp/joystick/xy_twist, rt/rammp/drive_command, rt/rammp/mib/status), from this
//   project's own submodule external/rammp-rtps-main. prototype-fw's external/rammp-rtps stays
//   on the PEAR branch for PEAR. Flash the HMI from pace-hmi-fw at the same rammp-rtps commit.
// - SeatCommand and Diagnostics are not used here (linkages: the web console).
// - Preset poses (2026-12-02, base_message.hpp): BasePoseCommand (hold-to-run, resent <= 100 ms while
//   held) goes to the PoseRunner; BaseStatus every 200 ms. A stick deflection, a DriveCommand
//   (DISABLE or any other) or silence stops a pose move. Planning runs in the runner's own task.
// - ProtoBOB (Rev K, 2026-12-03, base_message.hpp Rev C): BaseCommand RELEASE_BRAKES runs
//   Config::release_brakes on this link's own task (it blocks while every drive switches on);
//   ENGAGE_BRAKES stops the pose, the seat and the drive, then runs Config::engage_brakes, on the
//   RTPS task (no queueing behind anything). BaseStatus.brakes says ENGAGED / RELEASING /
//   RELEASED; MibStatus reads "BRAKES ON" while they are on. With a SeatRunner (the chair build):
//   SeatMoveCommand (hold-to-run) goes to it, SeatMoveStatus every 200 ms; without one neither
//   endpoint exists (the HMI says it hears nothing from the seat).
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>

#include "base_component.hpp"
#include "rtps_participant.hpp"
#include "rtps_pubsub.hpp"
#include "task.hpp"
#include "timer.hpp"

#include "messages.hpp"

#include "joystick_logic.hpp"

namespace base {

class JoystickLink : public espp::BaseComponent {
public:
  struct Config {
    DriveController &drive;
    PoseRunner *pose{nullptr}; ///< preset poses from the HMI; null = none
    /// run when the HMI's DISABLE ends joystick driving (the chair build stops the seat)
    std::function<void()> on_disable{nullptr};
    /// The seat moves (chair build): null = no seat endpoints.
    SeatRunner *seat{nullptr};
    /// RELEASE_BRAKES: every drive on, holding (blocking). false + why on failure (the brakes
    /// stay on). Null: refused.
    std::function<bool(std::string &why)> release_brakes{nullptr};
    /// ENGAGE_BRAKES, after the link stopped the pose, the seat and the drive: latch the brakes.
    std::function<void()> engage_brakes{nullptr};
    std::chrono::milliseconds publish_period{500};
    std::chrono::milliseconds base_status_period{200}; ///< BaseStatus (base_message.hpp)
    espp::Logger::Verbosity log_level{espp::Logger::Verbosity::INFO};
  };
  explicit JoystickLink(const Config &config);
  ~JoystickLink();
  JoystickLink(const JoystickLink &) = delete;
  JoystickLink &operator=(const JoystickLink &) = delete;

  /// Start the participant on the interface with that IPv4 address. true on success.
  bool start(const std::string &interface_address);
  void set_ready(bool ready) { logic_.set_ready(ready); }
  /// 0 no link, 1 HMI heard (within 2 s), 2 HMI driving on the stick.
  uint8_t state() const { return logic_.state(); }
  bool started() const { return participant_ != nullptr; }
  /// The running participant (after start()), for other subscribers on the same link
  /// (the chair build's seat joystick topics). Null before start().
  espp::RtpsParticipant *participant() { return participant_.get(); }

private:
  bool publish_step();
  void teardown();
  void base_command(const rammp::BaseCommand &m);

  Config config_;
  JoystickLogic logic_;
  std::unique_ptr<espp::RtpsParticipant> participant_;
  std::unique_ptr<espp::Publisher<rammp::MibStatus>> status_pub_;
  std::unique_ptr<espp::Subscriber<rammp::XYTwist>> twist_sub_;
  std::unique_ptr<espp::Subscriber<rammp::DriveCommand>> drive_sub_;
  std::unique_ptr<espp::Publisher<rammp::BaseStatus>> base_pub_;
  std::unique_ptr<espp::Subscriber<rammp::BasePoseCommand>> pose_sub_;
  std::unique_ptr<espp::Timer> publish_timer_;
  std::unique_ptr<espp::Timer> base_timer_;
  // ProtoBOB (Rev K)
  std::unique_ptr<espp::Subscriber<rammp::BaseCommand>> brake_sub_;
  std::unique_ptr<espp::Subscriber<rammp::SeatMoveCommand>> seat_sub_;
  std::unique_ptr<espp::Publisher<rammp::SeatMoveStatus>> seat_pub_;
  std::unique_ptr<espp::Timer> seat_timer_;  ///< SeatRunner::tick, 100 ms
  std::unique_ptr<espp::Task> brake_task_;   ///< runs a RELEASE_BRAKES
  std::mutex brake_mutex_;
  std::condition_variable brake_cv_;
  bool release_wanted_{false};
  std::atomic<uint32_t> heard_brake_{0}, heard_seat_{0};
  // link check (Rev E): what arrives from the HMI, per topic, logged every kHeardLogEvery
  std::atomic<uint32_t> heard_twist_{0}, heard_drive_{0}, heard_pose_{0};
  std::atomic<bool> first_twist_{true}, first_pose_{true};
  uint32_t publish_count_{0};
  static constexpr uint32_t kHeardLogEvery = 20; ///< MibStatus periods (10 s)
};

} // namespace base

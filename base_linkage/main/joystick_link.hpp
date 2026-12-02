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
//   reason shown in MibStatus). DISABLE: stop (zero held, not powered off).
// - MibStatus every 500 ms (the HMI declares the link lost after 2 s without it): INITIALIZING
//   until the CAN bus is up, ENABLED while the joystick drives, IDLE otherwise, ERROR with the
//   reason when an ENABLE was refused or driving stopped. seatState stays zero. Sent in
//   the pre-PEAR layout (base::wire::MibStatusV0, joystick_logic.hpp): the HMIs in use do not
//   have the PEAR fields the submodule's MibStatus carries. Topic names: the submodule's
//   (rammp/joystick/..., rammp/mib/status), not pace-hmi-fw main's ROS 2 names (rt/...).
// - SeatCommand and Diagnostics are not used here (linkages: the web console).
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include "base_component.hpp"
#include "rtps_participant.hpp"
#include "rtps_pubsub.hpp"
#include "timer.hpp"

#include "messages.hpp"

#include "joystick_logic.hpp"

namespace base {

class JoystickLink : public espp::BaseComponent {
public:
  struct Config {
    DriveController &drive;
    std::chrono::milliseconds publish_period{500};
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

private:
  bool publish_step();
  void teardown();

  Config config_;
  JoystickLogic logic_;
  std::unique_ptr<espp::RtpsParticipant> participant_;
  std::unique_ptr<espp::Publisher<wire::MibStatusV0>> status_pub_;
  std::unique_ptr<espp::Subscriber<rammp::XYTwist>> twist_sub_;
  std::unique_ptr<espp::Subscriber<rammp::DriveCommand>> drive_sub_;
  std::unique_ptr<espp::Timer> publish_timer_;
};

} // namespace base

#pragma once

// The STEM seat as one unit: the six Eyou seat motors (three reversed pairs), the
// seat-level controller, the seat swivel (MyActuator), the joystick jog, the
// CANopen heartbeat the seat drives watch, the motion task, the RTPS joystick
// subscribers and the seat CLI.
//
// Used by two apps, so the seat code exists once:
//   - STEM_V3 (the seat on its own board): main.cpp adds USB / OTA / core dump /
//     Ethernet (BSP) around it.
//   - base_linkage (the whole chair on one board, one CAN bus): its main.cpp adds
//     this next to the base linkages and hub wheels, with the seat CLI as the
//     "seat" sub-menu and module 7 next to module 8 on the same USB link.
//
// Order of use (CAN receivers must be registered before the bus starts):
//   StemSeat seat({...});        // constructs the motors: registers their receivers
//   seat.start_bus();            // registers the swivel's receivers, starts the shared bus
//   seat.boot();                 // torque limit, brakes engaged, zeros loaded, swivel probed
//   seat.start_tasks();          // heartbeat + motion task
//   seat.attach_rtps(participant); // once the network is up (optional)

#include <array>
#include <atomic>
#include <functional>
#include <memory>
#include <string>

#include "can_bus.hpp"
#include "cli.hpp"
#include "eyou_motor.hpp"
#include "logger.hpp"
#include "motor_actuator.hpp"
#include "paired_eyou_actuator.hpp"
#include "rtps_participant.hpp"
#include "rtps_pubsub.hpp"
#include "seat_joystick.hpp"
#include "seat_swivel.hpp"
#include "stem_controller.hpp"
#include "task.hpp"

#include "messages.hpp"

namespace stem {

// Seat swivel: the MyActuator RMD X6-40 on CAN id 6, a 12-tooth pinion in the
// 100-tooth ring gear under the seat (8.33 actuator deg per seat deg).
// Id 7 is wanted for clarity (the base's middle-left hub wheel is CANopen node 6;
// the frames never collide: MyActuator 0x146/0x246 vs CANopen 0x86..0x706 + 6), but
// this V2 driver ignored the 0x79 id change (2026-12-03), so it stays on 6 until its
// id is set with MyActuator's PC tool; then change kSeatSwivelMotorId to 7.
// swivel_set_id can move a V3 driver between the two ids (the build listens on both).
inline constexpr uint8_t kSeatSwivelMotorId = 6;
inline constexpr uint8_t kSeatSwivelPreviousMotorId = 7; // the other id swivel_set_id may use

// Joystick topics: local names (not in the spec), carrying rammp::XYTwist, whose layout
// is the same in rammp-rtps main and the PEAR branch. Only the wire names differ:
// main (the chair build, base_linkage) uses ROS 2 names ("rt/..." topics, the ROS type
// name); the PEAR branch (STEM_V3 alone) its own. The HMI must publish these exactly.
#if defined(RAMMP_ROS_TYPE_XY_TWIST) // rammp-rtps main
inline constexpr const char *kSeatXyTwistTopic = "rt/rammp/joystick/seat/xy_twist";
inline constexpr const char *kSwivelXyTwistTopic = "rt/rammp/joystick/swivel/xy_twist";
inline constexpr const char *kXyTwistTypeName = RAMMP_ROS_TYPE_XY_TWIST;
#else // the PEAR branch
inline constexpr const char *kSeatXyTwistTopic = "rammp/joystick/seat/xy_twist";
inline constexpr const char *kSwivelXyTwistTopic = "rammp/joystick/swivel/xy_twist";
inline constexpr const char *kXyTwistTypeName = RAMMP_TYPE_XY_TWIST;
#endif

class StemSeat {
public:
  struct Config {
    CanBus &can_bus;
    /// Torque ceiling the console / CLI may set, and the boot value (per-thousand of rated).
    uint16_t max_torque_permille;
    uint16_t boot_torque_permille;
    /// Called after every seat STOP (console, CLI, joystick ...), after the seat and the
    /// swivel were told to stop. The chair build stops the base from here.
    std::function<void()> on_stop{nullptr};
    espp::Logger::Verbosity log_level{espp::Logger::Verbosity::INFO};
  };

  /// Constructs the six motors on the bus: before the bus is started.
  explicit StemSeat(const Config &config);
  ~StemSeat();
  StemSeat(const StemSeat &) = delete;
  StemSeat &operator=(const StemSeat &) = delete;

  /// Registers the swivel's receivers and starts the shared CAN bus (1 Mbit/s).
  /// Whoever else is on the bus must have registered its receivers first and must
  /// not start the bus itself. false: the bus did not start.
  bool start_bus(uint32_t bitrate = 1'000'000);
  bool can_ok() const { return can_ok_; }

  /// Drives prepared but OFF (brakes engaged), boot torque limit, heartbeat consumers,
  /// saved zeros loaded, swivel probed. Nothing moves.
  void boot();
  /// The CANopen heartbeat the seat drives watch, and the 10 Hz motion task.
  void start_tasks();
  /// Seat / swivel joystick subscribers on an RTPS participant that is already running.
  void attach_rtps(espp::RtpsParticipant &participant);

  /// The seat CLI (every STEM command), as a menu called `name`.
  std::unique_ptr<cli::Menu> make_cli_menu(const std::string &name);

  // Valid after start_bus() (built once the bus state is known, as the controller reads
  // the motors at construction).
  StemController &controller() { return *controller_; }
  SeatSwivel &swivel() { return *swivel_; }
  SeatJoystick &joystick() { return *seat_joy_; }

  /// STOP: the linkage, the swivel, then Config::on_stop. Before start_bus(): false.
  bool stop() { return controller_ ? controller_->stop() : false; }

private:
  void handle_seat_xy_twist(const rammp::XYTwist &sample);
  void handle_swivel_xy_twist(const rammp::XYTwist &sample);

  Config config_;
  espp::Logger logger_;
  std::array<EyouMotor, kMotorCount> actuators_;
  MotorCanBus swivel_can_bus_;
  bool can_ok_{false};
  PairedEyouActuator m2_seat_pair_;
  PairedEyouActuator m1_seat_pair_;
  PairedEyouActuator m3_seat_pair_;
  EyouMotor::ProfilePositionConfig profile_;
  std::unique_ptr<StemController> controller_;
  std::unique_ptr<SeatSwivel> swivel_;
  std::unique_ptr<SeatJoystick> seat_joy_;
  std::atomic<bool> heartbeat_enabled_{true}; // CLI `heartbeat 0` pauses it (watchdog test)
  std::unique_ptr<espp::Task> heartbeat_task_;
  std::unique_ptr<espp::Task> motion_task_;
  std::unique_ptr<espp::Subscriber<rammp::XYTwist>> seat_xy_twist_subscriber_;
  std::unique_ptr<espp::Subscriber<rammp::XYTwist>> swivel_xy_twist_subscriber_;
};

} // namespace stem

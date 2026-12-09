/**
 * @file base_message.hpp
 * @brief RAMMP joystick <-> MIB: send the Lift Drive base to a preset pose (HOLO / FWD, which
 * also picks its drive mode), to HOME or to a ride height, and the base's answer.
 *
 * LOCAL COPY (2026-12-02): the draft from Jon's rammp-rtps branch feat/base-pose-command
 * (ff3836b, not on rammp-rtps main). pace-hmi-fw main/ and prototype-fw base_linkage/main
 * hold the same copy; the two must stay identical until it moves into rammp-rtps and both
 * copies are deleted.
 * Rev B (2026-12-02, later): HOME = 3 in, HEIGHT + height_in, BaseStatus height_in / allowed /
 * target_height_in. The rammp-rtps branch file must be updated to match.
 * Rev C (2026-12-03, ProtoBOB test screen): BaseCommand (release / engage the brakes),
 * BaseStatus.brakes (appended: old readers ignore it), SeatMoveCommand / SeatMoveStatus (the
 * seat to a point of its 2D map, the swivel to an angle; hold-to-run). New topics only: the Rev B
 * ones are unchanged.
 * Rev D (2026-12-08): SeatMoveKind SWIVEL_ZERO and SWIVEL_JOG (appended), so the swivel can be
 * zeroed from the joystick after a power-on. No layout change.
 *
 * - C++20. Each struct IS the wire layout: XCDR1, fields in declaration order. Enums are
 *   scoped with a fixed width; new values are appended so old ones keep their numbers.
 * - The joystick asks, the MIB decides (as joystick_message.hpp). The MIB plans the
 *   move (joint order, the middle-wheel ramp, limit checks) and owns every refusal.
 * - The drive mode follows the pose: at HOLONOMIC the MIB drives holonomic, at FORWARD
 *   it drives forward, anywhere else it refuses DriveRequest::ENABLE with the reason.
 *   So there is no "set drive mode" command: a mode button sends the matching pose.
 * - Heights: all six wheels on the ground, chassis level, the plate underside `height_in` whole
 *   inches off the floor. HOME is 3 in. HOLO / FWD <-> HOME only; HOME <-> any height; height
 *   <-> height. A height never goes straight to a driving pose, nor the other way: the MIB says
 *   in BaseStatus.allowed which buttons can start a move from where it is, and the joystick greys
 *   out the rest.
 *
 * Hold-to-run, like MotorJog:
 *   - The joystick resends BasePoseCommand at least every 100 ms while the button is
 *     held. The MIB stops the linkages 300 ms after the last one, so a released button
 *     or a lost link stops the move. pose NONE stops now.
 *   - The MIB starts a move only while MibStatus.system_state is IDLE and the e-stop is
 *     clear. A drive ENABLE, any stick deflection, a DriveCommand DISABLE or an e-stop
 *     during a move stops it (STOPPED, with the reason).
 *   - A stopped move leaves the base between poses. Holding the same button again plans
 *     from where the base is and continues; it never assumes the start pose.
 *
 * Example (espp, `rtps` a started espp::RtpsParticipant): the MIB taking pose requests
 *
 *   espp::Subscriber<rammp::BasePoseCommand> pose_sub(
 *       rtps, {.topic = rammp::kJoystickBasePoseCommand.name,
 *              .type_name = rammp::kJoystickBasePoseCommand.type,
 *              .on_message = [](const rammp::BasePoseCommand &c) { pose_request(c.pose); }});
 */

#ifndef RAMMP_RTPS_BASE_MESSAGE_HPP
#define RAMMP_RTPS_BASE_MESSAGE_HPP

#include <cstdint>
#include <string>

#include "messages/topic.hpp"

/* joystick -> MIB */
#define RAMMP_TOPIC_JOYSTICK_BASE_POSE_COMMAND "rammp/joystick/base_pose_command"
#define RAMMP_TYPE_BASE_POSE_COMMAND "rammp/msg/BasePoseCommand"
/* MIB -> joystick */
#define RAMMP_TOPIC_MIB_BASE_STATUS "rammp/mib/base_status"
#define RAMMP_TYPE_BASE_STATUS "rammp/msg/BaseStatus"
/* Rev C, joystick -> MIB */
#define RAMMP_TOPIC_JOYSTICK_BASE_COMMAND "rammp/joystick/base_command"
#define RAMMP_TYPE_BASE_COMMAND "rammp/msg/BaseCommand"
#define RAMMP_TOPIC_JOYSTICK_SEAT_MOVE_COMMAND "rammp/joystick/seat_move_command"
#define RAMMP_TYPE_SEAT_MOVE_COMMAND "rammp/msg/SeatMoveCommand"
/* Rev C, MIB -> joystick */
#define RAMMP_TOPIC_MIB_SEAT_MOVE_STATUS "rammp/mib/seat_move_status"
#define RAMMP_TYPE_SEAT_MOVE_STATUS "rammp/msg/SeatMoveStatus"

namespace rammp {

struct BasePoseCommand;
struct BaseStatus;
struct BaseCommand;
struct SeatMoveCommand;
struct SeatMoveStatus;

inline constexpr Topic<BasePoseCommand> kJoystickBasePoseCommand{
    RAMMP_TOPIC_JOYSTICK_BASE_POSE_COMMAND, RAMMP_TYPE_BASE_POSE_COMMAND};
inline constexpr Topic<BaseStatus> kMibBaseStatus{RAMMP_TOPIC_MIB_BASE_STATUS,
                                                  RAMMP_TYPE_BASE_STATUS};
inline constexpr Topic<BaseCommand> kJoystickBaseCommand{RAMMP_TOPIC_JOYSTICK_BASE_COMMAND,
                                                         RAMMP_TYPE_BASE_COMMAND};
inline constexpr Topic<SeatMoveCommand> kJoystickSeatMoveCommand{
    RAMMP_TOPIC_JOYSTICK_SEAT_MOVE_COMMAND, RAMMP_TYPE_SEAT_MOVE_COMMAND};
inline constexpr Topic<SeatMoveStatus> kMibSeatMoveStatus{RAMMP_TOPIC_MIB_SEAT_MOVE_STATUS,
                                                          RAMMP_TYPE_SEAT_MOVE_STATUS};

/** A preset pose of the base's six wheel linkages. */
enum class BasePose : uint8_t {
  NONE = 0,      /**< command: stop now. status: at no preset (between poses, or unknown) */
  HOLONOMIC = 1, /**< four corner omnis down, X layout: holonomic drive ("HOLO") */
  FORWARD = 2,   /**< middles down, front corners up: forward drive ("FWD") */
  HOME = 3,      /**< all six wheels down, level, plate 3 in off the floor (height_in 3) */
  HEIGHT = 4,    /**< all six wheels down, level, plate `height_in` inches off the floor */
};

/** BaseStatus.allowed bits: the buttons that can start a move from where the base is. */
inline constexpr uint16_t kBaseAllowHolonomic = 1u << 0;
inline constexpr uint16_t kBaseAllowForward = 1u << 1;
/** Height `in` inches (3 = HOME .. 9): bit in - 1. */
inline constexpr uint16_t base_allow_height(uint8_t in) { return static_cast<uint16_t>(1u << (in - 1)); }

/** The drive mode the pose allows: what an ENABLE would drive with right now. */
enum class BaseDriveMode : uint8_t {
  NONE = 0,      /**< no mode allowed here: ENABLE is refused */
  HOLONOMIC = 1, /**< 4 omnis */
  FORWARD = 2,   /**< middles differential, rear omnis free */
};

/** Where a pose request stands. */
enum class BaseMoveState : uint8_t {
  IDLE = 0,    /**< no move asked for */
  MOVING = 1,  /**< moving to `target` */
  REACHED = 2, /**< at `target`; stays until the next request or a drive */
  REFUSED = 3, /**< not started; `reason` says why */
  STOPPED = 4, /**< started, then stopped short of `target`; `reason` says why */
};

/** Rev C: the brakes (BaseStatus.brakes). */
enum class BaseBrakes : uint8_t {
  UNKNOWN = 0,   /**< not reported (a Rev B base) */
  ENGAGED = 1,   /**< latched on: nothing moves; boot, ENGAGE_BRAKES, or a failed release */
  RELEASING = 2, /**< RELEASE_BRAKES under way (every drive switching on) */
  RELEASED = 3,  /**< every drive on, holding: poses, seat moves and drive ENABLE can start */
};

/** Rev C: BaseCommand.action. */
enum class BaseAction : uint8_t {
  NONE = 0,
  RELEASE_BRAKES = 1, /**< switch every drive on, holding where it is (base, and the seat on a
                           chair build). Refused (stays ENGAGED, MibStatus.error_message says why)
                           while the MIB is not ready or the e-stop is set. */
  ENGAGE_BRAKES = 2,  /**< STOP everything (drive, pose, seat, swivel), end joystick driving as a
                           DISABLE does, then latch every brake. Always taken. */
};

/** Rev C: a one-shot request, not hold-to-run. The MIB acts once per new `seq`; the joystick
    sends each press 3 times, 100 ms apart, with the same seq (best-effort link). ENGAGE_BRAKES
    is the ProtoBOB screen's DISABLE / BRAKE and the stick's top button. 2 bytes on the wire. */
struct BaseCommand {
  BaseAction action;
  uint8_t seq; /**< +1 per press */
};

/** Rev C: SeatMoveCommand.kind. */
enum class SeatMoveKind : uint8_t {
  STOP = 0,   /**< stop the seat and the swivel now */
  POINT = 1,  /**< the seat (five-bar) to (x_mm, y_mm); the seat stays level */
  SWIVEL = 2, /**< the swivel to swivel_ddeg */
  /** Rev D. One shot per seq (resends of the same seq are ignored), not hold-to-run: */
  SWIVEL_ZERO = 3, /**< the swivel's zero = where the seat faces now (it must stand still) */
  SWIVEL_JOG = 4,  /**< the swivel by swivel_ddeg from where it is, at most +-20 (2 deg); needs no
                        zero, so it can bring an unzeroed seat to straight ahead */
};

/** Rev C: the seat to a point of its 2D map, or the swivel to an angle. Hold-to-run, exactly as
    BasePoseCommand (resend at least every 100 ms while GO is held; the MIB stops 300 ms after the
    last one; STOP stops now; a new seq per press). Started only while the brakes are RELEASED and
    MibStatus is IDLE (not driving). The seat frame is the STEM console's: mm from the seat's
    CAD home (plate (66, 360) in the plate frame), +x forward, +y up. The MIB checks the point
    against the seat's operable region and refuses one outside it. 8 bytes on the wire. */
struct SeatMoveCommand {
  SeatMoveKind kind;
  uint8_t seq;         /**< +1 per press (not per resend) */
  int16_t x_mm;        /**< POINT: forward of CAD home */
  int16_t y_mm;        /**< POINT: above CAD home */
  int16_t swivel_ddeg; /**< SWIVEL: tenths of a degree, + = seat turned LEFT (CCW from above),
                            -900 .. 900 */
};

/** Rev C: SeatMoveStatus.flags */
inline constexpr uint8_t kSeatPoseValid = 1u << 0;   /**< x_mm / y_mm are the seat's (IK solved) */
inline constexpr uint8_t kSwivelValid = 1u << 1;     /**< swivel_ddeg is the swivel's (zeroed) */
inline constexpr uint8_t kSeatPresent = 1u << 2;     /**< a seat is built in and answering */

/** Rev C: where the seat and the swivel are and the state of the last SeatMoveCommand. Sent on
    change and every 200 ms, best-effort, as BaseStatus. */
struct SeatMoveStatus {
  uint8_t flags{0};                           /**< kSeat* / kSwivelValid bits */
  SeatMoveKind kind{SeatMoveKind::STOP};      /**< the last request's kind (POINT / SWIVEL) */
  BaseMoveState move{BaseMoveState::IDLE};    /**< the last request's state (same meanings) */
  uint8_t progress_pct{0};                    /**< 0..100 of the current move */
  int16_t x_mm{0};                            /**< the seat now (kSeatPoseValid) */
  int16_t y_mm{0};
  int16_t swivel_ddeg{0};                     /**< the swivel now (kSwivelValid) */
  int16_t target_x_mm{0};                     /**< the last POINT */
  int16_t target_y_mm{0};
  int16_t target_swivel_ddeg{0};              /**< the last SWIVEL */
  uint8_t seq{0};                             /**< +1 per message, wraps */
  std::string reason{};                       /**< why REFUSED or STOPPED; "" otherwise */
};

/** Ask the MIB to move the base to `pose`. Hold-to-run (see the file comment).
    3 bytes on the wire. */
struct BasePoseCommand {
  BasePose pose;     /**< where to go; NONE = stop now */
  uint8_t height_in; /**< HEIGHT only: 3 (= HOME) .. 9 whole inches; ignored otherwise */
  uint8_t seq;       /**< +1 per press (not per resend), so the MIB can tell a new press */
};

/** The base's pose and the state of the last request. Sent on change and every 200 ms,
    best-effort. The joystick shows a move only from this message, never from its own
    button state. */
struct BaseStatus {
  BasePose pose{BasePose::NONE};               /**< where the base is (HOME / HEIGHT with height_in);
                                                    NONE = between */
  BaseDriveMode drive_mode{BaseDriveMode::NONE}; /**< what ENABLE would drive with here */
  BaseMoveState move{BaseMoveState::IDLE};     /**< the last request's state */
  BasePose target{BasePose::NONE};             /**< the last request's pose */
  uint8_t target_height_in{0};                 /**< ... and its height (HOME / HEIGHT), else 0 */
  uint8_t progress_pct{0};                     /**< 0..100 of the current move; 100 at REACHED */
  uint8_t height_in{0};                        /**< level: the plate's height, whole inches; 0 = not level */
  uint16_t allowed{0};                         /**< kBaseAllow* / base_allow_height bits */
  uint8_t seq{0};                              /**< +1 per message, wraps */
  std::string reason{};                        /**< why REFUSED or STOPPED; "" otherwise.
                                                    Short, shown as is: "DRIVE IS ON" */
  BaseBrakes brakes{BaseBrakes::UNKNOWN};      /**< Rev C (appended) */
};

} // namespace rammp

#endif /* RAMMP_RTPS_BASE_MESSAGE_HPP */

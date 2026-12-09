#pragma once
// Runs a pose request from the joystick HMI (2026-12-02): HOLO, FWD, HOME (3 in) and the heights
// 4 .. 9 in, hold-to-run, executed stage by stage on BaseController.
//
// Where the base can go from where it is (allowed(); the HMI greys the rest out):
//   at HOLO               -> FWD, HOME
//   at FWD                -> HOLO, HOME
//   at HOME (level, 3 in) -> HOLO, FWD, any height
//   at a height (level)   -> HOME, any other height
//   between (a move stopped part way) -> HOLO, FWD
// Routes:
//   HOLO <-> FWD, HOLO <-> HOME: plans worked out once at boot (precompute(), ~1 min on the board:
//     each side check is ~15 ms there) from the exact presets. FWD -> HOME = FWD -> HOLO (front
//     omnis down first, then the middles lift and centre) + HOLO -> HOME (middles straight down);
//     HOME -> FWD = HOME -> HOLO + HOLO -> FWD. Never a grounded middle wheel sliding fore/aft.
//     Used only when the base is within kArriveDeg of the route's start on every linkage
//     (Jon's option B, 2026-12-02): the stage lines were checked when the route was stored, so
//     they are NOT re-checked before each stage (that re-check alone takes ~14 s on the board).
//     What still guards every stage: BaseController::move_group checks each side's end pose,
//     and the watchdog checks the live pose every tick and STOPs on leaving the allowed region.
//   HOME <-> height, height <-> height: BaseController::move_level (all six wheels on one plane,
//     middles straight up / down; it checks its own path, ~1.5 s, then moves).
//   From between: planned now from the live pose (~14 s on the board) and every stage line
//     re-checked before it is sent (option A). Refused if it would slide a middle wheel.
// Hold-to-run: request() again within kKeepAlive (the HMI resends <= 100 ms while held). Silence,
// NONE, stop() or a blocker STOPs the linkages where they are; pressing again goes on from there.
//
// No ESP-IDF: the controller is reached through hooks, so the sim test drives the real one.
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <variant>

#include "base_geometry.hpp"
#include "pose_planner.hpp"

namespace base {

class PoseRunner {
public:
  enum class Move : uint8_t { Idle = 0, Moving = 1, Reached = 2, Refused = 3, Stopped = 4 };

  /// A pose the HMI can ask for: HOLO, FWD, or a height in whole inches (3 = HOME).
  struct Target {
    enum class Kind : uint8_t { Holo, Fwd, Height } kind{Kind::Holo};
    uint8_t inches{0}; ///< Height only: 3 (HOME) .. 9
    bool operator==(const Target &) const = default;
  };
  static std::string name(const Target &t);

  /// allowed() bits: HOLO, FWD, then one per height (bit 2 = 3 in HOME .. bit 8 = 9 in).
  static constexpr uint16_t kAllowHolo = 1u << 0, kAllowFwd = 1u << 1;
  static constexpr uint16_t allow_height(int in) { return static_cast<uint16_t>(1u << (in - 1)); }

  struct Group {
    std::array<std::optional<float>, 4> corner_s{};            ///< FL, FR, RL, RR
    std::array<float, 4> corner_scale{1, 1, 1, 1};
    std::array<std::optional<std::array<float, 2>>, 2> mid{}; ///< left, right: a1, a2
    std::array<float, 2> mid_scale{1, 1};
  };
  struct LivePose {
    std::array<std::optional<SidePose>, 2> sides; ///< left, right; nullopt = not known
    bool moving{false};
  };
  struct Config {
    std::function<LivePose()> pose;
    std::function<std::string()> blocked; ///< "" = free to move; otherwise why not
    /// one stage, every linkage started together (BaseController::move_group); "" = started
    std::function<std::string(const Group &)> move_group;
    /// all six to the plane `bottom_y` (CAD y of the wheel bottoms) at `speed_mm_s`
    /// (BaseController::move_level); "" = started
    std::function<std::string(float bottom_y, float speed_mm_s)> move_level;
    std::function<void(const char *why)> stop;
    std::function<float()> speed_deg_s; ///< the controller's move speed, for the stage timeout
    std::function<void(const std::string &)> log;
    float level_speed_mm_s{20.0f}; ///< plane speed of a height change (the console's default)
  };

  /// 600 ms since 2026-12-08 (was 300): the board's tasks wait on each other for up to ~300 ms
  /// while the drives are polled, and a late request then stopped a move that was still wanted.
  static constexpr auto kKeepAlive = std::chrono::milliseconds(600);
  static constexpr auto kStartGrace = std::chrono::milliseconds(600);
  static constexpr auto kLevelStartGrace = std::chrono::milliseconds(3000); ///< move_level checks first
  static constexpr auto kReasonHold = std::chrono::seconds(10);
  static constexpr double kLevelTolMm = 3.0;     ///< "level": all six bottoms within this (move_level's start rule)
  static constexpr double kCentredMm = 3.0;      ///< middle axles this close to centred fore/aft
  static constexpr double kAtHeightMm = 2.0;     ///< "at" a height: plane within this of it
  static constexpr double kLevelArriveMm = 1.5;  ///< a level move has arrived

  explicit PoseRunner(Config c) : config_(std::move(c)) {}

  /// Work out the stored routes and check the heights. Call once, from the runner's task, before
  /// tick(): ~1 min on the board. Until it is done a known route is planned live (slow).
  void precompute();
  bool precomputed() const;

  /// One BasePoseCommand: the target (nullopt = NONE, stop now) and the press counter.
  void request(std::optional<Target> t, uint8_t press);
  /// Stop a running move (DISABLE, ENABLE, stick deflection). No-op when idle.
  void stop(const std::string &why);
  /// Call at ~20 Hz from its own task. May plan (long) or send a stage.
  void tick();

  /// Where the live pose is.
  struct Where {
    enum class Kind : uint8_t { Unknown, Holo, Fwd, Level, Between } kind{Kind::Unknown};
    double height_mm{0};             ///< Level: the plate's height off the floor
    std::optional<uint8_t> at_inches; ///< Level and within kAtHeightMm of a whole inch 3..9
  };
  static Where where(const LivePose &p);
  static std::optional<poses::Pose6> pose6(const LivePose &p);

  struct Status {
    std::optional<Target> at; ///< HOLO, FWD, or a height the base is at
    Move move{Move::Idle};
    std::optional<Target> target;
    uint8_t progress_pct{0};
    uint8_t height_in{0};     ///< whole inches when level (3 = HOME), 0 = not level
    uint16_t allowed{0};      ///< kAllow* / allow_height bits: what a press may start now
    std::string reason;
    bool active{false};
  };
  /// The status from a pose read once by the caller (one CAN read for every BaseStatus field).
  Status status(const LivePose &live);
  Status status() { return status(live()); }
  /// The live linkage pose (8 SDO reads on the board: read it once per status).
  LivePose live() const { return config_.pose ? config_.pose() : LivePose{}; }

private:
  using Clock = std::chrono::steady_clock;
  enum class Phase : uint8_t { Idle, Plan, Run };
  /// One step of a run: a joint stage, or a level move to a height.
  struct Step {
    std::optional<poses::Stage> stage; ///< joint stage, or nullopt = level move
    double level_height_mm{0};
    bool trusted{false};               ///< from a stored route: line not re-checked (option B)
  };
  uint16_t allowed_from(const Where &w) const;
  /// The steps from `w` / `from` to `t`, or why not. Long when it has to plan.
  std::variant<std::vector<Step>, std::string> route(const Where &w, const poses::Pose6 &from, const Target &t);
  void finish_unlocked(Move m, std::string why);
  void start_step(const LivePose &live);

  Config config_;
  mutable std::mutex mutex_;
  // stored routes (precompute)
  struct Stored {
    poses::Plan holo_fwd, fwd_holo, holo_home, home_holo;
    uint16_t heights_ok{0}; ///< allow_height bits of the heights whose level pose is allowed
    bool band_ok{false};    ///< every level plane between HOME and the top height is allowed
    bool ready{false};
  } stored_;
  Phase phase_{Phase::Idle};
  Move move_{Move::Idle};
  std::optional<Target> target_;
  uint8_t press_{0};
  bool have_press_{false};
  Clock::time_point last_request_{};
  std::string reason_;
  Clock::time_point reason_time_{};
  std::vector<Step> steps_;
  size_t step_{0};
  poses::Keys keys_;
  Clock::time_point step_start_{};
  std::chrono::milliseconds step_timeout_{0};
  uint8_t progress_{0};
};

} // namespace base

#pragma once

// Wire protocol of the EYOU stand calibration: ONE request runs the whole
// arm-and-plate zeroing (approach the plate slowly N times, detect contact
// from the drive's torque, check the runs agree, set + save the zero there).
//
// A second dispatcher module next to the Eyou motor console's (eyou.motor,
// module 0x20): MODULE ID 0x21 by default, protocol "eyou.calibration". Same
// framing (espp stream_frame v2), same conventions: requests 0x1X, replies
// 0x9X, little-endian, floats IEEE-754 binary32. Standard-library only.

#include <array>
#include <bit>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "eyou_protocol.hpp" // put_* / get_* helpers

namespace cal_protocol {

static constexpr uint8_t kModuleId = 0x21;
static constexpr const char *kProtocol = "eyou.calibration";
static constexpr uint16_t kProtocolVersion = 1;
static constexpr size_t kMaxRuns = 8;

enum class Request : uint8_t {
  GetStatus = 0x10, ///< one CAL_STATUS (no payload)
  Start = 0x11,     ///< Config: run the calibration
  Abort = 0x12,     ///< stop it (the drive halts and stays enabled)
};

enum class Reply : uint8_t {
  Status = 0x90, ///< CalStatus; also sent unprompted whenever it changes
  Ok = 0x91,     ///< [request_type u8]
  Error = 0x92,  ///< [request_type u8][code u32][utf8 message]
};

/// Start payload (32 B):
///   [direction i8][runs u8][save u8][reserved u8]
///   [torque_limit_permille u16][threshold_permille u16]
///   [approach_dps f32][return_dps f32][max_travel_deg f32][lead_in_deg f32]
///   [sigma_k f32][spread_tol_deg f32]
struct Config {
  int8_t direction{-1};               ///< +1 / -1: the motor direction that lowers the tip
  uint8_t runs{3};                    ///< approaches (1..kMaxRuns)
  bool save{true};                    ///< save the zero to NVS when the runs agree
  uint16_t torque_limit_permille{120}; ///< max torque during the calibration (‰ of rated)
  uint16_t threshold_permille{25};    ///< minimum torque rise above the baseline = contact
  float approach_dps{2.0f};           ///< approach speed
  float return_dps{10.0f};            ///< speed back to the start between runs
  float max_travel_deg{25.0f};        ///< give up when no contact within this travel
  float lead_in_deg{3.0f};            ///< travel used to learn the free-running baseline
  float sigma_k{6.0f};                ///< contact = rise > max(threshold, sigma_k * baseline noise)
  float spread_tol_deg{0.10f};        ///< runs must agree within this, or no zero is set
  static constexpr size_t kSize = 32;

  static std::optional<Config> parse(std::span<const uint8_t> p) {
    using namespace eyou_protocol;
    if (p.size() < kSize)
      return std::nullopt;
    Config c;
    c.direction = static_cast<int8_t>(p[0]);
    c.runs = p[1];
    c.save = p[2] != 0;
    c.torque_limit_permille = get_u16(p, 4);
    c.threshold_permille = get_u16(p, 6);
    c.approach_dps = get_f32(p, 8);
    c.return_dps = get_f32(p, 12);
    c.max_travel_deg = get_f32(p, 16);
    c.lead_in_deg = get_f32(p, 20);
    c.sigma_k = get_f32(p, 24);
    c.spread_tol_deg = get_f32(p, 28);
    return c;
  }
  std::vector<uint8_t> serialize() const {
    using namespace eyou_protocol;
    std::vector<uint8_t> out{static_cast<uint8_t>(direction), runs,
                             static_cast<uint8_t>(save ? 1 : 0), 0};
    put_u16(out, torque_limit_permille);
    put_u16(out, threshold_permille);
    put_f32(out, approach_dps);
    put_f32(out, return_dps);
    put_f32(out, max_travel_deg);
    put_f32(out, lead_in_deg);
    put_f32(out, sigma_k);
    put_f32(out, spread_tol_deg);
    return out;
  }
};

enum class State : uint8_t { Idle = 0, Running = 1, Done = 2, Failed = 3, Aborted = 4 };
enum class Phase : uint8_t {
  None = 0,
  ToStart = 1,  ///< moving back to the start (raised) position
  Baseline = 2, ///< approaching, learning the free-running torque
  Approach = 3, ///< approaching, watching for contact
  Halting = 4,  ///< contact seen, stopping
  Zeroing = 5,  ///< applying / saving the zero
};

/// CAL_STATUS payload: 68 B fixed + utf8 message.
///   [state u8][phase u8][run u8][runs u8][flags u8][node u8][reserved u16]
///   [contact_deg f32 x8]   (in the angle frame active when the run started)
///   [mean_deg f32][spread_deg f32][baseline_permille f32][noise_permille f32]
///   [threshold_permille f32][start_deg f32][zero_offset_pulses i32]
///   [message utf8 ...]
/// flags: bit 0 zero applied, bit 1 zero saved.
struct Status {
  State state{State::Idle};
  Phase phase{Phase::None};
  uint8_t run{0};
  uint8_t runs{0};
  bool zero_applied{false};
  bool zero_saved{false};
  uint8_t node_id{0};
  std::array<float, kMaxRuns> contact_deg{};
  float mean_deg{0.0f};
  float spread_deg{0.0f};
  float baseline_permille{0.0f};
  float noise_permille{0.0f};
  float threshold_permille{0.0f};
  float start_deg{0.0f};
  int32_t zero_offset_pulses{0};
  std::string message;
  static constexpr size_t kFixedSize = 68;

  std::vector<uint8_t> serialize() const {
    using namespace eyou_protocol;
    std::vector<uint8_t> out;
    out.reserve(kFixedSize + message.size());
    out.push_back(static_cast<uint8_t>(state));
    out.push_back(static_cast<uint8_t>(phase));
    out.push_back(run);
    out.push_back(runs);
    out.push_back(static_cast<uint8_t>((zero_applied ? 1 : 0) | (zero_saved ? 2 : 0)));
    out.push_back(node_id);
    put_u16(out, 0);
    for (float c : contact_deg)
      put_f32(out, c);
    put_f32(out, mean_deg);
    put_f32(out, spread_deg);
    put_f32(out, baseline_permille);
    put_f32(out, noise_permille);
    put_f32(out, threshold_permille);
    put_f32(out, start_deg);
    put_i32(out, zero_offset_pulses);
    out.insert(out.end(), message.begin(), message.end());
    return out;
  }
};

} // namespace cal_protocol

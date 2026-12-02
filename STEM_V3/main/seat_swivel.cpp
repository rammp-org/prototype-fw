#include "seat_swivel.hpp"

#include <algorithm>
#include <cmath>

#include "nvs.hpp"

namespace stem {

namespace sw = swivel;

namespace {
constexpr char kNvsNamespace[] = "stem_swivel";
constexpr char kKeyProtocol[] = "proto";   // int32: 2 / 3
constexpr char kKeyDirection[] = "dir";    // int32: +1 / -1
constexpr char kKeyZero[] = "zero_cdeg";   // int32: output centidegrees at seat 0
constexpr float kRateLeadS = 0.5f;         // rate mode: set-point at most this far ahead
} // namespace

const char *SeatSwivel::to_string(Result result) {
  switch (result) {
  case Result::Ok:
    return "ok";
  case Result::NoMotor:
    return "swivel motor not answering";
  case Result::ProtocolUnconfirmed:
    return "swivel protocol (V2 / V3) not confirmed";
  case Result::NoDirection:
    return "swivel direction test not done";
  case Result::NoZero:
    return "swivel zero not confirmed since boot";
  case Result::OutOfLimits:
    return "swivel target outside the limits";
  case Result::Refused:
    return "swivel refused";
  case Result::Fault:
    return "swivel guard tripped (clear the fault first)";
  case Result::CommFailed:
    return "swivel command not sent";
  case Result::InvalidArgument:
    return "invalid argument";
  }
  return "?";
}

SeatSwivel::SeatSwivel(const Config &config)
    : espp::BaseComponent("SeatSwivel", config.log_level)
    , config_(config) {}

// ---------------------------------------------------------------------------
// CAN
// ---------------------------------------------------------------------------

bool SeatSwivel::request_unlocked(uint8_t command, sw::Frame &reply, uint32_t timeout_ms) {
  MotorPacket packet{};
  packet.id = config_.motor_id;
  packet.length = 8;
  packet.data[0] = command;
  MotorPacket response{};
  if (!config_.bus.request(packet, response, timeout_ms)) {
    return false;
  }
  reply = response.data;
  return true;
}

bool SeatSwivel::read_angle_unlocked(double &output_deg) {
  sw::Frame reply{};
  if (!request_unlocked(0x92, reply)) {
    return false;
  }
  const auto deg = sw::output_deg_from_angle_reply(s_.detected != sw::Protocol::Unknown
                                                       ? s_.detected
                                                       : s_.confirmed,
                                                   reply);
  if (!deg) {
    return false;
  }
  output_deg = *deg;
  return true;
}

bool SeatSwivel::send_position_unlocked(double output_deg, float seat_speed_dps) {
  const auto frame = sw::absolute_position_frame(s_.confirmed, output_deg,
                                                 seat_speed_dps * sw::kSeatGearRatio);
  if (!frame) {
    logger_.error("swivel: position {:.2f} / speed {:.1f} does not fit the command", output_deg,
                  seat_speed_dps);
    return false;
  }
  MotorPacket packet{};
  packet.id = config_.motor_id;
  packet.length = 8;
  packet.data = *frame;
  return config_.bus.send(packet);
}

bool SeatSwivel::save_int_unlocked(const char *key, int32_t value) {
  std::error_code ec;
  espp::Nvs nvs;
  nvs.init(ec);
  if (!ec) {
    nvs.set_var(kNvsNamespace, key, value, ec);
  }
  if (ec) {
    logger_.error("swivel: NVS save of {} failed: {}", key, ec.message());
    return false;
  }
  return true;
}

// ---------------------------------------------------------------------------
// Boot probe / setup
// ---------------------------------------------------------------------------

bool SeatSwivel::probe() {
  std::lock_guard<std::mutex> lock(mutex_);
  return probe_unlocked();
}

bool SeatSwivel::probe_unlocked() {
  // NVS first: the confirmed protocol is needed to read the angle when the
  // motor does not identify itself (V2).
  {
    std::error_code ec;
    espp::Nvs nvs;
    nvs.init(ec);
    if (!ec) {
      int32_t value = 0;
      std::error_code e1;
      nvs.get_var(kNvsNamespace, kKeyProtocol, value, e1);
      if (!e1 && (value == 2 || value == 3)) {
        s_.confirmed = static_cast<sw::Protocol>(value);
      }
      std::error_code e2;
      nvs.get_var(kNvsNamespace, kKeyDirection, value, e2);
      if (!e2 && (value == 1 || value == -1)) {
        s_.direction = static_cast<int8_t>(value);
      }
      std::error_code e3;
      nvs.get_var(kNvsNamespace, kKeyZero, value, e3);
      if (!e3) {
        saved_zero_output_deg_ = value * 0.01;
        s_.saved_zero = true;
      }
    }
  }

  sw::Frame reply{};
  bool any = false;
  if (request_unlocked(0xB5, reply, 30)) { // model string: V3 only
    s_.model = sw::model_from_reply(reply);
    s_.detected = sw::Protocol::V3;
    any = true;
  }
  if (request_unlocked(0xB2, reply, 30)) { // firmware date: V3 only
    s_.firmware_date = static_cast<uint32_t>(sw::read_i32_le(reply, 4));
    s_.detected = sw::Protocol::V3;
    any = true;
  }
  if (request_unlocked(0x9C, reply, 30)) { // both protocols answer status 2
    any = true;
    if (s_.detected == sw::Protocol::Unknown) {
      // Answered 0x9C but neither identity command: an older (V2) driver, or a
      // V3 build without them. Not decided here: the person confirms.
      logger_.warn("swivel: motor {} answers but does not identify itself (no 0xB5 / 0xB2): "
                   "probably protocol V2 - check the label and confirm",
                   config_.motor_id);
    }
  }
  s_.probed = any;
  s_.answered = any;
  if (!any) {
    logger_.warn("swivel: motor {} did not answer the probe (unpowered / not on the bus?)",
                 config_.motor_id);
    return false;
  }
  if (s_.detected == sw::Protocol::V3) {
    logger_.info("swivel: motor {} speaks V3 (model '{}', firmware {})", config_.motor_id,
                 s_.model.data(), s_.firmware_date);
  }
  if (s_.confirmed != sw::Protocol::Unknown && s_.detected != sw::Protocol::Unknown &&
      s_.confirmed != s_.detected) {
    logger_.error("swivel: saved protocol {} but the motor identifies as {}: motion refused "
                  "until confirmed again",
                  sw::to_string(s_.confirmed), sw::to_string(s_.detected));
  }
  double out = NAN;
  if (read_angle_unlocked(out)) {
    last_output_deg_ = out;
    s_.output_deg = out;
    if (saved_zero_output_deg_ && s_.direction != 0) {
      s_.saved_zero_seat_deg = sw::seat_from_output(out, *saved_zero_output_deg_, s_.direction);
    }
  }
  last_poll_ = Clock::now();
  return true;
}

SeatSwivel::Result SeatSwivel::confirm_protocol(sw::Protocol protocol, bool force) {
  if (protocol != sw::Protocol::V2 && protocol != sw::Protocol::V3) {
    return Result::InvalidArgument;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (force && s_.detected != protocol) {
    logger_.warn("swivel: protocol FORCED to {} (the probe said {})", sw::to_string(protocol),
                 sw::to_string(s_.detected));
    s_.detected = protocol;
  }
  if (s_.detected != sw::Protocol::Unknown && s_.detected != protocol) {
    logger_.error("swivel: refusing {}: the motor identifies as {}", sw::to_string(protocol),
                  sw::to_string(s_.detected));
    return Result::ProtocolUnconfirmed;
  }
  if (!save_int_unlocked(kKeyProtocol, static_cast<int32_t>(protocol))) {
    return Result::CommFailed;
  }
  if (s_.confirmed != protocol) {
    // a different unit scale: any zero taken under the old one is meaningless
    s_.zero_valid = false;
    move_.reset();
    hold_out_.reset();
  }
  s_.confirmed = protocol;
  logger_.info("swivel: protocol confirmed as {}", sw::to_string(protocol));
  return Result::Ok;
}

SeatSwivel::Result SeatSwivel::set_direction(int8_t sign) {
  if (sign != 1 && sign != -1) {
    return Result::InvalidArgument;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!save_int_unlocked(kKeyDirection, sign)) {
    return Result::CommFailed;
  }
  if (s_.direction != sign) {
    s_.zero_valid = false; // the seat frame flips: confirm the zero again
    s_.saved_zero_seat_deg = NAN;
  }
  s_.direction = sign;
  logger_.info("swivel: direction saved: + = seat turns left with motor {}",
               sign > 0 ? "+" : "-");
  return Result::Ok;
}

SeatSwivel::Result SeatSwivel::set_zero_here() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (s_.confirmed == sw::Protocol::Unknown) {
    return Result::ProtocolUnconfirmed;
  }
  if (s_.direction == 0) {
    return Result::NoDirection;
  }
  if (move_ || rate_dps_ != 0.0f) {
    return Result::Refused; // zero a still seat
  }
  double out = NAN;
  if (!read_angle_unlocked(out)) {
    return Result::NoMotor;
  }
  const double cdeg = std::round(out * 100.0);
  if (cdeg < INT32_MIN || cdeg > INT32_MAX ||
      !save_int_unlocked(kKeyZero, static_cast<int32_t>(cdeg))) {
    return Result::CommFailed;
  }
  zero_output_deg_ = out;
  saved_zero_output_deg_ = out;
  s_.saved_zero = true;
  s_.zero_valid = true;
  s_.fault = s_.fault == FaultCode::Jump ? FaultCode::None : s_.fault;
  last_output_deg_ = out;
  hold_out_ = out;
  logger_.info("swivel: zero set here (output {:.2f} deg), saved", out);
  return Result::Ok;
}

SeatSwivel::Result SeatSwivel::keep_saved_zero() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (s_.confirmed == sw::Protocol::Unknown) {
    return Result::ProtocolUnconfirmed;
  }
  if (s_.direction == 0) {
    return Result::NoDirection;
  }
  if (!saved_zero_output_deg_) {
    return Result::NoZero;
  }
  zero_output_deg_ = *saved_zero_output_deg_;
  s_.zero_valid = true;
  if (s_.fault == FaultCode::Jump) {
    s_.fault = FaultCode::None;
  }
  logger_.info("swivel: keeping the saved zero (output {:.2f} deg); seat reads {:.1f} deg",
               zero_output_deg_, seat_now_unlocked());
  return Result::Ok;
}

void SeatSwivel::clear_fault() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (s_.fault != FaultCode::None) {
    logger_.info("swivel: fault cleared");
  }
  s_.fault = FaultCode::None;
  missed_polls_ = 0;
}

// ---------------------------------------------------------------------------
// Motion
// ---------------------------------------------------------------------------

float SeatSwivel::speed_or_default(float speed_dps) const {
  if (!std::isfinite(speed_dps) || speed_dps <= 0.0f) {
    speed_dps = config_.default_speed_dps;
  }
  return std::clamp(speed_dps, 0.5f, config_.max_speed_dps);
}

float SeatSwivel::seat_now_unlocked() const {
  if (!s_.zero_valid || s_.direction == 0 || !std::isfinite(last_output_deg_)) {
    return NAN;
  }
  return sw::seat_from_output(last_output_deg_, zero_output_deg_, s_.direction);
}

SeatSwivel::Result SeatSwivel::check_ready_unlocked(bool need_zero) {
  if (s_.fault != FaultCode::None) {
    return Result::Fault;
  }
  if (!s_.probed) {
    return Result::NoMotor;
  }
  if (s_.confirmed == sw::Protocol::Unknown ||
      (s_.detected != sw::Protocol::Unknown && s_.detected != s_.confirmed)) {
    return Result::ProtocolUnconfirmed;
  }
  if (need_zero && s_.direction == 0) {
    return Result::NoDirection;
  }
  if (need_zero && !s_.zero_valid) {
    return Result::NoZero;
  }
  if (config_.motion_allowed) {
    std::string reason;
    if (!config_.motion_allowed(reason)) {
      logger_.warn("swivel: refused: {}", reason);
      return Result::Refused;
    }
  }
  return Result::Ok;
}

SeatSwivel::Result SeatSwivel::start_move_unlocked(double target_out, float speed_dps) {
  double now_out = NAN;
  if (!read_angle_unlocked(now_out)) {
    return Result::NoMotor;
  }
  last_output_deg_ = now_out;
  if (!send_position_unlocked(target_out, speed_dps)) {
    return Result::CommFailed;
  }
  move_ = Move{.start_out = now_out, .target_out = target_out, .speed_dps = speed_dps,
               .started = Clock::now()};
  hold_out_.reset();
  rate_dps_ = 0.0f;
  s_.rate_mode = false;
  s_.moving = true;
  s_.target_deg = s_.zero_valid ? sw::seat_from_output(target_out, zero_output_deg_, s_.direction)
                                : NAN;
  return Result::Ok;
}

SeatSwivel::Result SeatSwivel::move_to(float seat_deg, float speed_dps) {
  if (!std::isfinite(seat_deg)) {
    return Result::InvalidArgument;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (const Result ready = check_ready_unlocked(true); ready != Result::Ok) {
    return ready;
  }
  if (seat_deg < config_.min_deg || seat_deg > config_.max_deg) {
    return Result::OutOfLimits;
  }
  const float speed = speed_or_default(speed_dps);
  logger_.info("swivel: move to {:+.1f} deg at {:.1f} deg/s", seat_deg, speed);
  return start_move_unlocked(sw::output_from_seat(seat_deg, zero_output_deg_, s_.direction), speed);
}

SeatSwivel::Result SeatSwivel::jog(float delta_deg, float speed_dps) {
  if (!std::isfinite(delta_deg) || delta_deg == 0.0f) {
    return Result::InvalidArgument;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  const bool zeroed = s_.zero_valid && s_.direction != 0;
  if (std::fabs(delta_deg) > (zeroed ? kMaxJogDeg : kMaxUnzeroedJogDeg)) {
    return Result::OutOfLimits;
  }
  if (const Result ready = check_ready_unlocked(false); ready != Result::Ok) {
    return ready;
  }
  double now_out = NAN;
  if (!read_angle_unlocked(now_out)) {
    return Result::NoMotor;
  }
  last_output_deg_ = now_out;
  // From the set-point being held when there is one (repeated jogs add up
  // exactly), else from the reading.
  const double from = hold_out_.value_or(now_out);
  const double target_out = from + static_cast<double>(sign_or_plus()) * delta_deg * sw::kSeatGearRatio;
  if (zeroed) {
    const float target_seat = sw::seat_from_output(target_out, zero_output_deg_, s_.direction);
    if (target_seat < config_.min_deg || target_seat > config_.max_deg) {
      return Result::OutOfLimits;
    }
  }
  const float speed = speed_or_default(std::min(speed_dps > 0.0f ? speed_dps : 5.0f, 10.0f));
  logger_.info("swivel: jog {:+.1f} deg ({}) at {:.1f} deg/s", delta_deg,
               zeroed ? "zeroed" : "no zero: relative", speed);
  return start_move_unlocked(target_out, speed);
}

SeatSwivel::Result SeatSwivel::set_rate(float rate_dps) {
  if (!std::isfinite(rate_dps)) {
    return Result::InvalidArgument;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (rate_dps == 0.0f) {
    if (s_.rate_mode) {
      stop_unlocked();
    }
    return Result::Ok;
  }
  if (const Result ready = check_ready_unlocked(true); ready != Result::Ok) {
    return ready;
  }
  rate_dps = std::clamp(rate_dps, -config_.max_speed_dps, config_.max_speed_dps);
  if (!s_.rate_mode) {
    move_.reset();
    hold_out_.reset();
    rate_target_deg_ = seat_now_unlocked();
    if (!std::isfinite(rate_target_deg_)) {
      return Result::NoMotor;
    }
  }
  rate_dps_ = rate_dps;
  rate_until_ = Clock::now() + kRateTimeout;
  s_.rate_mode = true;
  s_.moving = true;
  return Result::Ok;
}

bool SeatSwivel::stop_unlocked() {
  move_.reset();
  rate_dps_ = 0.0f;
  s_.rate_mode = false;
  s_.moving = false;
  double out = NAN;
  bool ok = false;
  if (s_.confirmed != sw::Protocol::Unknown && read_angle_unlocked(out)) {
    last_output_deg_ = out;
    // hold where it is (an actively held position, not a coasting motor)
    ok = send_position_unlocked(out, std::max(5.0f, config_.default_speed_dps));
    if (ok) {
      hold_out_ = out;
      s_.target_deg = s_.zero_valid ? sw::seat_from_output(out, zero_output_deg_, s_.direction) : NAN;
    }
  }
  if (!ok) {
    MotorPacket packet{};
    packet.id = config_.motor_id;
    packet.length = 8;
    packet.data[0] = 0x81; // stop
    ok = config_.bus.send(packet);
    hold_out_.reset();
  }
  return ok;
}

bool SeatSwivel::stop() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!s_.probed) {
    return true; // nothing on the bus to stop
  }
  return stop_unlocked();
}

void SeatSwivel::trip_unlocked(FaultCode code, const char *why) {
  logger_.error("swivel: STOP: {}", why);
  stop_unlocked();
  s_.fault = code;
  if (code == FaultCode::Jump) {
    s_.zero_valid = false;
  }
}

// ---------------------------------------------------------------------------
// service(): poll + guards (motion task)
// ---------------------------------------------------------------------------

void SeatSwivel::service() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!s_.probed || s_.confirmed == sw::Protocol::Unknown) {
    // Not found yet (powered up after the board?): probe again every ~5 s.
    // Not confirmed yet: keep the reading fresh for the console, nothing else.
    if (!s_.probed) {
      if (++poll_count_ % 40 == 0 && probe_unlocked()) {
        logger_.info("swivel: motor {} found", config_.motor_id);
      }
    } else if (++poll_count_ % 3 == 0) {
      // Protocol not confirmed: the angle cannot be decoded yet (V2 / V3 units
      // differ), so only check that the motor replies. 0x9C byte 1 is the
      // temperature in both protocols.
      sw::Frame reply{};
      s_.answered = request_unlocked(0x9C, reply);
      if (s_.answered) {
        s_.temperature_c = static_cast<int8_t>(reply[1]);
      }
    }
    return;
  }
  const auto now = Clock::now();
  const float dt = std::chrono::duration<float>(now - last_poll_).count();
  last_poll_ = now;

  double out = NAN;
  if (!read_angle_unlocked(out)) {
    s_.answered = false;
    if (++missed_polls_ >= kMaxMissedPolls && (s_.moving || hold_out_)) {
      // Motion commands are positions: the motor finishes / holds the last one
      // by itself. Stop streaming and say so.
      move_.reset();
      rate_dps_ = 0.0f;
      s_.rate_mode = false;
      s_.moving = false;
      if (s_.fault == FaultCode::None) {
        logger_.error("swivel: motor {} stopped answering", config_.motor_id);
        s_.fault = FaultCode::NoReply;
      }
    }
    return;
  }
  missed_polls_ = 0;
  s_.answered = true;
  if (++poll_count_ % 3 == 0) {
    sw::Frame reply{};
    if (request_unlocked(0x9C, reply)) {
      if (const auto st = sw::decode_status2(s_.confirmed, reply)) {
        s_.temperature_c = st->temperature_c;
        s_.current_a = st->current_a;
        s_.seat_speed_dps =
            static_cast<float>(sign_or_plus()) * st->output_speed_dps / sw::kSeatGearRatio;
      }
    }
  }

  // Jump: more motion than any command could explain (reboot / slip).
  if (std::isfinite(last_output_deg_) && dt > 0.0f) {
    const float seat_step = static_cast<float>(std::fabs(out - last_output_deg_) / sw::kSeatGearRatio);
    const float allowed = (config_.max_speed_dps * 1.5f) * std::max(dt, 0.1f) + 2.0f;
    if (seat_step > allowed) {
      last_output_deg_ = out;
      s_.output_deg = out;
      trip_unlocked(FaultCode::Jump, "the reading jumped (motor rebooted or slipped): zero lost");
      return;
    }
  }
  last_output_deg_ = out;
  s_.output_deg = out;
  const float seat = seat_now_unlocked();
  s_.seat_deg = seat;
  if (saved_zero_output_deg_ && s_.direction != 0) {
    s_.saved_zero_seat_deg = sw::seat_from_output(out, *saved_zero_output_deg_, s_.direction);
  }

  if (std::isfinite(seat) &&
      (seat < config_.min_deg - kLimitSlackDeg || seat > config_.max_deg + kLimitSlackDeg)) {
    if (s_.fault == FaultCode::None) {
      trip_unlocked(FaultCode::OutOfLimits, "seat outside the swivel limits");
    }
    return;
  }

  if (s_.rate_mode) {
    if (now > rate_until_) {
      logger_.info("swivel: rate command timed out (dead man): stop");
      stop_unlocked();
      return;
    }
    const float lead = std::fabs(rate_dps_) * kRateLeadS;
    float next = rate_target_deg_ + rate_dps_ * std::min(dt, 0.3f);
    next = std::clamp(next, seat - lead, seat + lead);
    next = std::clamp(next, config_.min_deg, config_.max_deg);
    if (std::fabs(seat - rate_target_deg_) > sw::follow_slack_deg(std::fabs(rate_dps_)) + lead) {
      trip_unlocked(FaultCode::NotFollowing, "seat not following the joystick set-point");
      return;
    }
    rate_target_deg_ = next;
    s_.target_deg = next;
    send_position_unlocked(sw::output_from_seat(next, zero_output_deg_, s_.direction),
                           std::fabs(rate_dps_));
    return;
  }

  if (move_) {
    const float t = std::chrono::duration<float>(now - move_->started).count();
    const float span = static_cast<float>((move_->target_out - move_->start_out) / sw::kSeatGearRatio);
    const float done = static_cast<float>((out - move_->start_out) / sw::kSeatGearRatio);
    // both in "seat degrees along the move" (sign of the actuator, not the seat)
    const float plan = sw::planned_seat_deg(0.0f, span, move_->speed_dps, t);
    if (std::fabs(done - plan) > sw::follow_slack_deg(move_->speed_dps)) {
      trip_unlocked(FaultCode::NotFollowing, "seat not following the move");
      return;
    }
    const float remaining = std::fabs(span - done);
    if (remaining < kArriveTolDeg) {
      hold_out_ = move_->target_out;
      move_.reset();
      s_.moving = false;
      return;
    }
    const float budget = std::fabs(span) / move_->speed_dps * 1.5f + 2.0f;
    if (t > budget) {
      trip_unlocked(FaultCode::NotArriving, "move did not arrive in time");
    }
    return;
  }

  if (hold_out_) {
    const float drift = static_cast<float>(std::fabs(out - *hold_out_) / sw::kSeatGearRatio);
    if (drift > kDriftDeg && s_.fault == FaultCode::None) {
      trip_unlocked(FaultCode::Drift, "holding seat drifted (pushed / slipping)");
    }
  }
}

SeatSwivel::Snapshot SeatSwivel::snapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return s_;
}

} // namespace stem

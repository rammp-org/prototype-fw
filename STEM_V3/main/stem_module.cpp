#include "stem_module.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <string>
#include <string_view>
#include <system_error>

#include "esp_timer.h"

namespace stem {

namespace proto = stem_proto;
using Msg = proto::Msg;
using Result = StemController::Result;

namespace {

uint32_t uptime_ms() { return static_cast<uint32_t>(esp_timer_get_time() / 1000); }

void put_point(std::vector<uint8_t> &out, const std::array<float, 2> &point) {
  proto::put_f32(out, point[0]);
  proto::put_f32(out, point[1]);
}

} // namespace

StemModule::StemModule(const Config &config)
    : espp::BaseComponent("StemModule", config.log_level)
    , config_(config) {}

espp::Dispatcher::ModuleInfo StemModule::module_info() {
  return {.name = "STEM Linkage",
          .app = "stem_console.html",
          .description = "5-bar seat linkage + seat swivel: 3D live pose, drag-to-move, pair control, telemetry",
          .protocol = "rammp.stem",
          .protocol_version = proto::kProtocolVersion};
}

bool StemModule::streaming(Transport transport) const {
  return streaming_[static_cast<size_t>(transport)].load();
}

void StemModule::set_streaming(Transport transport, bool enable) {
  streaming_[static_cast<size_t>(transport)].store(enable);
}

bool StemModule::any_streaming() const {
  for (const auto &flag : streaming_) {
    if (flag.load())
      return true;
  }
  return false;
}

std::vector<uint8_t> StemModule::error_for(Msg request, Result result, const std::string &context) {
  std::errc errc = std::errc::invalid_argument;
  switch (result) {
  case Result::Unreachable:
    errc = std::errc::argument_out_of_domain;
    break;
  case Result::OutOfLimits:
    errc = std::errc::result_out_of_range;
    break;
  case Result::ActuatorFailed:
    errc = std::errc::io_error;
    break;
  case Result::ZeroMismatch:
  case Result::Measuring:
  case Result::BrakesEngaged:
    errc = std::errc::operation_not_permitted;
    break;
  case Result::InvalidArgument:
  case Result::Ok:
    break;
  }
  const auto ec = std::make_error_code(errc);
  return proto::make_error(request, static_cast<uint32_t>(ec.value()),
                           context + ": " + StemController::to_string(result));
}

std::vector<uint8_t> StemModule::swivel_error(Msg request, SeatSwivel::Result result) {
  std::errc errc = std::errc::operation_not_permitted;
  switch (result) {
  case SeatSwivel::Result::OutOfLimits:
    errc = std::errc::result_out_of_range;
    break;
  case SeatSwivel::Result::NoMotor:
  case SeatSwivel::Result::CommFailed:
    errc = std::errc::io_error;
    break;
  case SeatSwivel::Result::InvalidArgument:
    errc = std::errc::invalid_argument;
    break;
  default:
    break;
  }
  return proto::make_error(request, static_cast<uint32_t>(std::make_error_code(errc).value()),
                           std::string("swivel: ") + SeatSwivel::to_string(result));
}

std::vector<uint8_t> StemModule::build_info(Transport transport) const {
  const auto &cfg = config_.controller.config();
  std::vector<uint8_t> payload;
  payload.push_back(proto::kProtocolVersion);
  proto::put_str(payload, config_.app.project);
  proto::put_str(payload, config_.app.version);
  proto::put_str(payload, config_.app.build);
  proto::put_str(payload, config_.app.idf);

  payload.push_back(proto::kPairCount);
  const PairedEyouActuator *pairs[] = {&cfg.m1_seat, &cfg.m2_seat, &cfg.m3_seat};
  for (uint8_t i = 0; i < proto::kPairCount; ++i) {
    payload.push_back(i);
    proto::put_str(payload, to_string(static_cast<Pair>(i)));
    payload.push_back(pairs[i]->primary_id());
    payload.push_back(pairs[i]->secondary_id());
    proto::put_f32(payload, cfg.min_deg[i]);
    proto::put_f32(payload, cfg.max_deg[i]);
  }

  const auto &g = cfg.geometry;
  for (const float value :
       {g.m1_x, g.m1_y, g.m2_x, g.m2_y, g.j4_x, g.j4_y, g.bar_length_m3_to_j2,
        g.bar_length_m3_to_j3, g.bar_length_m3_to_j5, g.bar_length_j1_to_j3,
        g.bar_length_j5_perp_offset, g.crank_length_m1_to_j2, g.crank_length_m2_to_j1}) {
    proto::put_f32(payload, value);
  }
  const auto &r = cfg.reference;
  for (const float value : {r.x, r.y, r.m1_angle_deg, r.m2_angle_deg, r.m3_angle_deg}) {
    proto::put_f32(payload, value);
  }
  proto::put_f32(payload, cfg.default_move_rpm);
  proto::put_f32(payload, cfg.default_set_rpm);
  proto::put_f32(payload, cfg.max_rpm);
  proto::put_u16(payload, stream_period_ms(transport)); // this stream's period
  payload.push_back(streaming(transport) ? 1 : 0);
  // v2
  proto::put_u16(payload, config_.controller.torque_limit());
  proto::put_u16(payload, cfg.max_torque_permille);
  proto::put_u32(payload, config_.controller.rated_torque_mnm());
  // v5 swivel
  if (config_.swivel != nullptr) {
    const auto &sc = config_.swivel->config();
    const auto snap = config_.swivel->snapshot();
    payload.push_back(sc.motor_id);
    proto::put_f32(payload, swivel::kSeatGearRatio);
    proto::put_f32(payload, sc.min_deg);
    proto::put_f32(payload, sc.max_deg);
    proto::put_f32(payload, sc.default_speed_dps);
    proto::put_f32(payload, sc.max_speed_dps);
    proto::put_str(payload, std::string_view{snap.model.data()});
    proto::put_u32(payload, snap.firmware_date);
  } else {
    payload.push_back(0);
    for (int i = 0; i < 5; ++i) {
      proto::put_f32(payload, 0.0f);
    }
    proto::put_str(payload, "");
    proto::put_u32(payload, 0);
  }
  return proto::build(Msg::Info, payload);
}

namespace {
// CanBus::Status::state is the driver's wording; the wire carries a byte.
uint8_t can_state_byte(const CanTelemetry &can) {
  if (!can.started) {
    return proto::can_state::kNotStarted;
  }
  if (can.bus_off) {
    return proto::can_state::kBusOff;
  }
  const std::string_view state{can.state != nullptr ? can.state : ""};
  if (state.find("passive") != std::string_view::npos) {
    return proto::can_state::kErrorPassive;
  }
  if (state.find("warning") != std::string_view::npos) {
    return proto::can_state::kErrorWarning;
  }
  if (state.find("active") != std::string_view::npos) {
    return proto::can_state::kErrorActive;
  }
  return proto::can_state::kUnknown;
}
} // namespace

std::vector<uint8_t> StemModule::build_state_frame(Msg type, const State &state,
                                                   Transport transport) const {
  std::vector<uint8_t> payload;
  proto::put_u32(payload, uptime_ms());
  uint8_t flags = 0;
  if (streaming(transport))
    flags |= proto::flags::kStreaming;
  if (state.target_valid)
    flags |= proto::flags::kTargetValid;
  if (state.pose_valid)
    flags |= proto::flags::kPoseValid;
  if (state.motors_ok)
    flags |= proto::flags::kMotorsOk;
  if (state.can_ok)
    flags |= proto::flags::kCanOk;
  if (state.can.bus_off)
    flags |= proto::flags::kCanBusOff;
  if (state.measuring)
    flags |= proto::flags::kMeasuring;
  if (state.brakes_engaged)
    flags |= proto::flags::kBrakesEngaged;
  payload.push_back(flags);
  proto::put_f32(payload, state.target_x);
  proto::put_f32(payload, state.target_y);
  proto::put_f32(payload, state.pose_x);
  proto::put_f32(payload, state.pose_y);
  for (const float deg : state.pair_deg) {
    proto::put_f32(payload, deg);
  }
  proto::put_f32(payload, state.seat_tilt_deg);
  payload.push_back(static_cast<uint8_t>(state.motors.size()));
  for (const auto &motor : state.motors) {
    payload.push_back(motor.id);
    payload.push_back(motor.ok ? 1 : 0);
    proto::put_u16(payload, motor.statusword);
    proto::put_u16(payload, motor.error_code);
    proto::put_f32(payload, motor.tracked_deg);
    proto::put_i16(payload, motor.torque_permille); // v2
    proto::put_f32(payload, motor.velocity_deg_s);  // v2
  }
  // v2 CAN controller block
  payload.push_back(can_state_byte(state.can));
  proto::put_u16(payload, state.can.tx_error_count);
  proto::put_u16(payload, state.can.rx_error_count);
  proto::put_u32(payload, state.can.bus_error_count);
  proto::put_u32(payload, state.can.bus_off_count);
  proto::put_u32(payload, state.can.signal_errors);
  proto::put_u32(payload, state.can.ack_errors);
  // v3 torque sensor block (after the CAN block, so a v2 host is unaffected)
  for (const auto &motor : state.motors) {
    payload.push_back(motor.sensor_ok ? 1 : 0);
    proto::put_f32(payload, motor.sensor_torque_nm);
  }
  // v5 swivel block (cached by SeatSwivel::service(); no CAN traffic here)
  SeatSwivel::Snapshot sw{};
  if (config_.swivel != nullptr) {
    sw = config_.swivel->snapshot();
  }
  uint8_t swivel_flags = 0;
  if (sw.answered)
    swivel_flags |= proto::swivel_flags::kAnswered;
  if (sw.zero_valid)
    swivel_flags |= proto::swivel_flags::kZeroValid;
  if (sw.moving)
    swivel_flags |= proto::swivel_flags::kMoving;
  if (sw.rate_mode)
    swivel_flags |= proto::swivel_flags::kRateMode;
  if (sw.saved_zero)
    swivel_flags |= proto::swivel_flags::kSavedZero;
  if (sw.probed)
    swivel_flags |= proto::swivel_flags::kProbed;
  payload.push_back(swivel_flags);
  payload.push_back(static_cast<uint8_t>(sw.fault));
  payload.push_back(static_cast<uint8_t>(sw.direction));
  payload.push_back(static_cast<uint8_t>(sw.confirmed));
  payload.push_back(static_cast<uint8_t>(sw.detected));
  proto::put_f32(payload, sw.seat_deg);
  proto::put_f32(payload, sw.target_deg);
  proto::put_f32(payload, sw.saved_zero_seat_deg);
  proto::put_f32(payload, static_cast<float>(sw.output_deg));
  payload.push_back(static_cast<uint8_t>(sw.temperature_c));
  proto::put_f32(payload, sw.current_a);
  proto::put_f32(payload, sw.seat_speed_dps);
  return proto::build(type, payload);
}

std::vector<uint8_t> StemModule::build_moved(const PoseCommand &pose) const {
  std::vector<uint8_t> payload;
  proto::put_f32(payload, pose.x_rel);
  proto::put_f32(payload, pose.y_rel);
  for (const float deg : pose.pair_deg) {
    proto::put_f32(payload, deg);
  }
  return proto::build(Msg::Moved, payload);
}

std::vector<uint8_t> StemModule::build_ik_result(float x_rel, float y_rel, bool reachable,
                                                 const PoseCommand &pose) const {
  std::vector<uint8_t> payload;
  proto::put_f32(payload, x_rel);
  proto::put_f32(payload, y_rel);
  payload.push_back(reachable ? 1 : 0);
  payload.push_back(reachable && pose.within_limits ? 1 : 0);
  if (reachable) {
    for (const float deg : pose.pair_deg) {
      proto::put_f32(payload, deg);
    }
    put_point(payload, pose.solution.j1);
    put_point(payload, pose.solution.j2);
    put_point(payload, pose.solution.j3);
    put_point(payload, pose.solution.j5);
    put_point(payload, pose.solution.m3);
  }
  return proto::build(Msg::IkResult, payload);
}

void StemModule::handle_frame(const espp::stream_frame::Frame &frame, Transport transport,
                              const send_fn &send) {
  auto &controller = config_.controller;
  const auto request = static_cast<Msg>(frame.type);
  const std::span<const uint8_t> payload = frame.payload;
  auto bad_args = [&](const char *expected) {
    send(proto::make_error(
        request, static_cast<uint32_t>(std::make_error_code(std::errc::invalid_argument).value()),
        expected));
  };
  auto reply_result = [&](Result result, const char *context) {
    if (result == Result::Ok)
      send(proto::make_ok(request, 0));
    else
      send(error_for(request, result, context));
  };

  switch (request) {
  case Msg::GetInfo:
    send(build_info(transport));
    break;

  case Msg::GetState:
    send(build_state_frame(Msg::State, controller.snapshot(true), transport));
    break;

  case Msg::MoveTo: {
    const auto x = proto::get_f32_at(payload, 0);
    const auto y = proto::get_f32_at(payload, 4);
    const auto rpm = proto::get_f32_at(payload, 8);
    if (payload.size() != 12 || !x || !y || !rpm) {
      bad_args("MOVE_TO needs f32 x_rel, f32 y_rel, f32 rpm");
      break;
    }
    PoseCommand pose{};
    const Result result = controller.move_to(*x, *y, *rpm, &pose);
    if (result == Result::Ok)
      send(build_moved(pose));
    else
      send(error_for(request, result, "move rejected"));
    break;
  }

  case Msg::Home: {
    float rpm = 0.0f;
    if (!payload.empty()) {
      const auto value = proto::get_f32_at(payload, 0);
      if (payload.size() != 4 || !value) {
        bad_args("HOME takes an optional f32 rpm");
        break;
      }
      rpm = *value;
    }
    PoseCommand pose{};
    const Result result = controller.home(rpm, &pose);
    if (result == Result::Ok)
      send(build_moved(pose));
    else
      send(error_for(request, result, "home rejected"));
    break;
  }

  case Msg::SetPair: {
    const auto index = proto::get_u8_at(payload, 0);
    const auto degrees = proto::get_f32_at(payload, 1);
    const auto rpm = proto::get_f32_at(payload, 5);
    const auto pair = index ? pair_from_index(*index) : std::nullopt;
    if (payload.size() != 9 || !pair || !degrees || !rpm) {
      bad_args("SET_PAIR needs u8 pair (0 M1_Seat, 1 M2_Seat, 2 M3_Seat), f32 degrees, f32 rpm");
      break;
    }
    reply_result(controller.set_pair(*pair, *degrees, *rpm), "set pair rejected");
    break;
  }

  case Msg::Stop:
    reply_result(controller.stop() ? Result::Ok : Result::ActuatorFailed, "stop");
    break;

  case Msg::Release:
    reply_result(controller.release_brakes() ? Result::Ok : Result::ActuatorFailed, "release");
    break;

  case Msg::SetMeasure: {
    const auto enable = proto::get_u8_at(payload, 0);
    const auto mode = payload.size() >= 2 ? proto::get_u8_at(payload, 1) : std::optional<uint8_t>{13};
    if ((payload.size() != 1 && payload.size() != 2) || !enable || !mode) {
      bad_args("SET_MEASURE needs u8 enable, optional u8 drive mode (13 or 1)");
      break;
    }
    const Result result = controller.set_measure_mode(*enable != 0, static_cast<int8_t>(*mode));
    if (result == Result::Ok)
      send(proto::make_ok(request, *enable ? *mode : 0));
    else
      send(error_for(request, result,
                     *enable ? "measure mode refused (see the device log)" : "measure mode exit"));
    break;
  }

  case Msg::Engage:
    reply_result(controller.engage_brakes() ? Result::Ok : Result::ActuatorFailed, "engage brakes");
    break;

  case Msg::Nudge: {
    const auto id = proto::get_u8_at(payload, 0);
    const auto step = proto::get_f32_at(payload, 1);
    const auto flags = proto::get_u8_at(payload, 5);
    if (payload.size() != 6 || !id || !step || !flags) {
      bad_args("NUDGE needs u8 motor id, f32 step deg, u8 flags");
      break;
    }
    const auto report = controller.nudge(*id, *step, *flags);
    std::vector<uint8_t> out;
    out.push_back(static_cast<uint8_t>(report.status));
    out.push_back(report.motor_id);
    proto::put_f32(out, report.step_deg);
    proto::put_f32(out, report.session_deg);
    out.push_back(static_cast<uint8_t>(report.ids.size()));
    for (size_t i = 0; i < report.ids.size(); ++i) {
      out.push_back(report.ids[i]);
      proto::put_f32(out, report.sensor_before[i]);
      proto::put_f32(out, report.sensor_after[i]);
      proto::put_f32(out, report.position_before[i]);
      proto::put_f32(out, report.position_after[i]);
    }
    out.insert(out.end(), report.message.begin(), report.message.end());
    send(proto::build(Msg::NudgeResult, out));
    break;
  }

  case Msg::SetMotorZero: {
    const auto id = proto::get_u8_at(payload, 0);
    if (payload.size() != 1 || !id) {
      bad_args("SET_MOTOR_ZERO needs u8 motor id");
      break;
    }
    float change = 0.0f;
    std::string message;
    const Result result = controller.set_motor_zero(*id, change, message);
    if (result == Result::Ok)
      send(proto::make_ok(request, std::bit_cast<uint32_t>(change)));
    else
      send(error_for(request, result, "set motor zero: " + message));
    break;
  }

  case Msg::SwivelMove:
  case Msg::SwivelJog: {
    const auto value = proto::get_f32_at(payload, 0);
    const auto speed = proto::get_f32_at(payload, 4);
    if (payload.size() != 8 || !value || !speed) {
      bad_args("SWIVEL_MOVE / SWIVEL_JOG need f32 degrees, f32 speed deg/s");
      break;
    }
    if (config_.swivel == nullptr) {
      send(swivel_error(request, SeatSwivel::Result::NoMotor));
      break;
    }
    const auto result = request == Msg::SwivelMove ? config_.swivel->move_to(*value, *speed)
                                                   : config_.swivel->jog(*value, *speed);
    send(result == SeatSwivel::Result::Ok ? proto::make_ok(request, 0) : swivel_error(request, result));
    break;
  }

  case Msg::SwivelZero: {
    const auto mode = proto::get_u8_at(payload, 0);
    if (payload.size() != 1 || !mode || *mode > 1) {
      bad_args("SWIVEL_ZERO needs u8 mode (0 = here, 1 = keep saved)");
      break;
    }
    if (config_.swivel == nullptr) {
      send(swivel_error(request, SeatSwivel::Result::NoMotor));
      break;
    }
    const auto result =
        *mode == 0 ? config_.swivel->set_zero_here() : config_.swivel->keep_saved_zero();
    send(result == SeatSwivel::Result::Ok ? proto::make_ok(request, 0) : swivel_error(request, result));
    break;
  }

  case Msg::SwivelSetup: {
    const auto what = proto::get_u8_at(payload, 0);
    const auto value = proto::get_u8_at(payload, 1);
    if (payload.size() != 2 || !what || !value || *what < 1 || *what > 3) {
      bad_args("SWIVEL_SETUP needs u8 what (1 direction, 2 protocol, 3 clear fault), i8 value");
      break;
    }
    if (config_.swivel == nullptr) {
      send(swivel_error(request, SeatSwivel::Result::NoMotor));
      break;
    }
    if (*what == 3) {
      config_.swivel->clear_fault();
      send(proto::make_ok(request, 0));
      break;
    }
    const auto v = static_cast<int8_t>(*value);
    const auto result = *what == 1
                            ? config_.swivel->set_direction(v)
                            : config_.swivel->confirm_protocol(static_cast<swivel::Protocol>(v));
    send(result == SeatSwivel::Result::Ok ? proto::make_ok(request, 0) : swivel_error(request, result));
    break;
  }

  case Msg::ResetFault:
    if (config_.swivel != nullptr) {
      config_.swivel->clear_fault();
    }
    reply_result(controller.reset_fault() ? Result::Ok : Result::ActuatorFailed,
                 "fault reset (a fault that comes straight back has its cause still present)");
    break;

  case Msg::Zero: {
    const auto index = proto::get_u8_at(payload, 0);
    const auto align = proto::get_u8_at(payload, 1);
    if (payload.size() != 2 || !index || !align ||
        (*index != proto::kAllPairs && !pair_from_index(*index))) {
      bad_args("ZERO needs u8 pair (0xFF = all), u8 align");
      break;
    }
    const std::optional<Pair> pair =
        *index == proto::kAllPairs ? std::nullopt : pair_from_index(*index);
    reply_result(controller.zero(pair, *align != 0) ? Result::Ok : Result::ActuatorFailed, "zero");
    break;
  }

  case Msg::SetStreaming: {
    const auto enable = proto::get_u8_at(payload, 0);
    const auto period = proto::get_u16_at(payload, 1);
    if (payload.size() != 3 || !enable || !period) {
      bad_args("SET_STREAMING needs u8 enable, u16 period_ms");
      break;
    }
    const uint16_t period_ms =
        std::clamp<uint16_t>(*period == 0 ? proto::kDefaultStreamPeriodMs : *period,
                             proto::kMinStreamPeriodMs, proto::kMaxStreamPeriodMs);
    period_ms_[static_cast<size_t>(transport)].store(period_ms);
    set_streaming(transport, *enable != 0);
    logger_.info("telemetry streaming {} on {} (period {} ms)", *enable ? "on" : "off",
                 transport == Transport::Vendor ? "WebUSB" : "CDC", period_ms);
    send(proto::make_ok(request, period_ms));
    break;
  }

  case Msg::SetSeatTilt: {
    const auto tilt = proto::get_f32_at(payload, 0);
    const auto rpm = proto::get_f32_at(payload, 4);
    if (payload.size() != 8 || !tilt || !rpm) {
      bad_args("SET_SEAT_TILT needs f32 tilt_deg, f32 rpm");
      break;
    }
    reply_result(controller.set_seat_tilt(*tilt, *rpm), "seat tilt rejected");
    break;
  }

  case Msg::SetTorqueLimit: {
    const auto permille = proto::get_u16_at(payload, 0);
    if (payload.size() != 2 || !permille) {
      bad_args("SET_TORQUE_LIMIT needs u16 permille of the rated torque");
      break;
    }
    const Result result = controller.set_torque_limit(*permille);
    if (result == Result::Ok)
      send(proto::make_ok(request, *permille));
    else
      send(error_for(request, result,
                     result == Result::OutOfLimits ? "torque limit above the device's ceiling"
                                                   : "torque limit"));
    break;
  }

  case Msg::SolveIk: {
    const auto x = proto::get_f32_at(payload, 0);
    const auto y = proto::get_f32_at(payload, 4);
    if (payload.size() != 8 || !x || !y) {
      bad_args("SOLVE_IK needs f32 x_rel, f32 y_rel");
      break;
    }
    PoseCommand pose{};
    const bool reachable = controller.solve(*x, *y, pose);
    send(build_ik_result(*x, *y, reachable, pose));
    break;
  }

  default:
    send(proto::make_error(
        request, static_cast<uint32_t>(std::make_error_code(std::errc::not_supported).value()),
        "unknown STEM message type"));
    break;
  }
}

} // namespace stem

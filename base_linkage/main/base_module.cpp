#include "base_module.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <string_view>
#include <system_error>

#include "esp_timer.h"

namespace base {

namespace proto = base_proto;
using Msg = proto::Msg;
using Result = BaseController::Result;

namespace {
uint32_t uptime_ms() { return static_cast<uint32_t>(esp_timer_get_time() / 1000); }

uint32_t errc_for(Result result) {
  std::errc errc = std::errc::invalid_argument;
  switch (result) {
  case Result::OutOfLimits:
  case Result::StepTooLarge:
    errc = std::errc::result_out_of_range;
    break;
  case Result::NotCalibrated:
  case Result::Busy:
  case Result::BrakesEngaged:
    errc = std::errc::operation_not_permitted;
    break;
  case Result::ActuatorFailed:
    errc = std::errc::io_error;
    break;
  case Result::InvalidArgument:
  case Result::Ok:
    break;
  }
  return static_cast<uint32_t>(std::make_error_code(errc).value());
}
} // namespace

BaseModule::BaseModule(const Config &config)
    : espp::BaseComponent("BaseModule", config.log_level)
    , config_(config) {}

espp::Dispatcher::ModuleInfo BaseModule::module_info() {
  return {.name = "Base Linkages",
          .app = "base_console.html",
          .description = "Lift Drive wheel linkages: 3D live pose, jog, corner / 5-bar moves",
          .protocol = "rammp.base_linkage",
          .protocol_version = proto::kProtocolVersion};
}

bool BaseModule::streaming(Transport transport) const {
  return streaming_[static_cast<size_t>(transport)].load();
}
void BaseModule::set_streaming(Transport transport, bool enable) {
  streaming_[static_cast<size_t>(transport)].store(enable);
}

std::vector<uint8_t> BaseModule::build_info(Transport transport) const {
  auto &c = config_.controller;
  const auto &cal = c.calibration();
  std::vector<uint8_t> p;
  p.push_back(proto::kProtocolVersion);
  proto::put_str(p, config_.app.project);
  proto::put_str(p, config_.app.version);
  proto::put_str(p, config_.app.build);
  proto::put_str(p, config_.app.idf);
  p.push_back(static_cast<uint8_t>(kMotors.size()));
  for (size_t i = 0; i < kMotors.size(); ++i) {
    const auto &m = kMotors[i];
    p.push_back(m.node);
    proto::put_str(p, m.name);
    p.push_back(static_cast<uint8_t>(m.role));
    p.push_back(static_cast<uint8_t>(m.linkage));
    p.push_back(static_cast<uint8_t>(m.side));
    p.push_back(m.rear ? 1 : 0);
    p.push_back(static_cast<uint8_t>(m.role == Role::Corner ? cal.corner_sign[i] : 0));
    proto::put_f32(p, m.role == Role::Corner
                          ? static_cast<float>(cal.corner_raw_ref[i])
                          : (cal.mid_zero_deg[i] ? static_cast<float>(*cal.mid_zero_deg[i]) : NAN));
  }
  proto::put_f32(p, static_cast<float>(kCornerSRef));
  proto::put_f32(p, static_cast<float>(corner::kMinS));
  proto::put_f32(p, static_cast<float>(corner::kMaxS));
  proto::put_f32(p, static_cast<float>(clearance::kMinGapMm));
  proto::put_f32(p, static_cast<float>(BaseController::kMaxStepDeg));
  proto::put_f32(p, static_cast<float>(BaseController::kMaxJogDeg));
  proto::put_u16(p, c.torque_limit());
  proto::put_u16(p, c.torque_ceiling());
  proto::put_u32(p, c.rated_torque_mnm());
  proto::put_u16(p, stream_period_ms(transport));
  p.push_back(streaming(transport) ? 1 : 0);
  proto::put_f32(p, c.speed());     // v2
  proto::put_f32(p, c.max_speed()); // v2
  proto::put_f32(p, config_.wheels.max_rpm); // v3
  for (const float v : {config_.drive.holo_v, config_.drive.holo_w_deg, config_.drive.fwd_v, config_.drive.fwd_w_deg})
    proto::put_f32(p, v); // v6
  return proto::build(Msg::Info, p);
}

std::vector<uint8_t> BaseModule::build_state_frame(Msg type, const State &state,
                                                   Transport transport) const {
  std::vector<uint8_t> p;
  proto::put_u32(p, uptime_ms());
  uint8_t flags = 0;
  if (streaming(transport))
    flags |= proto::flags::kStreaming;
  if (state.can_ok)
    flags |= proto::flags::kCanOk;
  if (state.motors_ok)
    flags |= proto::flags::kMotorsOk;
  if (state.any_moving)
    flags |= proto::flags::kMoving;
  if (state.brakes_engaged)
    flags |= proto::flags::kBrakes;
  p.push_back(flags);
  p.push_back(static_cast<uint8_t>(state.motors.size()));
  for (const auto &m : state.motors) {
    p.push_back(m.node);
    p.push_back(m.ok ? 1 : 0);
    proto::put_u16(p, m.statusword);
    proto::put_u16(p, m.error_code);
    proto::put_f32(p, m.raw_deg);
    proto::put_f32(p, m.model_deg);
    proto::put_i16(p, m.torque_permille);
    proto::put_f32(p, m.velocity_deg_s);
    p.push_back(m.sensor_ok ? 1 : 0);
    proto::put_f32(p, m.sensor_torque_nm);
    p.push_back(m.moving ? 1 : 0);
  }
  p.push_back(static_cast<uint8_t>(state.sides.size()));
  for (const auto &s : state.sides) {
    p.push_back(s.pose_valid ? 1 : 0);
    for (const double v : {s.pose.front_s, s.pose.a1, s.pose.a2, s.pose.rear_s})
      proto::put_f32(p, s.pose_valid ? static_cast<float>(v) : NAN);
    proto::put_f32(p, s.front_gap_mm);
    proto::put_f32(p, s.rear_gap_mm);
    p.push_back(s.allowed ? 1 : 0);
    proto::put_str(p, s.reason);
  }
  // v2 CAN block
  const auto &cn = state.can;
  const std::string_view cs{cn.state != nullptr ? cn.state : ""};
  p.push_back(!cn.started ? proto::can_state::kNotStarted
              : cn.bus_off ? proto::can_state::kBusOff
              : cs.find("passive") != std::string_view::npos ? proto::can_state::kErrorPassive
              : cs.find("warning") != std::string_view::npos ? proto::can_state::kErrorWarning
              : cs.find("active") != std::string_view::npos ? proto::can_state::kErrorActive
                                                             : proto::can_state::kUnknown);
  proto::put_u16(p, cn.tec);
  proto::put_u16(p, cn.rec);
  proto::put_u32(p, cn.bus_errors);
  proto::put_u32(p, cn.bus_off_count);
  proto::put_u32(p, cn.signal_errors);
  proto::put_u32(p, cn.ack_errors);
  // v3 wheel block, v4 wheel-forward block (one read of the drives for both)
  std::array<WheelTelemetry, kWheelCount> ws{};
  const bool have = static_cast<bool>(config_.wheels.snapshot);
  if (have)
    ws = config_.wheels.snapshot();
  p.push_back(have ? static_cast<uint8_t>(ws.size()) : 0);
  if (have)
    for (const auto &w : ws) {
      p.push_back(w.node);
      p.push_back(w.ok ? 1 : 0);
      p.push_back(w.enabled ? 1 : 0);
      proto::put_u16(p, w.statusword);
      proto::put_u16(p, w.error_code);
      for (const float v : {w.rpm, w.target_rpm, w.current_a, w.temperature_c})
        proto::put_f32(p, v);
    }
  p.push_back(have ? static_cast<uint8_t>(ws.size()) : 0);
  if (have)
    for (const auto &w : ws) {
      p.push_back(static_cast<uint8_t>(w.forward));
      p.push_back(w.forward_confirmed ? 1 : 0);
    }
  p.push_back(have ? static_cast<uint8_t>(ws.size()) : 0); // v5
  if (have)
    for (const auto &w : ws)
      proto::put_f32(p, w.position_deg);
  // v6 drive block
  p.push_back(config_.drive.status ? 1 : 0);
  if (config_.drive.status) {
    const auto d = config_.drive.status();
    for (const uint8_t b : {d.mode, d.state, d.source, d.joystick}) p.push_back(b);
    for (const float v : {d.vx, d.vy, d.wz_deg, d.v_cap, d.w_cap_deg, d.scale}) proto::put_f32(p, v);
    proto::put_str(p, d.holo_why);
    proto::put_str(p, d.fwd_why);
    proto::put_str(p, d.last_stop);
  }
  return proto::build(type, p);
}

void BaseModule::handle_frame(const espp::stream_frame::Frame &frame, Transport transport,
                              const send_fn &send) {
  auto &c = config_.controller;
  const auto request = static_cast<Msg>(frame.type);
  const std::span<const uint8_t> payload = frame.payload;
  auto bad_args = [&](const char *expected) {
    send(proto::make_error(
        request, static_cast<uint32_t>(std::make_error_code(std::errc::invalid_argument).value()),
        expected));
  };
  auto reply = [&](Result result, const std::string &why) {
    if (result == Result::Ok)
      send(proto::make_ok(request, 0));
    else
      send(proto::make_error(request, errc_for(result),
                             std::string(BaseController::to_string(result)) +
                                 (why.empty() ? "" : ": " + why)));
  };
  auto reply_bool = [&](bool ok, const char *what) {
    reply(ok ? Result::Ok : Result::ActuatorFailed, ok ? "" : what);
  };
  std::string why;

  switch (request) {
  case Msg::GetInfo:
    send(build_info(transport));
    break;
  case Msg::GetState:
    send(build_state_frame(Msg::State, c.snapshot(), transport));
    break;
  case Msg::Stop:
    if (config_.drive.stop)
      config_.drive.stop("STOP");
    if (config_.wheels.stop)
      config_.wheels.stop();
    {
      const bool ok = c.stop();
      if (config_.on_stop)
        config_.on_stop(); // the chair build: the seat too
      reply_bool(ok, "a drive did not confirm the halt (see the device log)");
    }
    break;
  case Msg::EngageBrakes: {
    // payload 1: the whole chair (base + seat) in the same instant, when the build has a seat
    const bool chair = payload.size() == 1 && payload[0] == 1 && config_.engage_chair;
    if (config_.drive.off)
      config_.drive.off("Engage brakes (console)");
    if (config_.wheels.off)
      config_.wheels.off();
    reply_bool(chair ? config_.engage_chair() : c.engage_brakes(),
               "a drive did not confirm - cut power if anything moves");
    break;
  }
  case Msg::ReleaseBrakes:
    if (payload.size() == 1 && payload[0] == 1 && config_.release_chair) {
      std::string chair_why;
      const bool ok = config_.release_chair(chair_why);
      reply(ok ? Result::Ok : Result::ActuatorFailed, ok ? "" : chair_why);
    } else {
      reply_bool(c.release_brakes(), "a motor could not be enabled under a confirmed torque limit; every brake engaged again");
    }
    break;
  case Msg::DisableAll:
    if (config_.drive.off)
      config_.drive.off("Disable all (console)");
    if (config_.wheels.off)
      config_.wheels.off();
    reply_bool(c.disable_all(), "a drive did not confirm");
    break;
  case Msg::Wave: {
    const auto action = proto::get_u8_at(payload, 0);
    if (!action || payload.size() > 2 || !config_.wave) {
      bad_args("WAVE needs u8 action (and u8 waves); chair build only");
      break;
    }
    std::string err;
    const uint32_t value = config_.wave(*action, proto::get_u8_at(payload, 1).value_or(3), err);
    if (err.empty())
      send(proto::make_ok(request, value));
    else
      send(proto::make_error(request, errc_for(Result::Busy), err));
    break;
  }
  case Msg::ReleaseOne: {
    const auto node = proto::get_u8_at(payload, 0);
    if (payload.size() != 1 || !node) {
      bad_args("RELEASE_ONE needs u8 node");
      break;
    }
    reply(c.release_motor(*node, why), why);
    break;
  }
  case Msg::Disable: {
    const auto node = proto::get_u8_at(payload, 0);
    if (payload.size() != 1 || !node) {
      bad_args("DISABLE needs u8 node");
      break;
    }
    reply_bool(c.disable(*node), "drive did not confirm");
    break;
  }
  case Msg::Jog: {
    const auto node = proto::get_u8_at(payload, 0);
    const auto deg = proto::get_f32_at(payload, 1);
    if (payload.size() != 5 || !node || !deg) {
      bad_args("JOG needs u8 node, f32 deg");
      break;
    }
    reply(c.jog(*node, *deg, why), why);
    break;
  }
  case Msg::Scan: {
    const auto a = proto::get_u8_at(payload, 0), b = proto::get_u8_at(payload, 1);
    if (payload.size() != 2 || !a || !b || !config_.wheels.scan) {
      bad_args("SCAN needs u8 first, u8 last node");
      break;
    }
    const auto hits = config_.wheels.scan(*a, *b);
    std::vector<uint8_t> out;
    out.push_back(static_cast<uint8_t>(hits.size()));
    for (const auto &h : hits) {
      out.push_back(h.node);
      proto::put_u32(out, h.device_type);
      out.push_back(h.vendor_ok ? 1 : 0);
      proto::put_u32(out, h.vendor);
    }
    send(proto::build(Msg::ScanResult, out));
    break;
  }
  case Msg::WheelSpin: {
    const auto w = proto::get_u8_at(payload, 0);
    const auto rpm = proto::get_f32_at(payload, 1);
    if (payload.size() != 5 || !w || !rpm || !config_.wheels.spin) {
      bad_args("WHEEL_SPIN needs u8 wheel (0 FL .. 5 RR), f32 rpm");
      break;
    }
    const auto err = config_.wheels.spin(*w, *rpm);
    if (err.empty())
      send(proto::make_ok(request, 0));
    else
      send(proto::make_error(request, static_cast<uint32_t>(std::make_error_code(std::errc::operation_not_permitted).value()), err));
    break;
  }
  case Msg::WheelForward: {
    const auto w = proto::get_u8_at(payload, 0);
    const auto s = proto::get_u8_at(payload, 1);
    if (payload.size() != 2 || !w || !s || !config_.wheels.set_forward) {
      bad_args("WHEEL_FORWARD needs u8 wheel (0 FL .. 5 RR), i8 sign (+1, -1, 0)");
      break;
    }
    const auto err = config_.wheels.set_forward(*w, static_cast<int8_t>(*s));
    if (err.empty())
      send(proto::make_ok(request, 0));
    else
      send(proto::make_error(request, static_cast<uint32_t>(std::make_error_code(std::errc::operation_not_permitted).value()), err));
    break;
  }
  case Msg::DriveMode: {
    const auto mode = proto::get_u8_at(payload, 0);
    if (payload.size() != 1 || !mode || *mode > 3 || !config_.drive.set_mode) {
      bad_args("DRIVE_MODE needs u8 0 off / 1 holonomic / 2 forward drive / 3 auto");
      break;
    }
    const auto err = config_.drive.set_mode(*mode);
    if (err.empty())
      send(proto::make_ok(request, 0));
    else
      send(proto::make_error(request, static_cast<uint32_t>(std::make_error_code(std::errc::operation_not_permitted).value()), err));
    break;
  }
  case Msg::DriveCmd: {
    const auto x = proto::get_f32_at(payload, 0), y = proto::get_f32_at(payload, 4), tw = proto::get_f32_at(payload, 8);
    if (payload.size() != 12 || !x || !y || !tw || !config_.drive.command) {
      bad_args("DRIVE_CMD needs f32 x, f32 y, f32 twist");
      break;
    }
    const auto err = config_.drive.command(*x, *y, *tw);
    if (!err.empty()) // success is silent: the console streams this at 10 Hz
      send(proto::make_error(request, static_cast<uint32_t>(std::make_error_code(std::errc::operation_not_permitted).value()), err));
    break;
  }
  case Msg::WheelsOff:
    if (config_.drive.off)
      config_.drive.off("Wheels off (console)");
    reply_bool(config_.wheels.off ? config_.wheels.off() : true, "a wheel drive did not confirm");
    break;
  case Msg::MoveLevel: {
    const auto y = proto::get_f32_at(payload, 0), v = proto::get_f32_at(payload, 4);
    const auto xl = proto::get_f32_at(payload, 8), xr = proto::get_f32_at(payload, 12);
    if (payload.size() != 16 || !y || !v || !xl || !xr) {
      bad_args("MOVE_LEVEL needs f32 wheel-bottom y mm, f32 mm/s, f32 middle axle x left mm, f32 right mm");
      break;
    }
    reply(c.move_level(*y, *v, *xl, *xr, why), why);
    break;
  }
  case Msg::SetSpeed: {
    const auto v = proto::get_f32_at(payload, 0);
    if (payload.size() != 4 || !v) {
      bad_args("SET_SPEED needs f32 deg/s");
      break;
    }
    const auto r = c.set_speed(*v);
    if (r == Result::Ok)
      send(proto::make_ok(request, static_cast<uint32_t>(std::lround(*v * 100.0f))));
    else
      reply(r, "ceiling " + std::to_string(static_cast<int>(c.max_speed())) + " deg/s");
    break;
  }
  case Msg::MoveCorner: {
    const auto corner = proto::get_u8_at(payload, 0);
    const auto s = proto::get_f32_at(payload, 1);
    const auto scale = payload.size() == 9 ? proto::get_f32_at(payload, 5) : std::optional<float>(1.0f);
    if ((payload.size() != 5 && payload.size() != 9) || !corner || !s || !scale) {
      bad_args("MOVE_CORNER needs u8 corner (0 FL, 1 FR, 2 RL, 3 RR), f32 s [, f32 speed scale 0..1]");
      break;
    }
    reply(c.move_corner(*corner, *s, why, *scale), why);
    break;
  }
  case Msg::MoveMid: {
    const auto side = proto::get_u8_at(payload, 0);
    const auto a1 = proto::get_f32_at(payload, 1);
    const auto a2 = proto::get_f32_at(payload, 5);
    const auto scale = payload.size() == 13 ? proto::get_f32_at(payload, 9) : std::optional<float>(1.0f);
    if ((payload.size() != 9 && payload.size() != 13) || !side || *side > 1 || !a1 || !a2 || !scale) {
      bad_args("MOVE_MID needs u8 side (0 left, 1 right), f32 a1, f32 a2 [, f32 speed scale 0..1]");
      break;
    }
    reply(c.move_mid(static_cast<Side>(*side), *a1, *a2, why, *scale), why);
    break;
  }
  case Msg::CheckSide: {
    const auto side = proto::get_u8_at(payload, 0);
    const auto fs = proto::get_f32_at(payload, 1);
    const auto a1 = proto::get_f32_at(payload, 5);
    const auto a2 = proto::get_f32_at(payload, 9);
    const auto rs = proto::get_f32_at(payload, 13);
    if (payload.size() != 17 || !side || *side > 1 || !fs || !a1 || !a2 || !rs) {
      bad_args("CHECK_SIDE needs u8 side, f32 front_s, f32 a1, f32 a2, f32 rear_s");
      break;
    }
    reply(c.check(static_cast<Side>(*side), {*fs, *a1, *a2, *rs}, why), why);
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
    send(proto::make_ok(request, period_ms));
    break;
  }
  case Msg::SetTorqueLimit: {
    const auto permille = proto::get_u16_at(payload, 0);
    if (payload.size() != 2 || !permille) {
      bad_args("SET_TORQUE_LIMIT needs u16 permille");
      break;
    }
    const Result r = c.set_torque_limit(*permille);
    if (r == Result::Ok)
      send(proto::make_ok(request, *permille));
    else
      reply(r, r == Result::OutOfLimits ? "above the device's ceiling (menuconfig)" : "");
    break;
  }
  case Msg::SetCornerSign: {
    const auto node = proto::get_u8_at(payload, 0);
    const auto sign = proto::get_u8_at(payload, 1);
    if (payload.size() != 2 || !node || !sign) {
      bad_args("SET_CORNER_SIGN needs u8 node, i8 sign");
      break;
    }
    reply(c.set_corner_sign(*node, static_cast<int8_t>(*sign), why), why);
    break;
  }
  case Msg::SetCornerRef: {
    const auto node = proto::get_u8_at(payload, 0);
    const auto s = proto::get_f32_at(payload, 1);
    if (payload.size() != 5 || !node || !s) {
      bad_args("SET_CORNER_REF needs u8 node, f32 s");
      break;
    }
    reply(c.set_corner_reference(*node, *s, why), why);
    break;
  }
  case Msg::ResetFault: {
    const bool wheels_ok = config_.wheels.reset_fault ? config_.wheels.reset_fault() : true;
    reply_bool(c.reset_fault() && wheels_ok, "a fault that comes straight back has its cause still present");
    break;
  }
  default:
    send(proto::make_error(
        request, static_cast<uint32_t>(std::make_error_code(std::errc::not_supported).value()),
        "unknown base-linkage message type"));
    break;
  }
}

} // namespace base

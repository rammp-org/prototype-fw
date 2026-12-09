#pragma once

// CalibrationService: the eyou.calibration protocol (calibration_protocol.hpp)
// as a dispatcher module around the shared CalibrationRunner. One instance per
// transport (vendor / CDC), like EyouService. The application's poll loop calls
// on_poll() every period; a CAL_STATUS goes out whenever the runner's status
// changed (and once a second while a calibration runs).

#include <chrono>
#include <cstdint>
#include <functional>
#include <span>
#include <string>
#include <string_view>
#include <system_error>

#include "base_component.hpp"
#include "calibration_protocol.hpp"
#include "calibration_runner.hpp"
#include "dispatcher.hpp"
#include "stream_frame.hpp"

class CalibrationService : public espp::BaseComponent {
public:
  using send_fn = std::function<void(std::span<const uint8_t> frame)>;
  struct Config {
    send_fn send{nullptr};
    uint8_t module{cal_protocol::kModuleId};
    espp::Logger::Verbosity log_level{espp::Logger::Verbosity::WARN};
  };

  CalibrationService(CalibrationRunner &runner, const Config &config)
      : espp::BaseComponent("CalibrationService", config.log_level)
      , runner_(runner)
      , config_(config) {}

  uint8_t module_id() const { return config_.module; }

  espp::Dispatcher::ModuleInfo module_info() const {
    return {.name = "Eyou stand calibration",
            .app = "eyou_calibration_console.html",
            .description = "One-click arm-and-plate zeroing of an Eyou actuator on the stand",
            .protocol = cal_protocol::kProtocol,
            .protocol_version = cal_protocol::kProtocolVersion};
  }

  void handle(const espp::stream_frame::Frame &frame) {
    if (frame.module != module_id() || frame.is_reply())
      return;
    const auto type = frame.type;
    switch (static_cast<cal_protocol::Request>(type)) {
    case cal_protocol::Request::GetStatus:
      send_status();
      return;
    case cal_protocol::Request::Start: {
      const auto cfg = cal_protocol::Config::parse(frame.payload);
      if (!cfg) {
        send_error(type, std::errc::invalid_argument, "short payload");
        return;
      }
      const auto why = runner_.start(*cfg);
      if (!why.empty()) {
        send_error(type, std::errc::operation_not_permitted, why);
        return;
      }
      send_ok(type);
      return;
    }
    case cal_protocol::Request::Abort:
      runner_.abort();
      send_ok(type);
      return;
    default:
      send_error(type, std::errc::not_supported, "unknown calibration message");
      return;
    }
  }

  /// Call every poll period (any task; it only transmits).
  void on_poll() {
    const auto v = runner_.version();
    const auto now = std::chrono::steady_clock::now();
    const bool changed = v != last_version_;
    const bool heartbeat = runner_.busy() && now - last_sent_ > std::chrono::seconds(1);
    if (!changed && !heartbeat)
      return;
    last_version_ = v;
    last_sent_ = now;
    send_status();
  }

private:
  void send_status() {
    send(cal_protocol::Reply::Status, runner_.status().serialize());
  }
  void send_ok(uint8_t request_type) {
    send(cal_protocol::Reply::Ok, eyou_protocol::make_ok_payload(request_type));
  }
  void send_error(uint8_t request_type, std::errc errc, std::string_view context) {
    logger_.warn("{}", context);
    send(cal_protocol::Reply::Error,
         eyou_protocol::make_error_payload(request_type,
                                           static_cast<uint32_t>(std::make_error_code(errc).value()),
                                           std::string(context)));
  }
  void send(cal_protocol::Reply type, std::span<const uint8_t> payload) {
    if (!config_.send)
      return;
    const auto t = static_cast<uint8_t>(type);
    config_.send(espp::stream_frame::build_frame(true, module_id(), t, payload));
  }

  CalibrationRunner &runner_;
  Config config_;
  uint32_t last_version_{0xFFFFFFFF};
  std::chrono::steady_clock::time_point last_sent_{};
};

static_assert(espp::DispatcherModuleConcept<CalibrationService>);

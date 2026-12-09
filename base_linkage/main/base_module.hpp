#pragma once

// The base-linkage dispatcher module (module 8): decodes base_proto request frames,
// drives the BaseController and encodes the replies / telemetry. Transport
// agnostic, same design as STEM_V3/main/stem_module.hpp.

#include <array>
#include <atomic>
#include <functional>
#include <span>
#include <string>
#include <vector>

#include "base_component.hpp"
#include "base_controller.hpp"
#include "wheel_types.hpp"
#include "base_protocol.hpp"
#include "dispatcher.hpp"

namespace base {

class BaseModule : public espp::BaseComponent {
public:
  using send_fn = std::function<bool(std::span<const uint8_t>)>;

  enum class Transport : uint8_t { Vendor = 0, Cdc = 1 };
  static constexpr size_t kTransportCount = 2;

  struct AppInfo {
    std::string project;
    std::string version;
    std::string build;
    std::string idf;
  };

  struct Config {
    BaseController &controller;
    AppInfo app{};
    espp::Logger::Verbosity log_level{espp::Logger::Verbosity::INFO};
    WheelHooks wheels{}; ///< the hub-wheel drives (optional)
    DriveHooks drive{};  ///< driving (optional)
    /// Optional: run after a console STOP stopped the base (the chair build stops the seat).
    std::function<void()> on_stop{nullptr};
    /// Optional: the chair wave (wave_runner.hpp). Returns the status word; `err` = a refusal.
    std::function<uint32_t(uint8_t action, uint8_t waves, std::string &err)> wave{nullptr};
    /// Optional (the chair build, 2026-12-08): EngageBrakes / ReleaseBrakes with payload 1 switch
    /// the base's and the seat's drives in the same instant (the chair console's "both" buttons).
    std::function<bool()> engage_chair{nullptr};
    std::function<bool(std::string &why)> release_chair{nullptr};
  };

  explicit BaseModule(const Config &config);

  static espp::Dispatcher::ModuleInfo module_info();

  void handle_frame(const espp::stream_frame::Frame &frame, Transport transport,
                    const send_fn &send);

  bool streaming(Transport transport) const;
  void set_streaming(Transport transport, bool enable);
  uint16_t stream_period_ms(Transport transport) const {
    const uint16_t period = period_ms_[static_cast<size_t>(transport)].load();
    return period == 0 ? base_proto::kDefaultStreamPeriodMs : period;
  }

  std::vector<uint8_t> build_state_frame(base_proto::Msg type, const State &state,
                                         Transport transport) const;

private:
  std::vector<uint8_t> build_info(Transport transport) const;

  Config config_;
  std::array<std::atomic<bool>, kTransportCount> streaming_{};
  std::array<std::atomic<uint16_t>, kTransportCount> period_ms_{};
};

} // namespace base

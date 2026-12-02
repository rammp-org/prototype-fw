#include "joystick_link.hpp"

#include <cmath>

namespace base {

JoystickLink::JoystickLink(const Config &config)
    : espp::BaseComponent("Joystick", config.log_level)
    , config_(config)
    , logic_(config.drive) {}

JoystickLink::~JoystickLink() { teardown(); }

void JoystickLink::teardown() {
  publish_timer_.reset();
  twist_sub_.reset();
  drive_sub_.reset();
  status_pub_.reset();
  participant_.reset();
}

bool JoystickLink::start(const std::string &interface_address) {
  participant_ = std::make_unique<espp::RtpsParticipant>(espp::RtpsParticipant::Config{
      .interface_address = interface_address,
      .on_publisher_matched = [this]() { logger_.info("HMI matched (reader)"); },
      .on_subscriber_matched = [this]() { logger_.info("HMI matched (writer)"); },
      .log_level = espp::Logger::Verbosity::WARN,
  });
  if (!participant_->start()) {
    logger_.error("RTPS participant did not start on {}", interface_address);
    participant_.reset();
    return false;
  }
  status_pub_ = std::make_unique<espp::Publisher<wire::MibStatusV0>>(
      *participant_, espp::Publisher<wire::MibStatusV0>::Config{.topic = MIB::kMibStatus.name,
                                                             .type_name = MIB::kMibStatus.type});
  twist_sub_ = std::make_unique<espp::Subscriber<rammp::XYTwist>>(
      *participant_, espp::Subscriber<rammp::XYTwist>::Config{
                         .topic = rammp::kJoystickXYTwist.name,
                         .type_name = rammp::kJoystickXYTwist.type,
                         .on_message = [this](const rammp::XYTwist &m) {
                           if (const auto e = logic_.twist(m); !e.empty())
                             logger_.warn_rate_limited("{}", e);
                         }});
  drive_sub_ = std::make_unique<espp::Subscriber<rammp::DriveCommand>>(
      *participant_, espp::Subscriber<rammp::DriveCommand>::Config{
                         .topic = rammp::kJoystickDriveCommand.name,
                         .type_name = rammp::kJoystickDriveCommand.type,
                         .on_message = [this](const rammp::DriveCommand &m) { logger_.info("{}", logic_.drive_command(m)); }});
  if (!status_pub_->is_valid() || !twist_sub_->is_valid() || !drive_sub_->is_valid()) {
    logger_.error("RTPS endpoints not created (raise CONFIG_RTPS_LIMIT_NUM_* ?)");
    teardown();
    return false;
  }
  publish_timer_ = std::make_unique<espp::Timer>(espp::Timer::Config{
      .name = "mib_status",
      .period = config_.publish_period,
      .callback = [this]() { return publish_step(); },
      .stack_size_bytes = 8192,
      .log_level = espp::Logger::Verbosity::WARN,
  });
  logger_.info("RTPS up on {}: sub {} / {}, pub {}", interface_address, rammp::kJoystickXYTwist.name,
               rammp::kJoystickDriveCommand.name, MIB::kMibStatus.name);
  return true;
}

bool JoystickLink::publish_step() {
  status_pub_->publish(logic_.status());
  return false; // keep the timer
}

} // namespace base

#include "joystick_link.hpp"

#include <cmath>

#if defined(ESP_PLATFORM)
#include "esp_heap_caps.h"
#endif

namespace base {

JoystickLink::JoystickLink(const Config &config)
    : espp::BaseComponent("Joystick", config.log_level)
    , config_(config)
    , logic_(config.drive, config.pose, config.on_disable, config.seat) {
  if (config_.seat)
    config_.seat->set_blocked([this] { return logic_.seat_blocked(); });
}

JoystickLink::~JoystickLink() { teardown(); }

void JoystickLink::teardown() {
  seat_timer_.reset();
  brake_task_.reset();
  brake_sub_.reset();
  seat_sub_.reset();
  seat_pub_.reset();
  base_timer_.reset();
  pose_sub_.reset();
  base_pub_.reset();
  publish_timer_.reset();
  twist_sub_.reset();
  drive_sub_.reset();
  status_pub_.reset();
  participant_.reset();
}

bool JoystickLink::start(const std::string &interface_address) {
  participant_ = std::make_unique<espp::RtpsParticipant>(espp::RtpsParticipant::Config{
      .interface_address = interface_address,
      // espp's own comments disagree on which is which: count them, don't read them
      .on_publisher_matched = [this]() { logger_.info("HMI matched (publisher event)"); },
      .on_subscriber_matched = [this]() { logger_.info("HMI matched (subscriber event)"); },
      .log_level = espp::Logger::Verbosity::WARN,
  });
  if (!participant_->start()) {
    logger_.error("RTPS participant did not start on {}", interface_address);
    participant_.reset();
    return false;
  }
  status_pub_ = std::make_unique<espp::Publisher<rammp::MibStatus>>(
      *participant_, espp::Publisher<rammp::MibStatus>::Config{.topic = rammp::kMibStatus.name,
                                                             .type_name = rammp::kMibStatus.type});
  twist_sub_ = std::make_unique<espp::Subscriber<rammp::XYTwist>>(
      *participant_, espp::Subscriber<rammp::XYTwist>::Config{
                         .topic = rammp::kJoystickXYTwist.name,
                         .type_name = rammp::kJoystickXYTwist.type,
                         .on_message = [this](const rammp::XYTwist &m) {
                           ++heard_twist_;
                           if (first_twist_.exchange(false))
                             logger_.info("first XYTwist from the HMI");
                           if (const auto e = logic_.twist(m); !e.empty())
                             logger_.warn_rate_limited("{}", e);
                         }});
  drive_sub_ = std::make_unique<espp::Subscriber<rammp::DriveCommand>>(
      *participant_, espp::Subscriber<rammp::DriveCommand>::Config{
                         .topic = rammp::kDriveCommand.name,
                         .type_name = rammp::kDriveCommand.type,
                         .on_message = [this](const rammp::DriveCommand &m) {
                           ++heard_drive_;
                           logger_.info("{}", logic_.drive_command(m));
                         }});
  base_pub_ = std::make_unique<espp::Publisher<rammp::BaseStatus>>(
      *participant_, espp::Publisher<rammp::BaseStatus>::Config{.topic = rammp::kMibBaseStatus.name,
                                                              .type_name = rammp::kMibBaseStatus.type});
  pose_sub_ = std::make_unique<espp::Subscriber<rammp::BasePoseCommand>>(
      *participant_, espp::Subscriber<rammp::BasePoseCommand>::Config{
                         .topic = rammp::kJoystickBasePoseCommand.name,
                         .type_name = rammp::kJoystickBasePoseCommand.type,
                         .on_message = [this](const rammp::BasePoseCommand &m) {
                           ++heard_pose_;
                           if (first_pose_.exchange(false))
                             logger_.info("first BasePoseCommand from the HMI");
                           if (const auto e = logic_.pose_command(m); !e.empty())
                             logger_.warn_rate_limited("{}", e); // once per press (then the mode is off)
                         }});
  brake_sub_ = std::make_unique<espp::Subscriber<rammp::BaseCommand>>(
      *participant_, espp::Subscriber<rammp::BaseCommand>::Config{
                         .topic = rammp::kJoystickBaseCommand.name,
                         .type_name = rammp::kJoystickBaseCommand.type,
                         .on_message = [this](const rammp::BaseCommand &m) {
                           ++heard_brake_;
                           base_command(m);
                         }});
  bool seat_ok = true;
  if (config_.seat) {
    seat_pub_ = std::make_unique<espp::Publisher<rammp::SeatMoveStatus>>(
        *participant_, espp::Publisher<rammp::SeatMoveStatus>::Config{.topic = rammp::kMibSeatMoveStatus.name,
                                                                    .type_name = rammp::kMibSeatMoveStatus.type});
    seat_sub_ = std::make_unique<espp::Subscriber<rammp::SeatMoveCommand>>(
        *participant_, espp::Subscriber<rammp::SeatMoveCommand>::Config{
                           .topic = rammp::kJoystickSeatMoveCommand.name,
                           .type_name = rammp::kJoystickSeatMoveCommand.type,
                           .on_message = [this](const rammp::SeatMoveCommand &m) {
                             ++heard_seat_;
                             if (const auto line = config_.seat->command(m); !line.empty())
                               logger_.info("{}", line);
                           }});
    seat_ok = seat_pub_->is_valid() && seat_sub_->is_valid();
  }
  if (!status_pub_->is_valid() || !twist_sub_->is_valid() || !drive_sub_->is_valid() || !base_pub_->is_valid() ||
      !pose_sub_->is_valid() || !brake_sub_->is_valid() || !seat_ok) {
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
  base_timer_ = std::make_unique<espp::Timer>(espp::Timer::Config{
      .name = "base_status",
      .period = config_.base_status_period,
      .callback = [this]() {
        base_pub_->publish(logic_.base_status());
        if (seat_pub_)
          seat_pub_->publish(config_.seat->status());
        return false;
      },
      .stack_size_bytes = 8192,
      .log_level = espp::Logger::Verbosity::WARN,
  });
  if (config_.seat)
    seat_timer_ = std::make_unique<espp::Timer>(espp::Timer::Config{
        .name = "seat_moves",
        .period = std::chrono::milliseconds(100),
        .callback = [this]() {
          if (const auto line = config_.seat->tick(); !line.empty())
            logger_.info("{}", line);
          return false;
        },
        .stack_size_bytes = 6144,
        .log_level = espp::Logger::Verbosity::WARN,
    });
  // RELEASE_BRAKES blocks while every drive switches on: never on the RTPS task
  brake_task_ = std::make_unique<espp::Task>(espp::Task::Config{
      .callback = [this](std::mutex &m, std::condition_variable &cv) -> bool {
        {
          std::unique_lock l(brake_mutex_);
          brake_cv_.wait_for(l, std::chrono::milliseconds(200), [this] { return release_wanted_; });
          if (!release_wanted_)
            return false;
          release_wanted_ = false;
        }
        std::string why;
        const bool ok = config_.release_brakes ? config_.release_brakes(why) : false;
        if (!config_.release_brakes)
          why = "not available on this build";
        logic_.release_done(ok, why);
        if (ok)
          logger_.info("brakes released (HMI): every drive holding");
        else
          logger_.warn("brake release (HMI) failed: {}", why);
        return false;
      },
      .task_config = {.name = "hmi_brakes", .stack_size_bytes = 8192},
  });
  brake_task_->start();
  logger_.info("RTPS up on {}: sub {} / {} / {} / {}{}, pub {} / {}{}", interface_address,
               rammp::kJoystickXYTwist.name, rammp::kDriveCommand.name, rammp::kJoystickBasePoseCommand.name,
               rammp::kJoystickBaseCommand.name, config_.seat ? " / seat moves" : "", rammp::kMibStatus.name,
               rammp::kMibBaseStatus.name, config_.seat ? " / seat status" : "");
  return true;
}

void JoystickLink::base_command(const rammp::BaseCommand &m) {
  std::string line;
  switch (logic_.base_command(m, line)) {
  case JoystickLogic::BrakeAction::Engage:
    logger_.warn("{}", line);
    if (config_.pose)
      config_.pose->stop("brakes engaged");
    if (config_.seat)
      config_.seat->stop("BRAKES ENGAGED");
    config_.drive.off("brakes engaged (HMI)"); // brakes on: every drive off, the wheels too
    if (config_.engage_brakes)
      config_.engage_brakes();
    logic_.engaged();
    return;
  case JoystickLogic::BrakeAction::Release: {
    logger_.info("{}", line);
    std::lock_guard l(brake_mutex_);
    release_wanted_ = true;
    brake_cv_.notify_all();
    return;
  }
  default:
    if (!line.empty())
      logger_.info("{}", line);
    return;
  }
}

bool JoystickLink::publish_step() {
  status_pub_->publish(logic_.status());
  if (++publish_count_ % kHeardLogEvery == 0) {
    // what arrived, what discovery paired (HMI writers to our 3 readers, HMI readers to our 2
    // writers), and the internal RAM left: 0 messages with everything paired points below our code
    size_t heap_kb = 0, heap_min_kb = 0;
#if defined(ESP_PLATFORM)
    heap_kb = heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024;
    heap_min_kb = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL) / 1024;
#endif
    const auto &p = *participant_;
    logger_.info("link check, last 10 s from the HMI: {} XYTwist, {} DriveCommand, {} BasePoseCommand, "
                 "{} BaseCommand, {} SeatMoveCommand | "
                 "paired: HMI writers {}/{}/{}, HMI readers {}/{} | internal RAM {} KB free (lowest {} KB)",
                 heard_twist_.exchange(0), heard_drive_.exchange(0), heard_pose_.exchange(0),
                 heard_brake_.exchange(0), heard_seat_.exchange(0),
                 p.matched_writers(rammp::kJoystickXYTwist.name), p.matched_writers(rammp::kDriveCommand.name),
                 p.matched_writers(rammp::kJoystickBasePoseCommand.name), p.matched_readers(rammp::kMibStatus.name),
                 p.matched_readers(rammp::kMibBaseStatus.name), heap_kb, heap_min_kb);
  }
  return false; // keep the timer
}

} // namespace base

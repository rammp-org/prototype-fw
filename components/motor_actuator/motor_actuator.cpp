#include "motor_actuator.hpp"

#include <string_view>

#include <array>

#include <algorithm>
#include <cmath>
#include <mutex>

namespace {
constexpr size_t kPacketLength = 8;
}

MotorCanBus::MotorCanBus(gpio_num_t rx_gpio, gpio_num_t tx_gpio)
    : espp::BaseComponent("MotorCanBus", espp::Logger::Verbosity::INFO)
    , owned_bus_(std::make_unique<CanBus>(rx_gpio, tx_gpio))
    , bus_(owned_bus_.get()) {}

MotorCanBus::MotorCanBus(CanBus &bus, std::vector<uint8_t> motor_ids)
    : espp::BaseComponent("MotorCanBus", espp::Logger::Verbosity::INFO)
    , bus_(&bus)
    , motor_ids_(std::move(motor_ids)) {}

MotorCanBus::~MotorCanBus() {
  if (receive_queue_ != nullptr) {
    if (bus_ != nullptr) {
      bus_->unregister_receiver(receive_queue_); // the RX ISR must not see a deleted queue
    }
    vQueueDelete(receive_queue_);
  }
}

bool MotorCanBus::register_receivers() {
  if (receivers_registered_ || bus_ == nullptr || receive_queue_ == nullptr) {
    return receivers_registered_;
  }
  if (motor_ids_.empty()) {
    for (uint32_t motor_id = 1; motor_id <= 32; ++motor_id) {
      if (!bus_->register_receiver(0x240 + motor_id, receive_queue_)) {
        return false;
      }
    }
  } else {
    // V3 replies on 0x240 + id, V2 on 0x140 + id (the command id): listen on both
    for (const uint8_t motor_id : motor_ids_) {
      if (!bus_->register_receiver(0x240u + motor_id, receive_queue_) ||
          !bus_->register_receiver(0x140u + motor_id, receive_queue_)) {
        return false;
      }
    }
  }
  if (!bus_->register_receiver(0x300, receive_queue_)) {
    return false;
  }
  receivers_registered_ = true;
  return true;
}

bool MotorCanBus::start(uint32_t bitrate) {
  std::lock_guard<std::mutex> lock(transaction_mutex_);
  if (bus_ == nullptr) {
    return false;
  }
  if (receive_queue_ == nullptr) {
    receive_queue_ = xQueueCreate(32, sizeof(CanFrame));
  }
  if (receive_queue_ == nullptr) {
    logger_.error("Failed to create CAN receive queue");
    return false;
  }
  if (!register_receivers()) {
    logger_.error("Failed to register motor CAN receivers");
    return false;
  }
  if (!bus_->start(bitrate)) {
    logger_.error("Failed to start shared CAN bus");
    return false;
  }
  return true;
}

bool MotorCanBus::send(const MotorPacket &command) {
  std::lock_guard<std::mutex> lock(transaction_mutex_);
  // Fire-and-forget: enqueue non-blocking, drop if the TX queue is full. A
  // set-point that is dropped or still queued is superseded by the next tick;
  // a mode transition that must not let a queued set-point run after its stop
  // calls flush_pending() first.
  return send_unlocked(command, /*wait_for_queue_space=*/false);
}

bool MotorCanBus::flush_pending() {
  std::lock_guard<std::mutex> lock(transaction_mutex_);
  if (bus_ == nullptr) {
    return false;
  }
  // The shared bus drains its (bounded) TX backlog; the caller's stop frames
  // then go out on an empty queue with nothing older behind them.
  return bus_->flush_pending();
}

bool MotorCanBus::send_unlocked(const MotorPacket &command, bool wait_for_queue_space) {
  if (bus_ == nullptr) {
    logger_.error("Motor CAN is not started");
    return false;
  }
  if (command.id < 1 || command.id > 32 || command.length > kPacketLength) {
    logger_.error("Invalid CAN motor packet: id={}, length={}", command.id, command.length);
    return false;
  }
  const CanFrame frame{
      .id = command.data[0] == 0x79 ? 0x300u : 0x140u + command.id,
      .dlc = static_cast<uint8_t>(command.length),
      .data = command.data,
  };
  // CanBus::send() never waits on wire completion (see its TX ring); a dropped
  // fire-and-forget set-point is expected when nothing drains the bus and is
  // superseded by the next tick, so only the request path reports failures.
  if (!bus_->send(frame, wait_for_queue_space)) {
    if (wait_for_queue_space) {
      logger_.error("Motor CAN transmit failed");
    }
    return false;
  }
  return true;
}

bool MotorCanBus::request(const MotorPacket &command, MotorPacket &response, uint32_t timeout_ms) {
  std::lock_guard<std::mutex> lock(transaction_mutex_);
  if (receive_queue_ == nullptr) {
    logger_.error("Motor CAN is not started");
    return false;
  }
  CanFrame frame{};
  while (xQueueReceive(receive_queue_, &frame, 0) == pdTRUE) {
  }
  if (!send_unlocked(command)) {
    return false;
  }

  const TickType_t start_tick = xTaskGetTickCount();
  const TickType_t timeout_ticks = pdMS_TO_TICKS(timeout_ms);
  while (xTaskGetTickCount() - start_tick < timeout_ticks) {
    const TickType_t elapsed = xTaskGetTickCount() - start_tick;
    if (xQueueReceive(receive_queue_, &frame, timeout_ticks - elapsed) != pdTRUE) {
      break;
    }
    response = MotorPacket{
        .id = frame.id,
        .length = frame.dlc,
        .data = frame.data,
    };
    logger_.debug("CAN RX id=0x{:x} cmd=0x{:02x} length={}", response.id, response.data[0],
                  response.length);
    const uint32_t expected_reply_id_value = command.data[0] == 0x79 ? 0x300u : 0x240u + command.id;
    const bool expected_reply_id =
        response.id == expected_reply_id_value ||
        response.id == (command.data[0] == 0x79 ? 0x300u : 0x140u + command.id);
    if (expected_reply_id && response.length == kPacketLength &&
        response.data[0] == command.data[0]) {
      response.id = command.id;
      return true;
    }
  }
  return false;
}

namespace {
// One log tag per possible motor id, built at compile time into flash
// ("MotorActuator-0" .. "MotorActuator-255"): the logger keeps a string_view
// of its tag, so the tag must outlive the component without a heap string
// per instance and without the mutable-tag logger option (which costs RAM).
struct MotorTag {
  std::array<char, 18> text{}; // "MotorActuator-255" + NUL
};
constexpr std::array<MotorTag, 256> make_motor_tags() {
  std::array<MotorTag, 256> tags{};
  constexpr std::string_view prefix = "MotorActuator-";
  for (size_t id = 0; id < tags.size(); ++id) {
    auto &t = tags[id].text;
    size_t n = 0;
    for (const char c : prefix) {
      t[n++] = c;
    }
    char digits[3]{};
    size_t count = 0;
    size_t value = id;
    do {
      digits[count++] = static_cast<char>('0' + value % 10);
      value /= 10;
    } while (value != 0);
    while (count > 0) {
      t[n++] = digits[--count];
    }
    t[n] = '\0';
  }
  return tags;
}
constexpr auto kMotorTags = make_motor_tags();
} // namespace

std::string_view MotorActuator::log_tag_for(uint8_t motor_id) {
  return std::string_view{kMotorTags[motor_id].text.data()};
}

MotorActuator::MotorActuator(CommunicationFunction communication, uint8_t motor_id)
    : espp::BaseComponent(log_tag_for(motor_id), espp::Logger::Verbosity::INFO)
    , communication_(std::move(communication))
    , motor_id_(motor_id) {}

bool MotorActuator::send_command(const std::array<uint8_t, packet_length_> &command) {
  MotorPacket packet{};
  packet.id = motor_id_;
  packet.length = packet_length_;
  packet.data = command;
  MotorPacket response{};
  return communication_ && communication_(packet, response, 0);
}

bool MotorActuator::request(uint8_t command_code, MotorPacket &response, uint32_t timeout_ms) {
  std::array<uint8_t, packet_length_> command{};
  command[0] = command_code;
  MotorPacket packet{};
  packet.id = motor_id_;
  packet.length = packet_length_;
  packet.data = command;
  return request(packet, response, timeout_ms);
}

bool MotorActuator::request(const MotorPacket &command, MotorPacket &response,
                            uint32_t timeout_ms) {
  if (!communication_ || !communication_(command, response, timeout_ms)) {
    return false;
  }
  return true;
}

bool MotorActuator::read_status(Status &status, uint32_t timeout_ms) {
  MotorPacket response{};
  if (!request(0x9C, response, timeout_ms)) {
    logger_.warn("No motor status response received");
    return false;
  }
  status.data = response.data;
  status.temperature_c = response.data[1];
  status.torque_raw = read_i16(response.data, 2);
  status.velocity_rpm = static_cast<float>(read_i16(response.data, 4)) / (gear_ratio_ * 6.0f);
  // converted ONCE here: 65536 counts per motor revolution, then the gearbox
  status.encoder_raw = read_i16(response.data, 6);
  status.angle_degrees = static_cast<float>(status.encoder_raw) / 32768.0f * 180.0f / gear_ratio_;
  return true;
}

bool MotorActuator::read_motor_id(uint8_t &motor_id, uint32_t timeout_ms) {
  MotorPacket command{};
  command.id = motor_id_;
  command.length = packet_length_;
  command.data[0] = 0x79;
  command.data[2] = 1;
  MotorPacket response{};
  if (!request(command, response, timeout_ms)) {
    logger_.warn("No motor ID response received");
    return false;
  }
  const uint16_t can_id =
      static_cast<uint16_t>(response.data[6]) | (static_cast<uint16_t>(response.data[7]) << 8);
  if (can_id < 0x141 || can_id > 0x160) {
    logger_.warn("Invalid motor CAN ID in response: 0x{:x}", can_id);
    return false;
  }
  motor_id = static_cast<uint8_t>(can_id - 0x140);
  return true;
}

bool MotorActuator::write_motor_id(uint8_t motor_id, uint32_t timeout_ms) {
  if (motor_id < 1 || motor_id > 32) {
    logger_.error("Motor ID must be between 1 and 32");
    return false;
  }
  std::array<uint8_t, packet_length_> command{};
  command[0] = 0x79;
  command[2] = 0;
  command[7] = motor_id;
  MotorPacket packet{};
  packet.id = motor_id_;
  packet.length = packet_length_;
  packet.data = command;
  MotorPacket response{};
  if (!communication_ || !communication_(packet, response, timeout_ms)) {
    logger_.warn("No motor ID write response received");
    return false;
  }
  motor_id_ = motor_id;
  return true;
}

bool MotorActuator::is_connected(uint32_t timeout_ms) {
  Status status{};
  return read_status(status, timeout_ms);
}

bool MotorActuator::read_temperature(int &temperature_c, uint32_t timeout_ms) {
  Status status{};
  if (!read_status(status, timeout_ms))
    return false;
  temperature_c = status.temperature_c;
  return true;
}

bool MotorActuator::read_angle(float &angle_degrees, uint32_t timeout_ms) {
  Status status{};
  if (!read_status(status, timeout_ms))
    return false;
  angle_degrees = status.angle_degrees;
  return true;
}

bool MotorActuator::read_velocity(float &velocity_rpm, uint32_t timeout_ms) {
  Status status{};
  if (!read_status(status, timeout_ms))
    return false;
  velocity_rpm = status.velocity_rpm;
  return true;
}

bool MotorActuator::read_torque(int16_t &torque_raw, uint32_t timeout_ms) {
  Status status{};
  if (!read_status(status, timeout_ms))
    return false;
  torque_raw = status.torque_raw;
  return true;
}

bool MotorActuator::send_torque(int16_t torque_raw) {
  std::array<uint8_t, packet_length_> command{};
  command[0] = 0xA1;
  set_i16(command, 4, torque_raw);
  return send_command(command);
}

bool MotorActuator::send_velocity(float velocity_rpm) {
  if (!std::isfinite(velocity_rpm)) { // same hole as send_incremental_position
    logger_.error("Rejecting a non-finite velocity");
    return false;
  }
  const float motor_velocity_raw = velocity_rpm * gear_ratio_ * 6.0f * 100.0f;
  if (motor_velocity_raw < static_cast<float>(INT32_MIN) ||
      motor_velocity_raw > static_cast<float>(INT32_MAX)) {
    logger_.error("Requested velocity is out of range");
    return false;
  }
  std::array<uint8_t, packet_length_> command{};
  command[0] = 0xA2;
  set_i32(command, 4, static_cast<int32_t>(std::lround(motor_velocity_raw)));
  return send_command(command);
}

bool MotorActuator::zero_position(bool need_align) {
  virtual_position_degrees_ = 0.0f;
  bool aligned = true;
  if (need_align) {
    Status status{};
    bool status_ok = false;
    for (int attempt = 1; attempt <= 5; ++attempt) {
      status_ok = read_status(status, 100);
      if (status_ok) {
        break;
      }
      logger_.warn("Motor status read failed during zero alignment (attempt {}/5)", attempt);
    }
    if (status_ok) {
      // the encoder reads +a (output-shaft degrees): moving by -a brings it to
      // its zero, so the virtual zero set below coincides with the encoder zero
      const float encoder_offset_degrees = status.angle_degrees;
      logger_.info("Aligning to the encoder zero: offset {} deg", encoder_offset_degrees);
      aligned = send_incremental_position(-encoder_offset_degrees, 5.0f);
      if (!aligned) {
        logger_.error("Zero alignment move was refused");
      }
    } else {
      logger_.error("Failed to read motor status after 5 attempts; not aligned");
      aligned = false;
    }
  }

  logger_.info("Virtual motor position set to zero");
  return aligned;
}

bool MotorActuator::set_position_limits(float minimum_degrees, float maximum_degrees) {
  if (!std::isfinite(minimum_degrees) || !std::isfinite(maximum_degrees)) {
    // a NaN would pass the ordering check and silently disable the clamp
    logger_.error("Position limits must be finite (got {} / {})", minimum_degrees, maximum_degrees);
    return false;
  }
  if (minimum_degrees > maximum_degrees) {
    logger_.error("Position minimum {} exceeds maximum {}", minimum_degrees, maximum_degrees);
    return false;
  }
  minimum_position_degrees_ = minimum_degrees;
  maximum_position_degrees_ = maximum_degrees;
  logger_.info("Position limits set to [{}, {}] degrees", minimum_degrees, maximum_degrees);
  return true;
}

bool MotorActuator::set_position(float position_degrees, float max_speed_rpm) {
  const float limited_position_degrees =
      std::clamp(position_degrees, minimum_position_degrees_, maximum_position_degrees_);
  if (limited_position_degrees != position_degrees) {
    logger_.warn("Position {} degrees clamped to {} degrees", position_degrees,
                 limited_position_degrees);
  }
  const float delta_degrees = limited_position_degrees - virtual_position_degrees_;
  if (!send_incremental_position(delta_degrees, max_speed_rpm)) {
    return false;
  }
  virtual_position_degrees_ = limited_position_degrees;
  return true;
}

bool MotorActuator::send_incremental_position(float delta_degrees, float max_speed_rpm) {
  if (!std::isfinite(delta_degrees) || !std::isfinite(max_speed_rpm)) {
    // a NaN passes every range comparison below and lround() of it is undefined
    logger_.error("Rejecting a non-finite incremental position / speed");
    return false;
  }
  const float motor_delta_centidegrees = delta_degrees * gear_ratio_ * 100.0f;
  const float motor_speed_dps = max_speed_rpm * gear_ratio_ * 6.0f;
  if (motor_delta_centidegrees < static_cast<float>(INT32_MIN) ||
      motor_delta_centidegrees > static_cast<float>(INT32_MAX) || motor_speed_dps < 0.0f ||
      motor_speed_dps > static_cast<float>(UINT16_MAX)) {
    logger_.error("Requested incremental position or speed is out of range");
    return false;
  }
  logger_.info("Sending incremental position command: delta={} deg, speed={} RPM", delta_degrees,
               max_speed_rpm);
  std::array<uint8_t, packet_length_> command{};
  command[0] = 0xA8;
  const uint16_t speed_limit_dps = static_cast<uint16_t>(std::lround(motor_speed_dps));
  command[2] = static_cast<uint8_t>(speed_limit_dps & 0xFF);
  command[3] = static_cast<uint8_t>((speed_limit_dps >> 8) & 0xFF);
  set_i32(command, 4, static_cast<int32_t>(std::lround(motor_delta_centidegrees)));
  logger_.info("the command bytes: {::02X}", command);
  return send_command(command);
}

bool MotorActuator::stop() {
  std::array<uint8_t, packet_length_> command{};
  command[0] = 0x81;
  return send_command(command);
}

bool MotorActuator::stop_acknowledged(uint32_t timeout_ms) {
  MotorPacket response{};
  if (!request(0x81, response, timeout_ms)) {
    logger_.warn("Motor {} did not acknowledge stop within {} ms", motor_id_, timeout_ms);
    return false;
  }
  return response.data[0] == 0x81;
}

bool MotorActuator::disable() { return send_torque(0); }
bool MotorActuator::hold() { return send_velocity(0.0f); }

bool MotorActuator::reset_system() {
  std::array<uint8_t, packet_length_> command{};
  command[0] = 0x76;
  return send_command(command);
}

bool MotorActuator::release_brake() {
  std::array<uint8_t, packet_length_> command{};
  command[0] = 0x77;
  return send_command(command);
}

bool MotorActuator::lock_brake() {
  std::array<uint8_t, packet_length_> command{};
  command[0] = 0x78;
  return send_command(command);
}

bool MotorActuator::write_default_pid_rom() {
  std::array<uint8_t, packet_length_> command{0x32, 0, 0x64, 0x64, 0x32, 0x28, 0x32, 0x32};
  return send_command(command);
}

bool MotorActuator::write_default_pid_ram() {
  std::array<uint8_t, packet_length_> command{0x31, 0, 0x64, 0x64, 0x32, 0x28, 0x32, 0x32};
  return send_command(command);
}

bool MotorActuator::write_global_pid_gain(float gain) {
  gain = std::clamp(gain, 0.0f, 1.0f);
  std::array<uint8_t, packet_length_> command{
      0x31,
      0,
      static_cast<uint8_t>(std::lround(gain * 100.0f)),
      static_cast<uint8_t>(std::lround(gain * 100.0f)),
      static_cast<uint8_t>(std::lround(gain * 50.0f)),
      static_cast<uint8_t>(std::lround(gain * 40.0f)),
      static_cast<uint8_t>(std::lround(gain * 50.0f)),
      static_cast<uint8_t>(std::lround(gain * 50.0f)),
  };
  return send_command(command);
}

int16_t MotorActuator::read_i16(const std::array<uint8_t, 8> &data, size_t index) {
  return static_cast<int16_t>(static_cast<uint16_t>(data[index]) |
                              (static_cast<uint16_t>(data[index + 1]) << 8));
}

int32_t MotorActuator::read_i32(const std::array<uint8_t, 8> &data, size_t index) {
  return static_cast<int32_t>(static_cast<uint32_t>(data[index]) |
                              (static_cast<uint32_t>(data[index + 1]) << 8) |
                              (static_cast<uint32_t>(data[index + 2]) << 16) |
                              (static_cast<uint32_t>(data[index + 3]) << 24));
}

void MotorActuator::set_i16(std::array<uint8_t, 8> &data, size_t index, int16_t value) {
  data[index] = static_cast<uint8_t>(value & 0xFF);
  data[index + 1] = static_cast<uint8_t>((value >> 8) & 0xFF);
}

void MotorActuator::set_i32(std::array<uint8_t, 8> &data, size_t index, int32_t value) {
  data[index] = static_cast<uint8_t>(value & 0xFF);
  data[index + 1] = static_cast<uint8_t>((value >> 8) & 0xFF);
  data[index + 2] = static_cast<uint8_t>((value >> 16) & 0xFF);
  data[index + 3] = static_cast<uint8_t>((value >> 24) & 0xFF);
}

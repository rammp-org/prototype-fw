#pragma once
// Host stand-in for components/can_bus (simulation tests only).
#include <cstdint>
struct CanBus {
  struct Status {
    const char *state{"error active"};
    uint16_t tx_error_count{0}, rx_error_count{0};
    uint32_t bus_error_count{0}, tx_queue_free{10};
    bool bus_off{false};
    uint32_t arbitration_lost{0}, bit_errors{0}, form_errors{0}, stuff_errors{0}, ack_errors{0}, bus_off_count{0};
  };
  int flushes = 0;
  Status status{};
  bool flush_pending() { ++flushes; return true; }
  Status get_status() const { return status; }
};

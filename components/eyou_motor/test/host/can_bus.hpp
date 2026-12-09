#pragma once
// host shim: a CAN bus with simulated DS402 drives (EYOU-like SDO servers) behind it.
// Each frame takes frame_us on the bus (frame_us; the TX queue holds kTxQueueDepth + 1); a drive applies a controlword kDriveDelayUs after the
// frame lands (its own processing), and answers SDOs kReplyUs later. Brake events (leaving /
// entering Operation Enabled) are logged with their time, for the sync checks.
#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <queue>
#include <thread>
#include <vector>
#include "freertos/FreeRTOS.h"
struct CanFrame {
  uint32_t id{0};
  bool extended{false};
  bool rtr{false};
  uint8_t dlc{0};
  std::array<uint8_t, 8> data{};
};
class CanBus {
public:
  using Clock = std::chrono::steady_clock;
  static constexpr int kReplyUs = 300;
  int frame_us{130}; ///< bus time per frame (1 Mbit/s); raise it to make the TX queue fill
  struct Drive { uint16_t state{0x0021}; int32_t pos{0}; int delay_us{8000}; bool no_reply{false}; uint16_t last_cw{0}; };
  struct Event { double t_ms; uint8_t node; bool brake_on; };
  std::map<uint8_t, Drive> drives;
  std::vector<Event> events;
  std::vector<std::pair<double, uint8_t>> cw_frames; // when each controlword frame landed
  std::mutex log_m;
  CanBus() : th_([this] { run(); }) {}
  ~CanBus() { { std::lock_guard l(m_); stop_ = true; } cv_.notify_all(); th_.join(); }
  double now_ms() const { return std::chrono::duration<double, std::milli>(Clock::now() - t0_).count(); }
  void clear_log() { std::lock_guard l(log_m); events.clear(); cw_frames.clear(); }
  bool register_receiver(uint32_t id, QueueHandle_t q) { std::lock_guard l(m_); rx_[id] = q; return true; }
  void unregister_receiver(QueueHandle_t q) { std::lock_guard l(m_); for (auto it = rx_.begin(); it != rx_.end();) it = it->second == q ? rx_.erase(it) : std::next(it); }
  bool flush_pending() { return true; }
  // The ESP32 TWAI TX queue: kTxQueueDepth frames waiting + 1 on the wire. A full queue turns
  // a frame away; with `wait`, CanBus::send polls for space for up to 3 ms (as the real one).
  static constexpr int kTxQueueDepth = 8;
  int tx_full_rejects{0};
  bool send(const CanFrame &f, bool wait = true) {
    for (int poll = 0;; ++poll) {
      {
        std::lock_guard l(m_);
        const auto now = Clock::now();
        const auto backlog = bus_free_ > now ? (bus_free_ - now) / std::chrono::microseconds(frame_us) : 0;
        if (backlog < kTxQueueDepth + 1) return enqueue_locked(f, now);
        ++tx_full_rejects;
      }
      if (!wait || poll >= 30) return false;
      std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
  }
private:
  bool enqueue_locked(const CanFrame &f, Clock::time_point now) {
    bus_free_ = std::max(bus_free_, now) + std::chrono::microseconds(frame_us);
    const auto land = bus_free_;
    if (f.id == 0) return true; // NMT
    if (f.id < 0x600 || f.id > 0x67F) return true;
    const uint8_t node = f.id - 0x600;
    auto it = drives.find(node);
    if (it == drives.end() || it->second.no_reply) return true;
    at(land, [this, f, node, land] { on_sdo(node, f, land); });
    return true;
  }
  void at(Clock::time_point t, std::function<void()> fn) { ev_.push({t, seq_++, std::move(fn)}); cv_.notify_all(); }
  void reply(uint8_t node, std::array<uint8_t, 8> d, Clock::time_point t) {
    at(t + std::chrono::microseconds(kReplyUs), [this, node, d] {
      auto it = rx_.find(0x580 + node); if (it == rx_.end()) return;
      CanFrame r{0x580u + node, false, false, 8, d}; xQueueSend(it->second, &r, 0);
    });
  }
  void set_state(uint8_t node, uint16_t s) {
    auto &d = drives[node];
    if (d.state == s) return;
    const bool was_on = d.state == 0x0027, on = s == 0x0027;
    d.state = s;
    if (was_on != on) { std::lock_guard l(log_m); events.push_back({now_ms(), node, !on}); }
  }
  void on_sdo(uint8_t node, CanFrame f, Clock::time_point land) {
    auto &d = drives[node];
    const uint16_t idx = f.data[1] | (f.data[2] << 8);
    const uint8_t cmd = f.data[0];
    std::array<uint8_t, 8> r{0x60, f.data[1], f.data[2], f.data[3], 0, 0, 0, 0};
    if (cmd == 0x40) { // upload
      uint32_t v = 0; uint8_t rc = 0x43;
      if (idx == 0x6041) { v = d.state | 0x0200; rc = 0x4B; }
      else if (idx == 0x6061) { v = 1; rc = 0x4F; }
      else if (idx == 0x6064) { v = (uint32_t)d.pos; }
      r = {rc, f.data[1], f.data[2], f.data[3], (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24)};
      reply(node, r, land);
      return;
    }
    if (idx == 0x6040) {
      const uint16_t cw = f.data[4] | (f.data[5] << 8);
      { std::lock_guard l(log_m); cw_frames.push_back({now_ms(), node}); }
      const uint16_t prev = d.last_cw; d.last_cw = cw;
      at(land + std::chrono::microseconds(d.delay_us), [this, node, cw, prev] {
        auto &dd = drives[node]; const uint16_t s = dd.state;
        if ((cw & 0x80) && !(prev & 0x80)) { if (s == 0x0008) set_state(node, 0x0040); return; }
        if (s == 0x0008) return;
        switch (cw & 0x8F) {
        case 0x06: if (s == 0x40 || s == 0x21 || s == 0x23 || s == 0x27) set_state(node, 0x0021); break;
        case 0x07: if (s == 0x21 || s == 0x27) set_state(node, 0x0023); break;
        case 0x0F: if (s == 0x23) set_state(node, 0x0027); break;
        case 0x00: if (s == 0x21 || s == 0x23 || s == 0x27) set_state(node, 0x0040); break;
        default: break;
        }
      });
    }
    reply(node, r, land);
  }
  void run() {
    std::unique_lock l(m_);
    while (!stop_) {
      if (ev_.empty()) { cv_.wait_for(l, std::chrono::milliseconds(1)); continue; }
      auto e = ev_.top();
      if (e.t > Clock::now()) { cv_.wait_until(l, std::min(e.t, Clock::now() + std::chrono::microseconds(200))); continue; }
      ev_.pop(); e.fn();
    }
  }
  struct Ev { Clock::time_point t; uint64_t seq; std::function<void()> fn; bool operator<(const Ev &o) const { return t != o.t ? t > o.t : seq > o.seq; } };
  std::priority_queue<Ev> ev_;
  uint64_t seq_{0};
  std::map<uint32_t, QueueHandle_t> rx_;
  Clock::time_point bus_free_{Clock::now()};
  const Clock::time_point t0_{Clock::now()};
  std::mutex m_;
  std::condition_variable cv_;
  bool stop_{false};
  std::thread th_;
};

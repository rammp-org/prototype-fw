#pragma once
// host shim: FreeRTOS ticks = ms of steady_clock, queues = mutex + deque
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <deque>
#include <mutex>
#include <thread>
#include <vector>
using TickType_t = uint32_t;
using BaseType_t = int;
#define pdTRUE 1
#define pdFALSE 0
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#define portMAX_DELAY 0xFFFFFFFFu
inline TickType_t xTaskGetTickCount() {
  static const auto t0 = std::chrono::steady_clock::now();
  return (TickType_t)std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
}
inline void vTaskDelay(TickType_t ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
struct HostQueue { size_t item; size_t cap; std::deque<std::vector<uint8_t>> q; std::mutex m; std::condition_variable cv; };
using QueueHandle_t = HostQueue *;
inline QueueHandle_t xQueueCreate(size_t n, size_t sz) { return new HostQueue{sz, n, {}, {}, {}}; }
inline void vQueueDelete(QueueHandle_t q) { delete q; }
inline BaseType_t xQueueReset(QueueHandle_t q) { std::lock_guard l(q->m); q->q.clear(); return pdTRUE; }
inline BaseType_t xQueueSend(QueueHandle_t q, const void *item, TickType_t) {
  std::lock_guard l(q->m); if (q->q.size() >= q->cap) return pdFALSE;
  q->q.emplace_back((const uint8_t *)item, (const uint8_t *)item + q->item); q->cv.notify_all(); return pdTRUE;
}
inline BaseType_t xQueueReceive(QueueHandle_t q, void *out, TickType_t ticks) {
  std::unique_lock l(q->m);
  if (!q->cv.wait_for(l, std::chrono::milliseconds(ticks), [&] { return !q->q.empty(); })) return pdFALSE;
  std::memcpy(out, q->q.front().data(), q->item); q->q.pop_front(); return pdTRUE;
}

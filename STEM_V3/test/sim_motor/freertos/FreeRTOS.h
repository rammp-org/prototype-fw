#pragma once
// Host-test stand-in (seat_motion_host_test)
#include <chrono>
#include <cstdint>
#include <thread>
#define pdMS_TO_TICKS(ms) (ms)
inline void vTaskDelay(uint32_t ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

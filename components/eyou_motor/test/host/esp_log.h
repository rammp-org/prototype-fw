// Host shim for group_brake_host_test (components/eyou_motor/test/run_host_test.sh).
#pragma once
#include <cstdio>
#define ESP_LOGE(tag, fmt, ...) std::printf("E %s: " fmt "\n", tag, ##__VA_ARGS__)
#define ESP_LOGW(tag, fmt, ...) std::printf("W %s: " fmt "\n", tag, ##__VA_ARGS__)
#define ESP_LOGI(tag, fmt, ...) do {} while (0)

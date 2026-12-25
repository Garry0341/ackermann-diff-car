/**
 * @file hal_ultrasonic.h
 * @brief 前/后超声波非阻塞测距 + 5点中值防误报滤波（零 pulseIn 阻塞）
 */

#pragma once

#include <stdint.h>

namespace hal {

class UltrasonicDualHAL {
public:
    void begin();

    // 由 Core 0 周期调用（如 20Hz / 每 50ms 触发一次测距），绝不阻塞 CPU
    void update(uint32_t now_ms);

    float front_distance_m() const { return front_filtered_m_; }
    float rear_distance_m() const { return rear_filtered_m_; }

private:
    static float median5(const float buf[5]);

    float front_buf_[5] = {4.0f, 4.0f, 4.0f, 4.0f, 4.0f};
    float rear_buf_[5]  = {4.0f, 4.0f, 4.0f, 4.0f, 4.0f};
    uint8_t buf_idx_ = 0;

    float front_filtered_m_ = 4.0f;
    float rear_filtered_m_ = 4.0f;
    uint32_t last_trigger_ms_ = 0;
};

} // namespace hal

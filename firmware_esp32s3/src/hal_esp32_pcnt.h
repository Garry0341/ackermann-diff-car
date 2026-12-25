/**
 * @file hal_esp32_pcnt.h
 * @brief ESP32-S3 原生硬件 PCNT（Pulse Counter）驱动：
 *        - PCNT0：左轮 2线霍尔（Ha+Hb）60步/圈零开销正反转计数
 *        - PCNT1：右轮 2线霍尔（Ha+Hb）60步/圈零开销正反转计数
 *        - PCNT2：方向盘摩擦轮增量编码器（带一键回中校零）
 *
 * 自动兼容 ESP-IDF 4.x（Arduino-ESP32 2.x，driver/pcnt.h）与
 * ESP-IDF 5.x（Arduino-ESP32 3.x，driver/pulse_cnt.h）。
 */

#pragma once

#include <stdint.h>

namespace hal {

class Esp32PcntEncoders {
public:
    bool begin();

    // 每 10ms 读一次并清零左右轮增量脉冲（Core 1 调用）
    int32_t read_and_clear_left_wheel();
    int32_t read_and_clear_right_wheel();

    // 方向盘增量编码器：维护 32 位防溢出绝对角度
    void update_steering();
    float steering_wheel_deg() const;
    int32_t steering_total_ticks() const { return steer_total_ticks_; }
    void zero_steering_center();
    void set_steering_ticks_per_deg(float ticks_per_deg);

private:
    int32_t steer_total_ticks_ = 0;
    float steer_ticks_per_deg_ = 2.0f;
    bool initialized_ = false;
};

} // namespace hal

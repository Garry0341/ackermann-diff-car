/**
 * @file hal_ultrasonic.cpp
 * @brief 非阻塞中断脉宽捕获 + 5点中值滤波（防单帧空气杂波导致误触发限速或 AEB）
 */

#include "hal_ultrasonic.h"
#include "pin_config.h"
#include <Arduino.h>
#include <esp_timer.h>
#include <algorithm>

namespace hal {

namespace {
volatile int64_t s_front_rise_us = 0;
volatile int64_t s_front_width_us = 0;
volatile bool    s_front_ready = false;

volatile int64_t s_rear_rise_us = 0;
volatile int64_t s_rear_width_us = 0;
volatile bool    s_rear_ready = false;

void IRAM_ATTR isr_front_echo() {
    int64_t now = esp_timer_get_time();
    if (digitalRead(PinConfig::US_FRONT_ECHO_PIN) == HIGH) {
        s_front_rise_us = now;
    } else if (s_front_rise_us > 0) {
        s_front_width_us = now - s_front_rise_us;
        s_front_ready = true;
    }
}

void IRAM_ATTR isr_rear_echo() {
    int64_t now = esp_timer_get_time();
    if (digitalRead(PinConfig::US_REAR_ECHO_PIN) == HIGH) {
        s_rear_rise_us = now;
    } else if (s_rear_rise_us > 0) {
        s_rear_width_us = now - s_rear_rise_us;
        s_rear_ready = true;
    }
}

float pulse_us_to_meters(int64_t width_us) {
    // 有效测距范围：0.03m (175us) ~ 4.0m (23300us)
    if (width_us < 150 || width_us > 24000) {
        return 4.0f;
    }
    // 声速 ~343 m/s，往返除以 2：d(m) = us * 0.0001715
    return static_cast<float>(width_us) * 0.0001715f;
}
} // namespace

void UltrasonicDualHAL::begin() {
    pinMode(PinConfig::US_COMMON_TRIG_PIN, OUTPUT);
    digitalWrite(PinConfig::US_COMMON_TRIG_PIN, LOW);

    pinMode(PinConfig::US_FRONT_ECHO_PIN, INPUT);
    pinMode(PinConfig::US_REAR_ECHO_PIN, INPUT);

    attachInterrupt(digitalPinToInterrupt(PinConfig::US_FRONT_ECHO_PIN), isr_front_echo, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PinConfig::US_REAR_ECHO_PIN), isr_rear_echo, CHANGE);
}

float UltrasonicDualHAL::median5(const float buf[5]) {
    float tmp[5] = {buf[0], buf[1], buf[2], buf[3], buf[4]};
    std::sort(tmp, tmp + 5);
    return tmp[2];
}

void UltrasonicDualHAL::update(uint32_t now_ms) {
    // 每 60ms 触发一轮（足够 4m 声波往返衰减，避免二次回波串扰）
    if ((now_ms - last_trigger_ms_) < 60U) {
        return;
    }

    // 先消费上一轮回波结果（无回波则视作前方空旷 4.0m）
    float f_m = s_front_ready ? pulse_us_to_meters(s_front_width_us) : 4.0f;
    float r_m = s_rear_ready  ? pulse_us_to_meters(s_rear_width_us)  : 4.0f;

    front_buf_[buf_idx_] = f_m;
    rear_buf_[buf_idx_]  = r_m;
    buf_idx_ = (buf_idx_ + 1) % 5;

    front_filtered_m_ = median5(front_buf_);
    rear_filtered_m_  = median5(rear_buf_);

    // 发射新一轮 10us TRIG 触发脉冲（前后超声 180° 背向安装，零串扰同步测距）
    s_front_ready = false;
    s_rear_ready = false;
    s_front_rise_us = 0;
    s_rear_rise_us = 0;

    digitalWrite(PinConfig::US_COMMON_TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(PinConfig::US_COMMON_TRIG_PIN, LOW);
    last_trigger_ms_ = now_ms;
}

} // namespace hal

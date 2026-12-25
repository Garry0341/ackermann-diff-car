/**
 * @file hal_esp32_pcnt.cpp
 * @brief ESP32-S3 硬件 PCNT 4倍频正交解码实现（双 IDF 版本无缝兼容）
 */

#include "hal_esp32_pcnt.h"
#include "pin_config.h"
#include <Arduino.h>
#include <esp_idf_version.h>

#if defined(ESP_IDF_VERSION_MAJOR) && (ESP_IDF_VERSION_MAJOR >= 5)
#include <driver/pulse_cnt.h>
#define USE_IDF5_PCNT_API 1
#else
#include <driver/pcnt.h>
#define USE_IDF5_PCNT_API 0
#endif

namespace hal {

#if USE_IDF5_PCNT_API

namespace {
struct PcntUnitHandle {
    pcnt_unit_handle_t unit = nullptr;
    pcnt_channel_handle_t ch_a = nullptr;
    pcnt_channel_handle_t ch_b = nullptr;
};

PcntUnitHandle s_left;
PcntUnitHandle s_right;
PcntUnitHandle s_steer;

bool init_quad_unit_idf5(PcntUnitHandle& h, int pin_a, int pin_b, uint32_t glitch_ns) {
    pinMode(pin_a, INPUT_PULLUP);
    pinMode(pin_b, INPUT_PULLUP);

    pcnt_unit_config_t unit_cfg = {};
    unit_cfg.high_limit = 30000;
    unit_cfg.low_limit = -30000;
    if (pcnt_new_unit(&unit_cfg, &h.unit) != ESP_OK) {
        return false;
    }

    pcnt_glitch_filter_config_t filter_cfg = {};
    filter_cfg.max_glitch_ns = glitch_ns;
    pcnt_unit_set_glitch_filter(h.unit, &filter_cfg);

    pcnt_chan_config_t chan_a_cfg = {};
    chan_a_cfg.edge_gpio_num = pin_a;
    chan_a_cfg.level_gpio_num = pin_b;
    if (pcnt_new_channel(h.unit, &chan_a_cfg, &h.ch_a) != ESP_OK) {
        return false;
    }

    pcnt_chan_config_t chan_b_cfg = {};
    chan_b_cfg.edge_gpio_num = pin_b;
    chan_b_cfg.level_gpio_num = pin_a;
    if (pcnt_new_channel(h.unit, &chan_b_cfg, &h.ch_b) != ESP_OK) {
        return false;
    }

    // 标准 4 倍频正交（同样完美适配 120° 2线霍尔 Ha+Hb 伪正交！）
    pcnt_channel_set_edge_action(h.ch_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(h.ch_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    pcnt_channel_set_edge_action(h.ch_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(h.ch_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    pcnt_unit_enable(h.unit);
    pcnt_unit_clear_count(h.unit);
    pcnt_unit_start(h.unit);
    return true;
}

int32_t read_and_clear_idf5(const PcntUnitHandle& h) {
    if (!h.unit) return 0;
    int count = 0;
    pcnt_unit_get_count(h.unit, &count);
    pcnt_unit_clear_count(h.unit);
    return static_cast<int32_t>(count);
}
} // namespace

#else

namespace {
bool init_quad_unit_idf4(pcnt_unit_t unit, int pin_a, int pin_b, uint16_t filter_apb_cycles) {
    pinMode(pin_a, INPUT_PULLUP);
    pinMode(pin_b, INPUT_PULLUP);

    pcnt_config_t ch0 = {};
    ch0.pulse_gpio_num = pin_a;
    ch0.ctrl_gpio_num = pin_b;
    ch0.lctrl_mode = PCNT_MODE_REVERSE;
    ch0.hctrl_mode = PCNT_MODE_KEEP;
    ch0.pos_mode = PCNT_COUNT_DEC;
    ch0.neg_mode = PCNT_COUNT_INC;
    ch0.counter_h_lim = 30000;
    ch0.counter_l_lim = -30000;
    ch0.unit = unit;
    ch0.channel = PCNT_CHANNEL_0;
    if (pcnt_unit_config(&ch0) != ESP_OK) return false;

    pcnt_config_t ch1 = {};
    ch1.pulse_gpio_num = pin_b;
    ch1.ctrl_gpio_num = pin_a;
    ch1.lctrl_mode = PCNT_MODE_REVERSE;
    ch1.hctrl_mode = PCNT_MODE_KEEP;
    ch1.pos_mode = PCNT_COUNT_INC;
    ch1.neg_mode = PCNT_COUNT_DEC;
    ch1.counter_h_lim = 30000;
    ch1.counter_l_lim = -30000;
    ch1.unit = unit;
    ch1.channel = PCNT_CHANNEL_1;
    if (pcnt_unit_config(&ch1) != ESP_OK) return false;

    // 硬件毛刺滤波器：80MHz APB 下 200 周期约 2.5us，彻底滤除电机 PWM 换相毛刺
    pcnt_set_filter_value(unit, filter_apb_cycles);
    pcnt_filter_enable(unit);

    pcnt_counter_pause(unit);
    pcnt_counter_clear(unit);
    pcnt_counter_resume(unit);
    return true;
}

int32_t read_and_clear_idf4(pcnt_unit_t unit) {
    int16_t count = 0;
    pcnt_get_counter_value(unit, &count);
    pcnt_counter_clear(unit);
    return static_cast<int32_t>(count);
}
} // namespace

#endif

bool Esp32PcntEncoders::begin() {
    bool ok = true;
#if USE_IDF5_PCNT_API
    // 2500ns 硬件消抖毛刺滤波（轮毂电机最高 500RPM 时步间约 2ms，2.5us 零丢步且极抗干扰）
    ok &= init_quad_unit_idf5(s_left,  PinConfig::L_HALL_A_PIN,    PinConfig::L_HALL_B_PIN,    2500);
    ok &= init_quad_unit_idf5(s_right, PinConfig::R_HALL_A_PIN,    PinConfig::R_HALL_B_PIN,    2500);
    ok &= init_quad_unit_idf5(s_steer, PinConfig::STEER_ENC_A_PIN, PinConfig::STEER_ENC_B_PIN, 2500);
#else
    ok &= init_quad_unit_idf4(PCNT_UNIT_0, PinConfig::L_HALL_A_PIN,    PinConfig::L_HALL_B_PIN,    200);
    ok &= init_quad_unit_idf4(PCNT_UNIT_1, PinConfig::R_HALL_A_PIN,    PinConfig::R_HALL_B_PIN,    200);
    ok &= init_quad_unit_idf4(PCNT_UNIT_2, PinConfig::STEER_ENC_A_PIN, PinConfig::STEER_ENC_B_PIN, 200);
#endif
    steer_total_ticks_ = 0;
    initialized_ = ok;
    return ok;
}

int32_t Esp32PcntEncoders::read_and_clear_left_wheel() {
    if (!initialized_) return 0;
#if USE_IDF5_PCNT_API
    return read_and_clear_idf5(s_left);
#else
    return read_and_clear_idf4(PCNT_UNIT_0);
#endif
}

int32_t Esp32PcntEncoders::read_and_clear_right_wheel() {
    if (!initialized_) return 0;
#if USE_IDF5_PCNT_API
    return read_and_clear_idf5(s_right);
#else
    return read_and_clear_idf4(PCNT_UNIT_1);
#endif
}

void Esp32PcntEncoders::update_steering() {
    if (!initialized_) return;
#if USE_IDF5_PCNT_API
    steer_total_ticks_ += read_and_clear_idf5(s_steer);
#else
    steer_total_ticks_ += read_and_clear_idf4(PCNT_UNIT_2);
#endif
}

float Esp32PcntEncoders::steering_wheel_deg() const {
    return static_cast<float>(steer_total_ticks_) / ((steer_ticks_per_deg_ > 0.05f) ? steer_ticks_per_deg_ : 2.0f);
}

void Esp32PcntEncoders::zero_steering_center() {
    steer_total_ticks_ = 0;
}

void Esp32PcntEncoders::set_steering_ticks_per_deg(float ticks_per_deg) {
    if (ticks_per_deg > 0.05f && ticks_per_deg < 200.0f) {
        steer_ticks_per_deg_ = ticks_per_deg;
    }
}

} // namespace hal

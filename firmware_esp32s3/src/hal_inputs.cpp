/**
 * @file hal_inputs.cpp
 * @brief ADC1 采样滤波、36V/48V 自适应电量估算、多功能按键与 NVS Preferences 存取实现
 */

#include "hal_inputs.h"
#include "pin_config.h"
#include <Arduino.h>
#include <Preferences.h>
#include <algorithm>

namespace hal {

namespace {
constexpr const char* kNvsNamespace = "ackermann_cfg";

float read_adc_avg(int pin, int samples = 4) {
    uint32_t sum = 0;
    for (int i = 0; i < samples; ++i) {
        sum += static_cast<uint32_t>(analogRead(pin));
    }
    return static_cast<float>(sum) / static_cast<float>(samples);
}
} // namespace

void VehicleInputsHAL::begin() {
    analogReadResolution(12);
    // 11dB 衰减：满量程 ~3.1V~3.3V，完美覆盖常见霍尔踏板与电池分压
    analogSetPinAttenuation(PinConfig::ADC_THROTTLE_PIN, ADC_11db);
    analogSetPinAttenuation(PinConfig::ADC_BRAKE_PIN, ADC_11db);
    analogSetPinAttenuation(PinConfig::ADC_BATTERY_PIN, ADC_11db);

    pinMode(PinConfig::BTN_ESTOP_PIN, INPUT_PULLUP);
    pinMode(PinConfig::BTN_MODE_PIN, INPUT_PULLUP);
    adc_inited_ = false;
}

void VehicleInputsHAL::sample_fast() {
    float raw_th = read_adc_avg(PinConfig::ADC_THROTTLE_PIN, 4);
    float raw_br = read_adc_avg(PinConfig::ADC_BRAKE_PIN, 4);

    // 用 ESP32-S3 出厂校准后的毫伏接口读取电池分压，精度远高于直接 raw/4095
    uint32_t bat_mv = analogReadMilliVolts(PinConfig::ADC_BATTERY_PIN);
    float v_bat_inst = (static_cast<float>(bat_mv) * 0.001f) * PinConfig::BATTERY_DIVIDER_RATIO;

    if (!adc_inited_) {
        throttle_adc_ = raw_th;
        brake_adc_ = raw_br;
        battery_v_ = v_bat_inst;
        adc_inited_ = true;
    } else {
        // 踏板轻滤波（兼顾响应速度与抑制毛刺），电池电压重滤波防大电流压降闪烁
        throttle_adc_ += 0.35f * (raw_th - throttle_adc_);
        brake_adc_ += 0.35f * (raw_br - brake_adc_);
        battery_v_ += 0.03f * (v_bat_inst - battery_v_);
    }
}

uint8_t VehicleInputsHAL::battery_percent() const {
    if (battery_v_ < 10.0f) {
        return 0; // 未接主电池（仅 USB 调试供电）
    }
    // 自动识别 48V (13S: 41.6V~54.6V) 与 36V (10S: 32.0V~42.0V) 平衡车常见锂电池组
    float v_empty = (battery_v_ > 43.2f) ? 41.6f : 32.0f;
    float v_full  = (battery_v_ > 43.2f) ? 54.6f : 42.0f;
    float pct = ((battery_v_ - v_empty) / (v_full - v_empty)) * 100.0f;
    return static_cast<uint8_t>(kin::clampf(pct, 0.0f, 100.0f));
}

bool VehicleInputsHAL::is_hw_estop_active() const {
    bool pin_low = (digitalRead(PinConfig::BTN_ESTOP_PIN) == LOW);
    // 常闭蘑菇头（NC）：正常接通为 LOW，拍下/断线变 HIGH 触发急停（断线安全！）
    // 常开按键（NO）：按下拉低为 LOW 触发急停
    return PinConfig::ESTOP_NC_SWITCH ? (!pin_low) : pin_low;
}

ModeButtonEvent VehicleInputsHAL::poll_mode_button(uint32_t now_ms) {
    bool raw_pressed = (digitalRead(PinConfig::BTN_MODE_PIN) == LOW);
    if (raw_pressed != btn_last_raw_) {
        btn_last_raw_ = raw_pressed;
        btn_debounce_ms_ = now_ms;
    }
    if ((now_ms - btn_debounce_ms_) < 25U) {
        return ModeButtonEvent::NONE;
    }

    ModeButtonEvent ev = ModeButtonEvent::NONE;
    if (raw_pressed != btn_debounced_) {
        btn_debounced_ = raw_pressed;
        if (btn_debounced_) {
            btn_press_start_ms_ = now_ms;
            btn_long_fired_ = false;
        } else {
            if (!btn_long_fired_) {
                btn_click_count_++;
                btn_last_release_ms_ = now_ms;
            }
        }
    }

    // 长按 1.5s 立即触发标定向导
    if (btn_debounced_ && !btn_long_fired_ && (now_ms - btn_press_start_ms_) >= 1500U) {
        btn_long_fired_ = true;
        btn_click_count_ = 0;
        return ModeButtonEvent::LONG_PRESS;
    }

    // 松开后等待 320ms 区分单击与双击
    if (!btn_debounced_ && btn_click_count_ > 0 && (now_ms - btn_last_release_ms_) >= 320U) {
        ev = (btn_click_count_ >= 2) ? ModeButtonEvent::DOUBLE_PRESS : ModeButtonEvent::SHORT_PRESS;
        btn_click_count_ = 0;
    }

    return ev;
}

bool VehicleInputsHAL::load_config_from_nvs(PersistedConfig& cfg) {
    Preferences prefs;
    if (!prefs.begin(kNvsNamespace, true)) {
        return false;
    }
    if (!prefs.getBool("inited", false)) {
        prefs.end();
        return false;
    }

    // 系统 1 关键手感与几何参数
    cfg.sys1.wheelbase_m = prefs.getFloat("s1_wb", cfg.sys1.wheelbase_m);
    cfg.sys1.track_width_m = prefs.getFloat("s1_tw", cfg.sys1.track_width_m);
    cfg.sys1.steering_expo = prefs.getFloat("s1_expo", cfg.sys1.steering_expo);
    cfg.sys1.max_vehicle_speed_m_s = prefs.getFloat("s1_vmax", cfg.sys1.max_vehicle_speed_m_s);
    cfg.sys1.max_reverse_speed_m_s = prefs.getFloat("s1_vrev", cfg.sys1.max_reverse_speed_m_s);
    cfg.sys1.max_pivot_yaw_rate_rad_s = prefs.getFloat("s1_piv", cfg.sys1.max_pivot_yaw_rate_rad_s);

    // 系统 2 关键速度闭环与怠速参数
    cfg.sys2.track_width_m = cfg.sys1.track_width_m;
    cfg.sys2.max_linear_accel_m_s2 = prefs.getFloat("s2_acc", cfg.sys2.max_linear_accel_m_s2);
    cfg.sys2.idle_target_speed_m_s = prefs.getFloat("s2_idle", cfg.sys2.idle_target_speed_m_s);
    cfg.sys2.idle_coast_mode = (prefs.getUChar("s2_imode", 0) == 0)
        ? kin::IdleCoastMode::IDLE_CREEP
        : kin::IdleCoastMode::COAST_TO_STOP;
    cfg.sys2.enable_hill_auto_hold = prefs.getBool("s2_hsa", cfg.sys2.enable_hill_auto_hold);

    // 踏板标定与方向盘比例
    cfg.throttle_cal.raw_min = prefs.getFloat("th_min", cfg.throttle_cal.raw_min);
    cfg.throttle_cal.raw_max = prefs.getFloat("th_max", cfg.throttle_cal.raw_max);
    cfg.brake_cal.raw_min = prefs.getFloat("br_min", cfg.brake_cal.raw_min);
    cfg.brake_cal.raw_max = prefs.getFloat("br_max", cfg.brake_cal.raw_max);
    cfg.steer_ticks_per_deg = prefs.getFloat("st_tpd", cfg.steer_ticks_per_deg);

    // 安全阈值
    cfg.dsm.reverse_max_speed_m_s = cfg.sys1.max_reverse_speed_m_s;
    cfg.dsm.enable_front_speed_cap = prefs.getBool("sf_fcap", cfg.dsm.enable_front_speed_cap);
    cfg.dsm.enable_rear_aeb = prefs.getBool("sf_raeb", cfg.dsm.enable_rear_aeb);

    prefs.end();
    return true;
}

bool VehicleInputsHAL::save_config_to_nvs(const PersistedConfig& cfg) {
    Preferences prefs;
    if (!prefs.begin(kNvsNamespace, false)) {
        return false;
    }

    prefs.putBool("inited", true);
    prefs.putFloat("s1_wb", cfg.sys1.wheelbase_m);
    prefs.putFloat("s1_tw", cfg.sys1.track_width_m);
    prefs.putFloat("s1_expo", cfg.sys1.steering_expo);
    prefs.putFloat("s1_vmax", cfg.sys1.max_vehicle_speed_m_s);
    prefs.putFloat("s1_vrev", cfg.sys1.max_reverse_speed_m_s);
    prefs.putFloat("s1_piv", cfg.sys1.max_pivot_yaw_rate_rad_s);

    prefs.putFloat("s2_acc", cfg.sys2.max_linear_accel_m_s2);
    prefs.putFloat("s2_idle", cfg.sys2.idle_target_speed_m_s);
    prefs.putUChar("s2_imode", cfg.sys2.idle_coast_mode == kin::IdleCoastMode::IDLE_CREEP ? 0 : 1);
    prefs.putBool("s2_hsa", cfg.sys2.enable_hill_auto_hold);

    prefs.putFloat("th_min", cfg.throttle_cal.raw_min);
    prefs.putFloat("th_max", cfg.throttle_cal.raw_max);
    prefs.putFloat("br_min", cfg.brake_cal.raw_min);
    prefs.putFloat("br_max", cfg.brake_cal.raw_max);
    prefs.putFloat("st_tpd", cfg.steer_ticks_per_deg);

    prefs.putBool("sf_fcap", cfg.dsm.enable_front_speed_cap);
    prefs.putBool("sf_raeb", cfg.dsm.enable_rear_aeb);

    prefs.end();
    return true;
}

} // namespace hal

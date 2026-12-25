/**
 * @file hal_inputs.h
 * @brief ADC1 采样滤波（油门/刹车/电池电压）+ 物理急停/多功能按键消抖 + NVS Preferences 标定存取
 */

#pragma once

#include <stdint.h>
#include "kinematics_types.h"
#include "drive_state_machine.h"

namespace hal {

enum class ModeButtonEvent : uint8_t {
    NONE = 0,
    SHORT_PRESS = 1,   // 切换 OLED 显示页 / 标定向导下一步
    DOUBLE_PRESS = 2,  // 切换 PIVOT 原地转向模式
    LONG_PRESS = 3     // 进入或退出踏板/方向盘一键标定向导
};

struct PersistedConfig {
    kin::System1Config sys1 = kin::System1Config::for_hoverboard_8inch();
    kin::System2Config sys2 = kin::System2Config::for_esp32s3_zs_x11h_2wire();
    kin::DriveStateConfig dsm;
    kin::PedalCalibration throttle_cal;
    kin::PedalCalibration brake_cal;
    float steer_ticks_per_deg = 2.0f;
};

class VehicleInputsHAL {
public:
    void begin();

    // Core 1 以 100Hz 调用：采样油门/刹车/电池 ADC 并平滑滤波
    void sample_fast();

    float throttle_adc_filtered() const { return throttle_adc_; }
    float brake_adc_filtered() const { return brake_adc_; }
    float battery_voltage_v() const { return battery_v_; }
    uint8_t battery_percent() const;
    bool  is_hw_estop_active() const;

    // Core 0 以 50Hz 调用：检测多功能按键事件（短按/双击/长按）
    ModeButtonEvent poll_mode_button(uint32_t now_ms);

    // NVS Flash 掉电保存与加载
    static bool load_config_from_nvs(PersistedConfig& cfg);
    static bool save_config_to_nvs(const PersistedConfig& cfg);

private:
    float throttle_adc_ = 950.0f;
    float brake_adc_ = 950.0f;
    float battery_v_ = 38.0f;
    bool  adc_inited_ = false;

    // 按键状态机
    bool     btn_last_raw_ = false;
    bool     btn_debounced_ = false;
    uint32_t btn_debounce_ms_ = 0;
    uint32_t btn_press_start_ms_ = 0;
    uint32_t btn_last_release_ms_ = 0;
    bool     btn_long_fired_ = false;
    uint8_t  btn_click_count_ = 0;
};

} // namespace hal

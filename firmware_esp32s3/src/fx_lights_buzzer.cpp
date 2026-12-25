/**
 * @file fx_lights_buzzer.cpp
 * @brief WS2812B 汽车级联动灯光（转向流水/刹车高亮/倒车白灯/原地呼吸双闪/急停红闪/迎宾）+ 蜂鸣器实现
 */

#include "fx_lights_buzzer.h"
#include "pin_config.h"
#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <cmath>

namespace fx {

namespace {
Adafruit_NeoPixel s_strip(PinConfig::WS2812B_COUNT, PinConfig::WS2812B_PIN, NEO_GRB + NEO_KHZ800);

// 默认 16 颗灯珠分区布局：
// [0..3] 前左，[4..7] 前右，[8..11] 后左，[12..15] 后右
// （若只有 1 颗板载灯珠，第 0 颗自动呈现整车核心状态色）
void fill_range(uint16_t start_idx, uint16_t count, uint32_t color) {
    uint16_t n = s_strip.numPixels();
    for (uint16_t i = start_idx; i < start_idx + count && i < n; ++i) {
        s_strip.setPixelColor(i, color);
    }
}
} // namespace

void LightsAndBuzzerFX::begin() {
    pinMode(PinConfig::BUZZER_PIN, OUTPUT);
    set_buzzer_hw(false);

    s_strip.begin();
    s_strip.setBrightness(96);
    s_strip.clear();
    s_strip.show();

    boot_ms_ = millis();
    play_beep(BeepPattern::BOOT_CHIME, boot_ms_);
}

void LightsAndBuzzerFX::play_beep(BeepPattern pattern, uint32_t now_ms) {
    active_pattern_ = pattern;
    pattern_start_ms_ = now_ms;
}

void LightsAndBuzzerFX::set_buzzer_hw(bool on) {
    bool level = PinConfig::BUZZER_ACTIVE_HIGH ? on : !on;
    digitalWrite(PinConfig::BUZZER_PIN, level ? HIGH : LOW);
}

void LightsAndBuzzerFX::update(const app::SharedTelemetry& t, uint32_t now_ms) {
    if (t.gear != last_gear_) {
        last_gear_ = t.gear;
        if (t.gear != kin::GearState::ESTOP_LATCHED) {
            play_beep(BeepPattern::GEAR_SWITCH, now_ms);
        }
    }
    update_lights(t, now_ms);
    update_buzzer(t, now_ms);
}

void LightsAndBuzzerFX::update_lights(const app::SharedTelemetry& t, uint32_t now_ms) {
    if ((now_ms - last_led_ms_) < 33U) {
        return; // ~30Hz 流畅动效
    }
    last_led_ms_ = now_ms;

    uint16_t n = s_strip.numPixels();
    uint32_t col_off   = s_strip.Color(0, 0, 0);
    uint32_t col_red   = s_strip.Color(255, 0, 0);
    uint32_t col_red_lo= s_strip.Color(70, 0, 0);
    uint32_t col_white = s_strip.Color(220, 220, 235);
    uint32_t col_cyan  = s_strip.Color(0, 190, 255);
    uint32_t col_amber = s_strip.Color(255, 130, 0);

    // 1. 开机 1.5s 迎宾彩虹跑马灯
    if ((now_ms - boot_ms_) < 1500U) {
        uint16_t base_hue = static_cast<uint16_t>((now_ms - boot_ms_) * 40U);
        for (uint16_t i = 0; i < n; ++i) {
            uint16_t hue = base_hue + i * (65536U / (n > 0 ? n : 1));
            s_strip.setPixelColor(i, s_strip.gamma32(s_strip.ColorHSV(hue, 255, 180)));
        }
        s_strip.show();
        return;
    }

    // 2. 急停或后超声 AEB 触发：全车高频红灯爆闪
    if (t.gear == kin::GearState::ESTOP_LATCHED || t.rear_aeb_active) {
        bool flash = ((now_ms / 140U) % 2U) == 0U;
        fill_range(0, n, flash ? col_red : col_off);
        s_strip.show();
        return;
    }

    // 3. 原地转向（PIVOT 坦克掉头）：琥珀黄呼吸双闪，提醒周围人员避让
    if (t.gear == kin::GearState::PIVOT) {
        float phase = static_cast<float>(now_ms % 1000U) / 1000.0f;
        float breath = 0.25f + 0.75f * (0.5f - 0.5f * std::cos(2.0f * kin::kPi * phase));
        uint8_t r = static_cast<uint8_t>(255.0f * breath);
        uint8_t g = static_cast<uint8_t>(120.0f * breath);
        fill_range(0, n, s_strip.Color(r, g, 0));
        s_strip.show();
        return;
    }

    // 4. 常规驾驶：前日行灯（Web遥控呈青色科技感，物理驾驶呈纯白）+ 后尾灯/刹车灯/倒车灯
    uint32_t front_col = t.web_rc_active ? col_cyan : col_white;
    uint32_t rear_col = col_red_lo;
    if (t.gear == kin::GearState::REVERSE) {
        rear_col = col_white; // 倒车纯白高亮灯
    } else if (t.brake_norm > 0.08f || t.active_mode == kin::DriveMode::ACTIVE_BRAKE || t.auto_hold_active) {
        rear_col = col_red;   // 刹车/驻车高亮红灯
    }

    fill_range(0, 8, front_col);
    fill_range(8, 8, rear_col);

    // 5. 转向流水灯（方向盘打角 > 15° 激活同侧前+后流水琥珀黄）
    if (std::fabs(t.steering_deg) > 15.0f) {
        uint8_t step = static_cast<uint8_t>((now_ms / 110U) % 5U); // 0..3 流水点亮，4 全灭间隔
        if (step < 4U) {
            if (t.steering_deg > 0.0f) {
                // 左转：前左 [0..3] 与 后左 [8..11] 流水点亮
                for (uint8_t k = 0; k <= step; ++k) {
                    if (k < n) s_strip.setPixelColor(3 - k, col_amber);
                    if (8 + k < n) s_strip.setPixelColor(11 - k, col_amber);
                }
            } else {
                // 右转：前右 [4..7] 与 后右 [12..15] 流水点亮
                for (uint8_t k = 0; k <= step; ++k) {
                    if (4 + k < n) s_strip.setPixelColor(4 + k, col_amber);
                    if (12 + k < n) s_strip.setPixelColor(12 + k, col_amber);
                }
            }
        }
    }

    s_strip.show();
}

void LightsAndBuzzerFX::update_buzzer(const app::SharedTelemetry& t, uint32_t now_ms) {
    // 1. 最高优先级：倒车 AEB 或急停触发连续急促警报
    if (t.rear_aeb_active) {
        set_buzzer_hw(true); // 持续长鸣提醒紧急刹停
        return;
    }
    if (t.gear == kin::GearState::ESTOP_LATCHED && !t.estop_waiting_zero) {
        set_buzzer_hw(((now_ms / 250U) % 2U) == 0U);
        return;
    }

    // 2. 一次性短促提示音（开机/切挡/校准完成）
    if (active_pattern_ != BeepPattern::NONE) {
        uint32_t dt = now_ms - pattern_start_ms_;
        bool on = false;
        switch (active_pattern_) {
            case BeepPattern::BOOT_CHIME:
                on = (dt < 70U) || (dt >= 120U && dt < 200U);
                if (dt >= 220U) active_pattern_ = BeepPattern::NONE;
                break;
            case BeepPattern::GEAR_SWITCH:
                on = (dt < 45U);
                if (dt >= 60U) active_pattern_ = BeepPattern::NONE;
                break;
            case BeepPattern::CALIB_OK:
                on = (dt < 80U) || (dt >= 130U && dt < 210U) || (dt >= 260U && dt < 420U);
                if (dt >= 450U) active_pattern_ = BeepPattern::NONE;
                break;
            case BeepPattern::ERROR_DOUBLE:
                on = (dt < 120U) || (dt >= 200U && dt < 320U);
                if (dt >= 350U) active_pattern_ = BeepPattern::NONE;
                break;
            default:
                active_pattern_ = BeepPattern::NONE;
                break;
        }
        set_buzzer_hw(on);
        return;
    }

    // 3. 倒车雷达变频“嘀-嘀-嘀”（距离 1.6m -> 0.45m 越近间隔越短）
    if (t.gear == kin::GearState::REVERSE) {
        uint32_t period_ms = 900U;
        if (t.rear_ultra_m < 1.6f) {
            float ratio = kin::clampf((t.rear_ultra_m - 0.45f) / 1.15f, 0.0f, 1.0f);
            period_ms = static_cast<uint32_t>(160.0f + ratio * 640.0f);
        }
        set_buzzer_hw((now_ms % period_ms) < 75U);
        return;
    }

    set_buzzer_hw(false);
}

} // namespace fx

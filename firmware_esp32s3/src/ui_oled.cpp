/**
 * @file ui_oled.cpp
 * @brief 128x64 OLED 仪表盘绘制实现（基于轻量稳定的 U8g2）
 */

#include "ui_oled.h"
#include "pin_config.h"
#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <cstdio>
#include <cmath>

namespace ui {

namespace {
// 硬件 I2C SSD1306 128x64 全缓冲模式（单帧刷新快，无闪烁）
U8G2_SSD1306_128X64_NONAME_F_HW_I2C s_oled(U8G2_R0, U8X8_PIN_NONE);

int dist_to_bar_width(float dist_m, int max_w) {
    // 越近条越满（2.0m -> 0px, 0.2m -> max_w）
    float danger = kin::clampf((2.0f - dist_m) / 1.8f, 0.0f, 1.0f);
    return static_cast<int>(danger * static_cast<float>(max_w));
}
} // namespace

void OledDashboard::begin() {
    Wire.begin(PinConfig::I2C_SDA_PIN, PinConfig::I2C_SCL_PIN, 400000);
    s_oled.begin();
    s_oled.clearBuffer();
    s_oled.setFont(u8g2_font_ncenB10_tr);
    s_oled.drawStr(10, 28, "ACKERMANN S3");
    s_oled.setFont(u8g2_font_6x10_tr);
    s_oled.drawStr(16, 48, "Booting Dual-Core...");
    s_oled.sendBuffer();
    initialized_ = true;
}

void OledDashboard::next_page() {
    page_ = (page_ + 1) % 2;
}

void OledDashboard::render(
    const app::SharedTelemetry& t,
    app::CalibStep calib_step,
    const char* ip_str,
    uint32_t now_ms
) {
    if (!initialized_ || (now_ms - last_draw_ms_) < 100U) {
        return;
    }
    last_draw_ms_ = now_ms;

    s_oled.clearBuffer();
    if (calib_step != app::CalibStep::IDLE) {
        draw_calib_page(t, calib_step);
    } else if (page_ == 0) {
        draw_main_page(t);
    } else {
        draw_diag_page(t, ip_str);
    }
    s_oled.sendBuffer();
}

void OledDashboard::draw_main_page(const app::SharedTelemetry& t) {
    char buf[32];

    // 1. 左上：反显大档位徽章（D / R / HOLD / PIVOT / ESTOP）
    const char* gear_str = kin::gear_to_string(t.gear);
    s_oled.drawBox(0, 0, 46, 17);
    s_oled.setDrawColor(0);
    s_oled.setFont(u8g2_font_7x13B_tr);
    s_oled.drawStr(4, 13, gear_str);
    s_oled.setDrawColor(1);

    // 2. 右上：主电池电压与电量百分比
    s_oled.setFont(u8g2_font_6x10_tr);
    std::snprintf(buf, sizeof(buf), "%.1fV %u%%", t.battery_v, static_cast<unsigned>(t.battery_pct));
    s_oled.drawStr(54, 11, buf);

    // 状态小标签（Web遥控 / AEB / 限速 / 待归零）
    if (t.estop_waiting_zero) {
        s_oled.drawStr(54, 21, "ZERO PEDAL!");
    } else if (t.rear_aeb_active) {
        s_oled.drawStr(54, 21, "!REAR AEB!");
    } else if (t.front_cap_active) {
        s_oled.drawStr(54, 21, "FRONT CAP");
    } else if (t.web_rc_active) {
        s_oled.drawStr(54, 21, "WEB RC ON");
    } else if (t.pedal_fault) {
        s_oled.drawStr(54, 21, "PEDAL FLT!");
    } else if (t.auto_hold_active) {
        s_oled.drawStr(54, 21, "AUTO HOLD");
    }

    // 3. 中央：超大数字车速（km/h）
    s_oled.setFont(u8g2_font_logisoso22_tn);
    std::snprintf(buf, sizeof(buf), "%.1f", std::fabs(t.speed_km_h));
    s_oled.drawStr(6, 46, buf);
    s_oled.setFont(u8g2_font_6x10_tr);
    s_oled.drawStr(66, 36, "km/h");
    std::snprintf(buf, sizeof(buf), "ST:%+.0f", t.steering_deg);
    s_oled.drawStr(66, 46, buf);

    // 4. 底部：前/后超声波障碍距离条
    s_oled.drawHLine(0, 50, 128);
    s_oled.setFont(u8g2_font_5x7_tr);
    std::snprintf(buf, sizeof(buf), "F:%.1fm", t.front_ultra_m);
    s_oled.drawStr(0, 62, buf);
    s_oled.drawFrame(32, 55, 28, 7);
    s_oled.drawBox(33, 56, dist_to_bar_width(t.front_ultra_m, 26), 5);

    std::snprintf(buf, sizeof(buf), "R:%.1fm", t.rear_ultra_m);
    s_oled.drawStr(65, 62, buf);
    s_oled.drawFrame(97, 55, 28, 7);
    s_oled.drawBox(98, 56, dist_to_bar_width(t.rear_ultra_m, 26), 5);
}

void OledDashboard::draw_diag_page(const app::SharedTelemetry& t, const char* ip_str) {
    char buf[36];
    s_oled.setFont(u8g2_font_6x10_tr);
    s_oled.drawStr(0, 9, "== DIAG & SENSORS ==");

    std::snprintf(buf, sizeof(buf), "L:%+4.0f R:%+4.0f RPM", t.left_rpm, t.right_rpm);
    s_oled.drawStr(0, 21, buf);

    std::snprintf(buf, sizeof(buf), "TH:%4.0f(%2.0f%%)", t.throttle_adc_raw, t.throttle_norm * 100.0f);
    s_oled.drawStr(0, 32, buf);

    std::snprintf(buf, sizeof(buf), "BR:%4.0f(%2.0f%%)", t.brake_adc_raw, t.brake_norm * 100.0f);
    s_oled.drawStr(0, 43, buf);

    std::snprintf(buf, sizeof(buf), "Loop:%luus LTR:%.0f%%",
        static_cast<unsigned long>(t.control_loop_us), t.rollover_risk_pct);
    s_oled.drawStr(0, 53, buf);

    std::snprintf(buf, sizeof(buf), "IP:%s", ip_str ? ip_str : "192.168.4.1");
    s_oled.drawStr(0, 63, buf);
}

void OledDashboard::draw_calib_page(const app::SharedTelemetry& t, app::CalibStep step) {
    char buf[36];
    s_oled.setFont(u8g2_font_7x13B_tr);
    s_oled.drawStr(0, 13, "CALIBRATION");
    s_oled.drawHLine(0, 16, 128);
    s_oled.setFont(u8g2_font_6x10_tr);

    switch (step) {
        case app::CalibStep::PEDAL_RELEASED:
            s_oled.drawStr(0, 30, "1/4 Release BOTH");
            s_oled.drawStr(0, 41, "pedals, click BTN");
            break;
        case app::CalibStep::THROTTLE_FULL:
            s_oled.drawStr(0, 30, "2/4 Press THROTTLE");
            s_oled.drawStr(0, 41, "to FULL, click BTN");
            break;
        case app::CalibStep::BRAKE_FULL:
            s_oled.drawStr(0, 30, "3/4 Press BRAKE");
            s_oled.drawStr(0, 41, "to FULL, click BTN");
            break;
        case app::CalibStep::STEER_CENTER:
            s_oled.drawStr(0, 30, "4/4 Center STEER");
            s_oled.drawStr(0, 41, "wheel, click BTN");
            break;
        case app::CalibStep::DONE_SAVED:
            s_oled.drawStr(0, 34, "SAVED TO NVS!");
            s_oled.drawStr(0, 47, "Ready to drive.");
            break;
        default:
            break;
    }

    std::snprintf(buf, sizeof(buf), "TH:%4.0f  BR:%4.0f", t.throttle_adc_raw, t.brake_adc_raw);
    s_oled.drawStr(0, 61, buf);
}

} // namespace ui

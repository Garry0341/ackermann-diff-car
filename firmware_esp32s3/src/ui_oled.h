/**
 * @file ui_oled.h
 * @brief 128x64 I2C SSD1306 OLED 简洁高可读仪表盘与一键标定向导页
 */

#pragma once

#include <stdint.h>
#include "app_shared.h"

namespace ui {

class OledDashboard {
public:
    void begin();
    void next_page();
    uint8_t current_page() const { return page_; }

    // Core 0 以 ~10Hz 调用，刷新屏幕
    void render(
        const app::SharedTelemetry& t,
        app::CalibStep calib_step,
        const char* ip_str,
        uint32_t now_ms
    );

private:
    void draw_main_page(const app::SharedTelemetry& t);
    void draw_diag_page(const app::SharedTelemetry& t, const char* ip_str);
    void draw_calib_page(const app::SharedTelemetry& t, app::CalibStep step);

    uint8_t page_ = 0;
    uint32_t last_draw_ms_ = 0;
    bool initialized_ = false;
};

} // namespace ui

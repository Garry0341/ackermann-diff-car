/**
 * @file fx_lights_buzzer.h
 * @brief WS2812B 联动车灯效果 + 有源蜂鸣器非阻塞提示音/倒车变频雷达
 */

#pragma once

#include <stdint.h>
#include "app_shared.h"

namespace fx {

enum class BeepPattern : uint8_t {
    NONE = 0,
    BOOT_CHIME = 1,
    GEAR_SWITCH = 2,
    CALIB_OK = 3,
    ERROR_DOUBLE = 4
};

class LightsAndBuzzerFX {
public:
    void begin();

    // 触发一次短促事件提示音（非阻塞）
    void play_beep(BeepPattern pattern, uint32_t now_ms);

    // Core 0 以 ~30Hz 调用：刷新 WS2812B 灯带与蜂鸣器节拍
    void update(const app::SharedTelemetry& t, uint32_t now_ms);

private:
    void update_lights(const app::SharedTelemetry& t, uint32_t now_ms);
    void update_buzzer(const app::SharedTelemetry& t, uint32_t now_ms);
    void set_buzzer_hw(bool on);

    uint32_t boot_ms_ = 0;
    uint32_t last_led_ms_ = 0;
    BeepPattern active_pattern_ = BeepPattern::NONE;
    uint32_t pattern_start_ms_ = 0;
    kin::GearState last_gear_ = kin::GearState::HOLD;
};

} // namespace fx

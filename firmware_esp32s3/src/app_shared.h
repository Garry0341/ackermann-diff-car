/**
 * @file app_shared.h
 * @brief ESP32-S3 Core 0 (网络/UI/感知) 与 Core 1 (100Hz 实时运动学核) 共享数据契约
 *
 * 采用 FreeRTOS 临界区自旋锁保护的轻量值拷贝结构体，零动态内存分配、零死锁风险。
 */

#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include "kinematics_types.h"
#include "drive_state_machine.h"

namespace app {

// 校准向导状态（供 OLED 与 WebUI 联动引导用户一步步完成非满量程踏板与方向盘标定）
enum class CalibStep : uint8_t {
    IDLE = 0,
    PEDAL_RELEASED = 1,   // 第1步：双脚松开踏板，采集 min
    THROTTLE_FULL = 2,    // 第2步：油门踩到底，采集 throttle max
    BRAKE_FULL = 3,       // 第3步：刹车踩到底，采集 brake max
    STEER_CENTER = 4,     // 第4步：方向盘回正，归零中心点
    DONE_SAVED = 5        // 已自动写入 NVS Flash
};

// Core 0 -> Core 1：感知与远程交互输入
struct SharedFromCore0 {
    float front_ultra_m = 4.0f;
    float rear_ultra_m = 4.0f;

    // WebUI 虚拟摇杆与远程控制
    bool  web_rc_enabled = false;
    float web_rc_throttle = 0.0f;         // [-1.0, 1.0]
    float web_rc_steering_deg = 0.0f;     // [-180, 180]
    bool  web_rc_brake = false;
    uint32_t web_rc_last_ms = 0;          // 最近一次收到 Web 心跳的 millis()

    bool  web_estop_latched = false;
    bool  pivot_toggle_pending = false;   // 边沿标志，Core 1 消费后清零
    bool  steer_zero_pending = false;     // 方向盘一键回中清零请求
    bool  clear_fault_pending = false;    // 人工清除堵转/故障锁存

    // 在线热调参下发包（WebUI 修改后置 config_dirty = true）
    bool  config_dirty = false;
    kin::System1Config sys1_cfg = kin::System1Config::for_hoverboard_8inch();
    kin::System2Config sys2_cfg = kin::System2Config::for_esp32s3_zs_x11h_2wire();
    kin::DriveStateConfig dsm_cfg;
    kin::PedalCalibration throttle_cal;
    kin::PedalCalibration brake_cal;
    float steer_ticks_per_deg = 2.0f;     // 摩擦轮方向盘每度脉冲数
};

// Core 1 -> Core 0：实时底盘遥测快照
struct SharedTelemetry {
    kin::GearState gear = kin::GearState::HOLD;
    kin::FaultState fault = kin::FaultState::OK;
    kin::DriveMode active_mode = kin::DriveMode::DRIVE;

    float speed_m_s = 0.0f;
    float speed_km_h = 0.0f;
    float left_rpm = 0.0f;
    float right_rpm = 0.0f;
    float pwm_left = 0.0f;
    float pwm_right = 0.0f;
    float trip_odometer_m = 0.0f;
    float rollover_risk_pct = 0.0f;

    float steering_deg = 0.0f;
    float throttle_norm = 0.0f;
    float brake_norm = 0.0f;
    float throttle_adc_raw = 0.0f;
    float brake_adc_raw = 0.0f;
    float battery_v = 38.0f;
    uint8_t battery_pct = 80;

    float front_ultra_m = 4.0f;
    float rear_ultra_m = 4.0f;

    bool  hw_estop = false;
    bool  estop_waiting_zero = false;
    bool  pedal_fault = false;
    bool  web_rc_active = false;
    bool  front_cap_active = false;
    bool  rear_aeb_active = false;
    bool  low_battery_active = false;
    bool  auto_hold_active = false;

    uint32_t control_loop_us = 0;         // Core 1 单周期耗时（微秒），用于监控实时性
};

// 全局共享上下文（单实例）
struct SharedBus {
    portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    SharedFromCore0 from_core0;
    SharedTelemetry telem;
    CalibStep calib_step = CalibStep::IDLE;

    void write_telemetry(const SharedTelemetry& t) {
        portENTER_CRITICAL(&mux);
        telem = t;
        portEXIT_CRITICAL(&mux);
    }

    SharedTelemetry read_telemetry() {
        SharedTelemetry copy;
        portENTER_CRITICAL(&mux);
        copy = telem;
        portEXIT_CRITICAL(&mux);
        return copy;
    }

    SharedFromCore0 consume_core0_snapshot() {
        SharedFromCore0 copy;
        portENTER_CRITICAL(&mux);
        copy = from_core0;
        from_core0.pivot_toggle_pending = false;
        from_core0.steer_zero_pending = false;
        from_core0.clear_fault_pending = false;
        from_core0.config_dirty = false;
        portEXIT_CRITICAL(&mux);
        return copy;
    }
};

extern SharedBus g_shared;

} // namespace app

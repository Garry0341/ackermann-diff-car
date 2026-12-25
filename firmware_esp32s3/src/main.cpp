/**
 * @file main.cpp
 * @brief ESP32-S3 模拟阿克曼差动移动桌板车 双核 FreeRTOS 固件入口
 *
 * 双核职责严格隔离：
 * - Core 1（高优先级 100Hz 硬定时任务，CPU 占用 < 2%）：
 *   PCNT 2线霍尔读数 + 方向盘编码器 + 油门/刹车/电池 ADC + 驾驶状态机仲裁 +
 *   系统 1（模拟阿克曼/原地转向）+ 系统 2（匀加速/怠速保轨/交叉耦合/HSA）+
 *   统一驱动 HAL（ZS-X11H 过零换向互锁 + LEDC PWM & 线性 BRAKE 输出）
 * - Core 0（软实时交互与感知核）：
 *   前/后超声波非阻塞测距 + 128x64 OLED 仪表盘 + WS2812B 联动车灯 +
 *   有源蜂鸣器 + 多功能键标定向导 + Wi-Fi AP/WebUI/WebSocket 10Hz 推流
 */

#include <Arduino.h>
#include <cstring>
#include <esp_arduino_version.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "pin_config.h"
#include "app_shared.h"
#include "ackermann_mapper.h"
#include "speed_controller.h"
#include "driver_hal.h"
#include "drive_state_machine.h"

#include "hal_esp32_pcnt.h"
#include "hal_inputs.h"
#include "hal_ultrasonic.h"
#include "ui_oled.h"
#include "fx_lights_buzzer.h"
#include "web_server.h"

// 全局双核共享总线
app::SharedBus app::g_shared;

namespace {

// 硬件外设实例
hal::Esp32PcntEncoders s_pcnt;
hal::VehicleInputsHAL  s_inputs;
hal::UltrasonicDualHAL s_ultra;
ui::OledDashboard      s_oled;
fx::LightsAndBuzzerFX  s_fx;
web::CarWebServer      s_web;

// 持久化配置主副本（Core 0 读写，修改后原子推送给 Core 1）
hal::PersistedConfig   s_cfg;
uint32_t               s_calib_done_ms = 0;

// ============================================================================
// 兼容 Arduino-ESP32 2.x 与 3.x 的 LEDC 轻量封装（12kHz PWM + 线性 BRAKE）
// ============================================================================
void motor_pwm_attach(int pin, uint8_t ch) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    (void)ch;
    ledcAttach(pin, PinConfig::MOTOR_PWM_FREQ_HZ, PinConfig::MOTOR_PWM_RES_BITS);
    ledcWrite(pin, 0);
#else
    ledcSetup(ch, PinConfig::MOTOR_PWM_FREQ_HZ, PinConfig::MOTOR_PWM_RES_BITS);
    ledcAttachPin(pin, ch);
    ledcWrite(ch, 0);
#endif
}

void motor_pwm_write(int pin, uint8_t ch, uint16_t ccr) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    (void)ch;
    ledcWrite(pin, ccr);
#else
    (void)pin;
    ledcWrite(ch, ccr);
#endif
}

void init_motor_pins() {
    pinMode(PinConfig::L_DIR_PIN, OUTPUT);
    pinMode(PinConfig::R_DIR_PIN, OUTPUT);
    pinMode(PinConfig::MOTORS_STOP_PIN, OUTPUT);

    // 上电默认安全状态：拉低 STOP（硬停机）、PWM=0、BRAKE=0
    digitalWrite(PinConfig::MOTORS_STOP_PIN, LOW);
    digitalWrite(PinConfig::L_DIR_PIN, HIGH);
    digitalWrite(PinConfig::R_DIR_PIN, HIGH);

    motor_pwm_attach(PinConfig::L_PWM_PIN,   PinConfig::LEDC_CH_L_PWM);
    motor_pwm_attach(PinConfig::R_PWM_PIN,   PinConfig::LEDC_CH_R_PWM);
    motor_pwm_attach(PinConfig::L_BRAKE_PIN, PinConfig::LEDC_CH_L_BRAKE);
    motor_pwm_attach(PinConfig::R_BRAKE_PIN, PinConfig::LEDC_CH_R_BRAKE);
}

void apply_motor_hal_outputs(
    const kin::DriverPinCommand& left_cmd,
    const kin::DriverPinCommand& right_cmd,
    const kin::MotorDriverProfile& left_prof,
    const kin::MotorDriverProfile& right_prof
) {
    // 1. 公共硬停机 STOP 脚（只要任一轮请求硬停即拉低 STOP）
    bool stop_active_left  = left_prof.stop_active_low  ? (!left_cmd.stop_gpio_high)  : left_cmd.stop_gpio_high;
    bool stop_active_right = right_prof.stop_active_low ? (!right_cmd.stop_gpio_high) : right_cmd.stop_gpio_high;
    bool any_stop = stop_active_left || stop_active_right;
    bool stop_pin_high = left_prof.stop_active_low ? (!any_stop) : any_stop;
    digitalWrite(PinConfig::MOTORS_STOP_PIN, stop_pin_high ? HIGH : LOW);

    // 2. 方向脚 DIR
    digitalWrite(PinConfig::L_DIR_PIN, left_cmd.dir_gpio_high ? HIGH : LOW);
    digitalWrite(PinConfig::R_DIR_PIN, right_cmd.dir_gpio_high ? HIGH : LOW);

    // 3. 油门 PWM 占空比
    motor_pwm_write(PinConfig::L_PWM_PIN, PinConfig::LEDC_CH_L_PWM, left_cmd.pwm_ccr);
    motor_pwm_write(PinConfig::R_PWM_PIN, PinConfig::LEDC_CH_R_PWM, right_cmd.pwm_ccr);

    // 4. 线性/开关 BRAKE 输出（ZS-X11H 为高有效线性刹车，直接输出 0~1023 占空比）
    auto calc_brake_ccr = [](const kin::DriverPinCommand& c, const kin::MotorDriverProfile& p) -> uint16_t {
        if (p.brake_is_proportional) {
            float duty = p.brake_active_low ? (1.0f - c.brake_duty) : c.brake_duty;
            return static_cast<uint16_t>(kin::clampf(duty, 0.0f, 1.0f) * PinConfig::MOTOR_PWM_MAX_CCR);
        }
        return c.brake_gpio_high ? PinConfig::MOTOR_PWM_MAX_CCR : 0U;
    };
    motor_pwm_write(PinConfig::L_BRAKE_PIN, PinConfig::LEDC_CH_L_BRAKE, calc_brake_ccr(left_cmd, left_prof));
    motor_pwm_write(PinConfig::R_BRAKE_PIN, PinConfig::LEDC_CH_R_BRAKE, calc_brake_ccr(right_cmd, right_prof));
}

void push_config_to_core1(const hal::PersistedConfig& cfg) {
    portENTER_CRITICAL(&app::g_shared.mux);
    app::g_shared.from_core0.sys1_cfg = cfg.sys1;
    app::g_shared.from_core0.sys2_cfg = cfg.sys2;
    app::g_shared.from_core0.dsm_cfg = cfg.dsm;
    app::g_shared.from_core0.throttle_cal = cfg.throttle_cal;
    app::g_shared.from_core0.brake_cal = cfg.brake_cal;
    app::g_shared.from_core0.steer_ticks_per_deg = cfg.steer_ticks_per_deg;
    app::g_shared.from_core0.config_dirty = true;
    portEXIT_CRITICAL(&app::g_shared.mux);
}

// 踏板/方向盘一键标定动作执行（供 OLED 按键向导和 WebUI 共用）
void execute_calib_action(const char* step_name) {
    app::SharedTelemetry t = app::g_shared.read_telemetry();
    if (std::strcmp(step_name, "released") == 0) {
        s_cfg.throttle_cal.raw_min = t.throttle_adc_raw;
        s_cfg.brake_cal.raw_min = t.brake_adc_raw;
    } else if (std::strcmp(step_name, "th_full") == 0) {
        s_cfg.throttle_cal.raw_max = t.throttle_adc_raw;
    } else if (std::strcmp(step_name, "br_full") == 0) {
        s_cfg.brake_cal.raw_max = t.brake_adc_raw;
    } else if (std::strcmp(step_name, "steer_zero") == 0) {
        portENTER_CRITICAL(&app::g_shared.mux);
        app::g_shared.from_core0.steer_zero_pending = true;
        portEXIT_CRITICAL(&app::g_shared.mux);
    }
    push_config_to_core1(s_cfg);
    s_fx.play_beep(fx::BeepPattern::CALIB_OK, millis());
}

// ============================================================================
// Core 1 实时运动学闭环任务（100Hz 硬定时，dt = 0.01s）
// ============================================================================
void task_kinematics_core1(void* /*pvParameters*/) {
    // 核心算法对象全部栈/静态分配，零运行期堆分配
    kin::AckermannDiffMapper mapper(s_cfg.sys1);
    kin::DualWheelSpeedController speed_ctrl(s_cfg.sys2);
    kin::DriveStateMachine dsm(s_cfg.dsm, s_cfg.throttle_cal, s_cfg.brake_cal);

    // 驱动板档案：默认双红色 ZS-X11H（右轮镜像安装设 invert_wheel_mount = true）
    // 如需切换 ZS-X11F / H桥 / FOC，仅需替换此处工厂函数，核心算法零改动！
    kin::MotorDriverProfile left_prof  = kin::MotorDriverProfile::zs_x11h_hall(false);
    kin::MotorDriverProfile right_prof = kin::MotorDriverProfile::zs_x11h_hall(true);
    kin::UniversalMotorDriverHAL left_hal(left_prof, PinConfig::MOTOR_PWM_MAX_CCR);
    kin::UniversalMotorDriverHAL right_hal(right_prof, PinConfig::MOTOR_PWM_MAX_CCR);

    kin::SpeedometerDisplay speedo(
        s_cfg.sys1.wheel_radius_m,
        s_cfg.sys1.track_width_m,
        s_cfg.sys1.cg_height_m
    );

    s_pcnt.set_steering_ticks_per_deg(s_cfg.steer_ticks_per_deg);

    constexpr float kDt = 0.01f;
    constexpr TickType_t kPeriodTicks = pdMS_TO_TICKS(10);
    TickType_t last_wake = xTaskGetTickCount();

    float last_body_v_meas = 0.0f;

    for (;;) {
        vTaskDelayUntil(&last_wake, kPeriodTicks);
        uint32_t t0_us = micros();
        uint32_t now_ms = millis();

        // 1. 消费来自 Core 0 的感知与热调参快照
        app::SharedFromCore0 c0 = app::g_shared.consume_core0_snapshot();
        if (c0.config_dirty) {
            mapper.set_config(c0.sys1_cfg);
            speed_ctrl.set_config(c0.sys2_cfg);
            dsm.set_config(c0.dsm_cfg);
            dsm.set_pedal_calibrations(c0.throttle_cal, c0.brake_cal);
            speedo.configure(c0.sys1_cfg.wheel_radius_m, c0.sys1_cfg.track_width_m, c0.sys1_cfg.cg_height_m);
            s_pcnt.set_steering_ticks_per_deg(c0.steer_ticks_per_deg);
        }
        if (c0.steer_zero_pending) {
            s_pcnt.zero_steering_center();
        }
        if (c0.clear_fault_pending) {
            speed_ctrl.clear_fault();
        }

        // 2. 采样硬件输入：PCNT 双轮霍尔 + 方向盘编码器 + ADC1 踏板/电池 + 物理急停
        int32_t dl_ticks = s_pcnt.read_and_clear_left_wheel();
        int32_t dr_ticks = s_pcnt.read_and_clear_right_wheel();
        s_pcnt.update_steering();
        s_inputs.sample_fast();

        // 右轮镜像安装：若实车向前推车时右轮 RPM 为负，把此处 invert_dir 改为 true
        kin::TachometerSample left_tach_sample  = kin::TachometerSample::from_pcnt_delta(dl_ticks, false);
        kin::TachometerSample right_tach_sample = kin::TachometerSample::from_pcnt_delta(dr_ticks, true);

        // 3. 驾驶交互状态机仲裁（踏板非满量程重映射 + D<->R 刹停再踩倒车 + PIVOT + 前限速/后AEB + 急停归零）
        kin::VehicleSensorsInput sin;
        sin.throttle_adc_raw = s_inputs.throttle_adc_filtered();
        sin.brake_adc_raw = s_inputs.brake_adc_filtered();
        sin.steering_wheel_deg = s_pcnt.steering_wheel_deg();
        sin.hw_estop_pressed = s_inputs.is_hw_estop_active();
        sin.pivot_toggle_request = c0.pivot_toggle_pending;
        sin.web_estop_request = c0.web_estop_latched;
        sin.web_rc_enabled = c0.web_rc_enabled;
        sin.web_rc_throttle = c0.web_rc_throttle;
        sin.web_rc_steering_deg = c0.web_rc_steering_deg;
        sin.web_rc_brake = c0.web_rc_brake;
        sin.web_rc_last_heartbeat_age_s = static_cast<float>(now_ms - c0.web_rc_last_ms) * 0.001f;
        sin.front_ultra_m = c0.front_ultra_m;
        sin.rear_ultra_m = c0.rear_ultra_m;
        sin.battery_voltage_v = s_inputs.battery_voltage_v();

        kin::DriveArbitrationOutput arb = dsm.update(
            sin,
            last_body_v_meas,
            mapper.config().max_vehicle_speed_m_s,
            kDt
        );

        // 4. 系统 1：模拟阿克曼转向（或 PIVOT 原地转向）-> 双轮目标转速
        kin::AckermannOutput ack = mapper.compute(arb.driver_input, last_body_v_meas, kDt);

        // 5. 系统 2：匀加速/S曲线 + 松电门保轨 + Koren-Borenstein 交叉耦合 + HSA 坡道驻车
        kin::WheelSpeedCommand wcmd;
        wcmd.left_rad_s = ack.left_rad_s;
        wcmd.right_rad_s = ack.right_rad_s;
        wcmd.mode = ack.recommended_mode;

        kin::ControllerOutput ctrl = speed_ctrl.step(
            wcmd,
            left_tach_sample,
            right_tach_sample,
            kDt,
            false,
            0.0f,
            &arb.safety_override
        );
        last_body_v_meas = ctrl.body_v_meas;

        // 6. 统一驱动 HAL：过零安全换向互锁 + HSA 电子手刹 + AEB 满力刹车 + 人工线性刹车
        bool estop_hw = (ctrl.active_mode == kin::DriveMode::ESTOP) || (arb.gear == kin::GearState::ESTOP_LATCHED);
        float force_brake = arb.force_brake_strength;
        if (ctrl.aeb_brake_strength > force_brake) {
            force_brake = ctrl.aeb_brake_strength;
        }
        if (ctrl.auto_hold_brake && force_brake < 0.70f) {
            force_brake = 0.70f; // 坡道自动驻车温柔稳锁
        }

        kin::DriverPinCommand l_pin = left_hal.update(
            ctrl.pwm_left, ctrl.meas_left_rad_s, kDt,
            true, ctrl.ref_left_rad_s, estop_hw, force_brake
        );
        kin::DriverPinCommand r_pin = right_hal.update(
            ctrl.pwm_right, ctrl.meas_right_rad_s, kDt,
            true, ctrl.ref_right_rad_s, estop_hw, force_brake
        );

        apply_motor_hal_outputs(l_pin, r_pin, left_prof, right_prof);

        // 7. 更新实时仪表盘遥测并发布给 Core 0
        kin::SpeedometerReading spd = speedo.update(ctrl.meas_left_rad_s, ctrl.meas_right_rad_s, kDt);

        app::SharedTelemetry telem;
        telem.gear = arb.gear;
        telem.fault = ctrl.fault;
        telem.active_mode = ctrl.active_mode;
        telem.speed_m_s = spd.speed_m_s;
        telem.speed_km_h = spd.speed_km_h;
        telem.left_rpm = spd.left_rpm;
        telem.right_rpm = spd.right_rpm;
        telem.pwm_left = ctrl.pwm_left;
        telem.pwm_right = ctrl.pwm_right;
        telem.trip_odometer_m = spd.trip_odometer_m;
        telem.rollover_risk_pct = spd.rollover_risk_pct;
        telem.steering_deg = arb.web_rc_active ? sin.web_rc_steering_deg : sin.steering_wheel_deg;
        telem.throttle_norm = arb.throttle_norm;
        telem.brake_norm = arb.brake_norm;
        telem.throttle_adc_raw = sin.throttle_adc_raw;
        telem.brake_adc_raw = sin.brake_adc_raw;
        telem.battery_v = sin.battery_voltage_v;
        telem.battery_pct = s_inputs.battery_percent();
        telem.front_ultra_m = sin.front_ultra_m;
        telem.rear_ultra_m = sin.rear_ultra_m;
        telem.hw_estop = sin.hw_estop_pressed;
        telem.estop_waiting_zero = arb.estop_waiting_zero;
        telem.pedal_fault = arb.pedal_fault;
        telem.web_rc_active = arb.web_rc_active;
        telem.front_cap_active = arb.front_cap_active;
        telem.rear_aeb_active = arb.rear_aeb_active;
        telem.low_battery_active = arb.low_battery_active;
        telem.auto_hold_active = ctrl.auto_hold_brake;
        telem.control_loop_us = micros() - t0_us;

        app::g_shared.write_telemetry(telem);
    }
}

// 处理板载/外接多功能按键（OLED 翻页 / 双击原地转向 / 长按四步一键标定）
void handle_mode_button(uint32_t now_ms) {
    hal::ModeButtonEvent ev = s_inputs.poll_mode_button(now_ms);
    if (ev == hal::ModeButtonEvent::NONE) {
        if (app::g_shared.calib_step == app::CalibStep::DONE_SAVED && (now_ms - s_calib_done_ms) > 1800U) {
            app::g_shared.calib_step = app::CalibStep::IDLE;
        }
        return;
    }

    if (ev == hal::ModeButtonEvent::LONG_PRESS) {
        if (app::g_shared.calib_step == app::CalibStep::IDLE) {
            app::g_shared.calib_step = app::CalibStep::PEDAL_RELEASED;
            s_fx.play_beep(fx::BeepPattern::GEAR_SWITCH, now_ms);
        } else {
            app::g_shared.calib_step = app::CalibStep::IDLE;
            s_fx.play_beep(fx::BeepPattern::ERROR_DOUBLE, now_ms);
        }
        return;
    }

    // 正在标定向导中：短按确认当前步骤并自动进入下一步
    if (app::g_shared.calib_step != app::CalibStep::IDLE) {
        if (ev == hal::ModeButtonEvent::SHORT_PRESS) {
            switch (app::g_shared.calib_step) {
                case app::CalibStep::PEDAL_RELEASED:
                    execute_calib_action("released");
                    app::g_shared.calib_step = app::CalibStep::THROTTLE_FULL;
                    break;
                case app::CalibStep::THROTTLE_FULL:
                    execute_calib_action("th_full");
                    app::g_shared.calib_step = app::CalibStep::BRAKE_FULL;
                    break;
                case app::CalibStep::BRAKE_FULL:
                    execute_calib_action("br_full");
                    app::g_shared.calib_step = app::CalibStep::STEER_CENTER;
                    break;
                case app::CalibStep::STEER_CENTER:
                    execute_calib_action("steer_zero");
                    hal::VehicleInputsHAL::save_config_to_nvs(s_cfg);
                    app::g_shared.calib_step = app::CalibStep::DONE_SAVED;
                    s_calib_done_ms = now_ms;
                    break;
                default:
                    app::g_shared.calib_step = app::CalibStep::IDLE;
                    break;
            }
        }
        return;
    }

    // 正常模式：短按切 OLED 页，双击切换原地转向（PIVOT）
    if (ev == hal::ModeButtonEvent::SHORT_PRESS) {
        s_oled.next_page();
    } else if (ev == hal::ModeButtonEvent::DOUBLE_PRESS) {
        portENTER_CRITICAL(&app::g_shared.mux);
        app::g_shared.from_core0.pivot_toggle_pending = true;
        portEXIT_CRITICAL(&app::g_shared.mux);
    }
}

} // namespace

void setup() {
    Serial.begin(115200);
    delay(150);
    Serial.println("\n[Ackermann-S3] Booting firmware...");

    // 1. 最先初始化电机控制脚为安全停机状态，杜绝上电瞬间毛刺窜车
    init_motor_pins();

    // 2. 加载 NVS 掉电保存的踏板标定与热调参数
    if (hal::VehicleInputsHAL::load_config_from_nvs(s_cfg)) {
        Serial.println("[NVS] Loaded persisted calibration & tuning params.");
    } else {
        Serial.println("[NVS] Using default 8-inch hoverboard + ZS-X11H profile.");
    }
    push_config_to_core1(s_cfg);

    // 3. 初始化底层硬件：ADC/按键、PCNT 2线霍尔+方向盘编码器、超声波、OLED、灯效蜂鸣器
    s_inputs.begin();
    if (!s_pcnt.begin()) {
        Serial.println("[ERR] PCNT init failed!");
    }
    s_ultra.begin();
    s_oled.begin();
    s_fx.begin();

    // 4. 启动 Wi-Fi AP + WebUI + WebSocket 服务（运行在 Core 0）
    web::WebServerCallbacks cbs;
    cbs.on_calib_action = [](const char* step_name) {
        execute_calib_action(step_name);
    };
    cbs.on_save_nvs = []() {
        hal::VehicleInputsHAL::save_config_to_nvs(s_cfg);
        s_fx.play_beep(fx::BeepPattern::CALIB_OK, millis());
    };
    cbs.on_config_updated = [](const hal::PersistedConfig& cfg, bool save_nvs) {
        push_config_to_core1(cfg);
        if (save_nvs) {
            hal::VehicleInputsHAL::save_config_to_nvs(cfg);
        }
        s_fx.play_beep(fx::BeepPattern::GEAR_SWITCH, millis());
    };
    s_web.begin(&s_cfg, cbs);
    Serial.printf("[WebUI] AP Ready -> http://%s/ (SSID: AckermannCar-S3, PASS: 12345678)\n", s_web.ip_address());

    // 5. 在 Core 1 启动最高优先级 100Hz 硬定时运动学闭环任务（与 Core 0 Wi-Fi 物理隔离）
    xTaskCreatePinnedToCore(
        task_kinematics_core1,
        "kin_core1_100hz",
        8192,
        nullptr,
        configMAX_PRIORITIES - 2,
        nullptr,
        1
    );
}

void loop() {
    // Arduino loop() 默认运行在 Core 0：负责所有非实时感知、UI、灯效与网络服务
    uint32_t now_ms = millis();

    // 1. 非阻塞更新前/后超声波测距并推送至 Core 1
    s_ultra.update(now_ms);
    portENTER_CRITICAL(&app::g_shared.mux);
    app::g_shared.from_core0.front_ultra_m = s_ultra.front_distance_m();
    app::g_shared.from_core0.rear_ultra_m = s_ultra.rear_distance_m();
    portEXIT_CRITICAL(&app::g_shared.mux);

    // 2. 处理多功能按键（翻页 / 双击原地转向 / 长按一键标定）
    handle_mode_button(now_ms);

    // 3. 读取 Core 1 最新遥测快照，驱动 OLED、WS2812B 车灯、蜂鸣器与 WebUI 推流
    app::SharedTelemetry t = app::g_shared.read_telemetry();
    s_oled.render(t, app::g_shared.calib_step, s_web.ip_address(), now_ms);
    s_fx.update(t, now_ms);
    s_web.loop(t, now_ms);

    vTaskDelay(pdMS_TO_TICKS(5));
}

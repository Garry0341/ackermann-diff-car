/**
 * @file drive_state_machine.cpp
 * @brief 驾驶交互状态机实现：非满量程踏板保护 + 一脚刹停再踩倒车 + 原地转向 + 前限速/后AEB + 急停归零解锁
 */

#include "drive_state_machine.h"
#include <algorithm>
#include <cmath>

namespace kin {

PedalSample remap_pedal_adc(float raw_adc, const PedalCalibration& cal) {
    PedalSample out;
    float lo = std::min(cal.raw_min, cal.raw_max);
    float hi = std::max(cal.raw_min, cal.raw_max);
    float span = hi - lo;

    if (span < 50.0f) {
        // 标定范围异常（未标定或两点重合），直接 fail-safe
        out.normalized = 0.0f;
        out.fault = true;
        return out;
    }

    if (cal.enable_fault_check) {
        if (raw_adc < (lo - cal.fault_margin) || raw_adc > (hi + cal.fault_margin)) {
            out.normalized = 0.0f;
            out.fault = true;
            return out;
        }
    }

    // 支持正向踏板（raw_min < raw_max）和反向霍尔踏板（raw_min > raw_max）
    float frac = (raw_adc - cal.raw_min) / (cal.raw_max - cal.raw_min);
    frac = clampf(frac, 0.0f, 1.0f);

    // 两端死区重映射，保证离开初段死区连续平滑、踩到末端死区前即可满油/满刹
    float d_lo = clampf(cal.low_deadzone, 0.0f, 0.4f);
    float d_hi = clampf(cal.high_deadzone, 0.0f, 0.3f);
    float eff_span = std::max(0.05f, 1.0f - d_lo - d_hi);

    if (frac <= d_lo) {
        out.normalized = 0.0f;
    } else if (frac >= (1.0f - d_hi)) {
        out.normalized = 1.0f;
    } else {
        out.normalized = (frac - d_lo) / eff_span;
    }
    out.fault = false;
    return out;
}

const char* gear_to_string(GearState gear) {
    switch (gear) {
        case GearState::HOLD:          return "HOLD";
        case GearState::DRIVE:         return "D";
        case GearState::REVERSE:       return "R";
        case GearState::PIVOT:         return "PIVOT";
        case GearState::ESTOP_LATCHED: return "ESTOP";
        default:                       return "?";
    }
}

DriveStateMachine::DriveStateMachine(
    const DriveStateConfig& cfg,
    const PedalCalibration& throttle_cal,
    const PedalCalibration& brake_cal
)
    : cfg_(cfg), throttle_cal_(throttle_cal), brake_cal_(brake_cal) {}

void DriveStateMachine::set_pedal_calibrations(
    const PedalCalibration& throttle_cal,
    const PedalCalibration& brake_cal
) {
    throttle_cal_ = throttle_cal;
    brake_cal_ = brake_cal;
}

void DriveStateMachine::reset() {
    gear_ = GearState::HOLD;
    wait_brake_release_for_reverse_ = false;
    wait_throttle_release_for_drive_ = false;
    brake_armed_for_reverse_ = true;
    prev_brake_pressed_ = false;
    prev_throttle_pressed_ = false;
    estop_zero_hold_s_ = 0.0f;
}

DriveArbitrationOutput DriveStateMachine::update(
    const VehicleSensorsInput& in,
    float current_speed_m_s,
    float max_forward_speed_m_s,
    float dt
) {
    DriveArbitrationOutput out;

    // 1. 踏板非满量程重映射与断线/短路检测
    PedalSample th_s = remap_pedal_adc(in.throttle_adc_raw, throttle_cal_);
    PedalSample br_s = remap_pedal_adc(in.brake_adc_raw, brake_cal_);
    out.throttle_norm = th_s.normalized;
    out.brake_norm = br_s.normalized;
    out.pedal_fault = th_s.fault || br_s.fault;

    bool web_rc_alive = in.web_rc_enabled && (in.web_rc_last_heartbeat_age_s <= cfg_.web_rc_timeout_s);
    // 安全互锁：物理踏板只要有任何踩下动作（油门或刹车），立刻夺回控制权，不与 Web 遥控打架
    bool phys_pedal_touched = (!out.pedal_fault) &&
        ((out.throttle_norm > cfg_.pedal_engage_thresh) || (out.brake_norm > cfg_.pedal_engage_thresh));
    bool use_web_rc = web_rc_alive && !phys_pedal_touched;
    out.web_rc_active = use_web_rc;

    // 2. 最高优先级：物理急停 / Web 急停 / 非遥控状态下踏板断线故障 -> 锁存 ESTOP
    bool hard_estop_active = in.hw_estop_pressed || in.web_estop_request || (!use_web_rc && out.pedal_fault);
    if (hard_estop_active) {
        gear_ = GearState::ESTOP_LATCHED;
        estop_zero_hold_s_ = 0.0f;
        out.gear = gear_;
        out.driver_input.estop = true;
        out.driver_input.throttle_active = false;
        out.force_brake_strength = 1.0f;
        return out;
    }

    // 急停已松开，但处于锁存状态：必须油门、刹车、Web摇杆全部归零保持指定时间才允许解锁！
    if (gear_ == GearState::ESTOP_LATCHED) {
        bool all_zero = (out.throttle_norm < cfg_.pedal_release_thresh)
                     && (out.brake_norm < cfg_.pedal_release_thresh)
                     && (!use_web_rc || std::fabs(in.web_rc_throttle) < 0.05f);
        if (all_zero && !out.pedal_fault) {
            estop_zero_hold_s_ += std::max(0.0f, dt);
            if (estop_zero_hold_s_ >= cfg_.estop_unlock_zero_time_s) {
                gear_ = GearState::HOLD;
                wait_brake_release_for_reverse_ = false;
                wait_throttle_release_for_drive_ = false;
                brake_armed_for_reverse_ = true;
            }
        } else {
            estop_zero_hold_s_ = 0.0f;
        }

        if (gear_ == GearState::ESTOP_LATCHED) {
            out.gear = gear_;
            out.estop_waiting_zero = true;
            out.driver_input.estop = true;
            out.driver_input.throttle_active = false;
            out.force_brake_strength = 1.0f;
            return out;
        }
    }

    float abs_v = std::fabs(current_speed_m_s);
    bool is_stopped = (abs_v <= cfg_.stopped_speed_thresh_m_s);

    // 3. 原地转向（PIVOT 坦克掉头）切换仲裁
    if (in.pivot_toggle_request) {
        if (gear_ == GearState::PIVOT) {
            gear_ = GearState::HOLD;
        } else if (abs_v <= cfg_.pivot_entry_max_speed_m_s) {
            gear_ = GearState::PIVOT;
            wait_brake_release_for_reverse_ = false;
            wait_throttle_release_for_drive_ = false;
        }
    }

    // 4. 分支 A：WebUI 虚拟摇杆接管模式（350ms 看门狗保护）
    if (use_web_rc) {
        out.driver_input.steering_wheel_deg = in.web_rc_steering_deg;
        if (in.web_rc_brake) {
            out.driver_input.brake_active = true;
            out.driver_input.throttle_active = false;
            out.force_brake_strength = 0.85f;
            if (is_stopped) {
                gear_ = GearState::HOLD;
            }
        } else if (gear_ == GearState::PIVOT) {
            out.driver_input.pivot_mode = true;
            float norm_steer = clampf(in.web_rc_steering_deg / 180.0f, -1.0f, 1.0f);
            out.driver_input.pivot_command = (std::fabs(in.web_rc_steering_deg) < cfg_.pivot_steer_deadband_deg)
                ? 0.0f
                : norm_steer;
            out.driver_input.throttle_active = (std::fabs(out.driver_input.pivot_command) > 1e-3f);
        } else if (std::fabs(in.web_rc_throttle) >= 0.04f) {
            gear_ = (in.web_rc_throttle >= 0.0f) ? GearState::DRIVE : GearState::REVERSE;
            out.driver_input.has_throttle = true;
            out.driver_input.throttle = clampf(in.web_rc_throttle, -1.0f, 1.0f);
            out.driver_input.throttle_active = true;
        } else {
            // 虚拟摇杆归中：停稳则驻车，运动中则平顺刹停/驻车（遥控场景松手即停更安全）
            if (is_stopped) {
                gear_ = GearState::HOLD;
            }
            out.driver_input.brake_active = !is_stopped;
            out.driver_input.throttle_active = false;
        }
    } else {
        // 5. 分支 B：物理方向盘 + 油门/刹车双踏板核心驾驶状态机
        out.driver_input.steering_wheel_deg = in.steering_wheel_deg;

        // 带滞回的踏板踩下/松开状态判定
        bool th_pressed = prev_throttle_pressed_
            ? (out.throttle_norm > cfg_.pedal_release_thresh)
            : (out.throttle_norm > cfg_.pedal_engage_thresh);
        bool br_pressed = prev_brake_pressed_
            ? (out.brake_norm > cfg_.pedal_release_thresh)
            : (out.brake_norm > cfg_.pedal_engage_thresh);
        bool br_rising_edge = br_pressed && !prev_brake_pressed_;
        bool th_rising_edge = th_pressed && !prev_throttle_pressed_;

        prev_throttle_pressed_ = th_pressed;
        prev_brake_pressed_ = br_pressed;

        if (gear_ == GearState::PIVOT) {
            // 原地转向挡位：踩刹车立刻柔和刹停；打方向盘（超出死区）即可温柔原地旋转
            if (br_pressed) {
                out.driver_input.brake_active = true;
                out.driver_input.throttle_active = false;
                out.force_brake_strength = out.brake_norm;
            } else {
                out.driver_input.pivot_mode = true;
                float sw = in.steering_wheel_deg;
                if (std::fabs(sw) <= cfg_.pivot_steer_deadband_deg) {
                    out.driver_input.pivot_command = 0.0f;
                    out.driver_input.throttle_active = false;
                } else {
                    float sign = (sw > 0.0f) ? 1.0f : -1.0f;
                    float mag = clampf((std::fabs(sw) - cfg_.pivot_steer_deadband_deg) / (180.0f - cfg_.pivot_steer_deadband_deg), 0.0f, 1.0f);
                    // 油门可作为微调加速倍率：不踩油门时以 60% 柔和速度自转，轻踩油门可达 100%
                    float gain = 0.60f + 0.40f * out.throttle_norm;
                    out.driver_input.pivot_command = sign * mag * gain;
                    out.driver_input.throttle_active = true;
                }
            }
        } else {
            // --- 经典“一脚刹停、停稳松开再踩切倒车（D <-> R）”状态机 ---
            if (!br_pressed) {
                wait_brake_release_for_reverse_ = false;
                if (is_stopped) {
                    brake_armed_for_reverse_ = true;
                }
            }
            if (!th_pressed) {
                wait_throttle_release_for_drive_ = false;
            }

            if (gear_ == GearState::DRIVE) {
                if (br_pressed) {
                    // D 挡踩刹车：永远先一脚刹停，且在停稳后锁定 wait_brake_release_for_reverse_
                    // 绝不允许一直踩着刹车就自己变成倒车！
                    out.driver_input.brake_active = true;
                    out.driver_input.throttle_active = false;
                    out.force_brake_strength = out.brake_norm * 0.9f;
                    wait_brake_release_for_reverse_ = true;
                    brake_armed_for_reverse_ = false;
                    if (is_stopped) {
                        gear_ = GearState::HOLD;
                    }
                } else if (th_pressed) {
                    out.driver_input.has_throttle = true;
                    out.driver_input.throttle = out.throttle_norm;
                    out.driver_input.throttle_active = true;
                    brake_armed_for_reverse_ = false;
                } else {
                    // D 挡松油门且未踩刹车：交由系统 2 进入怠速/滑行保轨（若停稳则回 HOLD）
                    if (is_stopped) {
                        gear_ = GearState::HOLD;
                        brake_armed_for_reverse_ = true;
                        out.driver_input.throttle_active = true;
                        out.driver_input.has_target_speed = true;
                        out.driver_input.target_speed_m_s = 0.0f;
                    } else {
                        out.driver_input.throttle_active = false; // 触发 COAST_IDLE 保轨滑行
                    }
                }
            } else if (gear_ == GearState::HOLD) {
                if (th_pressed && !br_pressed) {
                    // 驻车状态踩油门 -> 切入 D 挡前进
                    gear_ = GearState::DRIVE;
                    brake_armed_for_reverse_ = false;
                    out.driver_input.has_throttle = true;
                    out.driver_input.throttle = out.throttle_norm;
                    out.driver_input.throttle_active = true;
                } else if (br_pressed && !th_pressed) {
                    // 关键手感：只有“停稳后已经松开过刹车（armed）且本次重新踩下”才切入 R 挡倒车！
                    if (brake_armed_for_reverse_ && !wait_brake_release_for_reverse_ && br_rising_edge) {
                        gear_ = GearState::REVERSE;
                        out.driver_input.has_target_speed = true;
                        out.driver_input.target_speed_m_s = -out.brake_norm * cfg_.reverse_max_speed_m_s;
                        out.driver_input.throttle_active = true;
                    } else {
                        // 仍是刹停那一脚还没松开 -> 继续稳稳驻车锁轮
                        out.driver_input.brake_active = true;
                        out.driver_input.throttle_active = false;
                        out.force_brake_strength = out.brake_norm;
                    }
                } else {
                    // 双脚均松开，静止驻车（通知系统 2 触发 HSA Auto-Hold）
                    out.driver_input.has_target_speed = true;
                    out.driver_input.target_speed_m_s = 0.0f;
                    out.driver_input.throttle_active = true;
                }
            } else if (gear_ == GearState::REVERSE) {
                if (th_pressed) {
                    // R 挡倒车中踩油门：先刹停，停稳后再踩或持续停稳切回 D 挡
                    if (!is_stopped && current_speed_m_s < -cfg_.stopped_speed_thresh_m_s) {
                        out.driver_input.brake_active = true;
                        out.driver_input.throttle_active = false;
                        out.force_brake_strength = out.throttle_norm * 0.85f;
                        wait_throttle_release_for_drive_ = true;
                    } else if (!wait_throttle_release_for_drive_ || th_rising_edge) {
                        gear_ = GearState::DRIVE;
                        out.driver_input.has_throttle = true;
                        out.driver_input.throttle = out.throttle_norm;
                        out.driver_input.throttle_active = true;
                    } else {
                        // 刚用油门把倒车刹停，等松一下或平稳过渡到 HOLD
                        gear_ = GearState::HOLD;
                        out.driver_input.brake_active = true;
                        out.driver_input.throttle_active = false;
                    }
                } else if (br_pressed) {
                    // R 挡中，刹车踏板就是“倒车比例电门”（越踩倒越快，上限 reverse_max_speed_m_s）
                    out.driver_input.has_target_speed = true;
                    out.driver_input.target_speed_m_s = -out.brake_norm * cfg_.reverse_max_speed_m_s;
                    out.driver_input.throttle_active = true;
                } else {
                    // R 挡松开倒车踏板：平滑刹停回 HOLD（倒车不滑行怠速，更安全！）
                    if (is_stopped) {
                        gear_ = GearState::HOLD;
                        brake_armed_for_reverse_ = true;
                        out.driver_input.has_target_speed = true;
                        out.driver_input.target_speed_m_s = 0.0f;
                        out.driver_input.throttle_active = true;
                    } else {
                        out.driver_input.brake_active = true;
                        out.driver_input.throttle_active = false;
                    }
                }
            }
        }
    }

    // 6. 务实感知安全仲裁（前方渐进限速 + 后方倒车 AEB + 电池低压温和限速）
    bool moving_or_intending_forward = (gear_ == GearState::DRIVE) || (current_speed_m_s > 0.05f);
    bool moving_or_intending_reverse = (gear_ == GearState::REVERSE) || (current_speed_m_s < -0.05f);

    // 6a. 最高感知优先级：倒车防撞自动急刹（Reverse AEB）
    if (cfg_.enable_rear_aeb && moving_or_intending_reverse && in.rear_ultra_m < cfg_.rear_aeb_dist_m) {
        out.rear_aeb_active = true;
        out.safety_override.level = SafetyOverrideLevel::HARD_AEB;
        out.safety_override.reason = "rear_ultra_aeb";
        out.gear = gear_;
        return out;
    }

    // 6b. 前方超声波渐进限速（不误报猛点头，近距离平稳停住）
    float effective_cap = max_forward_speed_m_s;
    bool has_cap = false;

    if (cfg_.enable_front_speed_cap && moving_or_intending_forward && gear_ != GearState::PIVOT) {
        if (in.front_ultra_m <= cfg_.front_stop_dist_m) {
            out.front_cap_active = true;
            out.safety_override.level = SafetyOverrideLevel::SOFT_STOP;
            out.safety_override.reason = "front_ultra_soft_stop";
            out.gear = gear_;
            return out;
        } else if (in.front_ultra_m < cfg_.front_cap_start_m) {
            float span = std::max(0.1f, cfg_.front_cap_start_m - cfg_.front_stop_dist_m);
            float frac = clampf((in.front_ultra_m - cfg_.front_stop_dist_m) / span, 0.0f, 1.0f);
            float cap_v = cfg_.front_min_creep_speed_m_s + frac * (max_forward_speed_m_s - cfg_.front_min_creep_speed_m_s);
            effective_cap = std::min(effective_cap, cap_v);
            has_cap = true;
            out.front_cap_active = true;
        }
    }

    // 6c. 电池低压温和限速（防止大电流拉垮锂电池保护板直接断电失控）
    if (cfg_.enable_low_battery_cap && in.battery_voltage_v > 5.0f && in.battery_voltage_v < cfg_.low_battery_warn_v) {
        out.low_battery_active = true;
        effective_cap = std::min(effective_cap, cfg_.low_battery_speed_cap_m_s);
        has_cap = true;
    }

    if (has_cap) {
        out.safety_override.level = SafetyOverrideLevel::SPEED_CAP;
        out.safety_override.has_max_speed = true;
        out.safety_override.max_speed_m_s = effective_cap;
        out.safety_override.reason = out.front_cap_active ? "front_ultra_speed_cap" : "low_battery_cap";
    }

    out.gear = gear_;
    return out;
}

} // namespace kin

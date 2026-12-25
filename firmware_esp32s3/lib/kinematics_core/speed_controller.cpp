/**
 * @file speed_controller.cpp
 * @brief 系统 2 主控制器实现（与 Python system2_speed_control/controller.py 逐行对齐）
 */

#include "speed_controller.h"
#include <algorithm>
#include <cmath>

namespace kin {

// ============================================================================
// SingleWheelPidLoop
// ============================================================================
SingleWheelPidLoop::SingleWheelPidLoop(const System2Config& cfg)
    : cfg_(cfg) {}

void SingleWheelPidLoop::reset(float meas) {
    integrator_ = 0.0f;
    prev_meas_ = meas;
    initialized_ = false;
}

float SingleWheelPidLoop::compute_raw(float ref, float accel_ref, float meas, float dt) {
    if (!initialized_) {
        prev_meas_ = meas;
        initialized_ = true;
    }

    float err = ref - meas;

    // 1. 前馈项（极低速线性平滑静摩擦补偿，避免零速抖动）
    float ks_term = (std::fabs(ref) < 0.15f)
        ? (cfg_.ff_ks * (ref / 0.15f))
        : copysign_nonzero(cfg_.ff_ks, ref);
    float u_ff = cfg_.ff_kv * ref + cfg_.ff_ka * accel_ref + ks_term;

    // 2. 比例项
    float u_p = cfg_.kp * err;

    // 3. 微分先行项（仅对测量值求导）
    float d_meas = (dt > 0.0f) ? ((meas - prev_meas_) / dt) : 0.0f;
    float u_d = -cfg_.kd * d_meas;
    prev_meas_ = meas;

    // 4. 积分项预更新
    integrator_ = clampf(integrator_ + cfg_.ki * err * dt, -cfg_.integrator_limit, cfg_.integrator_limit);
    return u_ff + u_p + integrator_ + u_d;
}

void SingleWheelPidLoop::apply_anti_windup(float u_unsat, float u_sat, float dt) {
    if (dt <= 0.0f) {
        return;
    }
    integrator_ = clampf(
        integrator_ + cfg_.anti_windup_kb * (u_sat - u_unsat) * dt,
        -cfg_.integrator_limit,
        cfg_.integrator_limit
    );
}

// ============================================================================
// DualWheelSpeedController
// ============================================================================
DualWheelSpeedController::DualWheelSpeedController(const System2Config& config)
    : cfg_(config),
      left_tach_(config.encoder_ticks_per_rev, config.tach_lpf_cutoff_hz, config.tach_max_slew_rad_s2),
      right_tach_(config.encoder_ticks_per_rev, config.tach_lpf_cutoff_hz, config.tach_max_slew_rad_s2),
      profiler_(config),
      left_pid_(config),
      right_pid_(config) {}

void DualWheelSpeedController::set_config(const System2Config& config) {
    cfg_ = config;
    left_tach_.configure(config.encoder_ticks_per_rev, config.tach_lpf_cutoff_hz, config.tach_max_slew_rad_s2);
    right_tach_.configure(config.encoder_ticks_per_rev, config.tach_lpf_cutoff_hz, config.tach_max_slew_rad_s2);
    profiler_.set_config(config);
    left_pid_.set_config(config);
    right_pid_.set_config(config);
}

void DualWheelSpeedController::reset() {
    left_tach_.reset();
    right_tach_.reset();
    profiler_.reset();
    left_pid_.reset();
    right_pid_.reset();

    cc_heading_err_int_ = 0.0f;
    prev_profiled_curvature_ = 0.0f;
    in_coast_state_ = false;
    locked_curvature_ = 0.0f;
    filtered_meas_curvature_ = 0.0f;
    coast_direction_ = 1.0f;
    coast_stopped_ = false;
    prev_pwm_left_ = 0.0f;
    prev_pwm_right_ = 0.0f;
    has_last_cmd_time_ = false;
    last_cmd_time_s_ = 0.0f;
    left_stall_timer_s_ = 0.0f;
    right_stall_timer_s_ = 0.0f;
    fault_ = FaultState::OK;
    auto_hold_engaged_ = false;
    hill_preload_timer_s_ = 0.0f;
}

void DualWheelSpeedController::clear_fault() {
    fault_ = FaultState::OK;
    left_stall_timer_s_ = 0.0f;
    right_stall_timer_s_ = 0.0f;
}

ControllerOutput DualWheelSpeedController::step(
    const WheelSpeedCommand& cmd,
    const TachometerSample& left_tach_sample,
    const TachometerSample& right_tach_sample,
    float dt,
    bool has_now,
    float now_s,
    const SafetyOverride* safety_override
) {
    if (dt <= 0.0f) {
        return emergency_cutoff(left_tach_.filtered_omega(), right_tach_.filtered_omega(), 0.0f, 0.0f);
    }

    // 1. 更新双轮转速计反馈
    float meas_l = left_tach_.update(left_tach_sample, dt);
    float meas_r = right_tach_.update(right_tach_sample, dt);
    float r = cfg_.wheel_radius_m;
    float w = std::max(0.05f, cfg_.track_width_m);
    float body_v_meas = 0.5f * r * (meas_l + meas_r);
    float yaw_meas = (r / w) * (meas_r - meas_l);

    if (std::fabs(body_v_meas) > 0.10f) {
        float raw_kappa = yaw_meas / body_v_meas;
        float alpha_k = dt / (0.026f + dt);
        filtered_meas_curvature_ += alpha_k * (raw_kappa - filtered_meas_curvature_);
    }

    // 2. 外部安全抢占仲裁（超声波/雷达优先级永远高于驾驶员油门）
    float eff_cmd_l = cmd.left_rad_s;
    float eff_cmd_r = cmd.right_rad_s;
    DriveMode active_mode = cmd.mode;

    if (safety_override != nullptr && safety_override->level != SafetyOverrideLevel::NONE) {
        if (safety_override->level == SafetyOverrideLevel::HARD_AEB) {
            left_pid_.reset(meas_l);
            right_pid_.reset(meas_r);
            cc_heading_err_int_ = 0.0f;
            prev_pwm_left_ = 0.0f;
            prev_pwm_right_ = 0.0f;
            auto_hold_engaged_ = true;

            ControllerOutput out;
            out.meas_left_rad_s = meas_l;
            out.meas_right_rad_s = meas_r;
            out.body_v_meas = body_v_meas;
            out.yaw_rate_meas = yaw_meas;
            out.active_mode = DriveMode::ACTIVE_BRAKE;
            out.fault = fault_;
            out.auto_hold_brake = true;
            out.aeb_brake_strength = 1.0f;
            return out;
        } else if (safety_override->level == SafetyOverrideLevel::SOFT_STOP) {
            active_mode = DriveMode::ACTIVE_BRAKE;
            eff_cmd_l = 0.0f;
            eff_cmd_r = 0.0f;
        } else if (
            safety_override->level == SafetyOverrideLevel::SPEED_CAP
            && safety_override->has_max_speed
            && active_mode == DriveMode::DRIVE
        ) {
            float cmd_v = 0.5f * r * (eff_cmd_l + eff_cmd_r);
            float cap = std::max(0.0f, safety_override->max_speed_m_s);
            if (std::fabs(cmd_v) > cap && std::fabs(cmd_v) > 1e-4f) {
                float scale = cap / std::fabs(cmd_v);
                eff_cmd_l *= scale;
                eff_cmd_r *= scale;
            }
        }
    }

    // 2b. 急停 / 锁存堵转故障 / 上层指令超时看门狗
    if (cmd.mode == DriveMode::ESTOP) {
        fault_ = FaultState::ESTOP_ACTIVE;
        return emergency_cutoff(meas_l, meas_r, body_v_meas, yaw_meas);
    }

    if (fault_ == FaultState::LEFT_STALL_OR_TACH_FAULT || fault_ == FaultState::RIGHT_STALL_OR_TACH_FAULT) {
        return emergency_cutoff(meas_l, meas_r, body_v_meas, yaw_meas);
    }

    if (has_now && cmd.has_timestamp) {
        has_last_cmd_time_ = true;
        last_cmd_time_s_ = cmd.timestamp_s;
        if ((now_s - last_cmd_time_s_) > cfg_.cmd_timeout_s) {
            fault_ = FaultState::CMD_TIMEOUT;
            active_mode = DriveMode::ACTIVE_BRAKE;
        } else if (fault_ == FaultState::CMD_TIMEOUT) {
            fault_ = FaultState::OK;
        }
    }

    if (
        active_mode == DriveMode::DRIVE
        && cfg_.zero_cmd_triggers_coast
        && std::fabs(eff_cmd_l) < 1e-4f
        && std::fabs(eff_cmd_r) < 1e-4f
        && std::fabs(body_v_meas) > cfg_.coast_stop_threshold_m_s
    ) {
        active_mode = DriveMode::COAST_IDLE;
    }

    // 3. 轨迹与匀加速曲线规划
    ProfiledWheelTarget profiled;

    if (active_mode == DriveMode::COAST_IDLE) {
        if (!in_coast_state_) {
            in_coast_state_ = true;
            coast_stopped_ = false;
            coast_direction_ = (body_v_meas >= -0.02f) ? 1.0f : -1.0f;
            locked_curvature_ = (std::fabs(body_v_meas) > 0.08f) ? filtered_meas_curvature_ : profiler_.curvature();
            profiler_.sync_to_measured(meas_l, meas_r);
        }

        if (cfg_.coast_allow_steer_update && !cfg_.coast_preserve_curvature) {
            float cmd_v = 0.5f * r * (eff_cmd_l + eff_cmd_r);
            float cmd_yaw = (r / w) * (eff_cmd_r - eff_cmd_l);
            if (std::fabs(cmd_v) > 0.05f) {
                locked_curvature_ = cmd_yaw / cmd_v;
            }
        }

        if (cfg_.idle_coast_mode == IdleCoastMode::IDLE_CREEP) {
            float target_coast_v = coast_direction_ * std::fabs(cfg_.idle_target_speed_m_s);
            profiled = profiler_.step_coast_with_curvature(
                target_coast_v, locked_curvature_, cfg_.coast_decel_m_s2, dt
            );
        } else {
            profiled = profiler_.step_coast_with_curvature(
                0.0f, locked_curvature_, cfg_.coast_decel_m_s2, dt
            );
            if (
                std::fabs(profiled.body_linear_v) <= cfg_.coast_stop_threshold_m_s
                && std::fabs(body_v_meas) <= cfg_.coast_stop_threshold_m_s * 1.5f
            ) {
                coast_stopped_ = true;
            }
        }

        if (coast_stopped_) {
            return standby_zero_output(meas_l, meas_r, body_v_meas, yaw_meas, active_mode);
        }
    } else if (active_mode == DriveMode::ACTIVE_BRAKE) {
        in_coast_state_ = false;
        float brake_kappa = (std::fabs(body_v_meas) > 0.08f) ? (yaw_meas / body_v_meas) : profiler_.curvature();
        profiled = profiler_.step_coast_with_curvature(
            0.0f, brake_kappa, cfg_.max_linear_decel_m_s2, dt
        );
        if (std::fabs(profiled.body_linear_v) < 0.02f && std::fabs(body_v_meas) < 0.03f) {
            return standby_zero_output(meas_l, meas_r, body_v_meas, yaw_meas, active_mode);
        }
    } else {
        // 正常 DRIVE 模式
        if (in_coast_state_) {
            in_coast_state_ = false;
            coast_stopped_ = false;
            profiler_.sync_to_measured(meas_l, meas_r);
        }

        bool wants_move = (std::fabs(eff_cmd_l) > 0.05f) || (std::fabs(eff_cmd_r) > 0.05f);
        float cmd_v_now = 0.5f * r * (eff_cmd_l + eff_cmd_r);
        if (auto_hold_engaged_ && wants_move) {
            auto_hold_engaged_ = false;
            hill_preload_timer_s_ = cfg_.hill_start_preload_time_s;
            if (body_v_meas * cmd_v_now < 0.0f) {
                profiler_.reset(0.0f, 0.0f);
            } else {
                profiler_.sync_to_measured(meas_l, meas_r);
            }
        }

        // 斜坡倒溜保护：真实速度与指令反向时，规划器起点钳位在 0 速，让 PID 直接正向顶坡
        if (wants_move && (body_v_meas * cmd_v_now < -0.05f) && (profiler_.v() * cmd_v_now < 0.0f)) {
            profiler_.reset(0.0f, 0.0f);
        }

        profiled = profiler_.step_drive(eff_cmd_l, eff_cmd_r, dt);

        if (
            std::fabs(eff_cmd_l) < 1e-3f
            && std::fabs(eff_cmd_r) < 1e-3f
            && std::fabs(profiled.left_rad_s) < 0.05f
            && std::fabs(profiled.right_rad_s) < 0.05f
            && std::fabs(meas_l) < cfg_.hill_hold_speed_threshold_rad_s
            && std::fabs(meas_r) < cfg_.hill_hold_speed_threshold_rad_s
        ) {
            return standby_zero_output(meas_l, meas_r, body_v_meas, yaw_meas, active_mode);
        }
    }

    // 4. 单轮前馈 + 抗饱和 PID
    float u_left_raw = left_pid_.compute_raw(profiled.left_rad_s, profiled.left_accel_rad_s2, meas_l, dt);
    float u_right_raw = right_pid_.compute_raw(profiled.right_rad_s, profiled.right_accel_rad_s2, meas_r, dt);

    // 坡道起步预顶力矩（HSA Preload）
    if (hill_preload_timer_s_ > 0.0f) {
        hill_preload_timer_s_ = std::max(0.0f, hill_preload_timer_s_ - dt);
        float preload = cfg_.hill_start_preload_pwm;
        if (std::fabs(eff_cmd_l) > 0.05f && std::fabs(u_left_raw) < preload) {
            u_left_raw = copysign_nonzero(preload, eff_cmd_l);
        }
        if (std::fabs(eff_cmd_r) > 0.05f && std::fabs(u_right_raw) < preload) {
            u_right_raw = copysign_nonzero(preload, eff_cmd_r);
        }
    }

    // 5. Koren-Borenstein 广义交叉耦合同步补偿
    float u_cc = 0.0f;
    float u_left_unsat = u_left_raw;
    float u_right_unsat = u_right_raw;

    if (cfg_.enable_cross_coupling) {
        float sync_yaw_ref = (std::fabs(profiled.body_linear_v) > 0.15f && cfg_.enable_pwm_desaturation)
            ? (body_v_meas * profiled.curvature)
            : profiled.body_yaw_rate;
        float yaw_err = sync_yaw_ref - yaw_meas;

        float kappa_rate = std::fabs(profiled.curvature - prev_profiled_curvature_) / dt;
        prev_profiled_curvature_ = profiled.curvature;
        float dynamic_decay = cfg_.cc_heading_decay_rate + ((kappa_rate > 0.35f) ? 0.6f : 0.0f);
        float decay = std::max(0.0f, 1.0f - dynamic_decay * dt);
        cc_heading_err_int_ = cc_heading_err_int_ * decay + yaw_err * dt;

        float max_int = cfg_.cc_integrator_limit / std::max(cfg_.cc_ki, 1e-6f);
        cc_heading_err_int_ = clampf(cc_heading_err_int_, -max_int, max_int);

        u_cc = cfg_.cc_kp * yaw_err + cfg_.cc_ki * cc_heading_err_int_;
        u_left_unsat = u_left_raw - u_cc;
        u_right_unsat = u_right_raw + u_cc;
    }

    // 6. PWM 饱和保比例去饱和（Desaturation）
    bool saturated = false;
    float max_pwm = cfg_.max_pwm;
    float peak_u = std::max(std::fabs(u_left_unsat), std::fabs(u_right_unsat));
    float u_left_sat = u_left_unsat;
    float u_right_sat = u_right_unsat;

    if (peak_u > max_pwm) {
        saturated = true;
        if (cfg_.enable_pwm_desaturation) {
            float dead = cfg_.ff_ks * 0.7f;
            float eff_l = copysign_nonzero(std::max(0.0f, std::fabs(u_left_unsat) - dead), u_left_unsat);
            float eff_r = copysign_nonzero(std::max(0.0f, std::fabs(u_right_unsat) - dead), u_right_unsat);
            float peak_eff = std::max(std::fabs(eff_l), std::fabs(eff_r));
            float avail_eff = std::max(1e-4f, max_pwm - dead);
            if (peak_eff > avail_eff) {
                float scale = avail_eff / peak_eff;
                eff_l *= scale;
                eff_r *= scale;
            }
            u_left_sat = clampf(eff_l + ((std::fabs(u_left_unsat) > 1e-4f) ? copysign_nonzero(dead, u_left_unsat) : 0.0f), -max_pwm, max_pwm);
            u_right_sat = clampf(eff_r + ((std::fabs(u_right_unsat) > 1e-4f) ? copysign_nonzero(dead, u_right_unsat) : 0.0f), -max_pwm, max_pwm);
        } else {
            u_left_sat = clampf(u_left_unsat, -max_pwm, max_pwm);
            u_right_sat = clampf(u_right_unsat, -max_pwm, max_pwm);
        }
    }

    // 7. PWM 变化率限幅
    float max_dpwm = cfg_.pwm_slew_rate_per_s * dt;
    float pwm_left = clampf(u_left_sat, prev_pwm_left_ - max_dpwm, prev_pwm_left_ + max_dpwm);
    float pwm_right = clampf(u_right_sat, prev_pwm_right_ - max_dpwm, prev_pwm_right_ + max_dpwm);
    prev_pwm_left_ = pwm_left;
    prev_pwm_right_ = pwm_right;

    // 8. 抗积分饱和回灌
    left_pid_.apply_anti_windup(u_left_unsat, pwm_left, dt);
    right_pid_.apply_anti_windup(u_right_unsat, pwm_right, dt);

    // 9. 堵转 / 测速断线安全检测
    if (cfg_.enable_stall_protection) {
        if (std::fabs(pwm_left) >= cfg_.stall_pwm_threshold && std::fabs(meas_l) <= cfg_.stall_speed_threshold_rad_s) {
            left_stall_timer_s_ += dt;
        } else {
            left_stall_timer_s_ = std::max(0.0f, left_stall_timer_s_ - 2.0f * dt);
        }

        if (std::fabs(pwm_right) >= cfg_.stall_pwm_threshold && std::fabs(meas_r) <= cfg_.stall_speed_threshold_rad_s) {
            right_stall_timer_s_ += dt;
        } else {
            right_stall_timer_s_ = std::max(0.0f, right_stall_timer_s_ - 2.0f * dt);
        }

        if (left_stall_timer_s_ >= cfg_.stall_detect_time_s) {
            fault_ = FaultState::LEFT_STALL_OR_TACH_FAULT;
            return emergency_cutoff(meas_l, meas_r, body_v_meas, yaw_meas);
        }
        if (right_stall_timer_s_ >= cfg_.stall_detect_time_s) {
            fault_ = FaultState::RIGHT_STALL_OR_TACH_FAULT;
            return emergency_cutoff(meas_l, meas_r, body_v_meas, yaw_meas);
        }
    }

    ControllerOutput out;
    out.pwm_left = pwm_left;
    out.pwm_right = pwm_right;
    out.ref_left_rad_s = profiled.left_rad_s;
    out.ref_right_rad_s = profiled.right_rad_s;
    out.meas_left_rad_s = meas_l;
    out.meas_right_rad_s = meas_r;
    out.body_v_ref = profiled.body_linear_v;
    out.body_v_meas = body_v_meas;
    out.yaw_rate_ref = profiled.body_yaw_rate;
    out.yaw_rate_meas = yaw_meas;
    out.locked_curvature = in_coast_state_ ? locked_curvature_ : profiled.curvature;
    out.cc_compensation = u_cc;
    out.saturated = saturated;
    out.active_mode = active_mode;
    out.fault = fault_;
    out.auto_hold_brake = false;
    out.aeb_brake_strength = 0.0f;
    return out;
}

ControllerOutput DualWheelSpeedController::standby_zero_output(
    float meas_l,
    float meas_r,
    float body_v_meas,
    float yaw_meas,
    DriveMode active_mode
) {
    left_pid_.reset(meas_l);
    right_pid_.reset(meas_r);
    cc_heading_err_int_ = 0.0f;
    prev_profiled_curvature_ = 0.0f;
    prev_pwm_left_ = 0.0f;
    prev_pwm_right_ = 0.0f;
    bool hold = cfg_.enable_hill_auto_hold;
    auto_hold_engaged_ = hold;

    ControllerOutput out;
    out.meas_left_rad_s = meas_l;
    out.meas_right_rad_s = meas_r;
    out.body_v_meas = body_v_meas;
    out.yaw_rate_meas = yaw_meas;
    out.active_mode = active_mode;
    out.fault = fault_;
    out.auto_hold_brake = hold;
    out.aeb_brake_strength = 0.0f;
    return out;
}

ControllerOutput DualWheelSpeedController::emergency_cutoff(
    float meas_l,
    float meas_r,
    float body_v_meas,
    float yaw_meas
) {
    left_pid_.reset(meas_l);
    right_pid_.reset(meas_r);
    cc_heading_err_int_ = 0.0f;
    prev_profiled_curvature_ = 0.0f;
    prev_pwm_left_ = 0.0f;
    prev_pwm_right_ = 0.0f;

    ControllerOutput out;
    out.meas_left_rad_s = meas_l;
    out.meas_right_rad_s = meas_r;
    out.body_v_meas = body_v_meas;
    out.yaw_rate_meas = yaw_meas;
    out.active_mode = DriveMode::ESTOP;
    out.fault = fault_;
    return out;
}

} // namespace kin

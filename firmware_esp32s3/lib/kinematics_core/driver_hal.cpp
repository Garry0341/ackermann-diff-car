/**
 * @file driver_hal.cpp
 * @brief 统一驱动板 HAL（4套预设档案 + 过零换向互锁 + 低速倒溜顶坡 + 仪表盘估算）
 */

#include "driver_hal.h"
#include <algorithm>
#include <cmath>

namespace kin {

MotorDriverProfile MotorDriverProfile::zs_x11h_hall(bool invert_wheel_mount) {
    MotorDriverProfile p;
    p.name = "ZS-X11H (6-60V 400W Hall)";
    p.has_hall_commutation = true;
    p.dir_active_low = true;
    p.brake_active_low = false;
    p.brake_is_proportional = true;
    p.stop_active_low = true;
    p.require_zero_speed_reversal = true;
    p.safe_reverse_omega_rad_s = 0.45f;
    p.reverse_deadtime_s = 0.05f;
    p.hill_recovery_max_rollback_rad_s = 12.0f;
    p.min_kickstart_duty = 0.02f;
    p.pwm_freq_hz = 12000;
    p.invert_wheel_mount = invert_wheel_mount;
    return p;
}

MotorDriverProfile MotorDriverProfile::zs_x11f_sensorless(bool invert_wheel_mount) {
    MotorDriverProfile p;
    p.name = "ZS-X11F (5-50V 380W Sensorless)";
    p.has_hall_commutation = false;
    p.dir_active_low = true;
    p.brake_active_low = true;
    p.brake_is_proportional = false;
    p.stop_active_low = true;
    p.require_zero_speed_reversal = true;
    p.safe_reverse_omega_rad_s = 0.45f;
    p.reverse_deadtime_s = 0.08f;
    p.hill_recovery_max_rollback_rad_s = 0.0f;
    p.min_kickstart_duty = 0.08f;
    p.pwm_freq_hz = 10000;
    p.invert_wheel_mount = invert_wheel_mount;
    return p;
}

MotorDriverProfile MotorDriverProfile::generic_hbridge(bool invert_wheel_mount) {
    MotorDriverProfile p;
    p.name = "Generic H-Bridge";
    p.has_hall_commutation = true;
    p.dir_active_low = false;
    p.brake_active_low = false;
    p.brake_is_proportional = false;
    p.stop_active_low = false;
    p.require_zero_speed_reversal = false;
    p.safe_reverse_omega_rad_s = 0.0f;
    p.reverse_deadtime_s = 0.0f;
    p.hill_recovery_max_rollback_rad_s = 0.0f;
    p.min_kickstart_duty = 0.02f;
    p.pwm_freq_hz = 16000;
    p.invert_wheel_mount = invert_wheel_mount;
    return p;
}

MotorDriverProfile MotorDriverProfile::foc_bridge(bool invert_wheel_mount) {
    MotorDriverProfile p;
    p.name = "FOC Bidirectional Driver";
    p.has_hall_commutation = true;
    p.dir_active_low = false;
    p.brake_active_low = false;
    p.brake_is_proportional = true;
    p.stop_active_low = false;
    p.require_zero_speed_reversal = false;
    p.safe_reverse_omega_rad_s = 0.0f;
    p.reverse_deadtime_s = 0.0f;
    p.hill_recovery_max_rollback_rad_s = 0.0f;
    p.min_kickstart_duty = 0.0f;
    p.pwm_freq_hz = 20000;
    p.invert_wheel_mount = invert_wheel_mount;
    return p;
}

UniversalMotorDriverHAL::UniversalMotorDriverHAL(const MotorDriverProfile& profile, uint16_t timer_period_arr)
    : profile_(profile), timer_period_arr_(timer_period_arr) {}

void UniversalMotorDriverHAL::reset() {
    active_dir_ = 1;
    pending_dir_ = 1;
    state_ = InterlockState::RUN;
    deadtime_s_ = 0.0f;
}

bool UniversalMotorDriverHAL::encode_dir_gpio(int8_t logic_dir) const {
    bool physical_rev = (logic_dir < 0) ^ profile_.invert_wheel_mount;
    return profile_.dir_active_low ? (!physical_rev) : physical_rev;
}

bool UniversalMotorDriverHAL::encode_active_gpio(bool active, bool active_low) {
    return active_low ? (!active) : active;
}

DriverPinCommand UniversalMotorDriverHAL::update(
    float normalized_pwm,
    float meas_omega_rad_s,
    float dt,
    bool has_ref_omega,
    float ref_omega_rad_s,
    bool estop,
    float force_brake_strength
) {
    const auto& p = profile_;
    float u = clampf(normalized_pwm, -1.0f, 1.0f);

    DriverPinCommand out;
    out.active_dir_sign = active_dir_;

    if (estop) {
        state_ = InterlockState::STOPPED;
        out.pwm_duty = 0.0f;
        out.pwm_ccr = 0;
        out.dir_gpio_high = encode_dir_gpio(active_dir_);
        out.brake_gpio_high = encode_active_gpio(true, p.brake_active_low);
        out.brake_duty = 1.0f;
        out.stop_gpio_high = encode_active_gpio(true, p.stop_active_low);
        out.interlock_state = InterlockState::STOPPED;
        return out;
    }

    if (force_brake_strength > 1e-3f) {
        float b = clampf(force_brake_strength, 0.0f, 1.0f);
        out.pwm_duty = 0.0f;
        out.pwm_ccr = 0;
        out.dir_gpio_high = encode_dir_gpio(active_dir_);
        out.brake_gpio_high = encode_active_gpio(true, p.brake_active_low);
        out.brake_duty = p.brake_is_proportional ? b : 1.0f;
        out.stop_gpio_high = encode_active_gpio(false, p.stop_active_low);
        out.interlock_state = InterlockState::DECEL_BRAKE;
        return out;
    }

    if (!p.require_zero_speed_reversal) {
        active_dir_ = (u >= 0.0f) ? 1 : -1;
        float duty = std::fabs(u);
        out.pwm_duty = duty;
        out.pwm_ccr = static_cast<uint16_t>(std::lround(duty * timer_period_arr_));
        out.dir_gpio_high = encode_dir_gpio(active_dir_);
        out.brake_gpio_high = encode_active_gpio(false, p.brake_active_low);
        out.brake_duty = 0.0f;
        out.stop_gpio_high = encode_active_gpio(false, p.stop_active_low);
        out.active_dir_sign = active_dir_;
        out.interlock_state = InterlockState::RUN;
        return out;
    }

    // --- 单向 DIR+PWM BLDC 驱动器（ZS-X11H / ZS-X11F）换向安全互锁状态机 ---
    int8_t intent_dir = active_dir_;
    if (has_ref_omega && std::fabs(ref_omega_rad_s) > 0.08f) {
        intent_dir = (ref_omega_rad_s > 0.0f) ? 1 : -1;
    } else if (std::fabs(u) > 0.15f) {
        intent_dir = (u > 0.0f) ? 1 : -1;
    }

    if (state_ == InterlockState::REVERSE_DEADTIME) {
        deadtime_s_ += dt;
        if (deadtime_s_ >= p.reverse_deadtime_s) {
            active_dir_ = pending_dir_;
            state_ = InterlockState::RUN;
        } else {
            out.pwm_duty = 0.0f;
            out.pwm_ccr = 0;
            out.dir_gpio_high = encode_dir_gpio(active_dir_);
            out.brake_gpio_high = encode_active_gpio(false, p.brake_active_low);
            out.brake_duty = 0.0f;
            out.stop_gpio_high = encode_active_gpio(false, p.stop_active_low);
            out.active_dir_sign = active_dir_;
            out.interlock_state = InterlockState::REVERSE_DEADTIME;
            return out;
        }
    }

    bool need_flip = (intent_dir != active_dir_);
    if (state_ == InterlockState::BRAKE_BEFORE_REVERSE && !need_flip) {
        state_ = InterlockState::RUN;
    }

    if (state_ == InterlockState::BRAKE_BEFORE_REVERSE || need_flip) {
        pending_dir_ = intent_dir;
        bool is_low_speed_rollback =
            p.has_hall_commutation
            && p.hill_recovery_max_rollback_rad_s > 0.0f
            && (meas_omega_rad_s * static_cast<float>(intent_dir) < 0.0f)
            && (std::fabs(meas_omega_rad_s) <= p.hill_recovery_max_rollback_rad_s);

        if (std::fabs(meas_omega_rad_s) > p.safe_reverse_omega_rad_s && !is_low_speed_rollback) {
            state_ = InterlockState::BRAKE_BEFORE_REVERSE;
            float brake_strength = p.brake_is_proportional
                ? clampf(std::fabs(meas_omega_rad_s) / 15.0f, 0.35f, 1.0f)
                : 1.0f;
            out.pwm_duty = 0.0f;
            out.pwm_ccr = 0;
            out.dir_gpio_high = encode_dir_gpio(active_dir_);
            out.brake_gpio_high = encode_active_gpio(true, p.brake_active_low);
            out.brake_duty = brake_strength;
            out.stop_gpio_high = encode_active_gpio(false, p.stop_active_low);
            out.active_dir_sign = active_dir_;
            out.interlock_state = InterlockState::BRAKE_BEFORE_REVERSE;
            return out;
        }

        if (active_dir_ != pending_dir_) {
            state_ = InterlockState::REVERSE_DEADTIME;
            deadtime_s_ = 0.0f;
            out.pwm_duty = 0.0f;
            out.pwm_ccr = 0;
            out.dir_gpio_high = encode_dir_gpio(active_dir_);
            out.brake_gpio_high = encode_active_gpio(false, p.brake_active_low);
            out.brake_duty = 0.0f;
            out.stop_gpio_high = encode_active_gpio(false, p.stop_active_low);
            out.active_dir_sign = active_dir_;
            out.interlock_state = InterlockState::REVERSE_DEADTIME;
            return out;
        }
        state_ = InterlockState::RUN;
    }

    // 同向行驶减速微调：不翻 DIR，仅在需要明显减速时温和介入线性刹车
    if (u * static_cast<float>(active_dir_) < 0.0f) {
        float neg_mag = std::fabs(u);
        if (p.brake_is_proportional && neg_mag > 0.26f && std::fabs(meas_omega_rad_s) > 0.4f) {
            out.pwm_duty = 0.0f;
            out.pwm_ccr = 0;
            out.dir_gpio_high = encode_dir_gpio(active_dir_);
            out.brake_gpio_high = encode_active_gpio(true, p.brake_active_low);
            out.brake_duty = std::min(0.85f, (neg_mag - 0.22f) * 1.1f);
            out.stop_gpio_high = encode_active_gpio(false, p.stop_active_low);
            out.active_dir_sign = active_dir_;
            out.interlock_state = InterlockState::DECEL_BRAKE;
            return out;
        }
        bool use_switch_brake = (!p.brake_is_proportional) && (neg_mag >= 0.35f) && (std::fabs(meas_omega_rad_s) > 0.5f);
        out.pwm_duty = 0.0f;
        out.pwm_ccr = 0;
        out.dir_gpio_high = encode_dir_gpio(active_dir_);
        out.brake_gpio_high = encode_active_gpio(use_switch_brake, p.brake_active_low);
        out.brake_duty = use_switch_brake ? 1.0f : 0.0f;
        out.stop_gpio_high = encode_active_gpio(false, p.stop_active_low);
        out.active_dir_sign = active_dir_;
        out.interlock_state = use_switch_brake ? InterlockState::DECEL_BRAKE : InterlockState::RUN;
        return out;
    }

    float duty = std::fabs(u);
    if (duty > 1e-4f && std::fabs(meas_omega_rad_s) < 0.2f && duty < p.min_kickstart_duty) {
        duty = (duty > 0.025f) ? p.min_kickstart_duty : 0.0f;
    }

    out.pwm_duty = duty;
    out.pwm_ccr = static_cast<uint16_t>(std::lround(duty * timer_period_arr_));
    out.dir_gpio_high = encode_dir_gpio(active_dir_);
    out.brake_gpio_high = encode_active_gpio(false, p.brake_active_low);
    out.brake_duty = 0.0f;
    out.stop_gpio_high = encode_active_gpio(false, p.stop_active_low);
    out.active_dir_sign = active_dir_;
    out.interlock_state = InterlockState::RUN;
    return out;
}

// ============================================================================
// SpeedometerDisplay
// ============================================================================
SpeedometerDisplay::SpeedometerDisplay(
    float wheel_radius_m,
    float track_width_m,
    float cg_height_m,
    float display_lpf_hz
)
    : wheel_radius_m_(wheel_radius_m),
      track_width_m_(track_width_m),
      cg_height_m_(cg_height_m),
      display_lpf_hz_(display_lpf_hz) {}

void SpeedometerDisplay::configure(float wheel_radius_m, float track_width_m, float cg_height_m) {
    wheel_radius_m_ = std::max(0.01f, wheel_radius_m);
    track_width_m_ = std::max(0.05f, track_width_m);
    cg_height_m_ = std::max(0.01f, cg_height_m);
}

void SpeedometerDisplay::reset_trip() {
    trip_odometer_m_ = 0.0f;
    smooth_v_m_s_ = 0.0f;
}

SpeedometerReading SpeedometerDisplay::update(float meas_left_rad_s, float meas_right_rad_s, float dt) {
    float v_inst = 0.5f * wheel_radius_m_ * (meas_left_rad_s + meas_right_rad_s);
    float yaw_rad_s = (wheel_radius_m_ / std::max(0.05f, track_width_m_)) * (meas_right_rad_s - meas_left_rad_s);

    if (dt > 0.0f) {
        trip_odometer_m_ += std::fabs(v_inst) * dt;
        float tau = 1.0f / (2.0f * kPi * std::max(0.5f, display_lpf_hz_));
        float alpha = dt / (tau + dt);
        smooth_v_m_s_ += alpha * (v_inst - smooth_v_m_s_);
    } else {
        smooth_v_m_s_ = v_inst;
    }

    float lat_accel = std::fabs(v_inst * yaw_rad_s);
    float ltr = (2.0f * cg_height_m_ * lat_accel) / std::max(0.01f, kGravity * track_width_m_);

    SpeedometerReading r;
    r.speed_m_s = smooth_v_m_s_;
    r.speed_km_h = smooth_v_m_s_ * 3.6f;
    r.left_rpm = rad_s_to_rpm(meas_left_rad_s);
    r.right_rpm = rad_s_to_rpm(meas_right_rad_s);
    r.yaw_rate_deg_s = rad2deg(yaw_rad_s);
    r.turning_radius_m = (std::fabs(yaw_rad_s) > 1e-3f)
        ? std::fabs(v_inst / yaw_rad_s)
        : std::numeric_limits<float>::infinity();
    r.trip_odometer_m = trip_odometer_m_;
    r.lateral_g = lat_accel / kGravity;
    r.rollover_risk_pct = clampf(ltr * 100.0f, 0.0f, 100.0f);
    return r;
}

} // namespace kin

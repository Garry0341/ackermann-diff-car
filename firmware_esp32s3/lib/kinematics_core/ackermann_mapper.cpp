/**
 * @file ackermann_mapper.cpp
 * @brief 系统 1 模拟阿克曼 + 原地转向（Zero-Radius Pivot）实现
 */

#include "ackermann_mapper.h"
#include <algorithm>
#include <cmath>

namespace kin {

AckermannDiffMapper::AckermannDiffMapper(const System1Config& config)
    : cfg_(config), feel_shaper_(config), safety_guard_(config) {}

void AckermannDiffMapper::set_config(const System1Config& config) {
    cfg_ = config;
    feel_shaper_.set_config(config);
    safety_guard_.set_config(config);
}

void AckermannDiffMapper::reset() {
    feel_shaper_.reset(0.0f);
}

SpeedRegime AckermannDiffMapper::classify_speed_regime(float v_abs) const {
    if (v_abs <= cfg_.low_speed_threshold_m_s) {
        return SpeedRegime::SPEED_LOW;
    }
    if (v_abs >= cfg_.high_speed_threshold_m_s) {
        return SpeedRegime::SPEED_HIGH;
    }
    return SpeedRegime::SPEED_MID;
}

AckermannOutput AckermannDiffMapper::compute(
    const DriverInput& driver,
    float current_speed_m_s,
    float dt
) {
    AckermannOutput out;

    // 1. 推荐运行模式仲裁
    if (driver.estop) {
        out.recommended_mode = DriveMode::ESTOP;
    } else if (driver.brake_active) {
        out.recommended_mode = DriveMode::ACTIVE_BRAKE;
    } else if (!driver.throttle_active && !driver.pivot_mode) {
        out.recommended_mode = DriveMode::COAST_IDLE;
    } else {
        out.recommended_mode = DriveMode::DRIVE;
    }

    // 1b. 原地转向（Zero-Radius Pivot / 坦克掉头）分支：充分发挥差动底盘零转弯半径优势
    if (driver.pivot_mode && out.recommended_mode == DriveMode::DRIVE) {
        float pivot_norm = clampf(driver.pivot_command, -1.0f, 1.0f);
        // 用柔和的 Expo 映射让低速微调更细腻，不猛甩桌板
        float e = clampf(cfg_.steering_expo, 0.0f, 1.0f);
        float shaped = (1.0f - e) * pivot_norm + e * (pivot_norm * pivot_norm * pivot_norm);
        float yaw_rate = shaped * cfg_.max_pivot_yaw_rate_rad_s;

        float v_left = -0.5f * cfg_.track_width_m * yaw_rate;
        float v_right = 0.5f * cfg_.track_width_m * yaw_rate;
        float w_left = v_left / std::max(0.01f, cfg_.wheel_radius_m);
        float w_right = v_right / std::max(0.01f, cfg_.wheel_radius_m);

        float peak_w = std::max(std::fabs(w_left), std::fabs(w_right));
        if (peak_w > cfg_.max_wheel_rad_s && peak_w > 1e-6f) {
            float scale = cfg_.max_wheel_rad_s / peak_w;
            w_left *= scale;
            w_right *= scale;
            yaw_rate *= scale;
        }

        out.left_rad_s = w_left;
        out.right_rad_s = w_right;
        out.left_rpm = rad_s_to_rpm(w_left);
        out.right_rpm = rad_s_to_rpm(w_right);
        out.target_body_v_m_s = 0.0f;
        out.target_yaw_rate_rad_s = yaw_rate;
        out.effective_front_angle_deg = 0.0f;
        out.effective_wheelbase_m = cfg_.wheelbase_m;
        out.curvature_1_m = 0.0f;
        out.turning_radius_m = 0.0f;
        out.speed_regime = SpeedRegime::SPEED_LOW;
        out.feel.raw_steering_wheel_deg = driver.steering_wheel_deg;
        return out;
    }

    // 2. 解析期望线速度
    float desired_v = 0.0f;
    if (driver.has_target_speed) {
        desired_v = clampf(driver.target_speed_m_s, -cfg_.max_reverse_speed_m_s, cfg_.max_vehicle_speed_m_s);
    } else if (driver.has_throttle) {
        float th = clampf(driver.throttle, -1.0f, 1.0f);
        desired_v = th * (th >= 0.0f ? cfg_.max_vehicle_speed_m_s : cfg_.max_reverse_speed_m_s);
    }

    if (out.recommended_mode == DriveMode::ESTOP || out.recommended_mode == DriveMode::ACTIVE_BRAKE) {
        desired_v = 0.0f;
    }

    // 3. 方向盘手感塑形
    SteeringFeelState feel = feel_shaper_.shape(
        driver.steering_wheel_deg,
        current_speed_m_s,
        dt,
        driver.use_direct_front_wheel,
        driver.direct_front_wheel_deg
    );
    float delta_rad = deg2rad(feel.smoothed_front_wheel_deg);

    // 4. 高中低速自然阿克曼几何与 2-DOF 不足转向偏移
    float v_abs = std::fabs(current_speed_m_s);
    SpeedRegime regime = classify_speed_regime(v_abs);

    float low_frac = std::max(0.0f, 1.0f - v_abs / std::max(0.1f, cfg_.low_speed_threshold_m_s));
    float steer_frac = std::fabs(feel.smoothed_front_wheel_deg) / std::max(1.0f, cfg_.max_front_wheel_deg);
    float l_eff = cfg_.wheelbase_m * (1.0f - cfg_.low_speed_wheelbase_shrink * low_frac * steer_frac);

    float kappa_kin = std::tan(delta_rad) / std::max(0.05f, l_eff);
    float understeer_factor = 1.0f + cfg_.understeer_gradient_k * (v_abs * v_abs);
    float kappa_natural = kappa_kin / understeer_factor;

    // 5. 高速防侧翻 & 防侧滑安全卫士
    SafetyGuardResult safety = safety_guard_.apply(kappa_natural, desired_v, current_speed_m_s);
    float kappa_final = safety.safe_curvature;
    float v_final = safety.safe_target_speed_m_s;

    // 6. 电子差速器运动学分配（左转 delta>0 -> kappa>0；倒车遵循真实汽车阿克曼几何）
    float yaw_rate = cfg_.enable_reverse_ackermann_sign
        ? (v_final * kappa_final)
        : (std::fabs(v_final) * kappa_final);

    float v_left = v_final - 0.5f * cfg_.track_width_m * yaw_rate;
    float v_right = v_final + 0.5f * cfg_.track_width_m * yaw_rate;
    float inv_r = 1.0f / std::max(0.01f, cfg_.wheel_radius_m);
    float w_left = v_left * inv_r;
    float w_right = v_right * inv_r;

    // 7. 单轮物理转速天花板保护（等比缩放保曲率）
    float peak_w = std::max(std::fabs(w_left), std::fabs(w_right));
    if (peak_w > cfg_.max_wheel_rad_s && peak_w > 1e-6f) {
        float scale = cfg_.max_wheel_rad_s / peak_w;
        w_left *= scale;
        w_right *= scale;
        v_final *= scale;
        yaw_rate *= scale;
    }

    out.left_rad_s = w_left;
    out.right_rad_s = w_right;
    out.left_rpm = rad_s_to_rpm(w_left);
    out.right_rpm = rad_s_to_rpm(w_right);
    out.target_body_v_m_s = v_final;
    out.target_yaw_rate_rad_s = yaw_rate;
    out.effective_front_angle_deg = rad2deg(std::atan(kappa_final * l_eff));
    out.effective_wheelbase_m = l_eff;
    out.curvature_1_m = kappa_final;
    out.turning_radius_m = (std::fabs(kappa_final) > 1e-5f)
        ? (1.0f / std::fabs(kappa_final))
        : std::numeric_limits<float>::infinity();
    out.speed_regime = regime;
    out.feel = feel;
    out.safety = safety;
    return out;
}

} // namespace kin

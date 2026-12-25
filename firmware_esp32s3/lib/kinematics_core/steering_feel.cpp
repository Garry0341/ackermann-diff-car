/**
 * @file steering_feel.cpp
 * @brief 系统 1 转向手感塑形实现（与 Python system1_ackermann_steering/steering_feel.py 逐行对齐）
 */

#include "steering_feel.h"
#include <algorithm>
#include <cmath>

namespace kin {

SteeringFeelShaper::SteeringFeelShaper(const System1Config& config)
    : cfg_(config) {}

void SteeringFeelShaper::reset(float front_wheel_deg) {
    filtered_front_deg_ = front_wheel_deg;
    initialized_ = false;
}

float SteeringFeelShaper::smoothstep(float x) {
    float t = clampf(x, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

float SteeringFeelShaper::compute_speed_gain(float speed_m_s) const {
    float v = std::fabs(speed_m_s);
    if (v <= cfg_.low_speed_threshold_m_s) {
        return cfg_.low_speed_steering_gain;
    }
    if (v >= cfg_.high_speed_threshold_m_s) {
        return cfg_.high_speed_steering_gain;
    }

    float mid_v = 0.5f * (cfg_.low_speed_threshold_m_s + cfg_.high_speed_threshold_m_s);
    if (v <= mid_v) {
        float denom = std::max(1e-4f, mid_v - cfg_.low_speed_threshold_m_s);
        float s = smoothstep((v - cfg_.low_speed_threshold_m_s) / denom);
        return cfg_.low_speed_steering_gain + s * (cfg_.mid_speed_steering_gain - cfg_.low_speed_steering_gain);
    }

    float denom = std::max(1e-4f, cfg_.high_speed_threshold_m_s - mid_v);
    float s = smoothstep((v - mid_v) / denom);
    return cfg_.mid_speed_steering_gain + s * (cfg_.high_speed_steering_gain - cfg_.mid_speed_steering_gain);
}

SteeringFeelState SteeringFeelShaper::shape(
    float steering_wheel_deg,
    float current_speed_m_s,
    float dt,
    bool use_direct_front_wheel,
    float direct_front_wheel_deg
) {
    float speed_gain = compute_speed_gain(current_speed_m_s);
    float norm_db = 0.0f;
    float norm_expo = 0.0f;
    float target_front_deg = 0.0f;

    if (use_direct_front_wheel) {
        float clamped_front = clampf(direct_front_wheel_deg, -cfg_.max_front_wheel_deg, cfg_.max_front_wheel_deg);
        norm_db = clamped_front / std::max(1e-4f, cfg_.max_front_wheel_deg);
        norm_expo = norm_db;
        target_front_deg = clamped_front;
    } else {
        // 1. 中心死区（连续重映射到 [-1, 1]）
        float max_sw = std::max(1.0f, cfg_.max_steering_wheel_deg);
        float db = clampf(cfg_.steering_deadband_deg, 0.0f, max_sw * 0.5f);
        float sw_clamped = clampf(steering_wheel_deg, -max_sw, max_sw);
        if (std::fabs(sw_clamped) <= db) {
            norm_db = 0.0f;
        } else {
            float mag = (std::fabs(sw_clamped) - db) / (max_sw - db);
            norm_db = copysign_nonzero(mag, sw_clamped);
        }

        // 2. RC Expo 立方-线性混合手感
        float e = clampf(cfg_.steering_expo, 0.0f, 1.0f);
        norm_expo = (1.0f - e) * norm_db + e * (norm_db * norm_db * norm_db);

        // 3. 随速转向增益映射至等效前轮转角
        target_front_deg = clampf(
            norm_expo * cfg_.max_front_wheel_deg * speed_gain,
            -cfg_.max_front_wheel_deg,
            cfg_.max_front_wheel_deg
        );
    }

    if (!initialized_ || dt <= 0.0f) {
        filtered_front_deg_ = target_front_deg;
        initialized_ = true;
    } else {
        // 4. 随速微调阻尼低通 + 转向速率限幅
        float v_ratio = std::min(1.0f, std::fabs(current_speed_m_s) / std::max(0.5f, cfg_.high_speed_threshold_m_s));
        float eff_cutoff = cfg_.steering_lpf_cutoff_hz * (1.0f - 0.35f * v_ratio);
        float tau = 1.0f / (2.0f * kPi * std::max(1.0f, eff_cutoff));
        float alpha = dt / (tau + dt);
        float lpf_next = filtered_front_deg_ + alpha * (target_front_deg - filtered_front_deg_);

        float max_step = cfg_.steering_rate_limit_deg_s * dt;
        float delta = clampf(lpf_next - filtered_front_deg_, -max_step, max_step);
        filtered_front_deg_ += delta;
    }

    SteeringFeelState out;
    out.raw_steering_wheel_deg = steering_wheel_deg;
    out.normalized_after_deadband = norm_db;
    out.normalized_after_expo = norm_expo;
    out.speed_gain = speed_gain;
    out.target_front_wheel_deg = target_front_deg;
    out.smoothed_front_wheel_deg = filtered_front_deg_;
    return out;
}

} // namespace kin

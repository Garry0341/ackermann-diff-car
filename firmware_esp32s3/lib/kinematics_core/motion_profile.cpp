/**
 * @file motion_profile.cpp
 * @brief 车身任务空间匀加速/S曲线与曲率保形同步规划实现（与 Python motion_profile.py 逐行对齐）
 */

#include "motion_profile.h"
#include <algorithm>
#include <cmath>

namespace kin {

BodyMotionProfiler::BodyMotionProfiler(const System2Config& config)
    : cfg_(config) {}

void BodyMotionProfiler::reset(float left_rad_s, float right_rad_s) {
    float r = cfg_.wheel_radius_m;
    float w = std::max(0.05f, cfg_.track_width_m);
    v_ = 0.5f * r * (left_rad_s + right_rad_s);
    a_ = 0.0f;
    yaw_rate_ = (r / w) * (right_rad_s - left_rad_s);
    curvature_ = (std::fabs(v_) > 0.05f) ? (yaw_rate_ / v_) : 0.0f;
    prev_left_rad_s_ = left_rad_s;
    prev_right_rad_s_ = right_rad_s;
}

void BodyMotionProfiler::sync_to_measured(float meas_left_rad_s, float meas_right_rad_s) {
    reset(meas_left_rad_s, meas_right_rad_s);
}

void BodyMotionProfiler::step_linear_speed(
    float target_v,
    float dt,
    float max_accel,
    float max_decel,
    float max_jerk
) {
    float dv = target_v - v_;
    if (std::fabs(dv) < 1e-6f) {
        v_ = target_v;
        a_ = 0.0f;
        return;
    }

    bool is_decel = (v_ * dv < 0.0f) && (std::fabs(target_v) < std::fabs(v_));
    float accel_limit = is_decel ? max_decel : max_accel;

    if (max_jerk <= 0.0f) {
        float max_step = accel_limit * dt;
        if (std::fabs(dv) <= max_step) {
            a_ = (target_v - v_) / dt;
            v_ = target_v;
        } else {
            a_ = copysign_nonzero(accel_limit, dv);
            v_ += a_ * dt;
        }
        return;
    }

    float soft_a_bound = std::sqrt(2.0f * max_jerk * std::fabs(dv));
    float desired_a = copysign_nonzero(std::min(accel_limit, soft_a_bound), dv);

    float max_da = max_jerk * dt;
    float da = clampf(desired_a - a_, -max_da, max_da);
    float new_a = clampf(a_ + da, -accel_limit, accel_limit);
    float new_v = v_ + new_a * dt;

    if ((dv > 0.0f && new_v > target_v) || (dv < 0.0f && new_v < target_v)) {
        new_v = target_v;
        new_a = 0.0f;
    }

    v_ = new_v;
    a_ = new_a;
}

ProfiledWheelTarget BodyMotionProfiler::step_drive(
    float cmd_left_rad_s,
    float cmd_right_rad_s,
    float dt,
    float custom_decel
) {
    float r = cfg_.wheel_radius_m;
    float w = std::max(0.05f, cfg_.track_width_m);
    float target_v = 0.5f * r * (cmd_left_rad_s + cmd_right_rad_s);
    float target_yaw = (r / w) * (cmd_right_rad_s - cmd_left_rad_s);

    float max_decel = (custom_decel > 0.0f) ? custom_decel : cfg_.max_linear_decel_m_s2;
    step_linear_speed(
        target_v,
        dt,
        cfg_.max_linear_accel_m_s2,
        max_decel,
        cfg_.max_linear_jerk_m_s3
    );

    if (std::fabs(target_v) < 0.03f && std::fabs(v_) < 0.05f) {
        // 原地转向（Pivot）：直接平滑角速度，清零曲率
        float max_dyaw = cfg_.max_yaw_accel_rad_s2 * dt;
        yaw_rate_ += clampf(target_yaw - yaw_rate_, -max_dyaw, max_dyaw);
        curvature_ = 0.0f;
    } else {
        float target_kappa = (std::fabs(target_v) >= 0.05f) ? (target_yaw / target_v) : curvature_;
        float max_dkappa = cfg_.max_curvature_rate_1_ms * dt;
        curvature_ += clampf(target_kappa - curvature_, -max_dkappa, max_dkappa);

        float desired_yaw = v_ * curvature_;
        float max_dyaw = cfg_.max_yaw_accel_rad_s2 * dt;
        yaw_rate_ += clampf(desired_yaw - yaw_rate_, -max_dyaw, max_dyaw);
    }

    return body_to_wheels(v_, a_, yaw_rate_, curvature_, dt);
}

ProfiledWheelTarget BodyMotionProfiler::step_coast_with_curvature(
    float target_v,
    float locked_curvature,
    float coast_decel,
    float dt
) {
    step_linear_speed(target_v, dt, coast_decel, coast_decel, cfg_.max_linear_jerk_m_s3);
    curvature_ = locked_curvature;
    yaw_rate_ = v_ * locked_curvature;
    return body_to_wheels(v_, a_, yaw_rate_, locked_curvature, dt);
}

ProfiledWheelTarget BodyMotionProfiler::body_to_wheels(
    float v,
    float a,
    float yaw_rate,
    float curvature,
    float dt
) {
    float r = std::max(0.01f, cfg_.wheel_radius_m);
    float w = cfg_.track_width_m;

    float v_left = v - 0.5f * w * yaw_rate;
    float v_right = v + 0.5f * w * yaw_rate;
    float w_left = v_left / r;
    float w_right = v_right / r;

    float peak = std::max(std::fabs(w_left), std::fabs(w_right));
    if (peak > cfg_.max_wheel_rad_s && peak > 1e-6f) {
        float scale = cfg_.max_wheel_rad_s / peak;
        w_left *= scale;
        w_right *= scale;
        v *= scale;
        yaw_rate *= scale;
    }

    float alpha_left = (dt > 0.0f) ? ((w_left - prev_left_rad_s_) / dt) : 0.0f;
    float alpha_right = (dt > 0.0f) ? ((w_right - prev_right_rad_s_) / dt) : 0.0f;
    prev_left_rad_s_ = w_left;
    prev_right_rad_s_ = w_right;

    ProfiledWheelTarget out;
    out.left_rad_s = w_left;
    out.right_rad_s = w_right;
    out.left_accel_rad_s2 = alpha_left;
    out.right_accel_rad_s2 = alpha_right;
    out.body_linear_v = v;
    out.body_linear_a = a;
    out.body_yaw_rate = yaw_rate;
    out.curvature = curvature;
    return out;
}

} // namespace kin

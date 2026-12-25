/**
 * @file motion_profile.h
 * @brief 系统 2：车身任务空间匀加速/S曲线 + 曲率保形同步规划器
 */

#pragma once

#include "kinematics_types.h"

namespace kin {

struct ProfiledWheelTarget {
    float left_rad_s = 0.0f;
    float right_rad_s = 0.0f;
    float left_accel_rad_s2 = 0.0f;
    float right_accel_rad_s2 = 0.0f;
    float body_linear_v = 0.0f;
    float body_linear_a = 0.0f;
    float body_yaw_rate = 0.0f;
    float curvature = 0.0f;
};

class BodyMotionProfiler {
public:
    explicit BodyMotionProfiler(const System2Config& config);

    void set_config(const System2Config& config) { cfg_ = config; }
    void reset(float left_rad_s = 0.0f, float right_rad_s = 0.0f);
    void sync_to_measured(float meas_left_rad_s, float meas_right_rad_s);

    ProfiledWheelTarget step_drive(
        float cmd_left_rad_s,
        float cmd_right_rad_s,
        float dt,
        float custom_decel = -1.0f
    );

    ProfiledWheelTarget step_coast_with_curvature(
        float target_v,
        float locked_curvature,
        float coast_decel,
        float dt
    );

    float v() const { return v_; }
    float a() const { return a_; }
    float yaw_rate() const { return yaw_rate_; }
    float curvature() const { return curvature_; }

private:
    void step_linear_speed(
        float target_v,
        float dt,
        float max_accel,
        float max_decel,
        float max_jerk
    );

    ProfiledWheelTarget body_to_wheels(
        float v,
        float a,
        float yaw_rate,
        float curvature,
        float dt
    );

    System2Config cfg_;
    float v_ = 0.0f;
    float a_ = 0.0f;
    float yaw_rate_ = 0.0f;
    float curvature_ = 0.0f;
    float prev_left_rad_s_ = 0.0f;
    float prev_right_rad_s_ = 0.0f;
};

} // namespace kin

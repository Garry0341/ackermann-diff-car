/**
 * @file steering_feel.h
 * @brief 系统 1：方向盘转向手感塑形模块（Deadband + RC Expo + 随速可变转向比 + 阻尼速率滤波）
 */

#pragma once

#include "kinematics_types.h"

namespace kin {

struct SteeringFeelState {
    float raw_steering_wheel_deg = 0.0f;
    float normalized_after_deadband = 0.0f;
    float normalized_after_expo = 0.0f;
    float speed_gain = 1.0f;
    float target_front_wheel_deg = 0.0f;
    float smoothed_front_wheel_deg = 0.0f;
};

class SteeringFeelShaper {
public:
    explicit SteeringFeelShaper(const System1Config& config);

    void set_config(const System1Config& config) { cfg_ = config; }
    void reset(float front_wheel_deg = 0.0f);

    float compute_speed_gain(float speed_m_s) const;

    SteeringFeelState shape(
        float steering_wheel_deg,
        float current_speed_m_s,
        float dt,
        bool use_direct_front_wheel = false,
        float direct_front_wheel_deg = 0.0f
    );

private:
    static float smoothstep(float x);

    System1Config cfg_;
    float filtered_front_deg_ = 0.0f;
    bool  initialized_ = false;
};

} // namespace kin

/**
 * @file dynamics_guard.h
 * @brief 系统 1：高速动力学安全卫士（SSF 防侧翻 + 摩擦圆防侧滑 + 弯道协同降速）
 */

#pragma once

#include "kinematics_types.h"

namespace kin {

struct SafetyGuardResult {
    float safe_curvature = 0.0f;
    float safe_target_speed_m_s = 0.0f;
    float max_allowed_lat_accel_m_s2 = 4.2f;
    float max_allowed_curvature = std::numeric_limits<float>::infinity();
    float predicted_lat_accel_m_s2 = 0.0f;
    float predicted_ltr = 0.0f;
    float rollover_limit_m_s2 = 0.0f;
    float slip_limit_m_s2 = 0.0f;
    bool  curvature_clamped = false;
    bool  speed_reduced = false;
};

class HighSpeedDynamicsGuard {
public:
    explicit HighSpeedDynamicsGuard(const System1Config& config);

    void set_config(const System1Config& config) { cfg_ = config; }

    void compute_lat_accel_limits(float& rollover_limit, float& slip_limit, float& effective_max) const;

    SafetyGuardResult apply(
        float desired_curvature,
        float desired_speed_m_s,
        float current_speed_m_s
    ) const;

private:
    System1Config cfg_;
};

} // namespace kin

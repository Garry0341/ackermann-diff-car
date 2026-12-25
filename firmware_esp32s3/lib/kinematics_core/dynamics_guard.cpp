/**
 * @file dynamics_guard.cpp
 * @brief 系统 1 高速防侧翻/防侧滑安全卫士实现（与 Python dynamics_guard.py 逐行对齐）
 */

#include "dynamics_guard.h"
#include <algorithm>
#include <cmath>

namespace kin {

HighSpeedDynamicsGuard::HighSpeedDynamicsGuard(const System1Config& config)
    : cfg_(config) {}

void HighSpeedDynamicsGuard::compute_lat_accel_limits(
    float& rollover_limit,
    float& slip_limit,
    float& effective_max
) const {
    float ssf = cfg_.track_width_m / std::max(0.02f, 2.0f * cfg_.cg_height_m);
    rollover_limit = cfg_.rollover_safety_factor * kGravity * ssf;
    slip_limit = cfg_.slip_safety_factor * cfg_.friction_mu * kGravity;
    effective_max = std::max(0.5f, std::min({rollover_limit, slip_limit, cfg_.comfort_max_lat_accel_m_s2}));
}

SafetyGuardResult HighSpeedDynamicsGuard::apply(
    float desired_curvature,
    float desired_speed_m_s,
    float current_speed_m_s
) const {
    float roll_lim = 0.0f, slip_lim = 0.0f, ay_max = 0.0f;
    compute_lat_accel_limits(roll_lim, slip_lim, ay_max);

    float v_eval = std::max(std::fabs(current_speed_m_s), std::fabs(desired_speed_m_s));

    SafetyGuardResult res;
    res.max_allowed_lat_accel_m_s2 = ay_max;
    res.rollover_limit_m_s2 = roll_lim;
    res.slip_limit_m_s2 = slip_lim;

    if (!cfg_.enable_high_speed_safety_guard || v_eval < 0.25f) {
        float pred_ay = (v_eval * v_eval) * std::fabs(desired_curvature);
        float pred_ltr = (2.0f * cfg_.cg_height_m * pred_ay) / std::max(0.01f, kGravity * cfg_.track_width_m);
        res.safe_curvature = desired_curvature;
        res.safe_target_speed_m_s = desired_speed_m_s;
        res.max_allowed_curvature = std::numeric_limits<float>::infinity();
        res.predicted_lat_accel_m_s2 = pred_ay;
        res.predicted_ltr = pred_ltr;
        res.curvature_clamped = false;
        res.speed_reduced = false;
        return res;
    }

    float v_now = std::max(0.25f, std::fabs(current_speed_m_s));
    float kappa_max_now = ay_max / (v_now * v_now);
    float raw_ay = (v_eval * v_eval) * std::fabs(desired_curvature);

    bool curvature_clamped = false;
    bool speed_reduced = false;
    float safe_v = desired_speed_m_s;
    float safe_kappa = desired_curvature;
    float kappa_max_guard = kappa_max_now;

    if (raw_ay > ay_max && std::fabs(desired_curvature) > 1e-4f) {
        if (cfg_.enable_corner_speed_assist && std::fabs(desired_speed_m_s) > 0.3f) {
            float v_safe_for_curve = std::sqrt(ay_max / std::fabs(desired_curvature));
            if (v_safe_for_curve < std::fabs(desired_speed_m_s)) {
                float blended = std::fabs(desired_speed_m_s) * (1.0f - cfg_.corner_speed_assist_gain)
                              + v_safe_for_curve * cfg_.corner_speed_assist_gain;
                safe_v = copysign_nonzero(std::max(0.3f, blended), desired_speed_m_s);
                speed_reduced = true;
            }
        }

        float v_guard = std::max(v_now, std::fabs(safe_v));
        kappa_max_guard = ay_max / (v_guard * v_guard);
        if (std::fabs(safe_kappa) > kappa_max_guard) {
            safe_kappa = copysign_nonzero(kappa_max_guard, desired_curvature);
            curvature_clamped = true;
        }
    }

    float v_pred = std::max(v_now, std::fabs(safe_v));
    float pred_ay = (v_pred * v_pred) * std::fabs(safe_kappa);
    float pred_ltr = (2.0f * cfg_.cg_height_m * pred_ay) / std::max(0.01f, kGravity * cfg_.track_width_m);

    res.safe_curvature = safe_kappa;
    res.safe_target_speed_m_s = safe_v;
    res.max_allowed_curvature = kappa_max_guard;
    res.predicted_lat_accel_m_s2 = pred_ay;
    res.predicted_ltr = pred_ltr;
    res.curvature_clamped = curvature_clamped;
    res.speed_reduced = speed_reduced;
    return res;
}

} // namespace kin

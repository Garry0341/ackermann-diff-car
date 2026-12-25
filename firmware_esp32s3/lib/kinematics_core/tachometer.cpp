/**
 * @file tachometer.cpp
 * @brief 单轮转速计（M/T 混合 + 防毛刺限幅 + RC 低通）与 2线伪正交解码器实现
 */

#include "tachometer.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace kin {

WheelTachometer::WheelTachometer(float ticks_per_rev, float cutoff_hz, float max_slew_rad_s2) {
    configure(ticks_per_rev, cutoff_hz, max_slew_rad_s2);
}

void WheelTachometer::configure(float ticks_per_rev, float cutoff_hz, float max_slew_rad_s2) {
    ticks_per_rev_ = std::max(1.0f, ticks_per_rev);
    cutoff_hz_ = std::max(0.5f, cutoff_hz);
    max_slew_rad_s2_ = std::max(10.0f, max_slew_rad_s2);
}

void WheelTachometer::reset(float initial_omega) {
    filtered_omega_ = initial_omega;
    raw_omega_ = initial_omega;
    prev_filtered_omega_ = initial_omega;
    time_since_last_tick_s_ = 0.0f;
    last_direction_ = 0.0f;
    initialized_ = false;
}

float WheelTachometer::update(const TachometerSample& sample, float dt) {
    if (dt <= 0.0f) {
        return filtered_omega_;
    }

    float rad_per_tick = (2.0f * kPi) / ticks_per_rev_;
    float raw = 0.0f;

    if (sample.use_direct_omega) {
        raw = sample.omega_rad_s;
    } else {
        int32_t ticks = sample.delta_ticks;
        if (ticks != 0) {
            float direction = (ticks > 0) ? 1.0f : -1.0f;
            last_direction_ = direction;
            if (std::abs(ticks) <= 2 && sample.has_pulse_dt && sample.last_pulse_dt_s > 1e-6f) {
                raw = direction * (rad_per_tick / sample.last_pulse_dt_s);
            } else {
                float effective_dt = dt + time_since_last_tick_s_;
                raw = (static_cast<float>(ticks) * rad_per_tick) / std::max(dt, effective_dt);
            }
            time_since_last_tick_s_ = 0.0f;
        } else {
            time_since_last_tick_s_ += dt;
            float max_possible = rad_per_tick / std::max(time_since_last_tick_s_, dt);
            if (time_since_last_tick_s_ > 0.25f) {
                raw = 0.0f;
            } else if (std::fabs(filtered_omega_) > max_possible) {
                raw = copysign_nonzero(max_possible, filtered_omega_);
            } else {
                raw = filtered_omega_ * 0.85f;
            }
        }
    }

    raw_omega_ = raw;

    if (!initialized_) {
        filtered_omega_ = raw;
        prev_filtered_omega_ = raw;
        initialized_ = true;
        return filtered_omega_;
    }

    // 1. 电磁干扰异常尖峰限幅
    float max_delta = max_slew_rad_s2_ * dt;
    float clamped_raw = clampf(raw, filtered_omega_ - max_delta, filtered_omega_ + max_delta);

    // 2. 一阶低通滤波
    float tau = 1.0f / (2.0f * kPi * cutoff_hz_);
    float alpha = dt / (tau + dt);
    prev_filtered_omega_ = filtered_omega_;
    filtered_omega_ = filtered_omega_ + alpha * (clamped_raw - filtered_omega_);
    return filtered_omega_;
}

Hall2WireQuadDecoder::Hall2WireQuadDecoder(int pole_pairs, bool invert_direction)
    : pole_pairs_(std::max(1, pole_pairs)),
      dir_sign_(invert_direction ? -1 : 1) {}

void Hall2WireQuadDecoder::reset() {
    last_ab_ = -1;
    last_edge_time_s_ = -1.0f;
    pending_steps_ = 0;
    has_step_dt_ = false;
    last_step_dt_s_ = 0.0f;
    glitch_count_ = 0;
}

int Hall2WireQuadDecoder::on_ab_edge(bool ha, bool hb, float now_s) {
    // 2线伪正交 4 态查找表：00(0) -> 10(2) -> 11(3) -> 01(1) -> 00(0) 为 +1
    static constexpr int8_t kTrans[4][4] = {
        { 0, -1, +1,  0},
        {+1,  0,  0, -1},
        {-1,  0,  0, +1},
        { 0, +1, -1,  0}
    };

    int ab = ((ha ? 1 : 0) << 1) | (hb ? 1 : 0);
    if (last_ab_ < 0) {
        last_ab_ = ab;
        last_edge_time_s_ = now_s;
        return 0;
    }
    if (ab == last_ab_) {
        return 0;
    }

    int step = kTrans[last_ab_][ab];
    if (step == 0) {
        glitch_count_++;
        last_ab_ = ab;
        return 0;
    }

    step *= dir_sign_;
    if (last_edge_time_s_ >= 0.0f && now_s > last_edge_time_s_) {
        last_step_dt_s_ = now_s - last_edge_time_s_;
        has_step_dt_ = true;
    }
    last_ab_ = ab;
    last_edge_time_s_ = now_s;
    pending_steps_ += step;
    return step;
}

TachometerSample Hall2WireQuadDecoder::consume_sample() {
    TachometerSample s;
    s.use_direct_omega = false;
    s.delta_ticks = pending_steps_;
    s.has_pulse_dt = has_step_dt_;
    s.last_pulse_dt_s = last_step_dt_s_;
    pending_steps_ = 0;
    return s;
}

} // namespace kin

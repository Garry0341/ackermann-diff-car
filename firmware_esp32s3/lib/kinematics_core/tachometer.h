/**
 * @file tachometer.h
 * @brief 系统 2：单轮转速计滤波估算器 + 2线霍尔 PCNT 伪正交解码器
 */

#pragma once

#include "kinematics_types.h"

namespace kin {

struct TachometerSample {
    bool  use_direct_omega = false;
    float omega_rad_s = 0.0f;          // 直接提供的角速度读数 (rad/s)
    int32_t delta_ticks = 0;           // 本周期增量脉冲数（带方向符号）
    bool  has_pulse_dt = false;
    float last_pulse_dt_s = 0.0f;      // 可选：T 法最近两脉冲间隔 (s)

    static TachometerSample from_omega(float omega) {
        TachometerSample s;
        s.use_direct_omega = true;
        s.omega_rad_s = omega;
        return s;
    }

    static TachometerSample from_pcnt_delta(int32_t delta_counts, bool invert_dir = false) {
        TachometerSample s;
        s.use_direct_omega = false;
        s.delta_ticks = invert_dir ? -delta_counts : delta_counts;
        return s;
    }
};

class WheelTachometer {
public:
    WheelTachometer(
        float ticks_per_rev = 60.0f,
        float cutoff_hz = 8.0f,
        float max_slew_rad_s2 = 250.0f
    );

    void configure(float ticks_per_rev, float cutoff_hz, float max_slew_rad_s2);
    void reset(float initial_omega = 0.0f);

    float update(const TachometerSample& sample, float dt);

    float filtered_omega() const { return filtered_omega_; }
    float raw_omega() const { return raw_omega_; }

private:
    float ticks_per_rev_ = 60.0f;
    float cutoff_hz_ = 8.0f;
    float max_slew_rad_s2_ = 250.0f;

    float filtered_omega_ = 0.0f;
    float raw_omega_ = 0.0f;
    float prev_filtered_omega_ = 0.0f;
    float time_since_last_tick_s_ = 0.0f;
    float last_direction_ = 0.0f;
    bool  initialized_ = false;
};

/**
 * @brief 2线霍尔（Ha + Hb）软件状态机解码器（PC 仿真/无 PCNT 硬件时使用；ESP32-S3 实车直接读硬件 PCNT）
 */
class Hall2WireQuadDecoder {
public:
    Hall2WireQuadDecoder(int pole_pairs = 15, bool invert_direction = false);

    void reset();
    int on_ab_edge(bool ha, bool hb, float now_s);
    TachometerSample consume_sample();

    int steps_per_rev() const { return 4 * pole_pairs_; }
    uint32_t glitch_count() const { return glitch_count_; }

private:
    int pole_pairs_ = 15;
    int dir_sign_ = 1;
    int last_ab_ = -1;
    float last_edge_time_s_ = -1.0f;
    int32_t pending_steps_ = 0;
    bool has_step_dt_ = false;
    float last_step_dt_s_ = 0.0f;
    uint32_t glitch_count_ = 0;
};

} // namespace kin

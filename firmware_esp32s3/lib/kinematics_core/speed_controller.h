/**
 * @file speed_controller.h
 * @brief 系统 2 主控制器：双轮速度闭环 + Koren-Borenstein 交叉耦合 + 松电门保轨 + HSA 坡道驻车 + SafetyOverride
 */

#pragma once

#include "kinematics_types.h"
#include "tachometer.h"
#include "motion_profile.h"

namespace kin {

struct WheelSpeedCommand {
    float left_rad_s = 0.0f;
    float right_rad_s = 0.0f;
    DriveMode mode = DriveMode::DRIVE;
    bool  has_timestamp = false;
    float timestamp_s = 0.0f;
};

struct ControllerOutput {
    float pwm_left = 0.0f;
    float pwm_right = 0.0f;
    float ref_left_rad_s = 0.0f;
    float ref_right_rad_s = 0.0f;
    float meas_left_rad_s = 0.0f;
    float meas_right_rad_s = 0.0f;
    float body_v_ref = 0.0f;
    float body_v_meas = 0.0f;
    float yaw_rate_ref = 0.0f;
    float yaw_rate_meas = 0.0f;
    float locked_curvature = 0.0f;
    float cc_compensation = 0.0f;
    bool  saturated = false;
    DriveMode active_mode = DriveMode::DRIVE;
    FaultState fault = FaultState::OK;
    bool  auto_hold_brake = false;       // true = 坡道电子驻车锁轮
    float aeb_brake_strength = 0.0f;     // >0 = 外部/紧急主动刹车力度 [0, 1]
};

class SingleWheelPidLoop {
public:
    explicit SingleWheelPidLoop(const System2Config& cfg);

    void set_config(const System2Config& cfg) { cfg_ = cfg; }
    void reset(float meas = 0.0f);

    float compute_raw(float ref, float accel_ref, float meas, float dt);
    void apply_anti_windup(float u_unsat, float u_sat, float dt);

private:
    System2Config cfg_;
    float integrator_ = 0.0f;
    float prev_meas_ = 0.0f;
    bool  initialized_ = false;
};

class DualWheelSpeedController {
public:
    explicit DualWheelSpeedController(const System2Config& config = System2Config::for_esp32s3_zs_x11h_2wire());

    void set_config(const System2Config& config);
    const System2Config& config() const { return cfg_; }
    void reset();
    void clear_fault();

    FaultState fault() const { return fault_; }

    ControllerOutput step(
        const WheelSpeedCommand& cmd,
        const TachometerSample& left_tach_sample,
        const TachometerSample& right_tach_sample,
        float dt,
        bool has_now = false,
        float now_s = 0.0f,
        const SafetyOverride* safety_override = nullptr
    );

private:
    ControllerOutput standby_zero_output(
        float meas_l,
        float meas_r,
        float body_v_meas,
        float yaw_meas,
        DriveMode active_mode
    );

    ControllerOutput emergency_cutoff(
        float meas_l,
        float meas_r,
        float body_v_meas,
        float yaw_meas
    );

    System2Config cfg_;
    WheelTachometer left_tach_;
    WheelTachometer right_tach_;
    BodyMotionProfiler profiler_;
    SingleWheelPidLoop left_pid_;
    SingleWheelPidLoop right_pid_;

    float cc_heading_err_int_ = 0.0f;
    float prev_profiled_curvature_ = 0.0f;

    bool  in_coast_state_ = false;
    float locked_curvature_ = 0.0f;
    float filtered_meas_curvature_ = 0.0f;
    float coast_direction_ = 1.0f;
    bool  coast_stopped_ = false;

    float prev_pwm_left_ = 0.0f;
    float prev_pwm_right_ = 0.0f;

    bool  has_last_cmd_time_ = false;
    float last_cmd_time_s_ = 0.0f;
    float left_stall_timer_s_ = 0.0f;
    float right_stall_timer_s_ = 0.0f;
    FaultState fault_ = FaultState::OK;

    bool  auto_hold_engaged_ = false;
    float hill_preload_timer_s_ = 0.0f;
};

} // namespace kin

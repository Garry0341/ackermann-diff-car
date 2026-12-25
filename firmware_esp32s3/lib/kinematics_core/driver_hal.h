/**
 * @file driver_hal.h
 * @brief 统一电机驱动硬件抽象层（支持 ZS-X11H / ZS-X11F / H桥 / FOC 一键切换 + 过零互锁 + 仪表盘遥测）
 */

#pragma once

#include "kinematics_types.h"

namespace kin {

enum class InterlockState : uint8_t {
    RUN = 0,
    DECEL_BRAKE = 1,
    BRAKE_BEFORE_REVERSE = 2,
    REVERSE_DEADTIME = 3,
    STOPPED = 4
};

struct MotorDriverProfile {
    const char* name = "ZS-X11H";
    bool  has_hall_commutation = true;
    bool  dir_active_low = true;
    bool  brake_active_low = false;          // ZS-X11H 高有效(false)，ZS-X11F 低有效(true)
    bool  brake_is_proportional = true;      // ZS-X11H 支持 0~1 线性刹车
    bool  stop_active_low = true;
    bool  require_zero_speed_reversal = true;
    float safe_reverse_omega_rad_s = 0.45f;
    float reverse_deadtime_s = 0.05f;
    float hill_recovery_max_rollback_rad_s = 12.0f; // 有霍尔低速倒溜直接正向顶坡门限
    float min_kickstart_duty = 0.02f;
    uint32_t pwm_freq_hz = 12000;
    bool  invert_wheel_mount = false;

    static MotorDriverProfile zs_x11h_hall(bool invert_wheel_mount = false);
    static MotorDriverProfile zs_x11f_sensorless(bool invert_wheel_mount = false);
    static MotorDriverProfile generic_hbridge(bool invert_wheel_mount = false);
    static MotorDriverProfile foc_bridge(bool invert_wheel_mount = false);
};

struct DriverPinCommand {
    float pwm_duty = 0.0f;
    uint16_t pwm_ccr = 0;
    bool  dir_gpio_high = true;
    bool  brake_gpio_high = false;
    float brake_duty = 0.0f;
    bool  stop_gpio_high = true;
    int8_t active_dir_sign = 1;
    InterlockState interlock_state = InterlockState::RUN;
};

class UniversalMotorDriverHAL {
public:
    UniversalMotorDriverHAL(const MotorDriverProfile& profile, uint16_t timer_period_arr = 1023);

    void set_profile(const MotorDriverProfile& profile) { profile_ = profile; }
    const MotorDriverProfile& profile() const { return profile_; }
    void reset();

    DriverPinCommand update(
        float normalized_pwm,
        float meas_omega_rad_s,
        float dt,
        bool has_ref_omega = false,
        float ref_omega_rad_s = 0.0f,
        bool estop = false,
        float force_brake_strength = 0.0f
    );

private:
    bool encode_dir_gpio(int8_t logic_dir) const;
    static bool encode_active_gpio(bool active, bool active_low);

    MotorDriverProfile profile_;
    uint16_t timer_period_arr_ = 1023;
    int8_t active_dir_ = 1;
    int8_t pending_dir_ = 1;
    InterlockState state_ = InterlockState::RUN;
    float deadtime_s_ = 0.0f;
};

struct SpeedometerReading {
    float speed_m_s = 0.0f;
    float speed_km_h = 0.0f;
    float left_rpm = 0.0f;
    float right_rpm = 0.0f;
    float yaw_rate_deg_s = 0.0f;
    float turning_radius_m = std::numeric_limits<float>::infinity();
    float trip_odometer_m = 0.0f;
    float lateral_g = 0.0f;
    float rollover_risk_pct = 0.0f;
};

class SpeedometerDisplay {
public:
    SpeedometerDisplay(
        float wheel_radius_m = 0.10f,
        float track_width_m = 0.42f,
        float cg_height_m = 0.22f,
        float display_lpf_hz = 5.0f
    );

    void configure(float wheel_radius_m, float track_width_m, float cg_height_m);
    void reset_trip();
    SpeedometerReading update(float meas_left_rad_s, float meas_right_rad_s, float dt);

private:
    float wheel_radius_m_ = 0.10f;
    float track_width_m_ = 0.42f;
    float cg_height_m_ = 0.22f;
    float display_lpf_hz_ = 5.0f;
    float trip_odometer_m_ = 0.0f;
    float smooth_v_m_s_ = 0.0f;
};

} // namespace kin

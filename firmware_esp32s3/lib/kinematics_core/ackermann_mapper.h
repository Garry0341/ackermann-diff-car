/**
 * @file ackermann_mapper.h
 * @brief 系统 1 核心映射器：方向盘转角 -> 模拟阿克曼转向 / 原地转向 -> 双轮目标转速
 */

#pragma once

#include "kinematics_types.h"
#include "steering_feel.h"
#include "dynamics_guard.h"

namespace kin {

enum class SpeedRegime : uint8_t {
    SPEED_LOW = 0,
    SPEED_MID = 1,
    SPEED_HIGH = 2
};

struct DriverInput {
    float steering_wheel_deg = 0.0f;         // 方向盘转角（度，左正右负）
    bool  has_throttle = false;
    float throttle = 0.0f;                   // 归一化油门 [-1.0, 1.0]
    bool  has_target_speed = false;
    float target_speed_m_s = 0.0f;           // 直接指定期望车速 (m/s)
    bool  use_direct_front_wheel = false;
    float direct_front_wheel_deg = 0.0f;     // 直接指定等效前轮角（度，左正右负）
    bool  throttle_active = true;            // false = 松开电门（通知系统2怠速/滑行保轨）
    bool  brake_active = false;              // true  = 主动刹车
    bool  estop = false;                     // true  = 急停
    bool  pivot_mode = false;                // true  = 原地转向（坦克掉头，左右轮反向等速）
    float pivot_command = 0.0f;              // 原地转向归一化指令 [-1.0, 1.0]（左正右负）
};

struct AckermannOutput {
    float left_rad_s = 0.0f;
    float right_rad_s = 0.0f;
    float left_rpm = 0.0f;
    float right_rpm = 0.0f;
    float target_body_v_m_s = 0.0f;
    float target_yaw_rate_rad_s = 0.0f;
    float effective_front_angle_deg = 0.0f;
    float effective_wheelbase_m = 0.55f;
    float curvature_1_m = 0.0f;
    float turning_radius_m = std::numeric_limits<float>::infinity();
    SpeedRegime speed_regime = SpeedRegime::SPEED_LOW;
    SteeringFeelState feel;
    SafetyGuardResult safety;
    DriveMode recommended_mode = DriveMode::DRIVE;
};

class AckermannDiffMapper {
public:
    explicit AckermannDiffMapper(const System1Config& config = System1Config::for_hoverboard_8inch());

    void set_config(const System1Config& config);
    const System1Config& config() const { return cfg_; }
    void reset();

    AckermannOutput compute(
        const DriverInput& driver,
        float current_speed_m_s,
        float dt = 0.01f
    );

private:
    SpeedRegime classify_speed_regime(float v_abs) const;

    System1Config cfg_;
    SteeringFeelShaper feel_shaper_;
    HighSpeedDynamicsGuard safety_guard_;
};

} // namespace kin

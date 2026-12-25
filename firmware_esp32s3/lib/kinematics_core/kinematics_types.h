/**
 * @file kinematics_types.h
 * @brief 纯 C++ 核心算法库公共数学工具、枚举与配置结构体（零 Arduino 依赖）
 *
 * 与已验证的 Python 参考实现 1:1 字段对齐，支持在 PC 宿主直接编译单测，
 * 也支持在 ESP32-S3 Core 1 上以 100Hz 零堆分配实时运行。
 */

#pragma once

#include <cmath>
#include <cstdint>
#include <limits>

namespace kin {

// ============================================================================
// 通用轻量数学工具（避免平台差异与隐式类型转换）
// ============================================================================
constexpr float kPi = 3.14159265358979323846f;
constexpr float kGravity = 9.81f;

inline float clampf(float x, float lo, float hi) {
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

inline float deg2rad(float deg) {
    return deg * (kPi / 180.0f);
}

inline float rad2deg(float rad) {
    return rad * (180.0f / kPi);
}

inline float rad_s_to_rpm(float rad_s) {
    return rad_s * (60.0f / (2.0f * kPi));
}

inline float rpm_to_rad_s(float rpm) {
    return rpm * ((2.0f * kPi) / 60.0f);
}

inline float copysign_nonzero(float mag, float sign_src) {
    return (sign_src < 0.0f) ? -std::fabs(mag) : std::fabs(mag);
}

// ============================================================================
// 系统 1 配置：虚拟阿克曼几何 + 手感 + 高中低速自然偏移 + SSF 防翻车卫士
// ============================================================================
struct System1Config {
    // 1. 底盘与虚拟阿克曼几何参数
    float wheelbase_m = 0.55f;               // 虚拟轴距 L (m)
    float track_width_m = 0.42f;             // 左右轮距 W (m)
    float wheel_radius_m = 0.10f;            // 驱动轮半径 R (m)，8寸 200x50 平衡车轮 = 0.10m
    float cg_height_m = 0.22f;               // 重心离地高度 h (m)
    float friction_mu = 0.72f;               // 轮胎-地面附着系数 mu

    // 2. 方向盘与等效前轮转角标定
    float max_steering_wheel_deg = 180.0f;   // 方向盘单侧最大打角（±180°）
    float max_front_wheel_deg = 36.0f;       // 最大等效前轮转角 delta_max（度）
    float max_vehicle_speed_m_s = 3.2f;      // 前进满油门最高车速 (m/s)
    float max_reverse_speed_m_s = 1.0f;      // 倒车最高车速 (m/s)
    float max_wheel_rad_s = 35.0f;           // 单轮转速物理上限 (rad/s)

    // 3. 转向手感塑形（Steering Feel）
    float steering_deadband_deg = 2.5f;      // 中心死区（度）
    float steering_expo = 0.35f;             // RC Expo 非线性手感 [0, 1]
    float steering_rate_limit_deg_s = 260.0f;// 等效前轮角最大变化率 (deg/s)
    float steering_lpf_cutoff_hz = 8.0f;     // 转向阻尼低通截止频率 (Hz)

    // 4. 高中低速差异化偏移与自然不足转向
    float low_speed_threshold_m_s = 0.8f;
    float high_speed_threshold_m_s = 2.4f;
    float low_speed_steering_gain = 1.15f;
    float mid_speed_steering_gain = 1.00f;
    float high_speed_steering_gain = 0.62f;
    float understeer_gradient_k = 0.065f;    // 2-DOF 不足转向梯度 K_us (s^2/m^2)
    float low_speed_wheelbase_shrink = 0.12f;// 低速满舵虚拟轴距微缩比例
    bool  enable_reverse_ackermann_sign = true;

    // 5. 高速防侧翻 & 防侧滑动力学安全卫士
    bool  enable_high_speed_safety_guard = true;
    float rollover_safety_factor = 0.65f;    // LTR <= 0.65
    float slip_safety_factor = 0.72f;
    float comfort_max_lat_accel_m_s2 = 4.2f;
    bool  enable_corner_speed_assist = true;
    float corner_speed_assist_gain = 0.65f;

    // 6. 原地转向（Zero-Radius Pivot / 坦克掉头）参数
    float max_pivot_yaw_rate_rad_s = 1.35f;  // 柔和原地自转角速度上限（约 77°/s，防止桌板水杯洒水）

    // 与 Python System1Config() 默认值一致（供对齐单测使用）
    static System1Config default_compact() {
        System1Config c;
        c.wheelbase_m = 0.45f;
        c.track_width_m = 0.30f;
        c.wheel_radius_m = 0.065f;
        c.cg_height_m = 0.16f;
        c.friction_mu = 0.75f;
        c.max_steering_wheel_deg = 180.0f;
        c.max_front_wheel_deg = 38.0f;
        c.max_vehicle_speed_m_s = 2.4f;
        c.max_reverse_speed_m_s = 1.0f;
        c.max_wheel_rad_s = 38.0f;
        c.low_speed_threshold_m_s = 0.6f;
        c.high_speed_threshold_m_s = 1.8f;
        c.understeer_gradient_k = 0.085f;
        c.rollover_safety_factor = 0.65f;
        c.slip_safety_factor = 0.75f;
        c.comfort_max_lat_accel_m_s2 = 4.5f;
        return c;
    }

    // 与 Python System1Config.for_hoverboard_8inch() 对齐（实车默认）
    static System1Config for_hoverboard_8inch(
        float wheelbase_m = 0.55f,
        float track_width_m = 0.42f,
        float cg_height_m = 0.22f
    ) {
        System1Config c;
        c.wheelbase_m = wheelbase_m;
        c.track_width_m = track_width_m;
        c.wheel_radius_m = 0.10f;
        c.cg_height_m = cg_height_m;
        c.friction_mu = 0.72f;
        c.max_steering_wheel_deg = 180.0f;
        c.max_front_wheel_deg = 36.0f;
        c.max_vehicle_speed_m_s = 3.2f;
        c.max_reverse_speed_m_s = 1.2f;
        c.max_wheel_rad_s = 35.0f;
        c.low_speed_threshold_m_s = 0.8f;
        c.high_speed_threshold_m_s = 2.4f;
        c.understeer_gradient_k = 0.065f;
        c.rollover_safety_factor = 0.65f;
        c.slip_safety_factor = 0.72f;
        c.comfort_max_lat_accel_m_s2 = 4.2f;
        return c;
    }
};

// ============================================================================
// 系统 2 枚举与配置：速度闭环 + 交叉耦合 + 松电门怠速保轨 + HSA 坡道驻车
// ============================================================================
enum class DriveMode : uint8_t {
    DRIVE = 0,         // 正常给油驱动
    COAST_IDLE = 1,    // 松电门怠速/滑行保轨
    ACTIVE_BRAKE = 2,  // 主动匀减速保轨刹停
    ESTOP = 3          // 紧急停机
};

enum class IdleCoastMode : uint8_t {
    IDLE_CREEP = 0,    // 类似自动挡怠速爬行（沿锁定曲率匀速滑行）
    COAST_TO_STOP = 1  // 柔和滑行至停稳并自动驻车
};

enum class FaultState : uint8_t {
    OK = 0,
    CMD_TIMEOUT = 1,
    LEFT_STALL_OR_TACH_FAULT = 2,
    RIGHT_STALL_OR_TACH_FAULT = 3,
    ESTOP_ACTIVE = 4
};

enum class SafetyOverrideLevel : uint8_t {
    NONE = 0,          // 无干预
    SPEED_CAP = 1,     // 前方渐进限速（保曲率降速）
    SOFT_STOP = 2,     // 避障平滑刹停
    HARD_AEB = 3       // 倒车/紧急主动制动（立刻切断油门并拉满 BRAKE）
};

struct SafetyOverride {
    SafetyOverrideLevel level = SafetyOverrideLevel::NONE;
    bool  has_max_speed = false;
    float max_speed_m_s = 0.0f;
    const char* reason = "";
};

struct System2Config {
    // 1. 机械几何
    float wheel_radius_m = 0.10f;
    float track_width_m = 0.42f;

    // 2. 电机与 PWM 物理边界
    float max_wheel_rad_s = 35.0f;
    float max_pwm = 1.0f;
    float pwm_deadzone = 0.045f;
    float pwm_slew_rate_per_s = 12.0f;

    // 3. 前馈与单轮抗饱和 PID
    float ff_kv = 0.024f;
    float ff_ka = 0.0024f;
    float ff_ks = 0.048f;
    float kp = 0.055f;
    float ki = 0.36f;
    float kd = 0.0008f;
    float integrator_limit = 0.65f;
    float anti_windup_kb = 3.5f;

    // 4. Koren-Borenstein 广义交叉耦合同步控制
    bool  enable_cross_coupling = true;
    float cc_kp = 0.32f;
    float cc_ki = 1.35f;
    float cc_integrator_limit = 0.45f;
    float cc_heading_decay_rate = 0.0f;

    // 5. 车身空间匀加速/S曲线规划
    float max_linear_accel_m_s2 = 1.2f;
    float max_linear_decel_m_s2 = 2.2f;
    float max_linear_jerk_m_s3 = 5.0f;
    float max_yaw_accel_rad_s2 = 5.5f;
    float max_curvature_rate_1_ms = 4.0f;

    // 6. 松电门怠速/滑行保轨策略
    IdleCoastMode idle_coast_mode = IdleCoastMode::IDLE_CREEP;
    float coast_decel_m_s2 = 0.35f;
    float idle_target_speed_m_s = 0.35f;
    float coast_stop_threshold_m_s = 0.04f;
    bool  coast_preserve_curvature = true;
    bool  coast_allow_steer_update = false;
    bool  zero_cmd_triggers_coast = false;

    // 7. 转速计滤波与硬件容错保护
    float encoder_ticks_per_rev = 60.0f;   // 2线 Ha+Hb PCNT: 4 * 15极对 = 60 步/圈
    float tach_lpf_cutoff_hz = 8.0f;
    float tach_max_slew_rad_s2 = 250.0f;
    float cmd_timeout_s = 0.35f;
    float stall_pwm_threshold = 0.45f;
    float stall_speed_threshold_rad_s = 0.25f;
    float stall_detect_time_s = 0.60f;
    bool  enable_stall_protection = true;
    bool  enable_pwm_desaturation = true;

    // 8. 轮毂电机参数
    int   motor_pole_pairs = 15;
    float hall_steps_per_rev = 60.0f;
    float sc_pulses_per_rev = 15.0f;

    // 9. 坡道自动驻车与防倒溜起步（HSA / Auto-Hold）
    bool  enable_hill_auto_hold = true;
    float hill_hold_speed_threshold_rad_s = 0.20f;
    float hill_start_preload_pwm = 0.16f;
    float hill_start_preload_time_s = 0.08f;

    // 与 Python System2Config.for_esp32s3_zs_x11h_2wire() 完全对齐（实车默认）
    static System2Config for_esp32s3_zs_x11h_2wire(
        float track_width_m = 0.42f,
        float wheel_radius_m = 0.10f
    ) {
        System2Config c;
        c.track_width_m = track_width_m;
        c.wheel_radius_m = wheel_radius_m;
        return c;
    }

    // 与 Python System2Config() 默认紧凑型参数一致（供对齐单测使用）
    static System2Config default_compact() {
        System2Config c;
        c.wheel_radius_m = 0.065f;
        c.track_width_m = 0.30f;
        c.max_wheel_rad_s = 38.0f;
        c.pwm_deadzone = 0.06f;
        c.ff_kv = 0.024f;
        c.ff_ka = 0.0022f;
        c.ff_ks = 0.052f;
        c.kp = 0.068f;
        c.ki = 0.30f;
        c.kd = 0.0012f;
        c.integrator_limit = 0.50f;
        c.cc_kp = 0.72f;
        c.cc_ki = 3.20f;
        c.cc_integrator_limit = 0.40f;
        c.max_linear_accel_m_s2 = 1.2f;
        c.max_linear_decel_m_s2 = 2.0f;
        c.max_linear_jerk_m_s3 = 6.0f;
        c.idle_target_speed_m_s = 0.35f;
        c.coast_stop_threshold_m_s = 0.03f;
        c.encoder_ticks_per_rev = 600.0f;
        c.tach_lpf_cutoff_hz = 18.0f;
        return c;
    }
};

} // namespace kin

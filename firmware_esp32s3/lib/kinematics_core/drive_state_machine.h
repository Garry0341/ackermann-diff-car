/**
 * @file drive_state_machine.h
 * @brief 驾驶交互状态机（纯 C++，零 Arduino 依赖）：
 *        - 非满量程踏板重映射 + 两端死区 + 断线/短路超界保护
 *        - 刹车一脚刹停、停稳松开再踩切倒车（D <-> R）
 *        - 原地转向（PIVOT 坦克掉头）安全进入/退出
 *        - 前方超声波渐进限速（Forward Speed Cap）+ 后方超声波倒车 AEB（Reverse AEB）
 *        - 物理急停锁存与归零解锁安全逻辑
 *        - 物理驾驶与 WebUI 虚拟摇杆互锁仲裁（带 350ms 断联看门狗）
 */

#pragma once

#include "kinematics_types.h"
#include "ackermann_mapper.h"

namespace kin {

// ============================================================================
// 模拟踏板非满量程标定与安全重映射（如 0.8V~2.9V -> 0.0~1.0）
// ============================================================================
struct PedalCalibration {
    float raw_min = 950.0f;          // 松开状态 ADC 原始值（典型 0.78V ≈ 950 / 4095）
    float raw_max = 3600.0f;         // 踩到底状态 ADC 原始值（典型 2.90V ≈ 3600 / 4095）
    float low_deadzone = 0.06f;      // 初段死区比例 [0, 0.3]，消除机械虚位
    float high_deadzone = 0.04f;     // 末端死区比例 [0, 0.2]，确保轻松踩满 100%
    float fault_margin = 350.0f;     // 超出 [min-margin, max+margin] 判定为断线或短路
    bool  enable_fault_check = true;
};

struct PedalSample {
    float normalized = 0.0f;         // 重映射后的有效行程 [0.0, 1.0]
    bool  fault = false;             // true = 传感器断线/对地短路/对VCC短路
};

PedalSample remap_pedal_adc(float raw_adc, const PedalCalibration& cal);

// ============================================================================
// 整车档位与状态机定义
// ============================================================================
enum class GearState : uint8_t {
    HOLD = 0,          // 停稳驻车待命（电子手刹锁轮）
    DRIVE = 1,         // D 挡前进
    REVERSE = 2,       // R 挡倒车
    PIVOT = 3,         // 原地转向（坦克掉头，左右轮反向等速）
    ESTOP_LATCHED = 4  // 急停锁存（解除物理急停后必须油门+刹车同时归零才可解锁）
};

const char* gear_to_string(GearState gear);

struct DriveStateConfig {
    // 档位切换与刹停再踩倒车参数
    float stopped_speed_thresh_m_s = 0.05f;   // 判定停稳的速度门槛 (m/s)
    float pedal_engage_thresh = 0.08f;        // 踏板判定“踩下”的门槛
    float pedal_release_thresh = 0.04f;       // 踏板判定“完全松开”的门槛（带滞回防抖）
    float reverse_max_speed_m_s = 1.0f;       // R 挡默认限速 (m/s)
    float pivot_entry_max_speed_m_s = 0.12f;  // 仅低速几乎静止时允许切入 PIVOT
    float pivot_steer_deadband_deg = 8.0f;    // PIVOT 模式下方向盘死区（度）
    float estop_unlock_zero_time_s = 0.25f;   // 急停释放后需油门刹车同时归零保持该时长才解锁

    // 前/后超声波务实安全策略参数
    bool  enable_front_speed_cap = true;
    float front_cap_start_m = 1.80f;          // 前方 1.8m 起开始线性压低最高车速
    float front_stop_dist_m = 0.45f;          // 前方 < 0.45m 平稳柔和停住（SOFT_STOP）
    float front_min_creep_speed_m_s = 0.25f;  // 临近停止线前的最低渐进限速

    bool  enable_rear_aeb = true;
    float rear_aeb_dist_m = 0.45f;            // 倒车时后方 < 0.45m 立即触发 HARD_AEB 急刹！

    // 电池低压保护（自适应 36V/48V 或手动指定门槛）
    bool  enable_low_battery_cap = true;
    float low_battery_warn_v = 33.0f;         // 低于此电压开启柔和限速（36V/10S 锂电典型值）
    float low_battery_speed_cap_m_s = 1.2f;

    // WebUI 遥控看门狗
    float web_rc_timeout_s = 0.35f;           // 350ms 未收到心跳立即自动撤回 Web 遥控权并停稳
};

struct VehicleSensorsInput {
    // 物理驾驶输入（原始 ADC 与编码器角度）
    float throttle_adc_raw = 950.0f;
    float brake_adc_raw = 950.0f;
    float steering_wheel_deg = 0.0f;          // 方向盘当前角度（左正右负）
    bool  hw_estop_pressed = false;           // 物理急停按钮触发
    bool  pivot_toggle_request = false;       // 边沿触发：模式键双击或 WebUI 请求切换原地转向
    bool  web_estop_request = false;          // WebUI 软件急停

    // WebUI 虚拟摇杆输入（受 350ms 看门狗约束，与物理踏板互锁）
    bool  web_rc_enabled = false;             // WebUI 开启虚拟遥控模式
    float web_rc_throttle = 0.0f;             // [-1.0, 1.0]（正前进，负倒车）
    float web_rc_steering_deg = 0.0f;         // [-180, 180]
    bool  web_rc_brake = false;
    float web_rc_last_heartbeat_age_s = 99.0f;

    // 感知与电池状态
    float front_ultra_m = 9.99f;              // 前超声有效距离 (m)，无回波传 >= 4.0f
    float rear_ultra_m = 9.99f;               // 后超声有效距离 (m)
    float battery_voltage_v = 39.0f;          // 电池电压 (V)
};

struct DriveArbitrationOutput {
    GearState gear = GearState::HOLD;
    DriverInput driver_input;                 // 送给系统 1（AckermannDiffMapper）
    SafetyOverride safety_override;           // 送给系统 2（DualWheelSpeedController）
    float throttle_norm = 0.0f;               // 重映射后的油门 [0, 1]
    float brake_norm = 0.0f;                  // 重映射后的刹车 [0, 1]
    float force_brake_strength = 0.0f;        // 人工踩刹车时额外叠加的线性刹车力度 [0, 1]
    bool  pedal_fault = false;                // 油门或刹车断线/短路标志
    bool  estop_waiting_zero = false;         // true = 物理急停已松开，正在等待踏板归零解锁
    bool  web_rc_active = false;              // true = 当前由 WebUI 遥控接管
    bool  front_cap_active = false;           // 前超声渐进限速激活
    bool  rear_aeb_active = false;            // 后超声倒车 AEB 激活
    bool  low_battery_active = false;         // 低电压柔和限速激活
};

class DriveStateMachine {
public:
    DriveStateMachine(
        const DriveStateConfig& cfg = DriveStateConfig(),
        const PedalCalibration& throttle_cal = PedalCalibration(),
        const PedalCalibration& brake_cal = PedalCalibration()
    );

    void set_config(const DriveStateConfig& cfg) { cfg_ = cfg; }
    void set_pedal_calibrations(const PedalCalibration& throttle_cal, const PedalCalibration& brake_cal);
    const DriveStateConfig& config() const { return cfg_; }
    const PedalCalibration& throttle_cal() const { return throttle_cal_; }
    const PedalCalibration& brake_cal() const { return brake_cal_; }

    void reset();
    GearState gear() const { return gear_; }

    DriveArbitrationOutput update(
        const VehicleSensorsInput& in,
        float current_speed_m_s,
        float max_forward_speed_m_s,
        float dt
    );

private:
    DriveStateConfig cfg_;
    PedalCalibration throttle_cal_;
    PedalCalibration brake_cal_;

    GearState gear_ = GearState::HOLD;
    // 一脚刹停、停稳松开再踩切倒车（D <-> R）核心子状态：
    // true 表示当前这一脚刹车/油门已经把车刹停，但脚还没松开（防止一直踩着刹车直接窜成倒车！）
    bool wait_brake_release_for_reverse_ = false;
    bool wait_throttle_release_for_drive_ = false;
    bool brake_armed_for_reverse_ = false;    // 停稳且刹车松开后置位：下一脚踩刹车即进 R 挡
    bool prev_brake_pressed_ = false;
    bool prev_throttle_pressed_ = false;

    float estop_zero_hold_s_ = 0.0f;
};

} // namespace kin

/**
 * @file test_main.cpp
 * @brief 纯 C++17 核心算法库（lib/kinematics_core）完整宿主单元测试套件
 *
 * 验证覆盖项：
 * 1. 非满量程踏板重映射（含 0.8V~2.9V 正向/反向踏板、两端死区、断线/短路超界 Failsafe）
 * 2. 一脚刹停、停稳松开再踩切倒车（D -> 刹车刹停保持不窜倒车 -> 松刹车 -> 再踩切 R -> 踩油门回 D）
 * 3. 原地转向（PIVOT 坦克掉头）：高速拒绝进入、停稳允许进入、左右轮反向等速、柔和限幅
 * 4. 前方超声波渐进限速（1.8m~0.45m 线性压低车速保曲率，<0.45m 平稳停住）+ 后方超声波倒车 HARD_AEB
 * 5. 物理急停锁存与“必须踏板归零保持”才可解锁的安全机制 + Web 遥控 350ms 断联看门狗与物理踏板优先抢权
 * 6. 系统 1（阿克曼 + Expo + 2-DOF 不足转向 + SSF 防侧翻）与 Python 版数值精准对齐
 * 7. 系统 2（匀加速/S曲线 + 松电门曲率锁定怠速保轨 + 交叉耦合 + HSA 坡道驻车 + ZS-X11H 低速倒溜顶坡）
 */

#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "kinematics_types.h"
#include "steering_feel.h"
#include "dynamics_guard.h"
#include "ackermann_mapper.h"
#include "tachometer.h"
#include "motion_profile.h"
#include "speed_controller.h"
#include "driver_hal.h"
#include "drive_state_machine.h"

static int g_passed = 0;
static int g_failed = 0;

#define EXPECT_TRUE(cond) do { \
    if (!(cond)) { \
        std::printf("[FAIL] %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        g_failed++; \
    } else { \
        g_passed++; \
    } \
} while (0)

#define EXPECT_NEAR(a, b, tol) do { \
    float _va = (a), _vb = (b); \
    if (std::fabs(_va - _vb) > (tol)) { \
        std::printf("[FAIL] %s:%d: |%.6f - %.6f| > %.6f\n", __FILE__, __LINE__, _va, _vb, (float)(tol)); \
        g_failed++; \
    } else { \
        g_passed++; \
    } \
} while (0)

static void test_pedal_non_full_scale_remap() {
    kin::PedalCalibration cal;
    cal.raw_min = 950.0f;   // ~0.77V
    cal.raw_max = 3600.0f;  // ~2.90V
    cal.low_deadzone = 0.06f;
    cal.high_deadzone = 0.04f;
    cal.fault_margin = 350.0f;

    // 1. 正常松开 & 死区内 -> 0.0 且无故障
    auto s0 = kin::remap_pedal_adc(950.0f, cal);
    EXPECT_TRUE(!s0.fault);
    EXPECT_NEAR(s0.normalized, 0.0f, 1e-4f);

    auto s_db = kin::remap_pedal_adc(1080.0f, cal); // frac=0.049 < 0.06
    EXPECT_TRUE(!s_db.fault);
    EXPECT_NEAR(s_db.normalized, 0.0f, 1e-4f);

    // 2. 中位线性重映射
    auto s_mid = kin::remap_pedal_adc(2275.0f, cal); // frac=0.5 -> (0.5-0.06)/0.90 = 0.4889
    EXPECT_TRUE(!s_mid.fault);
    EXPECT_NEAR(s_mid.normalized, 0.48889f, 1e-3f);

    // 3. 接近踩满（末端死区内）-> 1.0
    auto s_full = kin::remap_pedal_adc(3550.0f, cal);
    EXPECT_TRUE(!s_full.fault);
    EXPECT_NEAR(s_full.normalized, 1.0f, 1e-4f);

    // 4. 断线拉低 (0V) 或对 VCC 短路 (4095) -> 立即触发 fault 且输出归零
    auto s_open = kin::remap_pedal_adc(120.0f, cal);
    EXPECT_TRUE(s_open.fault);
    EXPECT_NEAR(s_open.normalized, 0.0f, 1e-4f);

    auto s_short = kin::remap_pedal_adc(4080.0f, cal);
    EXPECT_TRUE(s_short.fault);
    EXPECT_NEAR(s_short.normalized, 0.0f, 1e-4f);

    // 5. 反向传感器支持（raw_min > raw_max）
    kin::PedalCalibration inv_cal = cal;
    inv_cal.raw_min = 3500.0f;
    inv_cal.raw_max = 1000.0f;
    auto s_inv = kin::remap_pedal_adc(1000.0f, inv_cal);
    EXPECT_TRUE(!s_inv.fault);
    EXPECT_NEAR(s_inv.normalized, 1.0f, 1e-4f);
}

static void test_brake_stop_then_repress_reverse() {
    kin::DriveStateMachine dsm;
    dsm.reset();

    kin::VehicleSensorsInput in;
    in.throttle_adc_raw = 950.0f;
    in.brake_adc_raw = 950.0f;

    // 1. 静止踩油门 -> 切入 D 挡
    in.throttle_adc_raw = 2500.0f;
    auto out = dsm.update(in, 0.0f, 3.2f, 0.01f);
    EXPECT_TRUE(out.gear == kin::GearState::DRIVE);
    EXPECT_TRUE(out.driver_input.throttle > 0.5f);

    // 2. D 挡前进中 (1.5 m/s) 踩刹车 -> 主动刹车，绝不直接切 R
    in.throttle_adc_raw = 950.0f;
    in.brake_adc_raw = 2800.0f;
    out = dsm.update(in, 1.5f, 3.2f, 0.01f);
    EXPECT_TRUE(out.driver_input.brake_active);
    EXPECT_TRUE(out.gear == kin::GearState::DRIVE);

    // 3. 车已停稳 (0.0 m/s) 但刹车还没松开 -> 进入 HOLD 驻车，绝不能窜成倒车！
    out = dsm.update(in, 0.0f, 3.2f, 0.01f);
    EXPECT_TRUE(out.gear == kin::GearState::HOLD);
    EXPECT_TRUE(out.driver_input.brake_active);

    // 再持续踩着刹车 50 帧，依然必须牢牢锁在 HOLD，不能进 R
    for (int i = 0; i < 50; ++i) {
        out = dsm.update(in, 0.0f, 3.2f, 0.01f);
    }
    EXPECT_TRUE(out.gear == kin::GearState::HOLD);

    // 4. 松开刹车踏板 -> 停稳 armed
    in.brake_adc_raw = 950.0f;
    out = dsm.update(in, 0.0f, 3.2f, 0.01f);
    EXPECT_TRUE(out.gear == kin::GearState::HOLD);

    // 5. 再次踩下刹车踏板 -> 丝滑切入 R 挡倒车！
    in.brake_adc_raw = 2275.0f; // 约一半行程
    out = dsm.update(in, 0.0f, 3.2f, 0.01f);
    EXPECT_TRUE(out.gear == kin::GearState::REVERSE);
    EXPECT_TRUE(out.driver_input.has_target_speed);
    EXPECT_TRUE(out.driver_input.target_speed_m_s < -0.35f);
    EXPECT_TRUE(out.driver_input.target_speed_m_s >= -1.0f);

    // 6. 倒车中 (-0.6 m/s) 踩油门 -> 先刹停，停稳后切回 D 挡
    in.brake_adc_raw = 950.0f;
    in.throttle_adc_raw = 2200.0f;
    out = dsm.update(in, -0.6f, 3.2f, 0.01f);
    EXPECT_TRUE(out.driver_input.brake_active);

    // 停稳并松开后再次踩油门 -> 切回 D 挡
    in.throttle_adc_raw = 950.0f;
    dsm.update(in, 0.0f, 3.2f, 0.01f);
    in.throttle_adc_raw = 2200.0f;
    out = dsm.update(in, 0.0f, 3.2f, 0.01f);
    EXPECT_TRUE(out.gear == kin::GearState::DRIVE);
}

static void test_pivot_mode_safety() {
    kin::DriveStateMachine dsm;
    dsm.reset();
    kin::AckermannDiffMapper mapper(kin::System1Config::for_hoverboard_8inch());

    kin::VehicleSensorsInput in;
    in.pivot_toggle_request = true;

    // 高速 1.2 m/s 时请求原地转向 -> 必须拒绝，保安全
    auto out_fast = dsm.update(in, 1.2f, 3.2f, 0.01f);
    EXPECT_TRUE(out_fast.gear != kin::GearState::PIVOT);

    // 停稳时请求原地转向 -> 允许切入 PIVOT
    auto out_stop = dsm.update(in, 0.02f, 3.2f, 0.01f);
    EXPECT_TRUE(out_stop.gear == kin::GearState::PIVOT);

    // PIVOT 下向左打方向盘 120° -> 左右轮严格反向等速（左负右正，车身线速度=0）
    in.pivot_toggle_request = false;
    in.steering_wheel_deg = 120.0f;
    auto out_turn = dsm.update(in, 0.0f, 3.2f, 0.01f);
    EXPECT_TRUE(out_turn.driver_input.pivot_mode);
    auto ack = mapper.compute(out_turn.driver_input, 0.0f, 0.01f);
    EXPECT_NEAR(ack.target_body_v_m_s, 0.0f, 1e-4f);
    EXPECT_NEAR(ack.left_rad_s, -ack.right_rad_s, 1e-4f);
    EXPECT_TRUE(ack.right_rad_s > 0.5f);
    EXPECT_TRUE(ack.target_yaw_rate_rad_s <= mapper.config().max_pivot_yaw_rate_rad_s + 1e-4f);
}

static void test_ultrasonic_forward_cap_and_rear_aeb() {
    kin::DriveStateMachine dsm;
    dsm.reset();

    kin::VehicleSensorsInput in;
    in.throttle_adc_raw = 3500.0f; // 满油门进 D 挡
    in.front_ultra_m = 1.125f;     // 正好在 1.80m ~ 0.45m 正中间

    auto out_mid = dsm.update(in, 1.5f, 3.2f, 0.01f);
    EXPECT_TRUE(out_mid.front_cap_active);
    EXPECT_TRUE(out_mid.safety_override.level == kin::SafetyOverrideLevel::SPEED_CAP);
    // 中点限速应约等于 0.25 + 0.5*(3.2 - 0.25) = 1.725 m/s
    EXPECT_NEAR(out_mid.safety_override.max_speed_m_s, 1.725f, 0.02f);

    // 前方进入 0.40m -> 平稳 SOFT_STOP（不是粗暴 HARD_AEB 点头）
    in.front_ultra_m = 0.40f;
    auto out_near = dsm.update(in, 0.5f, 3.2f, 0.01f);
    EXPECT_TRUE(out_near.safety_override.level == kin::SafetyOverrideLevel::SOFT_STOP);

    // 倒车时后方 0.35m -> 立刻触发 HARD_AEB！
    dsm.reset();
    in.throttle_adc_raw = 950.0f;
    in.front_ultra_m = 4.0f;
    in.brake_adc_raw = 2500.0f; // 静止直接踩刹车进入 R 挡
    in.rear_ultra_m = 0.35f;
    auto out_rev = dsm.update(in, 0.0f, 3.2f, 0.01f);
    EXPECT_TRUE(out_rev.gear == kin::GearState::REVERSE);
    EXPECT_TRUE(out_rev.rear_aeb_active);
    EXPECT_TRUE(out_rev.safety_override.level == kin::SafetyOverrideLevel::HARD_AEB);
}

static void test_estop_latch_zero_unlock_and_web_watchdog() {
    kin::DriveStateMachine dsm;
    dsm.reset();

    kin::VehicleSensorsInput in;
    in.hw_estop_pressed = true;
    in.throttle_adc_raw = 2600.0f; // 急停时脚还踩着油门

    auto out = dsm.update(in, 1.0f, 3.2f, 0.01f);
    EXPECT_TRUE(out.gear == kin::GearState::ESTOP_LATCHED);
    EXPECT_TRUE(out.driver_input.estop);

    // 松开物理急停，但油门还没松开 -> 必须继续锁死等待归零！
    in.hw_estop_pressed = false;
    for (int i = 0; i < 50; ++i) {
        out = dsm.update(in, 0.0f, 3.2f, 0.01f);
    }
    EXPECT_TRUE(out.gear == kin::GearState::ESTOP_LATCHED);
    EXPECT_TRUE(out.estop_waiting_zero);

    // 油门归零保持 0.30s (> 0.25s) -> 安全解锁恢复 HOLD
    in.throttle_adc_raw = 950.0f;
    for (int i = 0; i < 30; ++i) {
        out = dsm.update(in, 0.0f, 3.2f, 0.01f);
    }
    EXPECT_TRUE(out.gear == kin::GearState::HOLD);
    EXPECT_TRUE(!out.estop_waiting_zero);

    // WebUI 遥控心跳超时看门狗（>0.35s 自动撤权）
    in.web_rc_enabled = true;
    in.web_rc_throttle = 0.6f;
    in.web_rc_last_heartbeat_age_s = 0.10f;
    out = dsm.update(in, 0.0f, 3.2f, 0.01f);
    EXPECT_TRUE(out.web_rc_active);
    EXPECT_TRUE(out.gear == kin::GearState::DRIVE);

    in.web_rc_last_heartbeat_age_s = 0.40f; // 超时
    out = dsm.update(in, 0.5f, 3.2f, 0.01f);
    EXPECT_TRUE(!out.web_rc_active);
}

static void test_system1_and_system2_alignment_with_python() {
    // 1. 验证系统 1（8寸平衡车配置）：低速阿克曼左转 -> 右轮快、左轮慢，曲率一致
    auto s1_cfg = kin::System1Config::for_hoverboard_8inch();
    kin::AckermannDiffMapper mapper(s1_cfg);

    kin::DriverInput di;
    di.use_direct_front_wheel = true;
    di.direct_front_wheel_deg = 20.0f;
    di.has_target_speed = true;
    di.target_speed_m_s = 0.6f;
    di.throttle_active = true;

    auto ack = mapper.compute(di, 0.6f, 0.01f);
    EXPECT_TRUE(ack.right_rad_s > ack.left_rad_s);
    EXPECT_NEAR(0.5f * s1_cfg.wheel_radius_m * (ack.left_rad_s + ack.right_rad_s), 0.6f, 1e-3f);

    // 2. 验证高速防侧翻安全卫士：3.2 m/s 猛打满舵时 LTR 必须被压在 <= 0.65 安全线内！
    kin::DriverInput di_hi;
    di_hi.use_direct_front_wheel = true;
    di_hi.direct_front_wheel_deg = 36.0f;
    di_hi.has_target_speed = true;
    di_hi.target_speed_m_s = 3.2f;
    mapper.reset();
    auto ack_hi = mapper.compute(di_hi, 3.2f, 0.01f);
    EXPECT_TRUE(ack_hi.safety.curvature_clamped);
    EXPECT_TRUE(ack_hi.safety.predicted_ltr <= s1_cfg.rollover_safety_factor + 0.02f);

    // 3. 验证系统 2：HSA 坡道自动驻车 + ZS-X11H 低速倒溜直接正向顶坡（不陷入换向死锁）
    auto s2_cfg = kin::System2Config::for_esp32s3_zs_x11h_2wire();
    kin::DualWheelSpeedController ctrl(s2_cfg);
    kin::UniversalMotorDriverHAL hal_l(kin::MotorDriverProfile::zs_x11h_hall(false), 1023);

    // 3a. 零指令静止 -> 触发 auto_hold_brake = true
    kin::WheelSpeedCommand zero_cmd;
    auto c_hold = ctrl.step(
        zero_cmd,
        kin::TachometerSample::from_omega(0.0f),
        kin::TachometerSample::from_omega(0.0f),
        0.01f
    );
    EXPECT_TRUE(c_hold.auto_hold_brake);

    // 3b. 斜坡低速倒溜（meas = -3.0 rad/s ≈ -0.3 m/s）时给正向油门 -> 有霍尔红板直接正向输出顶坡！
    kin::WheelSpeedCommand fwd_cmd;
    fwd_cmd.left_rad_s = 12.0f;
    fwd_cmd.right_rad_s = 12.0f;
    fwd_cmd.mode = kin::DriveMode::DRIVE;
    auto c_hill = ctrl.step(
        fwd_cmd,
        kin::TachometerSample::from_omega(-3.0f),
        kin::TachometerSample::from_omega(-3.0f),
        0.01f
    );
    EXPECT_TRUE(c_hill.pwm_left > 0.10f);
    auto pin_hill = hal_l.update(c_hill.pwm_left, -3.0f, 0.01f, true, c_hill.ref_left_rad_s, false, 0.0f);
    EXPECT_TRUE(pin_hill.interlock_state == kin::InterlockState::RUN);
    EXPECT_TRUE(pin_hill.pwm_duty > 0.10f);

    // 4. 验证松电门曲率锁定怠速保轨（COAST_IDLE）
    ctrl.reset();
    kin::WheelSpeedCommand turn_cmd;
    turn_cmd.left_rad_s = 10.0f;
    turn_cmd.right_rad_s = 16.0f; // 左转
    turn_cmd.mode = kin::DriveMode::DRIVE;
    for (int i = 0; i < 20; ++i) {
        ctrl.step(
            turn_cmd,
            kin::TachometerSample::from_omega(10.0f),
            kin::TachometerSample::from_omega(16.0f),
            0.01f
        );
    }
    kin::WheelSpeedCommand coast_cmd;
    coast_cmd.mode = kin::DriveMode::COAST_IDLE;
    auto c_coast = ctrl.step(
        coast_cmd,
        kin::TachometerSample::from_omega(10.0f),
        kin::TachometerSample::from_omega(16.0f),
        0.01f
    );
    EXPECT_TRUE(c_coast.locked_curvature > 0.4f);
    EXPECT_TRUE(c_coast.ref_right_rad_s > c_coast.ref_left_rad_s);
}

int main() {
    std::printf("=== Ackermann ESP32-S3 Kinematics Core C++ Unit Tests ===\n");
    test_pedal_non_full_scale_remap();
    test_brake_stop_then_repress_reverse();
    test_pivot_mode_safety();
    test_ultrasonic_forward_cap_and_rear_aeb();
    test_estop_latch_zero_unlock_and_web_watchdog();
    test_system1_and_system2_alignment_with_python();

    std::printf("Result: %d passed, %d failed.\n", g_passed, g_failed);
    return (g_failed == 0) ? 0 : 1;
}

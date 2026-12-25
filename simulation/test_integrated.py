"""系统1 + 系统2 + 驱动HAL 端到端全工况虚拟测试套件。

运行方式：
    python -m simulation.test_integrated
"""

import json
import math
from pathlib import Path
import sys
import unittest

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from system1_ackermann_steering import System1Config, AckermannDiffMapper, DriverInput
from system2_speed_control import (
    System2Config,
    DriveMode,
    IdleCoastMode,
    WheelSpeedCommand,
    DualWheelSpeedController,
    TachometerSample,
    MotorDriverProfile,
    UniversalMotorDriverHAL,
    ScMysteryPortCalibrator,
    SpeedometerDisplay,
)
from simulation.vehicle_plant import DiffCarPlant, VehiclePlantConfig
from simulation.svg_plotter import Series, save_line_chart_svg

REPORT_DIR = PROJECT_ROOT / "reports"
METRICS_INTEGRATED: dict[str, dict] = {}


def _mode_str_to_enum(mode_str: str) -> DriveMode:
    return DriveMode(mode_str)


class TestIntegratedSystem(unittest.TestCase):
    """系统1（模拟阿克曼）与系统2（速度闭环/怠速保轨）解耦联调验证。"""

    def test_01_configurable_wheelbase_and_direct_angle_accuracy(self) -> None:
        """测试1：动态配置不同虚拟轴距 L 与指定前轮转角 delta，验证实测转弯半径精确吻合阿克曼几何。"""
        dt = 0.01
        results = {}
        for wheelbase in (0.45, 0.75):
            s1_cfg = System1Config(
                wheelbase_m=wheelbase,
                understeer_gradient_k=0.0,       # 本项专项检验纯几何阿克曼精度
                low_speed_wheelbase_shrink=0.0,
            )
            s2_cfg = System2Config()
            mapper = AckermannDiffMapper(s1_cfg)
            ctrl = DualWheelSpeedController(s2_cfg)
            plant = DiffCarPlant(VehiclePlantConfig(), seed=1001)

            front_angle_deg = 25.0
            expected_radius = wheelbase / math.tan(math.radians(front_angle_deg))
            left_s, right_s = TachometerSample(omega_rad_s=0.0), TachometerSample(omega_rad_s=0.0)
            meas_radii = []
            cur_v = 0.0

            for i in range(400):
                t = i * dt
                s1_out = mapper.compute(
                    DriverInput(
                        target_speed_m_s=0.8,
                        direct_front_wheel_deg=front_angle_deg,
                        throttle_active=True,
                    ),
                    current_speed_m_s=cur_v,
                    dt=dt,
                )
                cmd = WheelSpeedCommand(
                    left_rad_s=s1_out.left_rad_s,
                    right_rad_s=s1_out.right_rad_s,
                    mode=_mode_str_to_enum(s1_out.recommended_mode),
                    timestamp_s=t,
                )
                s2_out = ctrl.step(cmd, left_s, right_s, dt, now_s=t)
                st, left_s, right_s = plant.step(s2_out.pwm_left, s2_out.pwm_right, dt)
                cur_v = s2_out.body_v_meas
                if i > 200 and abs(st.curvature) > 1e-4:
                    meas_radii.append(1.0 / abs(st.curvature))

            avg_r = sum(meas_radii) / len(meas_radii)
            err_pct = abs(avg_r - expected_radius) / expected_radius * 100.0
            results[f"L_{wheelbase:.2f}m"] = {
                "expected_radius_m": round(expected_radius, 4),
                "measured_radius_m": round(avg_r, 4),
                "error_pct": round(err_pct, 2),
            }
            self.assertLess(err_pct, 2.5, f"轴距 {wheelbase}m 时实测转弯半径误差应小于 2.5%")

        METRICS_INTEGRATED["test_01_ackermann_geometry"] = results

    def test_02_low_mid_high_speed_natural_offset_and_feel(self) -> None:
        """测试2：相同方向盘转角(+90°)在低/中/高速下的自然偏移、转弯半径变化与手感曲线。"""
        dt = 0.01
        s1_cfg = System1Config()
        s2_cfg = System2Config(max_wheel_rad_s=45.0)
        speed_cases = [("LOW_0.5m/s", 0.5, "#059669"), ("MID_1.3m/s", 1.3, "#2563eb"), ("HIGH_2.2m/s", 2.2, "#ea580c")]

        traj_series = []
        summary = {}

        for label, spd, color in speed_cases:
            mapper = AckermannDiffMapper(System1Config())
            ctrl = DualWheelSpeedController(s2_cfg)
            plant = DiffCarPlant(VehiclePlantConfig(motor_kv_left=48.0, motor_kv_right=45.5), seed=1002)
            left_s, right_s = TachometerSample(omega_rad_s=0.0), TachometerSample(omega_rad_s=0.0)
            xs, ys, radii, front_degs = [], [], [], []
            cur_v = 0.0

            for i in range(420):
                t = i * dt
                # 0~1.5s 先匀加速到目标巡航速度，1.5s 后统一向左打方向盘 +90°
                sw_deg = 0.0 if t < 1.5 else 90.0
                s1_out = mapper.compute(
                    DriverInput(steering_wheel_deg=sw_deg, target_speed_m_s=spd, throttle_active=True),
                    current_speed_m_s=cur_v,
                    dt=dt,
                )
                s2_out = ctrl.step(
                    WheelSpeedCommand(s1_out.left_rad_s, s1_out.right_rad_s, DriveMode.DRIVE, t),
                    left_s,
                    right_s,
                    dt,
                    now_s=t,
                )
                st, left_s, right_s = plant.step(s2_out.pwm_left, s2_out.pwm_right, dt)
                cur_v = s2_out.body_v_meas
                if t >= 1.5:
                    # 统一平移起点到 (0,0) 方便同图对比三个速域的拐弯弧线自然度
                    if not xs:
                        x0, y0 = st.x, st.y
                    xs.append(st.x - x0)
                    ys.append(st.y - y0)
                if t >= 2.5 and abs(st.curvature) > 1e-4:
                    radii.append(1.0 / abs(st.curvature))
                    front_degs.append(s1_out.effective_front_angle_deg)

            avg_r = sum(radii) / len(radii)
            avg_delta = sum(front_degs) / len(front_degs)
            summary[label] = {
                "effective_front_angle_deg": round(avg_delta, 2),
                "steady_turn_radius_m": round(avg_r, 3),
            }
            traj_series.append(Series(f"{label} (R≈{avg_r:.2f}m)", xs, ys, color, width=2.4))

        # 绘制 1) 三速域同转角自然偏移对比轨迹图
        save_line_chart_svg(
            REPORT_DIR / "int_02_multi_speed_steering_offset.svg",
            title="联调-测试2：相同方向盘转角(+90°)在低/中/高速的自然转向半径偏移",
            x_label="相对前进 X (m)",
            y_label="相对横向 Y (m)",
            series_list=traj_series,
            equal_aspect=True,
        )

        # 绘制 2) 方向盘 Expo 手感与随速增益映射曲线图
        sw_angles = [float(a) for a in range(-180, 181, 4)]
        feel_series = []
        for spd_val, lbl, col in [(0.4, "低速 0.4 m/s (灵活)", "#059669"), (1.2, "中速 1.2 m/s (忠实)", "#2563eb"), (2.2, "高速 2.2 m/s (沉稳)", "#dc2626")]:
            shaper_tmp = AckermannDiffMapper(System1Config()).feel_shaper
            y_degs = []
            for a in sw_angles:
                shaper_tmp.reset()
                y_degs.append(shaper_tmp.shape(a, spd_val, dt=0.0).target_front_wheel_deg)
            feel_series.append(Series(lbl, sw_angles, y_degs, col, width=2.3))

        save_line_chart_svg(
            REPORT_DIR / "int_02_steering_feel_curves.svg",
            title="系统1：方向盘转角 -> 等效前轮转角（死区 + Expo + 随速可变转向比）",
            x_label="方向盘转角 (°)",
            y_label="等效前轮转角 (°)",
            series_list=feel_series,
        )

        METRICS_INTEGRATED["test_02_multi_speed_offset"] = summary
        r_low = summary["LOW_0.5m/s"]["steady_turn_radius_m"]
        r_mid = summary["MID_1.3m/s"]["steady_turn_radius_m"]
        r_high = summary["HIGH_2.2m/s"]["steady_turn_radius_m"]
        self.assertLess(r_low, r_mid, "低速应比中速更灵活（转弯半径更小）")
        self.assertLess(r_mid, r_high, "高速应比中速更沉稳（自然不足转向+随速增益衰减，半径更大）")

    def test_03_high_speed_emergency_turn_rollover_prevention(self) -> None:
        """测试3：8寸200x50高重心高速(3.0 m/s)急打满舵防翻车对比（关/开动力学安全卫士）。"""
        dt = 0.01

        def run_rollover_case(enable_guard: bool):
            s1_cfg = System1Config.for_hoverboard_8inch(
                wheelbase_m=0.52,
                track_width_m=0.38,
                cg_height_m=0.24,        # 较高重心，SSF = 0.38 / 0.48 = 0.792 -> 7.77 m/s^2 即翻车！
            )
            s1_cfg.enable_high_speed_safety_guard = enable_guard
            if not enable_guard:
                # 对照组：纯几何阿克曼、无随速衰减、无不足转向偏移、无防翻车卫士
                s1_cfg.high_speed_steering_gain = 1.0
                s1_cfg.understeer_gradient_k = 0.0
            else:
                s1_cfg.high_speed_steering_gain = 0.65
            s2_cfg = System2Config.for_hoverboard_zs_x11f(track_width_m=0.38)
            s2_cfg.max_linear_accel_m_s2 = 1.8
            mapper = AckermannDiffMapper(s1_cfg)
            ctrl = DualWheelSpeedController(s2_cfg)
            plant = DiffCarPlant(
                VehiclePlantConfig(
                    wheel_radius_m=0.10,
                    track_width_m=0.38,
                    cg_height_m=0.24,
                    motor_kv_left=44.0,
                    motor_kv_right=41.5,
                ),
                seed=1003,
            )
            left_s, right_s = TachometerSample(omega_rad_s=0.0), TachometerSample(omega_rad_s=0.0)
            ts, ltrs, ays, vs = [], [], [], []
            cur_v = 0.0

            for i in range(480):  # 4.8s
                t = i * dt
                # 0~2.2s 全油门匀加速冲到 3.0 m/s；2.2s 突然猛打死方向盘 +180°！
                sw = 0.0 if t < 2.2 else 180.0
                s1_out = mapper.compute(
                    DriverInput(steering_wheel_deg=sw, target_speed_m_s=3.0, throttle_active=True),
                    current_speed_m_s=cur_v,
                    dt=dt,
                )
                s2_out = ctrl.step(
                    WheelSpeedCommand(s1_out.left_rad_s, s1_out.right_rad_s, DriveMode.DRIVE, t),
                    left_s,
                    right_s,
                    dt,
                    now_s=t,
                )
                st, left_s, right_s = plant.step(s2_out.pwm_left, s2_out.pwm_right, dt)
                cur_v = s2_out.body_v_meas
                ts.append(t)
                ltrs.append(st.load_transfer_ratio)
                ays.append(abs(st.lateral_accel))
                vs.append(st.v_linear)
            return ts, ltrs, ays, vs

        ts, ltr_no, ay_no, v_no = run_rollover_case(False)
        _, ltr_ok, ay_ok, v_ok = run_rollover_case(True)

        peak_ltr_no = max(ltr_no)
        peak_ltr_ok = max(ltr_ok)
        peak_ay_no = max(ay_no)
        peak_ay_ok = max(ay_ok)

        METRICS_INTEGRATED["test_03_rollover_guard"] = {
            "peak_ltr_without_guard": round(peak_ltr_no, 3),
            "peak_ltr_with_guard": round(peak_ltr_ok, 3),
            "rollover_occurred_without_guard": peak_ltr_no >= 1.0,
            "rollover_occurred_with_guard": peak_ltr_ok >= 1.0,
            "peak_lat_accel_without_guard_m_s2": round(peak_ay_no, 2),
            "peak_lat_accel_with_guard_m_s2": round(peak_ay_ok, 2),
            "min_corner_speed_with_assist_m_s": round(min(v_ok[220:]), 2),
        }

        save_line_chart_svg(
            REPORT_DIR / "int_03_high_speed_rollover_guard.svg",
            title="联调-测试3：高速(3.0 m/s)急打满舵侧倾载荷转移率(LTR)对比（LTR≥1.0即翻车）",
            x_label="时间 (s)",
            y_label="侧倾载荷转移率 LTR",
            series_list=[
                Series("关闭安全卫士（发生内轮离地翻车!）", ts, ltr_no, "#dc2626", dashed=True, width=2.3),
                Series("开启防翻车限幅+弯道协同降速", ts, ltr_ok, "#059669", width=2.5),
            ],
            vlines=[(2.2, "t=2.2s 猛打死方向盘", "#475569")],
            hlines=[
                (1.0, "物理翻车红线 LTR = 1.0", "#dc2626"),
                (0.65, "设计安全阈值 LTR = 0.65", "#f59e0b"),
            ],
        )

        self.assertGreaterEqual(peak_ltr_no, 1.0, "无安全卫士时高速急打满舵应达到翻车风险以验证工况有效")
        self.assertLess(peak_ltr_ok, 0.75, "开启安全卫士后 LTR 应严格控制在安全裕度内，杜绝翻车！")

    def test_04_s_curve_double_lane_change_smoothness(self) -> None:
        """测试4：S 弯连续变道综合操控流畅度与轨迹验证。"""
        dt = 0.01
        mapper = AckermannDiffMapper(System1Config())
        ctrl = DualWheelSpeedController(System2Config())
        plant = DiffCarPlant(VehiclePlantConfig(), seed=1004)
        left_s, right_s = TachometerSample(omega_rad_s=0.0), TachometerSample(omega_rad_s=0.0)
        xs, ys, yaws, ts = [], [], [], []
        cur_v = 0.0

        for i in range(650):  # 6.5s
            t = i * dt
            if t < 1.2:
                sw = 0.0
            elif t < 2.6:
                sw = 110.0 * math.sin(math.pi * (t - 1.2) / 1.4)
            elif t < 4.0:
                sw = -110.0 * math.sin(math.pi * (t - 2.6) / 1.4)
            else:
                sw = 0.0
            s1_out = mapper.compute(
                DriverInput(steering_wheel_deg=sw, target_speed_m_s=1.5, throttle_active=True),
                current_speed_m_s=cur_v,
                dt=dt,
            )
            s2_out = ctrl.step(
                WheelSpeedCommand(s1_out.left_rad_s, s1_out.right_rad_s, DriveMode.DRIVE, t),
                left_s,
                right_s,
                dt,
                now_s=t,
            )
            st, left_s, right_s = plant.step(s2_out.pwm_left, s2_out.pwm_right, dt)
            cur_v = s2_out.body_v_meas
            ts.append(t)
            xs.append(st.x)
            ys.append(st.y)
            yaws.append(st.yaw_rate)

        # 检查出弯回正后航向稳定性
        final_yaw_rate = abs(yaws[-1])
        METRICS_INTEGRATED["test_04_s_curve"] = {
            "total_x_m": round(xs[-1], 2),
            "lane_shift_y_m": round(ys[-1], 3),
            "peak_yaw_rate_rad_s": round(max(abs(y) for y in yaws), 3),
            "final_yaw_rate_rad_s": round(final_yaw_rate, 4),
            "final_heading_deg": round(math.degrees(plant.theta), 2),
        }

        save_line_chart_svg(
            REPORT_DIR / "int_04_s_curve_trajectory.svg",
            title="联调-测试4：S弯连续变道 2D 轨迹（系统1手感塑形 + 系统2交叉耦合闭环）",
            x_label="世界坐标 X (m)",
            y_label="世界坐标 Y (m)",
            series_list=[Series("小车实际轨迹", xs, ys, "#2563eb", width=2.5)],
            equal_aspect=True,
        )

        self.assertLess(final_yaw_rate, 0.05, "S弯回正后应迅速稳态走直")
        self.assertGreater(abs(ys[-1]), 0.5, "应顺利完成清晰的车道横向变道")

    def test_05_end_to_end_curve_drive_to_idle_coast_to_reaccelerate(self) -> None:
        """测试5：全流程无缝切换（匀加速入弯 -> 弯中松电门怠速沿原弧线滑行 -> 再次给油直行出弯）。"""
        dt = 0.01
        mapper = AckermannDiffMapper(System1Config())
        ctrl = DualWheelSpeedController(
            System2Config(idle_coast_mode=IdleCoastMode.IDLE_CREEP, idle_target_speed_m_s=0.40)
        )
        plant = DiffCarPlant(VehiclePlantConfig(), seed=1005)
        left_s, right_s = TachometerSample(omega_rad_s=0.0), TachometerSample(omega_rad_s=0.0)
        ts, vs, kappas, ref_kappas = [], [], [], []
        cur_v = 0.0

        for i in range(860):  # 8.6s
            t = i * dt
            if t < 2.8:
                # 阶段1：匀加速入左弯
                drv = DriverInput(steering_wheel_deg=85.0, target_speed_m_s=1.4, throttle_active=True)
            elif t < 6.2:
                # 阶段2：弯中松电门！方向盘即使回中，系统2默认锁存原曲率怠速沿原弯弧滑行
                drv = DriverInput(steering_wheel_deg=0.0, target_speed_m_s=0.0, throttle_active=False)
            else:
                # 阶段3：重新给油并回正方向盘，平滑加速直线出弯
                drv = DriverInput(steering_wheel_deg=0.0, target_speed_m_s=1.5, throttle_active=True)

            s1_out = mapper.compute(drv, current_speed_m_s=cur_v, dt=dt)
            s2_out = ctrl.step(
                WheelSpeedCommand(
                    s1_out.left_rad_s,
                    s1_out.right_rad_s,
                    _mode_str_to_enum(s1_out.recommended_mode),
                    t,
                ),
                left_s,
                right_s,
                dt,
                now_s=t,
            )
            st, left_s, right_s = plant.step(s2_out.pwm_left, s2_out.pwm_right, dt)
            cur_v = s2_out.body_v_meas
            ts.append(t)
            vs.append(st.v_linear)
            kappas.append(st.curvature)
            ref_kappas.append(s2_out.locked_curvature)

        # 验证阶段2怠速期间曲率与进入松电门瞬间保持高度一致，且车速稳降到 0.40 m/s
        kappa_before_coast = sum(kappas[250:278]) / 28.0
        kappa_during_coast = sum(kappas[320:610]) / 290.0
        coast_end_v = vs[615]
        final_v = vs[-1]

        METRICS_INTEGRATED["test_05_drive_coast_resume"] = {
            "kappa_before_coast_1_m": round(kappa_before_coast, 4),
            "kappa_during_coast_1_m": round(kappa_during_coast, 4),
            "curvature_drift_pct": round(abs(kappa_during_coast - kappa_before_coast) / max(1e-4, abs(kappa_before_coast)) * 100.0, 2),
            "idle_coast_speed_m_s": round(coast_end_v, 3),
            "reaccelerated_final_speed_m_s": round(final_v, 3),
        }

        save_line_chart_svg(
            REPORT_DIR / "int_05_drive_coast_resume.svg",
            title="联调-测试5：入弯 -> 松电门怠速保轨 -> 重新给油出弯（车速与曲率全流程）",
            x_label="时间 (s)",
            y_label="车速 (m/s) / 曲率 (1/m)",
            series_list=[
                Series("实际车速 v (m/s)", ts, vs, "#2563eb", width=2.4),
                Series("实际轨迹曲率 κ (1/m)", ts, kappas, "#059669", width=2.2),
                Series("锁存/目标曲率 κ_ref (1/m)", ts, ref_kappas, "#ea580c", dashed=True, width=1.8),
            ],
            vlines=[(2.8, "松电门(进入怠速保轨)", "#f59e0b"), (6.2, "重新给油出弯", "#10b981")],
        )

        self.assertAlmostEqual(coast_end_v, 0.40, delta=0.04, msg="怠速滑行阶段车速应稳定在 0.40 m/s")
        self.assertLess(abs(kappa_during_coast - kappa_before_coast), 0.05, "松电门怠速阶段曲率应紧贴原轨迹")
        self.assertAlmostEqual(final_v, 1.50, delta=0.05, msg="重新给油后应平滑恢复到 1.50 m/s")

    def test_06_driver_hal_swapping_sc_calibration_and_speedometer(self) -> None:
        """测试6：驱动HAL热切换（ZS-X11H/ZS-X11F/H桥/FOC）+ SC接口逆向标定 + 实时仪表盘验证。"""
        # 1. 验证 ZS-X11H（高有效线性BRAKE）与 ZS-X11F（低有效开关BRAKE）极性完全自动隔离！
        hal_h = UniversalMotorDriverHAL(MotorDriverProfile.zs_x11h_hall())
        hal_f = UniversalMotorDriverHAL(MotorDriverProfile.zs_x11f_sensorless())
        hal_foc = UniversalMotorDriverHAL(MotorDriverProfile.foc_bridge())

        # 同一个高速换向请求（meas=18 rad/s 超出低速顶坡门限 12 rad/s, u=-0.50, ref=-5 rad/s）
        pin_h = hal_h.update(-0.50, meas_omega_rad_s=18.0, dt=0.01, ref_omega_rad_s=-5.0)
        pin_f = hal_f.update(-0.50, meas_omega_rad_s=18.0, dt=0.01, ref_omega_rad_s=-5.0)
        pin_foc = hal_foc.update(-0.50, meas_omega_rad_s=18.0, dt=0.01, ref_omega_rad_s=-5.0)

        self.assertEqual(pin_h.interlock_state, "BRAKE_BEFORE_REVERSE")
        self.assertTrue(pin_h.brake_gpio_high, "ZS-X11H 刹车必须输出高电平(2.5-5V)!")
        self.assertGreater(pin_h.brake_duty, 0.3)
        self.assertLessEqual(pin_h.brake_duty, 1.0, "ZS-X11H 支持线性调节刹车力度")

        self.assertEqual(pin_f.interlock_state, "BRAKE_BEFORE_REVERSE")
        self.assertFalse(pin_f.brake_gpio_high, "ZS-X11F 刹车必须拉低电平(GND)!")
        self.assertEqual(pin_f.brake_duty, 1.0)

        self.assertEqual(pin_foc.interlock_state, "RUN", "FOC 双象限驱动无需过零互锁，可直接反向输出")

        # 2. 验证 SC 神秘转速口逆向标定（手转 5 圈数到 225 个脉冲 -> 45 PPR = 3x 15极对）
        cal = ScMysteryPortCalibrator.calibrate(total_sc_pulses=225, known_wheel_revolutions=5.0, pole_pairs=15)
        self.assertEqual(cal.recommended_encoder_ticks_per_rev, 45.0)

        # 3. 验证实时仪表盘车速/km/h/RPM/里程/侧翻风险计算
        dash = SpeedometerDisplay(wheel_radius_m=0.10, track_width_m=0.42, cg_height_m=0.22)
        for _ in range(100):  # 1.0s，左轮 18 rad/s，右轮 22 rad/s -> 均速 2.0 m/s = 7.2 km/h
            reading = dash.update(meas_left_rad_s=18.0, meas_right_rad_s=22.0, dt=0.01)
        self.assertAlmostEqual(reading.speed_m_s, 2.0, delta=0.08)
        self.assertAlmostEqual(reading.speed_km_h, 7.2, delta=0.3)
        self.assertAlmostEqual(reading.trip_odometer_m, 2.0, delta=0.02)

        METRICS_INTEGRATED["test_06_hal_sc_speedometer"] = {
            "zs_x11h_brake_gpio_high": pin_h.brake_gpio_high,
            "zs_x11h_linear_brake_duty": round(pin_h.brake_duty, 2),
            "zs_x11f_brake_gpio_high": pin_f.brake_gpio_high,
            "sc_calibrated_ppr": cal.recommended_encoder_ticks_per_rev,
            "sc_inferred_mode": cal.inferred_mode,
            "dashboard_speed_km_h": reading.speed_km_h,
            "dashboard_trip_m": reading.trip_odometer_m,
            "dashboard_rollover_risk_pct": reading.rollover_risk_pct,
        }


def run_all() -> bool:
    REPORT_DIR.mkdir(parents=True, exist_ok=True)
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(TestIntegratedSystem)
    runner = unittest.TextTestRunner(verbosity=2)
    result = runner.run(suite)
    (REPORT_DIR / "integrated_metrics.json").write_text(
        json.dumps(METRICS_INTEGRATED, indent=2, ensure_ascii=False),
        encoding="utf-8",
    )
    print("\n=== 联调全工况虚拟测试量化指标汇总 ===")
    print(json.dumps(METRICS_INTEGRATED, indent=2, ensure_ascii=False))
    return result.wasSuccessful()


if __name__ == "__main__":
    ok = run_all()
    sys.exit(0 if ok else 1)

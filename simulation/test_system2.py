"""系统2专项虚拟测试套件（7项严苛工况验证 + 自动生成SVG仿真图表与JSON指标）。

运行方式：
    python -m simulation.test_system2
"""

from dataclasses import replace
import json
import math
from pathlib import Path
import sys
import unittest

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from system2_speed_control import (
    System2Config,
    DriveMode,
    IdleCoastMode,
    WheelSpeedCommand,
    DualWheelSpeedController,
    FaultState,
    TachometerSample,
    Hall3PhaseDecoder,
    ScPulseDecoder,
    RcPwmMapper,
    to_hbridge_pwm,
    ZsX11fBldcDriverAdapter,
)
from simulation.vehicle_plant import DiffCarPlant, VehiclePlantConfig
from simulation.svg_plotter import Series, save_line_chart_svg

REPORT_DIR = PROJECT_ROOT / "reports"
METRICS_COLLECTED: dict[str, dict] = {}


def _wheel_cmds_from_v_kappa(v: float, kappa: float, r: float = 0.065, w: float = 0.30) -> tuple[float, float]:
    """根据期望车身线速度与曲率计算左右轮角速度（用于独立测试系统2）。"""
    yaw = v * kappa
    wl = (v - 0.5 * w * yaw) / r
    wr = (v + 0.5 * w * yaw) / r
    return wl, wr


class TestSystem2Reliability(unittest.TestCase):
    """系统2可靠性全工况验证。"""

    def test_01_uniform_acceleration_and_steady_tracking(self) -> None:
        """测试1：匀加速曲线起步（直行 + 弯道）与稳态速度精度。"""
        dt = 0.01
        cfg = System2Config(
            max_linear_accel_m_s2=1.0,
            max_linear_jerk_m_s3=6.0,
        )
        ctrl = DualWheelSpeedController(cfg)
        plant = DiffCarPlant(VehiclePlantConfig(), seed=101)

        # 阶跃给到 1.6 m/s 目标车速，验证匀加速斜坡是否平滑且不超调
        target_v = 1.6
        wl_cmd, wr_cmd = _wheel_cmds_from_v_kappa(target_v, 0.0)
        ts, v_refs, v_meas, a_meas = [], [], [], []
        left_s = TachometerSample(omega_rad_s=0.0)
        right_s = TachometerSample(omega_rad_s=0.0)

        for i in range(400):  # 4.0 s
            t = i * dt
            out = ctrl.step(
                WheelSpeedCommand(wl_cmd, wr_cmd, DriveMode.DRIVE, timestamp_s=t),
                left_s,
                right_s,
                dt,
                now_s=t,
            )
            st, left_s, right_s = plant.step(out.pwm_left, out.pwm_right, dt)
            ts.append(t)
            v_refs.append(out.body_v_ref)
            v_meas.append(st.v_linear)
            a_meas.append(st.a_linear)

        steady_err = abs(v_meas[-1] - target_v)
        overshoot_pct = max(0.0, (max(v_meas) - target_v) / target_v * 100.0)
        # 50ms 窗口平滑加速度（过滤突破静摩擦瞬间单帧 10ms 的物理跳变，反映真实车身体感加速度）
        a_smooth = [
            sum(a_meas[j - 4 : j + 1]) / 5.0
            for j in range(5, len(a_meas))
        ]
        peak_accel = max(a_smooth)
        # 匀加速区间（0.35s ~ 1.4s）加速度均值应非常接近 1.0 m/s^2
        mid_accels = [a_meas[i] for i in range(35, 140)]
        mean_ramp_accel = sum(mid_accels) / len(mid_accels)

        METRICS_COLLECTED["test_01_uniform_accel"] = {
            "target_v_m_s": target_v,
            "final_v_m_s": round(v_meas[-1], 4),
            "steady_error_m_s": round(steady_err, 4),
            "overshoot_pct": round(overshoot_pct, 2),
            "mean_ramp_accel_m_s2": round(mean_ramp_accel, 3),
            "peak_accel_m_s2": round(peak_accel, 3),
            "final_lateral_drift_m": round(abs(plant.y), 4),
        }

        save_line_chart_svg(
            REPORT_DIR / "sys2_01_uniform_accel.svg",
            title="系统2-测试1：匀加速曲线与速度闭环跟踪（含左右电机不对称）",
            x_label="时间 (s)",
            y_label="速度 (m/s) / 加速度 (m/s²)",
            series_list=[
                Series("参考车速 v_ref", ts, v_refs, "#2563eb", dashed=True),
                Series("实际车速 v_actual", ts, v_meas, "#059669", width=2.4),
                Series("实际加速度 a (m/s²)", ts, a_meas, "#ea580c", width=1.6),
            ],
            hlines=[
                (target_v, "目标车速 1.6 m/s", "#64748b"),
                (1.0, "匀加速上限 1.0 m/s²", "#f97316"),
            ],
        )

        self.assertLess(steady_err, 0.02, "稳态速度误差应小于 0.02 m/s")
        self.assertLess(overshoot_pct, 3.0, "匀加速起步超调应小于 3%")
        self.assertLess(peak_accel, 1.35, "加速度峰值应受匀加速曲线严格约束")
        self.assertLess(abs(plant.y), 0.03, "左右电机不对称下直行4秒横向跑偏应小于3cm")

    def test_02_asymmetric_disturbance_cross_coupling_comparison(self) -> None:
        """测试2：单侧阻力突变扰动下，对比关闭/开启交叉耦合同步控制。"""
        dt = 0.01

        def run_case(enable_cc: bool):
            cfg = System2Config(enable_cross_coupling=enable_cc)
            ctrl = DualWheelSpeedController(cfg)
            plant = DiffCarPlant(VehiclePlantConfig(), seed=202)
            wl_cmd, wr_cmd = _wheel_cmds_from_v_kappa(1.4, 0.0)
            left_s, right_s = TachometerSample(omega_rad_s=0.0), TachometerSample(omega_rad_s=0.0)
            xs, ys, thetas = [], [], []
            for i in range(500):  # 5.0 s
                t = i * dt
                # 在 t = 1.8s ~ 3.5s 模拟右轮压上高阻地毯/泥地（阻力阶跃增大）
                plant.extra_drag_right = 0.16 if 1.8 <= t <= 3.5 else 0.0
                out = ctrl.step(
                    WheelSpeedCommand(wl_cmd, wr_cmd, DriveMode.DRIVE, timestamp_s=t),
                    left_s,
                    right_s,
                    dt,
                    now_s=t,
                )
                st, left_s, right_s = plant.step(out.pwm_left, out.pwm_right, dt)
                xs.append(st.x)
                ys.append(st.y)
                thetas.append(math.degrees(st.theta))
            return xs, ys, thetas

        xs_no_cc, ys_no_cc, th_no_cc = run_case(False)
        xs_cc, ys_cc, th_cc = run_case(True)

        drift_no_cc = max(abs(y) for y in ys_no_cc)
        drift_cc = max(abs(y) for y in ys_cc)
        yaw_no_cc = max(abs(a) for a in th_no_cc)
        yaw_cc = max(abs(a) for a in th_cc)

        METRICS_COLLECTED["test_02_cross_coupling"] = {
            "max_lateral_drift_no_cc_m": round(drift_no_cc, 4),
            "max_lateral_drift_with_cc_m": round(drift_cc, 4),
            "drift_reduction_pct": round((1.0 - drift_cc / max(drift_no_cc, 1e-6)) * 100.0, 1),
            "max_heading_err_no_cc_deg": round(yaw_no_cc, 2),
            "max_heading_err_with_cc_deg": round(yaw_cc, 2),
        }

        save_line_chart_svg(
            REPORT_DIR / "sys2_02_cross_coupling_disturbance.svg",
            title="系统2-测试2：右轮遭遇单侧阶跃阻力（1.8s-3.5s）直行轨迹对比",
            x_label="前进距离 X (m)",
            y_label="横向跑偏 Y (m)",
            series_list=[
                Series("无交叉耦合（独立双PID）", xs_no_cc, ys_no_cc, "#dc2626", dashed=True, width=2.2),
                Series("开启Koren-Borenstein交叉耦合", xs_cc, ys_cc, "#059669", width=2.5),
            ],
            hlines=[(0.0, "理想直线轨迹 Y=0", "#94a3b8")],
        )

        self.assertLess(drift_cc, drift_no_cc * 0.35, "开启交叉耦合后跑偏应大幅降低超过65%")
        self.assertLess(drift_cc, 0.10, "开启交叉耦合后在16%满载单侧持续阻力下最大跑偏应小于10cm")

    def test_03_caster_swivel_disturbance_rejection(self) -> None:
        """测试3：万向轮起步初始歪斜 65° 扰动测试。"""
        dt = 0.01
        plant_cfg = VehiclePlantConfig(caster_initial_angle_rad=math.radians(65.0))
        ctrl = DualWheelSpeedController(System2Config())
        plant = DiffCarPlant(plant_cfg, seed=303)
        wl_cmd, wr_cmd = _wheel_cmds_from_v_kappa(1.2, 0.0)
        left_s, right_s = TachometerSample(omega_rad_s=0.0), TachometerSample(omega_rad_s=0.0)
        for i in range(350):
            t = i * dt
            out = ctrl.step(
                WheelSpeedCommand(wl_cmd, wr_cmd, DriveMode.DRIVE, timestamp_s=t),
                left_s,
                right_s,
                dt,
                now_s=t,
            )
            _, left_s, right_s = plant.step(out.pwm_left, out.pwm_right, dt)

        METRICS_COLLECTED["test_03_caster_disturbance"] = {
            "caster_init_deg": 65.0,
            "final_x_m": round(plant.x, 3),
            "final_lateral_drift_m": round(abs(plant.y), 4),
            "final_heading_deg": round(math.degrees(plant.theta), 2),
        }
        self.assertLess(abs(plant.y), 0.06, "万向轮偏斜65°起步扰动下，横向偏移应控制在6cm内")
        self.assertLess(abs(math.degrees(plant.theta)), 1.5, "稳态航向偏差应收敛至1.5°以内")

    def test_04_straight_coast_idle_vs_open_loop_freewheel(self) -> None:
        """测试4：直行松电门对比（PWM=0自由滑行 vs 闭环怠速保轨 vs 闭环滑行刹停）。"""
        dt = 0.01

        def run_straight_coast(mode_name: str):
            if mode_name == "idle_creep":
                cfg = System2Config(idle_coast_mode=IdleCoastMode.IDLE_CREEP, idle_target_speed_m_s=0.35)
            else:
                cfg = System2Config(idle_coast_mode=IdleCoastMode.COAST_TO_STOP)
            ctrl = DualWheelSpeedController(cfg)
            plant = DiffCarPlant(VehiclePlantConfig(), seed=404)
            wl_cmd, wr_cmd = _wheel_cmds_from_v_kappa(1.5, 0.0)
            left_s, right_s = TachometerSample(omega_rad_s=0.0), TachometerSample(omega_rad_s=0.0)
            xs, ys, vs, ts = [], [], [], []
            for i in range(750):  # 7.5s，在 t=2.2s 松电门（保证柔和滑行刹停完全停稳）
                t = i * dt
                if t < 2.2:
                    out = ctrl.step(
                        WheelSpeedCommand(wl_cmd, wr_cmd, DriveMode.DRIVE, timestamp_s=t),
                        left_s,
                        right_s,
                        dt,
                        now_s=t,
                    )
                    pwm_l, pwm_r = out.pwm_left, out.pwm_right
                elif mode_name == "open_loop_freewheel":
                    # 传统错误做法：松电门直接给 PWM=0
                    pwm_l, pwm_r = 0.0, 0.0
                else:
                    out = ctrl.step(
                        WheelSpeedCommand(0.0, 0.0, DriveMode.COAST_IDLE, timestamp_s=t),
                        left_s,
                        right_s,
                        dt,
                        now_s=t,
                    )
                    pwm_l, pwm_r = out.pwm_left, out.pwm_right
                st, left_s, right_s = plant.step(pwm_l, pwm_r, dt)
                ts.append(t)
                xs.append(st.x)
                ys.append(st.y)
                vs.append(st.v_linear)
            return ts, xs, ys, vs, plant

        _, xs_fw, ys_fw, vs_fw, p_fw = run_straight_coast("open_loop_freewheel")
        ts, xs_ic, ys_ic, vs_ic, p_ic = run_straight_coast("idle_creep")
        _, xs_cs, ys_cs, vs_cs, p_cs = run_straight_coast("coast_stop")

        METRICS_COLLECTED["test_04_straight_coast"] = {
            "freewheel_final_drift_m": round(abs(p_fw.y), 4),
            "freewheel_final_heading_deg": round(math.degrees(p_fw.theta), 2),
            "idle_creep_final_drift_m": round(abs(p_ic.y), 4),
            "idle_creep_final_v_m_s": round(vs_ic[-1], 3),
            "coast_stop_final_drift_m": round(abs(p_cs.y), 4),
            "coast_stop_final_v_m_s": round(vs_cs[-1], 4),
        }

        save_line_chart_svg(
            REPORT_DIR / "sys2_04_straight_coast_comparison.svg",
            title="系统2-测试4：直行松电门（t=2.2s）保轨轨迹对比：直接断电 vs 闭环怠速保轨",
            x_label="前进距离 X (m)",
            y_label="横向跑偏 Y (m)",
            series_list=[
                Series("直接断电自由滑行 (PWM=0)", xs_fw, ys_fw, "#dc2626", dashed=True, width=2.2),
                Series("系统2 怠速巡航保轨 (IDLE_CREEP)", xs_ic, ys_ic, "#2563eb", width=2.4),
                Series("系统2 柔和滑行刹停 (COAST_TO_STOP)", xs_cs, ys_cs, "#059669", width=2.4),
            ],
            hlines=[(0.0, "目标直线轨迹 Y=0", "#94a3b8")],
        )

        self.assertGreater(abs(p_fw.y), 0.15, "对照组直接断电应明显跑偏以证明工况有效")
        self.assertLess(abs(p_ic.y), 0.04, "怠速巡航保轨跑偏应小于4cm")
        self.assertAlmostEqual(vs_ic[-1], 0.35, delta=0.03, msg="怠速模式应稳定在0.35 m/s")
        self.assertLess(abs(p_cs.y), 0.04, "滑行刹停保轨跑偏应小于4cm")
        self.assertLess(abs(vs_cs[-1]), 0.02, "滑行刹停模式最终应完全停稳")

    def test_05_curved_coast_trajectory_preservation(self) -> None:
        """测试5：弯道（R=1.6m）行驶中突然松电门，验证是否紧贴原圆弧轨迹滑行。"""
        dt = 0.01
        radius_target = 1.6
        kappa_target = 1.0 / radius_target

        def run_curve_coast(mode_name: str):
            cfg = System2Config(
                idle_coast_mode=IdleCoastMode.IDLE_CREEP if mode_name == "idle_creep" else IdleCoastMode.COAST_TO_STOP,
                idle_target_speed_m_s=0.35,
                coast_decel_m_s2=0.30,
            )
            ctrl = DualWheelSpeedController(cfg)
            plant = DiffCarPlant(VehiclePlantConfig(), seed=505)
            wl_cmd, wr_cmd = _wheel_cmds_from_v_kappa(1.2, kappa_target)
            left_s, right_s = TachometerSample(omega_rad_s=0.0), TachometerSample(omega_rad_s=0.0)
            xs, ys, kappas = [], [], []
            coast_start_idx = 0
            # 记录松电门瞬间的理想圆心，用于精确计算后续滑行相对原圆弧的径向偏差！
            cx, cy = 0.0, 0.0
            r_locked = radius_target

            for i in range(600):  # 6.0s，在 t=2.5s 弯中松电门
                t = i * dt
                if t < 2.5:
                    out = ctrl.step(
                        WheelSpeedCommand(wl_cmd, wr_cmd, DriveMode.DRIVE, timestamp_s=t),
                        left_s,
                        right_s,
                        dt,
                        now_s=t,
                    )
                    pwm_l, pwm_r = out.pwm_left, out.pwm_right
                else:
                    if coast_start_idx == 0:
                        coast_start_idx = i
                        # 根据松电门瞬间位姿与曲率计算原圆弧圆心 (cx, cy)
                        r_locked = 1.0 / max(1e-4, abs(plant.omega_right - plant.omega_left) * 0.065 / 0.30 / max(0.1, 0.5 * 0.065 * (plant.omega_left + plant.omega_right)))
                        cx = plant.x - r_locked * math.sin(plant.theta)
                        cy = plant.y + r_locked * math.cos(plant.theta)
                    if mode_name == "open_loop_freewheel":
                        pwm_l, pwm_r = 0.0, 0.0
                    else:
                        out = ctrl.step(
                            WheelSpeedCommand(0.0, 0.0, DriveMode.COAST_IDLE, timestamp_s=t),
                            left_s,
                            right_s,
                            dt,
                            now_s=t,
                        )
                        pwm_l, pwm_r = out.pwm_left, out.pwm_right

                st, left_s, right_s = plant.step(pwm_l, pwm_r, dt)
                xs.append(st.x)
                ys.append(st.y)
                if i >= coast_start_idx and st.v_linear > 0.12:
                    kappas.append(st.curvature)

            # 计算松电门后每一帧到原圆弧的径向偏离误差
            radial_errs = [
                abs(math.hypot(xs[j] - cx, ys[j] - cy) - r_locked)
                for j in range(coast_start_idx, len(xs))
            ]
            return xs, ys, max(radial_errs), (cx, cy, r_locked)

        xs_fw, ys_fw, err_fw, _ = run_curve_coast("open_loop_freewheel")
        xs_ic, ys_ic, err_ic, (cx, cy, r_ref) = run_curve_coast("idle_creep")
        xs_cs, ys_cs, err_cs, _ = run_curve_coast("coast_stop")

        # 生成参考圆弧点用于画图对照
        arc_xs = [cx + r_ref * math.cos(a) for a in [k * 0.05 for k in range(126)]]
        arc_ys = [cy + r_ref * math.sin(a) for a in [k * 0.05 for k in range(126)]]

        METRICS_COLLECTED["test_05_curve_coast"] = {
            "target_turn_radius_m": radius_target,
            "freewheel_max_radial_err_m": round(err_fw, 4),
            "idle_creep_max_radial_err_m": round(err_ic, 4),
            "coast_stop_max_radial_err_m": round(err_cs, 4),
        }

        save_line_chart_svg(
            REPORT_DIR / "sys2_05_curve_coast_preservation.svg",
            title="系统2-测试5：弯道（R=1.6m）松电门沿原圆弧怠速滑行对比",
            x_label="世界坐标 X (m)",
            y_label="世界坐标 Y (m)",
            series_list=[
                Series("松电门瞬间锁定原圆弧", arc_xs, arc_ys, "#94a3b8", dashed=True, width=1.6),
                Series("直接断电自由滑行 (PWM=0)", xs_fw, ys_fw, "#dc2626", dashed=True, width=2.2),
                Series("系统2 弯道怠速保轨 (IDLE_CREEP)", xs_ic, ys_ic, "#2563eb", width=2.5),
                Series("系统2 弯道滑行刹停 (COAST_TO_STOP)", xs_cs, ys_cs, "#059669", width=2.3),
            ],
            equal_aspect=True,
        )

        self.assertLess(err_ic, 0.08, "弯道怠速巡航最大径向偏离应小于8cm")
        self.assertLess(err_cs, 0.06, "弯道滑行刹停最大径向偏离应小于6cm")
        self.assertLess(err_ic, err_fw * 0.35, "闭环弯道保轨精度应远优于直接断电滑行")

    def test_06_pwm_saturation_desaturation(self) -> None:
        """测试6：亏电（电池压降到72%）高速转弯导致PWM触顶时，保比例缩放防止弯道推头。"""
        dt = 0.01

        def run_sat_case(enable_desat: bool) -> float:
            cfg = System2Config(enable_pwm_desaturation=enable_desat)
            ctrl = DualWheelSpeedController(cfg)
            plant = DiffCarPlant(VehiclePlantConfig(battery_voltage_scale=0.72), seed=606)
            # 高速大转弯，外侧轮目标转速远超亏电能力，必然触发 PWM 饱和
            wl_cmd, wr_cmd = _wheel_cmds_from_v_kappa(2.0, 0.70)
            left_s, right_s = TachometerSample(omega_rad_s=0.0), TachometerSample(omega_rad_s=0.0)
            kappas = []
            for i in range(350):
                t = i * dt
                out = ctrl.step(
                    WheelSpeedCommand(wl_cmd, wr_cmd, DriveMode.DRIVE, timestamp_s=t),
                    left_s,
                    right_s,
                    dt,
                    now_s=t,
                )
                st, left_s, right_s = plant.step(out.pwm_left, out.pwm_right, dt)
                if i > 200:
                    kappas.append(st.curvature)
            return sum(kappas) / len(kappas)

        kappa_no_desat = run_sat_case(False)
        kappa_desat = run_sat_case(True)
        err_no_desat = abs(kappa_no_desat - 0.70)
        err_desat = abs(kappa_desat - 0.70)

        METRICS_COLLECTED["test_06_pwm_desaturation"] = {
            "target_curvature_1_m": 0.70,
            "kappa_without_desat": round(kappa_no_desat, 4),
            "kappa_with_desat": round(kappa_desat, 4),
            "curvature_error_without_desat": round(err_no_desat, 4),
            "curvature_error_with_desat": round(err_desat, 4),
        }
        self.assertLess(err_desat, err_no_desat, "开启PWM饱和保差值缩放应显著减小亏电弯道推头误差")

    def test_07_encoder_quantization_spike_and_safety_faults(self) -> None:
        """测试7：离散脉冲测速、电磁毛刺抑制、转速计断线防飞车、指令超时看门狗与PWM适配层。"""
        dt = 0.01
        # A. 真实 600 PPR 离散脉冲 + 单周期 120 rad/s 电磁干扰毛刺
        ctrl = DualWheelSpeedController(System2Config())
        plant = DiffCarPlant(VehiclePlantConfig(use_discrete_encoder=True), seed=707)
        wl_cmd, wr_cmd = _wheel_cmds_from_v_kappa(1.0, 0.0)
        left_s, right_s = TachometerSample(delta_ticks=0), TachometerSample(delta_ticks=0)
        max_pwm_jump_on_spike = 0.0
        prev_pwm_l = 0.0

        for i in range(250):
            t = i * dt
            if i == 150:
                plant.inject_tach_spike(left_spike=120.0, right_spike=0.0)
            out = ctrl.step(
                WheelSpeedCommand(wl_cmd, wr_cmd, DriveMode.DRIVE, timestamp_s=t),
                left_s,
                right_s,
                dt,
                now_s=t,
            )
            if i == 151:
                max_pwm_jump_on_spike = abs(out.pwm_left - prev_pwm_l)
            prev_pwm_l = out.pwm_left
            _, left_s, right_s = plant.step(out.pwm_left, out.pwm_right, dt)

        self.assertLess(abs(plant.y), 0.05, "离散600PPR脉冲+电磁毛刺下直行跑偏应小于5cm")
        self.assertLess(max_pwm_jump_on_spike, 0.25, "电磁毛刺不应引起PWM剧烈跳变")

        # B. 单侧转速计断线故障检测（防单轮失控猛打转）
        ctrl_fault = DualWheelSpeedController(System2Config(stall_detect_time_s=0.5))
        plant_fault = DiffCarPlant(VehiclePlantConfig(right_tach_disconnected=True), seed=708)
        left_s, right_s = TachometerSample(omega_rad_s=0.0), TachometerSample(omega_rad_s=0.0)
        fault_trigger_t = None
        for i in range(200):
            t = i * dt
            out = ctrl_fault.step(
                WheelSpeedCommand(20.0, 20.0, DriveMode.DRIVE, timestamp_s=t),
                left_s,
                right_s,
                dt,
                now_s=t,
            )
            _, left_s, right_s = plant_fault.step(out.pwm_left, out.pwm_right, dt)
            if out.fault == FaultState.RIGHT_STALL_OR_TACH_FAULT:
                fault_trigger_t = t
                self.assertEqual(out.pwm_left, 0.0)
                self.assertEqual(out.pwm_right, 0.0)
                break
        self.assertIsNotNone(fault_trigger_t, "右轮转速计断线必须在设定时间内触发故障切断PWM")

        # C. 指令超时看门狗：通信停更超过 0.35s 后自动切入主动刹车
        ctrl_wd = DualWheelSpeedController(System2Config(cmd_timeout_s=0.35))
        plant_wd = DiffCarPlant(VehiclePlantConfig(), seed=709)
        left_s, right_s = TachometerSample(omega_rad_s=0.0), TachometerSample(omega_rad_s=0.0)
        last_cmd_t = 0.0
        for i in range(300):
            t = i * dt
            if t <= 1.2:
                last_cmd_t = t
            out = ctrl_wd.step(
                WheelSpeedCommand(18.0, 18.0, DriveMode.DRIVE, timestamp_s=last_cmd_t),
                left_s,
                right_s,
                dt,
                now_s=t,
            )
            st, left_s, right_s = plant_wd.step(out.pwm_left, out.pwm_right, dt)
        self.assertEqual(ctrl_wd.fault, FaultState.CMD_TIMEOUT)
        self.assertLess(abs(st.v_linear), 0.05, "指令超时后小车应自动安全刹停")

        # D. PWM 适配层自检
        rc = RcPwmMapper()
        val_center, ok_center = rc.decode(1510.0)
        val_full, ok_full = rc.decode(2000.0)
        _, ok_bad = rc.decode(500.0)
        self.assertTrue(ok_center and val_center == 0.0)
        self.assertTrue(ok_full and abs(val_full - 1.0) < 1e-6)
        self.assertFalse(ok_bad)
        hb = to_hbridge_pwm(-0.75, timer_period_arr=1000)
        self.assertEqual((hb.direction, hb.timer_compare), (-1, 750))

        METRICS_COLLECTED["test_07_faults_and_quantization"] = {
            "discrete_encoder_drift_m": round(abs(plant.y), 4),
            "pwm_jump_on_120rads_spike": round(max_pwm_jump_on_spike, 4),
            "tach_disconnect_cutoff_time_s": round(fault_trigger_t or -1.0, 3),
            "watchdog_final_speed_m_s": round(st.v_linear, 4),
        }

    def test_08_hoverboard_zs_x11f_hall_and_sc_hardware_ready(self) -> None:
        """测试8：实车硬件专项——200x50轮毂电机(R=0.10m,15极对) + ZS-X11F换向互锁 + 三相霍尔/SC双解码。"""
        dt = 0.01
        # A. 验证三相霍尔 6 步状态机正反转解码 + T法测速 + 000/111断线故障识别
        hall_seq = (1, 3, 2, 6, 4, 5)
        dec = Hall3PhaseDecoder(pole_pairs=15)
        t_sim = 0.0
        # 模拟正转 18 步（1/5 圈），每步间隔 5ms -> 理论转速 = (2*pi/90)/0.005 = 13.96 rad/s
        for k in range(19):
            code = hall_seq[k % 6]
            dec.on_hall_edge((code >> 2) & 1, (code >> 1) & 1, code & 1, t_sim)
            t_sim += 0.005
        sample_fwd = dec.consume_sample()
        self.assertEqual(sample_fwd.delta_ticks, 18)
        self.assertAlmostEqual(sample_fwd.last_pulse_dt_s, 0.005, places=5)
        self.assertFalse(dec.hall_fault)

        # 模拟突然反转 6 步，确认能立刻识别负方向！
        for k in range(17, 11, -1):
            code = hall_seq[k % 6]
            dec.on_hall_edge((code >> 2) & 1, (code >> 1) & 1, code & 1, t_sim)
            t_sim += 0.008
        sample_rev = dec.consume_sample()
        self.assertEqual(sample_rev.delta_ticks, -6)
        self.assertAlmostEqual(sample_rev.last_pulse_dt_s, 0.008, places=5)

        # 模拟霍尔线脱落（连续 3 次读到 000）
        for _ in range(3):
            dec.on_hall_edge(0, 0, 0, t_sim)
            t_sim += 0.002
        self.assertTrue(dec.hall_fault, "三相霍尔连续读到000必须立刻报警断线故障")

        # B. 验证 ZS-X11F 专用换向安全互锁 + 200x50 轮毂电机高速前进突然倒车闭环测试
        cfg = System2Config.for_hoverboard_zs_x11f(track_width_m=0.42, use_hall_tach=True)
        ctrl = DualWheelSpeedController(cfg)
        plant_cfg = VehiclePlantConfig(
            wheel_radius_m=0.10,
            track_width_m=0.42,
            encoder_ticks_per_rev=90.0,   # 真实 15 极对三相霍尔 90 步/圈
            use_discrete_encoder=True,
        )
        plant = DiffCarPlant(plant_cfg, seed=808)
        drv_l = ZsX11fBldcDriverAdapter(invert_dir_pin=False)
        drv_r = ZsX11fBldcDriverAdapter(invert_dir_pin=True)  # 右轮镜像安装

        left_s, right_s = TachometerSample(delta_ticks=0), TachometerSample(delta_ticks=0)
        unsafe_high_speed_dir_flip = False
        brake_interlock_triggered = False
        deadtime_triggered = False
        prev_dir_l = 1
        final_v = 0.0

        for i in range(600):  # 6.0 s
            t = i * dt
            # 0~2.2s 前进 1.5 m/s (15 rad/s)；2.2s~6.0s 突然给倒车 -1.0 m/s (-10 rad/s)
            target_w = 15.0 if t < 2.2 else -10.0
            out = ctrl.step(
                WheelSpeedCommand(target_w, target_w, DriveMode.DRIVE, timestamp_s=t),
                left_s,
                right_s,
                dt,
                now_s=t,
            )
            pins_l = drv_l.update(
                out.pwm_left,
                out.meas_left_rad_s,
                dt,
                ref_omega_rad_s=out.ref_left_rad_s,
                estop=(out.active_mode == DriveMode.ESTOP),
            )
            pins_r = drv_r.update(
                out.pwm_right,
                out.meas_right_rad_s,
                dt,
                ref_omega_rad_s=out.ref_right_rad_s,
                estop=(out.active_mode == DriveMode.ESTOP),
            )

            if pins_l.interlock_state == "BRAKE_BEFORE_REVERSE":
                brake_interlock_triggered = True
            if pins_l.interlock_state == "REVERSE_DEADTIME":
                deadtime_triggered = True
            # 严查：绝对不允许在真实转速 > 0.6 rad/s 时发生 DIR 翻转！
            if pins_l.driver_dir_sign != prev_dir_l and abs(plant.omega_left) > 0.6:
                unsafe_high_speed_dir_flip = True
            prev_dir_l = pins_l.driver_dir_sign

            # 把 ZS-X11F 实际引脚翻译回物理等效驱动（有源刹车等价于较强阻尼反向制动）
            def pins_to_plant_pwm(pins, omega_true: float) -> float:
                if pins.stop_low_active:
                    return 0.0
                if pins.brake_low_active:
                    return -math.copysign(min(0.45, abs(omega_true) * 0.08), omega_true) if abs(omega_true) > 0.1 else 0.0
                return pins.pwm_duty * pins.driver_dir_sign

            eff_l = pins_to_plant_pwm(pins_l, plant.omega_left)
            eff_r = pins_to_plant_pwm(pins_r, plant.omega_right)
            st, left_s, right_s = plant.step(eff_l, eff_r, dt)
            final_v = st.v_linear

        # C. 验证 SC 单线无方向脉冲解码器能正确借用 DIR 符号
        sc_dec = ScPulseDecoder(pulses_per_rev=15.0)
        sc_pos = sc_dec.build_sample(unsigned_pulses=3, last_pulse_dt_s=0.003, driver_dir_sign=1)
        sc_neg = sc_dec.build_sample(unsigned_pulses=3, last_pulse_dt_s=0.003, driver_dir_sign=-1)
        self.assertEqual(sc_pos.delta_ticks, 3)
        self.assertEqual(sc_neg.delta_ticks, -3)

        METRICS_COLLECTED["test_08_hoverboard_zs_x11f"] = {
            "wheel_radius_m": cfg.wheel_radius_m,
            "hall_steps_per_rev": cfg.hall_steps_per_rev,
            "brake_interlock_triggered": brake_interlock_triggered,
            "reverse_deadtime_triggered": deadtime_triggered,
            "unsafe_high_speed_dir_flip": unsafe_high_speed_dir_flip,
            "final_reverse_v_m_s": round(final_v, 3),
        }

        self.assertFalse(unsafe_high_speed_dir_flip, "严禁在高速旋转时直接翻转ZS-X11F的DIR引脚！")
        self.assertTrue(brake_interlock_triggered, "高速突切倒车必须触发有源刹车互锁")
        self.assertTrue(deadtime_triggered, "换向前必须经过退磁死区等待")
        self.assertAlmostEqual(final_v, -1.0, delta=0.08, msg="安全换向后应平稳收敛到倒车 -1.0 m/s")


def run_all() -> bool:
    REPORT_DIR.mkdir(parents=True, exist_ok=True)
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(TestSystem2Reliability)
    runner = unittest.TextTestRunner(verbosity=2)
    result = runner.run(suite)
    (REPORT_DIR / "system2_metrics.json").write_text(
        json.dumps(METRICS_COLLECTED, indent=2, ensure_ascii=False),
        encoding="utf-8",
    )
    print("\n=== 系统2虚拟测试量化指标汇总 ===")
    print(json.dumps(METRICS_COLLECTED, indent=2, ensure_ascii=False))
    return result.wasSuccessful()


if __name__ == "__main__":
    ok = run_all()
    sys.exit(0 if ok else 1)

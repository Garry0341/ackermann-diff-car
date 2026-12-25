"""斜坡溜车顶坡 + 上坡左转 + 2线霍尔PCNT + 超声波/雷达AEB 专项虚拟测试套件。

运行方式：
    python -m simulation.test_slope_and_esp32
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
    WheelSpeedCommand,
    DualWheelSpeedController,
    Hall2WireQuadDecoder,
    TachometerSample,
    MotorDriverProfile,
    UniversalMotorDriverHAL,
    SafetyOverride,
    SafetyOverrideLevel,
)
from simulation.vehicle_plant import DiffCarPlant, VehiclePlantConfig
from simulation.svg_plotter import Series, save_line_chart_svg

REPORT_DIR = PROJECT_ROOT / "reports"
METRICS_SLOPE: dict[str, dict] = {}


def _run_hal_to_plant(pins, profile: MotorDriverProfile) -> tuple[float, float]:
    """把 HAL 引脚电平还原为仿真物理输入 (signed_pwm, brake_strength)。"""
    stop_active = (not pins.stop_gpio_high) if profile.stop_active_low else pins.stop_gpio_high
    brake_active = (not pins.brake_gpio_high) if profile.brake_active_low else pins.brake_gpio_high
    if stop_active:
        return 0.0, 1.0
    if brake_active:
        return 0.0, max(0.2, pins.brake_duty)
    return pins.pwm_duty * pins.active_dir_sign, 0.0


class TestSlopeAndEsp32S3(unittest.TestCase):
    """ESP32-S3 + 红色 ZS-X11H + 2线霍尔 PCNT 斜坡与感知抢占专项测试。"""

    def test_01_hall_2wire_quad_decoder_and_unpowered_rollback(self) -> None:
        """测试1：2线霍尔(Ha+Hb)伪正交正反转精准判向（含干扰毛刺过滤与60步/圈验证）。"""
        dec = Hall2WireQuadDecoder(pole_pairs=15)
        self.assertEqual(dec.steps_per_rev, 60)

        # 标准 2线 120° 格雷码循环：00 -> 10 -> 11 -> 01 -> 00
        seq = [(0, 0), (1, 0), (1, 1), (0, 1)]
        t = 0.0
        for i in range(13):  # 正转 12 步
            ha, hb = seq[i % 4]
            dec.on_ab_edge(ha, hb, t)
            t += 0.005
        s_fwd = dec.consume_sample()
        self.assertEqual(s_fwd.delta_ticks, 12)
        self.assertAlmostEqual(s_fwd.last_pulse_dt_s, 0.005, places=5)

        # 模拟电机断电下坡倒溜（反序走 8 步）
        for i in range(11, 3, -1):
            ha, hb = seq[i % 4]
            dec.on_ab_edge(ha, hb, t)
            t += 0.007
        s_rev = dec.consume_sample()
        self.assertEqual(s_rev.delta_ticks, -8)

        # 模拟双脚同时翻转的电磁干扰毛刺 (00 -> 11)
        dec.on_ab_edge(0, 0, t)
        dec.on_ab_edge(1, 1, t + 0.001)
        self.assertGreaterEqual(dec.glitch_count, 1)

        # 模拟 ESP32-S3 PCNT 硬件计数器直出接口
        pcnt_sample = Hall2WireQuadDecoder.from_esp32_pcnt_delta(-5, invert_direction=True)
        self.assertEqual(pcnt_sample.delta_ticks, 5)

        METRICS_SLOPE["test_01_2wire_hall_pcnt"] = {
            "steps_per_rev": dec.steps_per_rev,
            "forward_steps_ok": s_fwd.delta_ticks == 12,
            "unpowered_rollback_steps_ok": s_rev.delta_ticks == -8,
            "glitch_rejected_count": dec.glitch_count,
        }

    def test_02_slope_rollback_recovery_and_auto_hold(self) -> None:
        """测试2：10° 陡坡驻车防溜(HSA) + 模拟下坡倒溜到 -0.7 m/s 时踩油门“噔噔直接顶上去”。"""
        dt = 0.01
        slope_deg = 10.0  # 10° 陡坡（约 17.6% 坡度，比常规地库斜坡更陡！）
        s2_cfg = System2Config.for_esp32s3_zs_x11h_2wire(track_width_m=0.42)
        ctrl = DualWheelSpeedController(s2_cfg)
        prof_l = MotorDriverProfile.zs_x11h_hall(invert_wheel_mount=False)
        prof_r = MotorDriverProfile.zs_x11h_hall(invert_wheel_mount=True)
        hal_l = UniversalMotorDriverHAL(prof_l)
        hal_r = UniversalMotorDriverHAL(prof_r)

        plant = DiffCarPlant(
            VehiclePlantConfig(
                wheel_radius_m=0.10,
                track_width_m=0.42,
                encoder_ticks_per_rev=60.0,   # 真实 2线 PCNT 60 步/圈
                use_discrete_encoder=True,
                road_slope_deg=slope_deg,
            ),
            seed=2002,
        )
        left_s, right_s = TachometerSample(delta_ticks=0), TachometerSample(delta_ticks=0)
        ts, vs, refs, pwms, hold_flags = [], [], [], [], []

        for i in range(650):  # 6.5s
            t = i * dt
            if t < 1.2:
                # 阶段1 (0~1.2s)：10° 陡坡静止驻车！验证自动拉 BRAKE 锁轮绝不下滑
                cmd = WheelSpeedCommand(0.0, 0.0, DriveMode.DRIVE, t)
                out = ctrl.step(cmd, left_s, right_s, dt, now_s=t)
                pl = hal_l.update(out.pwm_left, out.meas_left_rad_s, dt, out.ref_left_rad_s, force_brake_strength=(1.0 if out.auto_hold_brake else 0.0))
                pr = hal_r.update(out.pwm_right, out.meas_right_rad_s, dt, out.ref_right_rad_s, force_brake_strength=(1.0 if out.auto_hold_brake else 0.0))
                el, bl = _run_hal_to_plant(pl, prof_l)
                er, br = _run_hal_to_plant(pr, prof_r)
            elif t < 1.8:
                # 阶段2 (1.2~1.8s)：人为撤掉刹车模拟车子沿 10° 陡坡往下倒溜！
                el, bl, er, br = 0.0, 0.0, 0.0, 0.0
                # 让转速计持续跟踪真实倒溜速度（模拟 2线霍尔随时在线！）
                out = ctrl.step(WheelSpeedCommand(0.0, 0.0, DriveMode.DRIVE, t), left_s, right_s, dt, now_s=t)
            else:
                # 阶段3 (1.8~6.5s)：车正在往下倒溜时突然踩油门目标 1.2 m/s (12 rad/s) 往上冲！
                cmd = WheelSpeedCommand(12.0, 12.0, DriveMode.DRIVE, t)
                out = ctrl.step(cmd, left_s, right_s, dt, now_s=t)
                pl = hal_l.update(out.pwm_left, out.meas_left_rad_s, dt, out.ref_left_rad_s, force_brake_strength=(1.0 if out.auto_hold_brake else 0.0))
                pr = hal_r.update(out.pwm_right, out.meas_right_rad_s, dt, out.ref_right_rad_s, force_brake_strength=(1.0 if out.auto_hold_brake else 0.0))
                el, bl = _run_hal_to_plant(pl, prof_l)
                er, br = _run_hal_to_plant(pr, prof_r)

            st, left_s, right_s = plant.step(el, er, dt, brake_left=bl, brake_right=br)
            ts.append(t)
            vs.append(st.v_linear)
            refs.append(out.body_v_ref if t >= 1.8 else 0.0)
            pwms.append(el)
            hold_flags.append(1.0 if (t < 1.2 and out.auto_hold_brake) else 0.0)

        hold_drift = max(abs(v) for v in vs[:115])
        min_rollback_v = min(vs[120:220])
        final_climb_v = vs[-1]
        # 找出从踩油门(1.8s)到成功顶停并转为正向上爬(v > 0)的时间
        recover_t = next((ts[j] - 1.8 for j in range(180, len(ts)) if vs[j] > 0.05), 99.0)

        METRICS_SLOPE["test_02_slope_rollback_recovery"] = {
            "slope_deg": slope_deg,
            "auto_hold_max_creep_v_m_s": round(hold_drift, 4),
            "peak_rollback_speed_m_s": round(min_rollback_v, 3),
            "recovery_to_forward_time_s": round(recover_t, 3),
            "final_climb_speed_m_s": round(final_climb_v, 3),
            "final_lateral_drift_m": round(abs(plant.y), 4),
        }

        save_line_chart_svg(
            REPORT_DIR / "slope_02_rollback_recovery.svg",
            title="斜坡测试2：10°陡坡驻车防溜 -> 撤刹倒溜 -> 踩油门直接顶坡上行（2线霍尔+ZS-X11H）",
            x_label="时间 (s)",
            y_label="速度 (m/s) / 归一化PWM",
            series_list=[
                Series("实际车速 v (m/s)", ts, vs, "#2563eb", width=2.5),
                Series("规划参考车速 v_ref", ts, refs, "#059669", dashed=True, width=2.0),
                Series("左轮驱动 PWM", ts, pwms, "#ea580c", width=1.6),
            ],
            vlines=[
                (1.2, "撤刹模拟倒溜", "#dc2626"),
                (1.8, "倒溜中踩油门顶坡!", "#10b981"),
            ],
            hlines=[(0.0, "零速线 v=0", "#94a3b8"), (1.2, "上坡目标车速 1.2 m/s", "#64748b")],
        )

        self.assertLess(hold_drift, 0.01, "10°陡坡开启Auto-Hold驻车时应完全锁死不下滑")
        self.assertLess(min_rollback_v, -0.45, "对照组撤刹阶段应产生明显负向倒溜")
        self.assertLess(recover_t, 0.65, "倒溜中踩油门应在0.65秒内干脆顶停并转入正向上坡")
        self.assertAlmostEqual(final_climb_v, 1.2, delta=0.06, msg="应稳稳在10°陡坡上收敛到 1.2 m/s")

    def test_03_uphill_simultaneous_left_turn(self) -> None:
        """测试3：8° 上坡同时左打方向盘 +95°（系统1 + 系统2 + 2线霍尔全闭环爬坡过弯）。"""
        dt = 0.01
        s1_cfg = System1Config.for_hoverboard_8inch(wheelbase_m=0.55, track_width_m=0.42)
        s2_cfg = System2Config.for_esp32s3_zs_x11h_2wire(track_width_m=0.42)
        mapper = AckermannDiffMapper(s1_cfg)
        ctrl = DualWheelSpeedController(s2_cfg)
        prof_l = MotorDriverProfile.zs_x11h_hall(invert_wheel_mount=False)
        prof_r = MotorDriverProfile.zs_x11h_hall(invert_wheel_mount=True)
        hal_l = UniversalMotorDriverHAL(prof_l)
        hal_r = UniversalMotorDriverHAL(prof_r)

        plant = DiffCarPlant(
            VehiclePlantConfig(
                wheel_radius_m=0.10,
                track_width_m=0.42,
                encoder_ticks_per_rev=60.0,
                use_discrete_encoder=True,
                road_slope_deg=8.0,
            ),
            seed=2003,
        )
        left_s, right_s = TachometerSample(delta_ticks=0), TachometerSample(delta_ticks=0)
        cur_v = 0.0
        kappas_meas, kappas_target, inner_wheel_ws = [], [], []

        for i in range(450):  # 4.5s
            t = i * dt
            s1_out = mapper.compute(
                DriverInput(steering_wheel_deg=95.0, target_speed_m_s=1.1, throttle_active=True),
                current_speed_m_s=cur_v,
                dt=dt,
            )
            cmd = WheelSpeedCommand(s1_out.left_rad_s, s1_out.right_rad_s, DriveMode.DRIVE, t)
            s2_out = ctrl.step(cmd, left_s, right_s, dt, now_s=t)
            pl = hal_l.update(s2_out.pwm_left, s2_out.meas_left_rad_s, dt, s2_out.ref_left_rad_s)
            pr = hal_r.update(s2_out.pwm_right, s2_out.meas_right_rad_s, dt, s2_out.ref_right_rad_s)
            el, bl = _run_hal_to_plant(pl, prof_l)
            er, br = _run_hal_to_plant(pr, prof_r)
            st, left_s, right_s = plant.step(el, er, dt, brake_left=bl, brake_right=br)
            cur_v = s2_out.body_v_meas
            if i >= 220:
                kappas_meas.append(st.curvature)
                kappas_target.append(s1_out.curvature_1_m)
                inner_wheel_ws.append(st.omega_left)

        avg_k_meas = sum(kappas_meas) / len(kappas_meas)
        avg_k_tgt = sum(kappas_target) / len(kappas_target)
        kappa_err_pct = abs(avg_k_meas - avg_k_tgt) / max(1e-4, abs(avg_k_tgt)) * 100.0
        min_inner_w = min(inner_wheel_ws)

        METRICS_SLOPE["test_03_uphill_left_turn"] = {
            "slope_deg": 8.0,
            "target_curvature_1_m": round(avg_k_tgt, 4),
            "measured_curvature_1_m": round(avg_k_meas, 4),
            "curvature_error_pct": round(kappa_err_pct, 2),
            "min_inner_wheel_rad_s": round(min_inner_w, 2),
            "final_climb_speed_m_s": round(st.v_linear, 3),
        }

        self.assertGreater(min_inner_w, 3.0, "8°上坡左转时内侧轮不得失速或倒溜")
        self.assertLess(kappa_err_pct, 5.0, "上坡同时左转的稳态曲率跟踪误差应小于 5%")

    def test_04_ultrasonic_lidar_aeb_and_speed_cap_override(self) -> None:
        """测试4：超声波/激光雷达外部安全抢占接口（先限速 SPEED_CAP -> 突发障碍 HARD_AEB 急刹）。"""
        dt = 0.01
        s2_cfg = System2Config.for_esp32s3_zs_x11h_2wire(track_width_m=0.42)
        ctrl = DualWheelSpeedController(s2_cfg)
        prof_l = MotorDriverProfile.zs_x11h_hall(invert_wheel_mount=False)
        prof_r = MotorDriverProfile.zs_x11h_hall(invert_wheel_mount=True)
        hal_l = UniversalMotorDriverHAL(prof_l)
        hal_r = UniversalMotorDriverHAL(prof_r)

        plant = DiffCarPlant(
            VehiclePlantConfig(wheel_radius_m=0.10, track_width_m=0.42, encoder_ticks_per_rev=60.0, use_discrete_encoder=True),
            seed=2004,
        )
        left_s, right_s = TachometerSample(delta_ticks=0), TachometerSample(delta_ticks=0)
        v_before_cap, v_during_cap, aeb_stop_time = 0.0, 0.0, 99.0
        aeb_triggered_t = 3.2

        for i in range(450):
            t = i * dt
            # 驾驶员全程踩着 2.0 m/s 油门不松脚！
            cmd = WheelSpeedCommand(20.0, 20.0, DriveMode.DRIVE, t)
            if t < 1.8:
                ov = SafetyOverride(SafetyOverrideLevel.NONE)
            elif t < aeb_triggered_t:
                # 1.8s~3.2s：雷达前方 1.5m 发现行人，强行限速 0.7 m/s
                ov = SafetyOverride(SafetyOverrideLevel.SPEED_CAP, max_speed_m_s=0.7, reason="lidar_obstacle_1.5m")
            else:
                # 3.2s：超声波 < 0.35m 突发障碍，触发 HARD_AEB 满力电子刹车！
                ov = SafetyOverride(SafetyOverrideLevel.HARD_AEB, reason="ultrasonic_front<0.35m")

            out = ctrl.step(cmd, left_s, right_s, dt, now_s=t, safety_override=ov)
            brake_req = max(out.aeb_brake_strength, 1.0 if out.auto_hold_brake else 0.0)
            pl = hal_l.update(out.pwm_left, out.meas_left_rad_s, dt, out.ref_left_rad_s, force_brake_strength=brake_req)
            pr = hal_r.update(out.pwm_right, out.meas_right_rad_s, dt, out.ref_right_rad_s, force_brake_strength=brake_req)
            el, bl = _run_hal_to_plant(pl, prof_l)
            er, br = _run_hal_to_plant(pr, prof_r)
            st, left_s, right_s = plant.step(el, er, dt, brake_left=bl, brake_right=br)

            if abs(t - 1.75) < 0.01:
                v_before_cap = st.v_linear
            if abs(t - 3.15) < 0.01:
                v_during_cap = st.v_linear
            if t >= aeb_triggered_t and aeb_stop_time > 50.0 and abs(st.v_linear) < 0.03:
                aeb_stop_time = t - aeb_triggered_t

        METRICS_SLOPE["test_04_lidar_aeb_override"] = {
            "speed_before_cap_m_s": round(v_before_cap, 3),
            "speed_during_0.7_cap_m_s": round(v_during_cap, 3),
            "aeb_full_stop_time_s": round(aeb_stop_time, 3),
            "final_speed_after_aeb_m_s": round(st.v_linear, 4),
        }

        self.assertAlmostEqual(v_during_cap, 0.7, delta=0.06, msg="雷达 SPEED_CAP 应强制压低车速至 0.7 m/s")
        self.assertLess(aeb_stop_time, 0.55, "超声波 HARD_AEB 应在 0.55 秒内拉满 BRAKE 彻底刹停")
        self.assertLess(abs(st.v_linear), 0.02)


def run_all() -> bool:
    REPORT_DIR.mkdir(parents=True, exist_ok=True)
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(TestSlopeAndEsp32S3)
    runner = unittest.TextTestRunner(verbosity=2)
    result = runner.run(suite)
    (REPORT_DIR / "slope_esp32_metrics.json").write_text(
        json.dumps(METRICS_SLOPE, indent=2, ensure_ascii=False),
        encoding="utf-8",
    )
    print("\n=== 斜坡与ESP32-S3专项虚拟测试指标汇总 ===")
    print(json.dumps(METRICS_SLOPE, indent=2, ensure_ascii=False))
    return result.wasSuccessful()


if __name__ == "__main__":
    ok = run_all()
    sys.exit(0 if ok else 1)

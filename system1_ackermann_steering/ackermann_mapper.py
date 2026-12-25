"""系统1核心映射器：方向盘转角 -> 模拟阿克曼转向（含高中低速偏移与防翻车） -> 双轮目标转速。

与系统2完全解耦：
- 本模块不接触任何 PWM、PID、霍尔或编码器细节；
- 只负责根据底盘几何（可设轴距/轮距/轮径）、方向盘转角（或指定前轮转角）与车速，
  计算最自然、安全、好开的双轮目标转速，输出标准数据结构供任意底层执行器消费。
"""

from dataclasses import dataclass
import math
from typing import Optional

from .config import System1Config
from .steering_feel import SteeringFeelShaper, SteeringFeelState
from .dynamics_guard import HighSpeedDynamicsGuard, SafetyGuardResult


@dataclass
class DriverInput:
    """驾驶层输入（支持“方向盘转角 + 油门/目标车速”或“直接指定等效前轮转角”）。"""
    steering_wheel_deg: float = 0.0             # 方向盘转角（度，左正右负）
    throttle: Optional[float] = None            # 归一化油门 [-1.0, 1.0]（与 target_speed_m_s 二选一）
    target_speed_m_s: Optional[float] = None    # 直接指定的期望车速 (m/s)
    direct_front_wheel_deg: Optional[float] = None  # 若设置则直接按此等效前轮转角转向（度，左正右负）
    throttle_active: bool = True                # False 表示松开电门（通知系统2进入怠速/滑行保轨）
    brake_active: bool = False                  # True 表示主动刹车
    estop: bool = False                         # True 表示急停


@dataclass
class AckermannOutput:
    """系统1输出：双轮目标转速 + 完整转向几何与动力学诊断信息。"""
    left_rad_s: float
    right_rad_s: float
    left_rpm: float
    right_rpm: float
    target_body_v_m_s: float
    target_yaw_rate_rad_s: float
    effective_front_angle_deg: float
    effective_wheelbase_m: float
    curvature_1_m: float
    turning_radius_m: float                     # 直行时为 float('inf')
    speed_regime: str                           # "LOW" / "MID" / "HIGH"
    feel: SteeringFeelState
    safety: SafetyGuardResult
    recommended_mode: str                       # "drive" / "coast_idle" / "active_brake" / "estop"


class AckermannDiffMapper:
    """万向轮差动小车模拟常规阿克曼转向核心算法。"""

    def __init__(self, config: Optional[System1Config] = None) -> None:
        self.cfg = config or System1Config()
        self.feel_shaper = SteeringFeelShaper(self.cfg)
        self.safety_guard = HighSpeedDynamicsGuard(self.cfg)

    def reset(self) -> None:
        self.feel_shaper.reset()

    def set_geometry(
        self,
        wheelbase_m: Optional[float] = None,
        track_width_m: Optional[float] = None,
        wheel_radius_m: Optional[float] = None,
        cg_height_m: Optional[float] = None,
    ) -> None:
        """运行时动态修改轴距、轮距、轮径或重心高度（满足实时标定与体验切换）。"""
        if wheelbase_m is not None:
            if wheelbase_m <= 0.05:
                raise ValueError("轴距 wheelbase_m 必须大于 0.05m")
            self.cfg.wheelbase_m = float(wheelbase_m)
        if track_width_m is not None:
            if track_width_m <= 0.05:
                raise ValueError("轮距 track_width_m 必须大于 0.05m")
            self.cfg.track_width_m = float(track_width_m)
        if wheel_radius_m is not None:
            if wheel_radius_m <= 0.01:
                raise ValueError("轮半径 wheel_radius_m 必须大于 0.01m")
            self.cfg.wheel_radius_m = float(wheel_radius_m)
        if cg_height_m is not None:
            if cg_height_m <= 0.01:
                raise ValueError("重心高度 cg_height_m 必须大于 0.01m")
            self.cfg.cg_height_m = float(cg_height_m)

    def _classify_speed_regime(self, v_abs: float) -> str:
        if v_abs <= self.cfg.low_speed_threshold_m_s:
            return "LOW"
        if v_abs >= self.cfg.high_speed_threshold_m_s:
            return "HIGH"
        return "MID"

    def compute(
        self,
        driver: DriverInput,
        current_speed_m_s: float,
        dt: float = 0.01,
    ) -> AckermannOutput:
        """计算单步双轮目标转速。"""
        c = self.cfg

        # 1. 确定推荐运行模式（与系统2彻底通过模式码和目标转速解耦）
        if driver.estop:
            rec_mode = "estop"
        elif driver.brake_active:
            rec_mode = "active_brake"
        elif not driver.throttle_active:
            rec_mode = "coast_idle"
        else:
            rec_mode = "drive"

        # 2. 解析期望线速度
        if driver.target_speed_m_s is not None:
            desired_v = max(-c.max_reverse_speed_m_s, min(c.max_vehicle_speed_m_s, float(driver.target_speed_m_s)))
        elif driver.throttle is not None:
            th = max(-1.0, min(1.0, float(driver.throttle)))
            desired_v = th * (c.max_vehicle_speed_m_s if th >= 0.0 else c.max_reverse_speed_m_s)
        else:
            desired_v = 0.0

        if rec_mode in ("estop", "active_brake"):
            desired_v = 0.0

        # 3. 方向盘手感塑形（死区 + Expo + 随速可变转向比 + 阻尼）
        feel = self.feel_shaper.shape(
            steering_wheel_deg=driver.steering_wheel_deg,
            current_speed_m_s=current_speed_m_s,
            dt=dt,
            direct_front_wheel_deg=driver.direct_front_wheel_deg,
        )
        delta_rad = math.radians(feel.smoothed_front_wheel_deg)

        # 4. 高中低速自然阿克曼几何与不足转向偏移模型
        v_abs = abs(current_speed_m_s)
        regime = self._classify_speed_regime(v_abs)

        # 4a. 低速灵活虚拟轴距微缩：低速大舵角时略微缩小等效轴距，发挥万向轮底盘掉头灵活性
        low_frac = max(0.0, 1.0 - v_abs / max(0.1, c.low_speed_threshold_m_s))
        steer_frac = abs(feel.smoothed_front_wheel_deg) / max(1.0, c.max_front_wheel_deg)
        l_eff = c.wheelbase_m * (1.0 - c.low_speed_wheelbase_shrink * low_frac * steer_frac)

        # 4b. 纯几何阿克曼曲率 kappa_kin = tan(delta) / L_eff
        kappa_kin = math.tan(delta_rad) / max(0.05, l_eff)

        # 4c. 中高速自然不足转向偏移（2-DOF 自行车稳态特性）：
        #     kappa_nat = kappa_kin / (1 + K_us * v^2)
        #     当用户显式使用 direct_front_wheel_deg 精确指定转角且低速时几乎完全还原纯几何阿克曼；
        #     中高速时引入自然平滑的不足转向偏移，提升真实车辆操控感。
        understeer_factor = 1.0 + c.understeer_gradient_k * (v_abs * v_abs)
        kappa_natural = kappa_kin / understeer_factor

        # 5. 高速防侧翻 & 防侧滑动力学安全卫士
        safety = self.safety_guard.apply(
            desired_curvature=kappa_natural,
            desired_speed_m_s=desired_v,
            current_speed_m_s=current_speed_m_s,
        )
        kappa_final = safety.safe_curvature
        v_final = safety.safe_target_speed_m_s

        # 6. 电子差速器（Electronic Differential）运动学分配：车身 (v, kappa) -> 左右轮转速
        # 注意符号约定：
        # - 前进 (v > 0) + 左转 (delta > 0, kappa > 0) -> yaw_rate = v * kappa > 0 -> 右轮快、左轮慢
        # - 倒车 (v < 0) + 左打方向 (delta > 0, kappa > 0) -> yaw_rate = v * kappa < 0 -> 车尾向左摆（完全符合真车阿克曼几何！）
        yaw_rate = v_final * kappa_final if c.enable_reverse_ackermann_sign else abs(v_final) * kappa_final

        v_left = v_final - 0.5 * c.track_width_m * yaw_rate
        v_right = v_final + 0.5 * c.track_width_m * yaw_rate
        w_left = v_left / c.wheel_radius_m
        w_right = v_right / c.wheel_radius_m

        # 7. 单轮物理转速天花板保护（超限时同比例缩放双轮，绝不牺牲转弯曲率）
        peak_w = max(abs(w_left), abs(w_right))
        if peak_w > c.max_wheel_rad_s and peak_w > 1e-6:
            scale = c.max_wheel_rad_s / peak_w
            w_left *= scale
            w_right *= scale
            v_final *= scale
            yaw_rate *= scale

        rad_s_to_rpm = 60.0 / (2.0 * math.pi)
        effective_front_deg_after_guard = math.degrees(math.atan(kappa_final * l_eff))
        turn_radius = (1.0 / abs(kappa_final)) if abs(kappa_final) > 1e-5 else float("inf")

        return AckermannOutput(
            left_rad_s=w_left,
            right_rad_s=w_right,
            left_rpm=w_left * rad_s_to_rpm,
            right_rpm=w_right * rad_s_to_rpm,
            target_body_v_m_s=v_final,
            target_yaw_rate_rad_s=yaw_rate,
            effective_front_angle_deg=effective_front_deg_after_guard,
            effective_wheelbase_m=l_eff,
            curvature_1_m=kappa_final,
            turning_radius_m=turn_radius,
            speed_regime=regime,
            feel=feel,
            safety=safety,
            recommended_mode=rec_mode,
        )

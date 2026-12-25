"""方向盘转向手感塑形模块（Deadband + RC Expo + 随速可变转向比 + 阻尼速率滤波）。

设计目的：
让纯差动小车不再“一点方向就猛甩头”或“高速发贼不敢碰方向盘”，而是具备接近真车电动助力转向（EPS）的线性与韧性。
"""

from dataclasses import dataclass
import math
from .config import System1Config


@dataclass
class SteeringFeelState:
    """转向手感处理各阶段中间值（用于调试手感曲线和生成报告）。"""
    raw_steering_wheel_deg: float
    normalized_after_deadband: float
    normalized_after_expo: float
    speed_gain: float
    target_front_wheel_deg: float
    smoothed_front_wheel_deg: float


class SteeringFeelShaper:
    """方向盘转角 -> 平滑且随速自适应的等效前轮转角。"""

    def __init__(self, config: System1Config) -> None:
        self.cfg = config
        self._filtered_front_deg: float = 0.0
        self._initialized: bool = False

    def reset(self, front_wheel_deg: float = 0.0) -> None:
        self._filtered_front_deg = front_wheel_deg
        self._initialized = False

    def _smoothstep(self, x: float) -> float:
        """C1 连续平滑插值函数（比折线切换更顺滑，无手感突兀台阶）。"""
        t = max(0.0, min(1.0, x))
        return t * t * (3.0 - 2.0 * t)

    def compute_speed_gain(self, speed_m_s: float) -> float:
        """根据当前车速平滑计算随速转向增益（低速灵活 -> 中速忠实 -> 高速沉稳）。"""
        v = abs(speed_m_s)
        c = self.cfg
        if v <= c.low_speed_threshold_m_s:
            return c.low_speed_steering_gain
        if v >= c.high_speed_threshold_m_s:
            return c.high_speed_steering_gain

        # 低速到中速、中速到高速两段平滑过渡
        mid_v = 0.5 * (c.low_speed_threshold_m_s + c.high_speed_threshold_m_s)
        if v <= mid_v:
            frac = (v - c.low_speed_threshold_m_s) / max(1e-4, mid_v - c.low_speed_threshold_m_s)
            s = self._smoothstep(frac)
            return c.low_speed_steering_gain + s * (c.mid_speed_steering_gain - c.low_speed_steering_gain)

        frac = (v - mid_v) / max(1e-4, c.high_speed_threshold_m_s - mid_v)
        s = self._smoothstep(frac)
        return c.mid_speed_steering_gain + s * (c.high_speed_steering_gain - c.mid_speed_steering_gain)

    def shape(
        self,
        steering_wheel_deg: float,
        current_speed_m_s: float,
        dt: float,
        direct_front_wheel_deg: float | None = None,
    ) -> SteeringFeelState:
        """执行手感塑形。

        支持两种调用方式：
        1. 常规驾驶：传入方向盘转角 steering_wheel_deg（自动经过死区 + Expo + 随速可变转向比 + 阻尼）；
        2. 精确指定转向角度：传入 direct_front_wheel_deg（跳过方向盘死区与 Expo，直接按指定前轮角做平滑阻尼）。
        """
        c = self.cfg
        speed_gain = self.compute_speed_gain(current_speed_m_s)

        if direct_front_wheel_deg is not None:
            # 直接指定等效前轮转角模式（满足“可以指定转向角度”）
            clamped_front = max(
                -c.max_front_wheel_deg,
                min(c.max_front_wheel_deg, float(direct_front_wheel_deg)),
            )
            norm_db = clamped_front / max(1e-4, c.max_front_wheel_deg)
            norm_expo = norm_db
            target_front_deg = clamped_front
        else:
            # 1. 中心死区（连续重映射到 [0, 1]，离开死区无突跳）
            max_sw = max(1.0, c.max_steering_wheel_deg)
            db = max(0.0, min(c.steering_deadband_deg, max_sw * 0.5))
            sw_clamped = max(-max_sw, min(max_sw, float(steering_wheel_deg)))
            if abs(sw_clamped) <= db:
                norm_db = 0.0
            else:
                norm_db = math.copysign((abs(sw_clamped) - db) / (max_sw - db), sw_clamped)

            # 2. RC Expo 立方-线性混合手感：小角度微调细腻，大角度快速到位
            e = max(0.0, min(1.0, c.steering_expo))
            norm_expo = (1.0 - e) * norm_db + e * (norm_db ** 3)

            # 3. 乘以随速转向增益并映射至最大等效前轮角
            target_front_deg = norm_expo * c.max_front_wheel_deg * speed_gain
            target_front_deg = max(-c.max_front_wheel_deg, min(c.max_front_wheel_deg, target_front_deg))

        if not self._initialized or dt <= 0.0:
            self._filtered_front_deg = target_front_deg
            self._initialized = True
        else:
            # 4. 转向速率限幅 + 随速微调阻尼低通（高速转向阻尼略重，防止急打失控）
            v_ratio = min(1.0, abs(current_speed_m_s) / max(0.5, c.high_speed_threshold_m_s))
            effective_cutoff_hz = c.steering_lpf_cutoff_hz * (1.0 - 0.35 * v_ratio)
            tau = 1.0 / (2.0 * math.pi * max(1.0, effective_cutoff_hz))
            alpha = dt / (tau + dt)
            lpf_next = self._filtered_front_deg + alpha * (target_front_deg - self._filtered_front_deg)

            max_step = c.steering_rate_limit_deg_s * dt
            delta = max(-max_step, min(max_step, lpf_next - self._filtered_front_deg))
            self._filtered_front_deg += delta

        return SteeringFeelState(
            raw_steering_wheel_deg=steering_wheel_deg,
            normalized_after_deadband=norm_db,
            normalized_after_expo=norm_expo,
            speed_gain=speed_gain,
            target_front_wheel_deg=target_front_deg,
            smoothed_front_wheel_deg=self._filtered_front_deg,
        )

"""高速动力学安全卫士（防侧翻 SSF + 防侧滑摩擦圆 + 弯道协同降速）。

参考标准与开源先例：
- 汽车工程静态稳定因子 SSF = W / (2h)，侧倾载荷转移率 LTR = (2 * h * |a_y|) / (g * W)
- ArduPilot Rover `ATC_TURN_MAX_G` 横向加速度硬限幅
- 现代汽车 ESP / 弯道制动辅助（CBC）：超限时不仅收窄曲率，还协同适度降速以减少推头
"""

from dataclasses import dataclass
import math
from .config import System1Config


@dataclass
class SafetyGuardResult:
    """动力学安全卫士输出。"""
    safe_curvature: float
    safe_target_speed_m_s: float
    max_allowed_lat_accel_m_s2: float
    max_allowed_curvature: float
    predicted_lat_accel_m_s2: float
    predicted_ltr: float              # 预测载荷转移率（<1.0 不离地，推荐 <= 0.65）
    rollover_limit_m_s2: float
    slip_limit_m_s2: float
    curvature_clamped: bool
    speed_reduced: bool


class HighSpeedDynamicsGuard:
    """高速工况转向安全限幅与防翻车/防侧滑保护模块。"""

    G = 9.81

    def __init__(self, config: System1Config) -> None:
        self.cfg = config

    def compute_lat_accel_limits(self) -> tuple[float, float, float]:
        """计算三项横向加速度边界：(防翻车上限, 防侧滑上限, 最终生效上限)。"""
        c = self.cfg
        # 1. 静态侧翻阈值：a_y_crit = g * (W / (2 * h))
        ssf = c.track_width_m / max(0.02, 2.0 * c.cg_height_m)
        rollover_limit = c.rollover_safety_factor * self.G * ssf
        # 2. 轮胎侧向附着极限：a_y_slip = f_slip * mu * g
        slip_limit = c.slip_safety_factor * c.friction_mu * self.G
        # 3. 取最保守者并受舒适天花板约束
        effective_max = min(rollover_limit, slip_limit, c.comfort_max_lat_accel_m_s2)
        return rollover_limit, slip_limit, max(0.5, effective_max)

    def apply(
        self,
        desired_curvature: float,
        desired_speed_m_s: float,
        current_speed_m_s: float,
    ) -> SafetyGuardResult:
        """在当前车速下对期望曲率与期望车速施加动力学安全保护。"""
        c = self.cfg
        roll_lim, slip_lim, ay_max = self.compute_lat_accel_limits()

        # 取当前实测车速与目标车速中的较大值作为保守风险评估速度
        v_eval = max(abs(current_speed_m_s), abs(desired_speed_m_s))

        if not c.enable_high_speed_safety_guard or v_eval < 0.25:
            pred_ay = (v_eval ** 2) * abs(desired_curvature)
            pred_ltr = (2.0 * c.cg_height_m * pred_ay) / max(0.01, self.G * c.track_width_m)
            return SafetyGuardResult(
                safe_curvature=desired_curvature,
                safe_target_speed_m_s=desired_speed_m_s,
                max_allowed_lat_accel_m_s2=ay_max,
                max_allowed_curvature=float("inf"),
                predicted_lat_accel_m_s2=pred_ay,
                predicted_ltr=pred_ltr,
                rollover_limit_m_s2=roll_lim,
                slip_limit_m_s2=slip_lim,
                curvature_clamped=False,
                speed_reduced=False,
            )

        # 按当前实测车速先算瞬时防翻车曲率天花板：|kappa| <= ay_max / v_now^2
        v_now = max(0.25, abs(current_speed_m_s))
        kappa_max_now = ay_max / (v_now * v_now)
        raw_ay = (v_eval ** 2) * abs(desired_curvature)

        curvature_clamped = False
        speed_reduced = False
        safe_v = desired_speed_m_s
        safe_kappa = desired_curvature

        if raw_ay > ay_max and abs(desired_curvature) > 1e-4:
            # 1. 若开启弯道协同降速：温和拉低期望车速（防止高速急打方向严重推头冲出弯道）
            if c.enable_corner_speed_assist and abs(desired_speed_m_s) > 0.3:
                v_safe_for_curve = math.sqrt(ay_max / abs(desired_curvature))
                if v_safe_for_curve < abs(desired_speed_m_s):
                    # 按权重向安全过弯车速混合，避免突兀急刹
                    blended_mag = (
                        abs(desired_speed_m_s) * (1.0 - c.corner_speed_assist_gain)
                        + v_safe_for_curve * c.corner_speed_assist_gain
                    )
                    safe_v = math.copysign(max(0.3, blended_mag), desired_speed_m_s)
                    speed_reduced = True

            # 2. 无论是否降速，在当前实际车速 v_now 下必须硬性守住瞬时侧翻/侧滑曲率边界！
            v_guard = max(v_now, abs(safe_v))
            kappa_max_guard = ay_max / (v_guard * v_guard)
            if abs(safe_kappa) > kappa_max_guard:
                safe_kappa = math.copysign(kappa_max_guard, desired_curvature)
                curvature_clamped = True
        else:
            kappa_max_guard = kappa_max_now

        pred_ay = (max(v_now, abs(safe_v)) ** 2) * abs(safe_kappa)
        pred_ltr = (2.0 * c.cg_height_m * pred_ay) / max(0.01, self.G * c.track_width_m)

        return SafetyGuardResult(
            safe_curvature=safe_kappa,
            safe_target_speed_m_s=safe_v,
            max_allowed_lat_accel_m_s2=ay_max,
            max_allowed_curvature=kappa_max_guard,
            predicted_lat_accel_m_s2=pred_ay,
            predicted_ltr=pred_ltr,
            rollover_limit_m_s2=roll_lim,
            slip_limit_m_s2=slip_lim,
            curvature_clamped=curvature_clamped,
            speed_reduced=speed_reduced,
        )

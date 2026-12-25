"""车身任务空间匀加速曲线规划器（参考 ROS2 diff_drive_controller SpeedLimiter）。

核心思路（为什么不在单轮空间直接限加速度）：
- 如果左右两轮各自独立限加速度，弯道起步时低速轮会先到达目标、高速轮还在爬坡，
  导致加速前段两轮转速相同（走直线），后段才突然拐弯，轨迹彻底失真。
- 正确做法是把双轮目标先映射到车身线速度 v 和轨迹曲率 kappa（或角速度 omega_z）：
  1) 对线速度 v 实施严格的匀加速/S型加加速度限制；
  2) 同步保持或平滑过渡曲率 kappa；
  3) 再反算回左右轮参考转速，确保加速、减速、滑行全过程轨迹精准不跑偏！
"""

from dataclasses import dataclass
import math
from .config import System2Config


@dataclass
class ProfiledWheelTarget:
    """规划器输出的瞬时双轮参考目标与车身状态。"""
    left_rad_s: float
    right_rad_s: float
    left_accel_rad_s2: float
    right_accel_rad_s2: float
    body_linear_v: float
    body_linear_a: float
    body_yaw_rate: float
    curvature: float


class BodyMotionProfiler:
    """车身线速度匀加速（支持梯形/S曲线）+ 曲率保形同步规划器。"""

    def __init__(self, config: System2Config) -> None:
        self.cfg = config
        self.v: float = 0.0
        self.a: float = 0.0
        self.yaw_rate: float = 0.0
        self.curvature: float = 0.0
        self.prev_left_rad_s: float = 0.0
        self.prev_right_rad_s: float = 0.0

    def reset(self, left_rad_s: float = 0.0, right_rad_s: float = 0.0) -> None:
        r = self.cfg.wheel_radius_m
        w = self.cfg.track_width_m
        self.v = 0.5 * r * (left_rad_s + right_rad_s)
        self.a = 0.0
        self.yaw_rate = (r / w) * (right_rad_s - left_rad_s)
        self.curvature = self.yaw_rate / self.v if abs(self.v) > 0.05 else 0.0
        self.prev_left_rad_s = left_rad_s
        self.prev_right_rad_s = right_rad_s

    def sync_to_measured(self, meas_left_rad_s: float, meas_right_rad_s: float) -> None:
        """从松电门/急停切换时同步到真实车速，防止设定值跳变。"""
        self.reset(meas_left_rad_s, meas_right_rad_s)

    def _step_linear_speed(
        self,
        target_v: float,
        dt: float,
        max_accel: float,
        max_decel: float,
        max_jerk: float,
    ) -> tuple[float, float]:
        """推进线速度：支持纯匀加速（max_jerk<=0）与带加加速度限制的S型平滑曲线。"""
        dv = target_v - self.v
        if abs(dv) < 1e-6:
            self.v = target_v
            self.a = 0.0
            return self.v, self.a

        # 判断当前是“加速（绝对速度增大或换向起步）”还是“减速（向0靠近）”
        is_decelerating = (self.v * dv < 0.0) and (abs(target_v) < abs(self.v))
        accel_limit = max_decel if is_decelerating else max_accel

        if max_jerk <= 0.0:
            # 纯梯形匀加速曲线：加速度严格恒定，到点直接收敛
            max_step = accel_limit * dt
            if abs(dv) <= max_step:
                new_v = target_v
                new_a = (new_v - self.v) / dt
            else:
                new_a = math.copysign(accel_limit, dv)
                new_v = self.v + new_a * dt
            self.v = new_v
            self.a = new_a
            return self.v, self.a

        # S型曲线（梯形加速度）：通过剩余制动距离提前柔和收加速度，避免超调
        # 所需将当前加速度 a 归零的缓冲速度量：v_stop = a^2 / (2 * J)
        desired_a = math.copysign(accel_limit, dv)
        # 计算靠近目标时的收敛加速度边界：a_bound = sqrt(2 * J * |dv|)
        soft_a_bound = math.sqrt(2.0 * max_jerk * abs(dv))
        desired_a = math.copysign(min(accel_limit, soft_a_bound), dv)

        # 按最大 Jerk 限制加速度变化率
        max_da = max_jerk * dt
        da = max(-max_da, min(max_da, desired_a - self.a))
        new_a = self.a + da
        new_a = max(-accel_limit, min(accel_limit, new_a))

        new_v = self.v + new_a * dt
        # 防过冲锁定
        if (dv > 0.0 and new_v > target_v) or (dv < 0.0 and new_v < target_v):
            new_v = target_v
            new_a = 0.0

        self.v = new_v
        self.a = new_a
        return self.v, self.a

    def step_drive(
        self,
        cmd_left_rad_s: float,
        cmd_right_rad_s: float,
        dt: float,
        custom_decel: float | None = None,
    ) -> ProfiledWheelTarget:
        """正常驱动/主动减速模式：在车身空间规划匀加速并保形映射到双轮。"""
        r = self.cfg.wheel_radius_m
        w = self.cfg.track_width_m

        target_v = 0.5 * r * (cmd_left_rad_s + cmd_right_rad_s)
        target_yaw = (r / w) * (cmd_right_rad_s - cmd_left_rad_s)

        max_decel = custom_decel if custom_decel is not None else self.cfg.max_linear_decel_m_s2
        v, a = self._step_linear_speed(
            target_v=target_v,
            dt=dt,
            max_accel=self.cfg.max_linear_accel_m_s2,
            max_decel=max_decel,
            max_jerk=self.cfg.max_linear_jerk_m_s3,
        )

        # 判断是否为原地转向（目标线速度极小但角速度非零）
        if abs(target_v) < 0.03 and abs(v) < 0.05:
            max_dyaw = self.cfg.max_yaw_accel_rad_s2 * dt
            dyaw = max(-max_dyaw, min(max_dyaw, target_yaw - self.yaw_rate))
            self.yaw_rate += dyaw
            self.curvature = 0.0
        else:
            # 运动中采用曲率保形插值：先确定目标曲率，再按当前瞬时车速算出同步角速度
            if abs(target_v) >= 0.05:
                target_kappa = target_yaw / target_v
            else:
                # 目标减速归零时，默认保持当前曲率滑行/刹停，绝不歪车头
                target_kappa = self.curvature

            max_dkappa = self.cfg.max_curvature_rate_1_ms * dt
            dkappa = max(-max_dkappa, min(max_dkappa, target_kappa - self.curvature))
            self.curvature += dkappa

            desired_yaw = v * self.curvature
            max_dyaw = self.cfg.max_yaw_accel_rad_s2 * dt
            dyaw = max(-max_dyaw, min(max_dyaw, desired_yaw - self.yaw_rate))
            self.yaw_rate += dyaw

        return self._body_to_wheels(v, a, self.yaw_rate, self.curvature, dt)

    def step_coast_with_curvature(
        self,
        target_v: float,
        locked_curvature: float,
        coast_decel: float,
        dt: float,
    ) -> ProfiledWheelTarget:
        """松电门滑行/怠速保轨模式：锁定曲率 kappa，线速度柔和匀减速到 target_v。"""
        v, a = self._step_linear_speed(
            target_v=target_v,
            dt=dt,
            max_accel=coast_decel,
            max_decel=coast_decel,
            max_jerk=self.cfg.max_linear_jerk_m_s3,
        )
        self.curvature = locked_curvature
        self.yaw_rate = v * locked_curvature
        return self._body_to_wheels(v, a, self.yaw_rate, locked_curvature, dt)

    def _body_to_wheels(
        self,
        v: float,
        a: float,
        yaw_rate: float,
        curvature: float,
        dt: float,
    ) -> ProfiledWheelTarget:
        r = self.cfg.wheel_radius_m
        w = self.cfg.track_width_m

        v_left = v - 0.5 * w * yaw_rate
        v_right = v + 0.5 * w * yaw_rate
        w_left = v_left / r
        w_right = v_right / r

        # 单轮物理最大转速保护（若超限则同比例缩放，仍保持曲率不变）
        max_w = self.cfg.max_wheel_rad_s
        peak = max(abs(w_left), abs(w_right))
        if peak > max_w and peak > 1e-6:
            scale = max_w / peak
            w_left *= scale
            w_right *= scale
            v *= scale
            yaw_rate *= scale

        alpha_left = (w_left - self.prev_left_rad_s) / dt if dt > 0.0 else 0.0
        alpha_right = (w_right - self.prev_right_rad_s) / dt if dt > 0.0 else 0.0
        self.prev_left_rad_s = w_left
        self.prev_right_rad_s = w_right

        return ProfiledWheelTarget(
            left_rad_s=w_left,
            right_rad_s=w_right,
            left_accel_rad_s2=alpha_left,
            right_accel_rad_s2=alpha_right,
            body_linear_v=v,
            body_linear_a=a,
            body_yaw_rate=yaw_rate,
            curvature=curvature,
        )

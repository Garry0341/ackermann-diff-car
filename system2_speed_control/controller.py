"""系统2核心控制器：双轮速度闭环 + 交叉耦合同步 + 松电门怠速保轨 + 可靠性保护。

与系统1彻底解耦的边界：
- 输入：左/右轮目标转速（rad/s）+ 运行模式/电门状态 + 左右轮转速计样本
- 输出：左/右电机归一化 PWM 占空比（[-1.0, 1.0]）+ 完整遥测/故障状态
- 硬件假设：仅需 PWM 驱动输出 + 转速计反馈（无需 IMU、电流环或力矩传感器）
"""

from dataclasses import dataclass
from enum import Enum
import math
from typing import Optional

from .config import System2Config, DriveMode, IdleCoastMode
from .tachometer import WheelTachometer, TachometerSample
from .motion_profile import BodyMotionProfiler


class FaultState(str, Enum):
    """控制器故障状态码。"""
    OK = "ok"
    CMD_TIMEOUT = "cmd_timeout"                # 上层指令超时（安全滑行停机）
    LEFT_STALL_OR_TACH_FAULT = "left_fault"    # 左轮堵转或转速计断线
    RIGHT_STALL_OR_TACH_FAULT = "right_fault"  # 右轮堵转或转速计断线
    ESTOP_ACTIVE = "estop_active"              # 外部急停激活


@dataclass
class WheelSpeedCommand:
    """系统1 -> 系统2 的标准解耦指令接口。"""
    left_rad_s: float = 0.0
    right_rad_s: float = 0.0
    mode: DriveMode = DriveMode.DRIVE
    timestamp_s: Optional[float] = None

    @classmethod
    def from_rpm(
        cls,
        left_rpm: float,
        right_rpm: float,
        mode: DriveMode = DriveMode.DRIVE,
        timestamp_s: Optional[float] = None,
    ) -> "WheelSpeedCommand":
        factor = (2.0 * math.pi) / 60.0
        return cls(
            left_rad_s=left_rpm * factor,
            right_rad_s=right_rpm * factor,
            mode=mode,
            timestamp_s=timestamp_s,
        )


class SafetyOverrideLevel(str, Enum):
    """外部感知模块（超声波 / 激光雷达 / WebUI 急停）对运动学层的安全抢占等级。"""
    NONE = "none"                  # 无干预，完全听从驾驶员/系统1指令
    SPEED_CAP = "speed_cap"        # 前方预警限速（保持转向曲率不变，压低最高允许车速）
    SOFT_STOP = "soft_stop"        # 避障平滑刹停（保持曲率匀减速至停稳并自动驻车）
    HARD_AEB = "hard_aeb"          # 紧急主动制动（立刻撤油门 + 拉满 BRAKE 电子刹车！）


@dataclass
class SafetyOverride:
    """超声波 / 激光雷达 / 安全监控节点发给运动学控制器的标准抢占包（优先级高于驾驶员）。"""
    level: SafetyOverrideLevel = SafetyOverrideLevel.NONE
    max_speed_m_s: Optional[float] = None      # 仅 SPEED_CAP 生效时的最高允许车速 (m/s)
    reason: str = ""                           # 触发来源说明，如 "ultrasonic_front<0.4m" / "lidar_aeb"


@dataclass
class ControllerOutput:
    """系统2单步输出与核心遥测（便于调参、记录、WebUI显示与排错）。"""
    pwm_left: float
    pwm_right: float
    ref_left_rad_s: float
    ref_right_rad_s: float
    meas_left_rad_s: float
    meas_right_rad_s: float
    body_v_ref: float
    body_v_meas: float
    yaw_rate_ref: float
    yaw_rate_meas: float
    locked_curvature: float
    cc_compensation: float
    saturated: bool
    active_mode: DriveMode
    fault: FaultState
    auto_hold_brake: bool = False              # True 表示触发坡道电子驻车锁轮（送给 HAL 拉 BRAKE）
    aeb_brake_strength: float = 0.0            # >0 表示请求 HAL 直接施加外部/紧急主动刹车力度 [0~1]


class _SingleWheelPidLoop:
    """单轮抗饱和 PID + 速度/加速度/静摩擦前馈。"""

    def __init__(self, cfg: System2Config) -> None:
        self.cfg = cfg
        self.integrator: float = 0.0
        self.prev_meas: float = 0.0
        self._initialized: bool = False

    def reset(self, meas: float = 0.0) -> None:
        self.integrator = 0.0
        self.prev_meas = meas
        self._initialized = False

    def compute_raw(self, ref: float, accel_ref: float, meas: float, dt: float) -> float:
        """计算未饱和前的单轮期望 PWM（前馈 + P + I + 微分先行 D）。"""
        if not self._initialized:
            self.prev_meas = meas
            self._initialized = True

        err = ref - meas

        # 1. 前馈项（静摩擦死区补偿在极低速线性平滑过渡，避免零速抖动）
        if abs(ref) < 0.15:
            ks_term = self.cfg.ff_ks * (ref / 0.15)
        else:
            ks_term = math.copysign(self.cfg.ff_ks, ref)
        u_ff = self.cfg.ff_kv * ref + self.cfg.ff_ka * accel_ref + ks_term

        # 2. 比例项
        u_p = self.cfg.kp * err

        # 3. 微分先行项（只对测量值求导，避免目标速度变化产生微分尖峰）
        d_meas = (meas - self.prev_meas) / dt if dt > 0.0 else 0.0
        u_d = -self.cfg.kd * d_meas
        self.prev_meas = meas

        # 4. 积分项更新（先预积分，后续若饱和由 update_anti_windup 修正）
        self.integrator += self.cfg.ki * err * dt
        self.integrator = max(
            -self.cfg.integrator_limit,
            min(self.cfg.integrator_limit, self.integrator),
        )

        return u_ff + u_p + self.integrator + u_d

    def apply_anti_windup(self, u_unsat: float, u_sat: float, dt: float) -> None:
        """反计算抗饱和（Back-Calculation）：将饱和削减量回灌到积分器。"""
        if dt <= 0.0:
            return
        self.integrator += self.cfg.anti_windup_kb * (u_sat - u_unsat) * dt
        self.integrator = max(
            -self.cfg.integrator_limit,
            min(self.cfg.integrator_limit, self.integrator),
        )


class DualWheelSpeedController:
    """系统2主控制器：整合测速、匀加速规划、松电门怠速保轨、交叉耦合闭环与安全保护。"""

    def __init__(self, config: Optional[System2Config] = None) -> None:
        self.cfg = config or System2Config()
        self.left_tach = WheelTachometer(
            ticks_per_rev=self.cfg.encoder_ticks_per_rev,
            cutoff_hz=self.cfg.tach_lpf_cutoff_hz,
            max_slew_rad_s2=self.cfg.tach_max_slew_rad_s2,
        )
        self.right_tach = WheelTachometer(
            ticks_per_rev=self.cfg.encoder_ticks_per_rev,
            cutoff_hz=self.cfg.tach_lpf_cutoff_hz,
            max_slew_rad_s2=self.cfg.tach_max_slew_rad_s2,
        )
        self.profiler = BodyMotionProfiler(self.cfg)
        self.left_pid = _SingleWheelPidLoop(self.cfg)
        self.right_pid = _SingleWheelPidLoop(self.cfg)

        # 交叉耦合累积航向误差
        self._cc_heading_err_int: float = 0.0
        self._prev_profiled_curvature: float = 0.0
        # 滑行/怠速状态记忆
        self._in_coast_state: bool = False
        self._locked_curvature: float = 0.0
        self._filtered_meas_curvature: float = 0.0
        self._coast_direction: float = 1.0  # +1 前进滑行 / -1 倒车滑行
        self._coast_stopped: bool = False

        # PWM 速率限制记忆
        self._prev_pwm_left: float = 0.0
        self._prev_pwm_right: float = 0.0

        # 看门狗与堵转/测速故障检测计时器
        self._last_cmd_time_s: Optional[float] = None
        self._left_stall_timer_s: float = 0.0
        self._right_stall_timer_s: float = 0.0
        self.fault: FaultState = FaultState.OK

        # 坡道驻车（HSA）状态记忆
        self._auto_hold_engaged: bool = False
        self._hill_preload_timer_s: float = 0.0

    def reset(self) -> None:
        self.left_tach.reset()
        self.right_tach.reset()
        self.profiler.reset()
        self.left_pid.reset()
        self.right_pid.reset()
        self._cc_heading_err_int = 0.0
        self._prev_profiled_curvature = 0.0
        self._in_coast_state = False
        self._locked_curvature = 0.0
        self._filtered_meas_curvature = 0.0
        self._coast_direction = 1.0
        self._coast_stopped = False
        self._prev_pwm_left = 0.0
        self._prev_pwm_right = 0.0
        self._last_cmd_time_s = None
        self._left_stall_timer_s = 0.0
        self._right_stall_timer_s = 0.0
        self.fault = FaultState.OK
        self._auto_hold_engaged = False
        self._hill_preload_timer_s = 0.0

    def clear_fault(self) -> None:
        """人工确认排障后清除锁存故障。"""
        self.fault = FaultState.OK
        self._left_stall_timer_s = 0.0
        self._right_stall_timer_s = 0.0

    def step(
        self,
        cmd: WheelSpeedCommand,
        left_tach_sample: TachometerSample,
        right_tach_sample: TachometerSample,
        dt: float,
        now_s: Optional[float] = None,
        safety_override: Optional[SafetyOverride] = None,
    ) -> ControllerOutput:
        """执行单步控制周期（ESP32-S3 推荐 100Hz，dt=0.01s）。"""
        if dt <= 0.0:
            raise ValueError("dt 必须大于 0")

        # 1. 更新转速计反馈（支持 2线 Ha/Hb PCNT、3线霍尔或 SC 脉冲）
        meas_l = self.left_tach.update(left_tach_sample, dt)
        meas_r = self.right_tach.update(right_tach_sample, dt)
        r = self.cfg.wheel_radius_m
        w = self.cfg.track_width_m
        body_v_meas = 0.5 * r * (meas_l + meas_r)
        yaw_meas = (r / w) * (meas_r - meas_l)
        if abs(body_v_meas) > 0.10:
            raw_kappa = yaw_meas / body_v_meas
            # 6Hz 低通维护平滑曲率，避免松电门瞬间被单帧测速噪声锁偏
            alpha_k = dt / (0.026 + dt)
            self._filtered_meas_curvature += alpha_k * (raw_kappa - self._filtered_meas_curvature)

        # 2. 外部安全抢占仲裁（超声波 / 激光雷达 AEB 优先级永远高于驾驶员油门！）
        eff_cmd_l = cmd.left_rad_s
        eff_cmd_r = cmd.right_rad_s
        active_mode = cmd.mode
        if safety_override is not None and safety_override.level != SafetyOverrideLevel.NONE:
            if safety_override.level == SafetyOverrideLevel.HARD_AEB:
                self.left_pid.reset(meas_l)
                self.right_pid.reset(meas_r)
                self._cc_heading_err_int = 0.0
                self._prev_pwm_left = 0.0
                self._prev_pwm_right = 0.0
                self._auto_hold_engaged = True
                return ControllerOutput(
                    pwm_left=0.0,
                    pwm_right=0.0,
                    ref_left_rad_s=0.0,
                    ref_right_rad_s=0.0,
                    meas_left_rad_s=meas_l,
                    meas_right_rad_s=meas_r,
                    body_v_ref=0.0,
                    body_v_meas=body_v_meas,
                    yaw_rate_ref=0.0,
                    yaw_rate_meas=yaw_meas,
                    locked_curvature=0.0,
                    cc_compensation=0.0,
                    saturated=False,
                    active_mode=DriveMode.ACTIVE_BRAKE,
                    fault=self.fault,
                    auto_hold_brake=True,
                    aeb_brake_strength=1.0,
                )
            elif safety_override.level == SafetyOverrideLevel.SOFT_STOP:
                active_mode = DriveMode.ACTIVE_BRAKE
                eff_cmd_l, eff_cmd_r = 0.0, 0.0
            elif (
                safety_override.level == SafetyOverrideLevel.SPEED_CAP
                and safety_override.max_speed_m_s is not None
                and active_mode == DriveMode.DRIVE
            ):
                cmd_v = 0.5 * r * (eff_cmd_l + eff_cmd_r)
                cap = max(0.0, float(safety_override.max_speed_m_s))
                if abs(cmd_v) > cap and abs(cmd_v) > 1e-4:
                    # 避障限速时按等比例缩放双轮，不破坏原转弯避障弧线！
                    scale = cap / abs(cmd_v)
                    eff_cmd_l *= scale
                    eff_cmd_r *= scale

        # 2b. 安全状态机检查（急停 / 锁存故障 / 指令超时看门狗）
        if cmd.mode == DriveMode.ESTOP:
            self.fault = FaultState.ESTOP_ACTIVE
            return self._emergency_cutoff(meas_l, meas_r, body_v_meas, yaw_meas)

        if self.fault in (FaultState.LEFT_STALL_OR_TACH_FAULT, FaultState.RIGHT_STALL_OR_TACH_FAULT):
            return self._emergency_cutoff(meas_l, meas_r, body_v_meas, yaw_meas)

        if now_s is not None and cmd.timestamp_s is not None:
            self._last_cmd_time_s = cmd.timestamp_s
            if (now_s - self._last_cmd_time_s) > self.cfg.cmd_timeout_s:
                self.fault = FaultState.CMD_TIMEOUT
                active_mode = DriveMode.ACTIVE_BRAKE
            elif self.fault == FaultState.CMD_TIMEOUT:
                self.fault = FaultState.OK

        # 兼容开关：如果上层没有显式发 COAST_IDLE，但双轮指令全为 0 且开启自动滑行
        if (
            active_mode == DriveMode.DRIVE
            and self.cfg.zero_cmd_triggers_coast
            and abs(eff_cmd_l) < 1e-4
            and abs(eff_cmd_r) < 1e-4
            and abs(body_v_meas) > self.cfg.coast_stop_threshold_m_s
        ):
            active_mode = DriveMode.COAST_IDLE

        # 3. 轨迹与匀加速曲线规划（区分 正常驱动 / 松电门怠速保轨 / 主动刹车）
        if active_mode == DriveMode.COAST_IDLE:
            if not self._in_coast_state:
                # 刚松电门的瞬间：锁存当前真实行驶方向与轨迹曲率！
                self._in_coast_state = True
                self._coast_stopped = False
                self._coast_direction = 1.0 if body_v_meas >= -0.02 else -1.0
                if abs(body_v_meas) > 0.08:
                    # 锁存平滑去噪后的真实行驶曲率，消除单帧测速噪声引起的偏离
                    self._locked_curvature = self._filtered_meas_curvature
                else:
                    self._locked_curvature = self.profiler.curvature
                self.profiler.sync_to_measured(meas_l, meas_r)

            # 若配置允许滑行中接受方向盘微调曲率
            if self.cfg.coast_allow_steer_update and not self.cfg.coast_preserve_curvature:
                cmd_v = 0.5 * r * (eff_cmd_l + eff_cmd_r)
                cmd_yaw = (r / w) * (eff_cmd_r - eff_cmd_l)
                if abs(cmd_v) > 0.05:
                    self._locked_curvature = cmd_yaw / cmd_v

            if self.cfg.idle_coast_mode == IdleCoastMode.IDLE_CREEP:
                target_coast_v = self._coast_direction * abs(self.cfg.idle_target_speed_m_s)
                profiled = self.profiler.step_coast_with_curvature(
                    target_v=target_coast_v,
                    locked_curvature=self._locked_curvature,
                    coast_decel=self.cfg.coast_decel_m_s2,
                    dt=dt,
                )
            else:
                # COAST_TO_STOP：沿原轨迹柔和滑行至稳稳停下
                profiled = self.profiler.step_coast_with_curvature(
                    target_v=0.0,
                    locked_curvature=self._locked_curvature,
                    coast_decel=self.cfg.coast_decel_m_s2,
                    dt=dt,
                )
                if (
                    abs(profiled.body_linear_v) <= self.cfg.coast_stop_threshold_m_s
                    and abs(body_v_meas) <= self.cfg.coast_stop_threshold_m_s * 1.5
                ):
                    self._coast_stopped = True

            if self._coast_stopped:
                return self._standby_zero_output(meas_l, meas_r, body_v_meas, yaw_meas, active_mode)

        elif active_mode == DriveMode.ACTIVE_BRAKE:
            self._in_coast_state = False
            # 主动匀减速刹停：同样保持当前曲率不甩尾
            brake_kappa = yaw_meas / body_v_meas if abs(body_v_meas) > 0.08 else self.profiler.curvature
            profiled = self.profiler.step_coast_with_curvature(
                target_v=0.0,
                locked_curvature=brake_kappa,
                coast_decel=self.cfg.max_linear_decel_m_s2,
                dt=dt,
            )
            if abs(profiled.body_linear_v) < 0.02 and abs(body_v_meas) < 0.03:
                return self._standby_zero_output(meas_l, meas_r, body_v_meas, yaw_meas, active_mode)
        else:
            # 正常 DRIVE 模式
            if self._in_coast_state:
                self._in_coast_state = False
                self._coast_stopped = False
                self.profiler.sync_to_measured(meas_l, meas_r)

            # 坡道驻车（HSA）退出起步：如果刚从自动驻车切入给油，触发短暂预顶力矩防后溜
            wants_move = (abs(eff_cmd_l) > 0.05) or (abs(eff_cmd_r) > 0.05)
            cmd_v_now = 0.5 * r * (eff_cmd_l + eff_cmd_r)
            if self._auto_hold_engaged and wants_move:
                self._auto_hold_engaged = False
                self._hill_preload_timer_s = self.cfg.hill_start_preload_time_s
                if body_v_meas * cmd_v_now < 0.0:
                    self.profiler.reset(0.0, 0.0)
                else:
                    self.profiler.sync_to_measured(meas_l, meas_r)

            # 若正在斜坡倒溜（真实速度与指令方向相反），将规划器起点钳位在 0 速而非负速！
            # 这样 ref 保持与驾驶意图同向，不会误导 BLDC HAL 翻成倒车，PID 全力正向输出直接顶停再上坡！
            if wants_move and (body_v_meas * cmd_v_now < -0.05) and (self.profiler.v * cmd_v_now < 0.0):
                self.profiler.reset(0.0, 0.0)

            profiled = self.profiler.step_drive(eff_cmd_l, eff_cmd_r, dt)

            # 静止死区：若目标与当前速度均为零，清空积分并自动激活坡道电子驻车（Auto-Hold）
            if (
                abs(eff_cmd_l) < 1e-3
                and abs(eff_cmd_r) < 1e-3
                and abs(profiled.left_rad_s) < 0.05
                and abs(profiled.right_rad_s) < 0.05
                and abs(meas_l) < self.cfg.hill_hold_speed_threshold_rad_s
                and abs(meas_r) < self.cfg.hill_hold_speed_threshold_rad_s
            ):
                return self._standby_zero_output(meas_l, meas_r, body_v_meas, yaw_meas, active_mode)

        # 4. 单轮速度闭环计算（前馈 + 抗饱和 PID）
        u_left_raw = self.left_pid.compute_raw(
            ref=profiled.left_rad_s,
            accel_ref=profiled.left_accel_rad_s2,
            meas=meas_l,
            dt=dt,
        )
        u_right_raw = self.right_pid.compute_raw(
            ref=profiled.right_rad_s,
            accel_ref=profiled.right_accel_rad_s2,
            meas=meas_r,
            dt=dt,
        )

        # 坡道起步预顶力矩（HSA Preload）：刚松电子手刹的 80ms 内确保起步不低于正向预顶门限
        if self._hill_preload_timer_s > 0.0:
            self._hill_preload_timer_s = max(0.0, self._hill_preload_timer_s - dt)
            preload = self.cfg.hill_start_preload_pwm
            if abs(eff_cmd_l) > 0.05 and abs(u_left_raw) < preload:
                u_left_raw = math.copysign(preload, eff_cmd_l)
            if abs(eff_cmd_r) > 0.05 and abs(u_right_raw) < preload:
                u_right_raw = math.copysign(preload, eff_cmd_r)

        # 5. Koren-Borenstein 广义交叉耦合同步补偿（抗左右电机不对称与万向轮偏航扰动）
        u_cc = 0.0
        if self.cfg.enable_cross_coupling:
            # 关键物理设计：当进入运动状态且开启保比例去饱和时，若某侧受限导致实际线速度低于参考线速度，
            # 以当前实际线速度对应的目标曲率角速度（body_v_meas * curvature）作为同步基准，
            # 这样即使电池亏电或爬坡掉速，弯道曲率（转弯半径）依然精准锁定，绝不推头也不过转向！
            if abs(profiled.body_linear_v) > 0.15 and self.cfg.enable_pwm_desaturation:
                sync_yaw_ref = body_v_meas * profiled.curvature
            else:
                sync_yaw_ref = profiled.body_yaw_rate
            yaw_err = sync_yaw_ref - yaw_meas
            # 仅在曲率发生剧烈变化（主动大幅变道）时温和泄放旧航向记忆；
            # 直行、定半径过弯、松电门滑行期间不泄放，保证航向角零稳态漂移！
            kappa_rate = abs(profiled.curvature - self._prev_profiled_curvature) / dt
            self._prev_profiled_curvature = profiled.curvature
            dynamic_decay = self.cfg.cc_heading_decay_rate + (0.6 if kappa_rate > 0.35 else 0.0)
            decay = max(0.0, 1.0 - dynamic_decay * dt)
            self._cc_heading_err_int = self._cc_heading_err_int * decay + yaw_err * dt
            max_int = self.cfg.cc_integrator_limit / max(self.cfg.cc_ki, 1e-6)
            self._cc_heading_err_int = max(-max_int, min(max_int, self._cc_heading_err_int))

            u_cc = self.cfg.cc_kp * yaw_err + self.cfg.cc_ki * self._cc_heading_err_int
            # 协调推拉：若车身右偏不足（yaw_err > 0，需要更向左转/逆时针），右轮加速、左轮减速
            u_left_unsat = u_left_raw - u_cc
            u_right_unsat = u_right_raw + u_cc
        else:
            u_left_unsat = u_left_raw
            u_right_unsat = u_right_raw

        # 6. PWM 饱和保比例缩放（Desaturation）：防止外侧轮触顶导致差速丧失、弯道推头
        saturated = False
        max_pwm = self.cfg.max_pwm
        peak_u = max(abs(u_left_unsat), abs(u_right_unsat))
        if peak_u > max_pwm:
            saturated = True
            if self.cfg.enable_pwm_desaturation:
                # 扣除静摩擦死区后按等比例缩放：保持有效速度比 (omega_R / omega_L) 不变，从而严格保住弯道曲率！
                dead = self.cfg.ff_ks * 0.7
                eff_l = math.copysign(max(0.0, abs(u_left_unsat) - dead), u_left_unsat)
                eff_r = math.copysign(max(0.0, abs(u_right_unsat) - dead), u_right_unsat)
                peak_eff = max(abs(eff_l), abs(eff_r))
                avail_eff = max(1e-4, max_pwm - dead)
                if peak_eff > avail_eff:
                    scale = avail_eff / peak_eff
                    eff_l *= scale
                    eff_r *= scale
                u_left_sat = eff_l + (math.copysign(dead, u_left_unsat) if abs(u_left_unsat) > 1e-4 else 0.0)
                u_right_sat = eff_r + (math.copysign(dead, u_right_unsat) if abs(u_right_unsat) > 1e-4 else 0.0)
                u_left_sat = max(-max_pwm, min(max_pwm, u_left_sat))
                u_right_sat = max(-max_pwm, min(max_pwm, u_right_sat))
            else:
                u_left_sat = max(-max_pwm, min(max_pwm, u_left_unsat))
                u_right_sat = max(-max_pwm, min(max_pwm, u_right_unsat))
        else:
            u_left_sat = u_left_unsat
            u_right_sat = u_right_unsat

        # 7. PWM 变化率限幅（防止电流冲击与齿轮打齿）
        max_dpwm = self.cfg.pwm_slew_rate_per_s * dt
        pwm_left = max(
            self._prev_pwm_left - max_dpwm,
            min(self._prev_pwm_left + max_dpwm, u_left_sat),
        )
        pwm_right = max(
            self._prev_pwm_right - max_dpwm,
            min(self._prev_pwm_right + max_dpwm, u_right_sat),
        )
        self._prev_pwm_left = pwm_left
        self._prev_pwm_right = pwm_right

        # 8. 抗积分饱和回灌
        self.left_pid.apply_anti_windup(u_left_unsat, pwm_left, dt)
        self.right_pid.apply_anti_windup(u_right_unsat, pwm_right, dt)

        # 9. 堵转 / 转速计断线安全检测（防单侧失灵飞车打转）
        if self.cfg.enable_stall_protection:
            if (
                abs(pwm_left) >= self.cfg.stall_pwm_threshold
                and abs(meas_l) <= self.cfg.stall_speed_threshold_rad_s
            ):
                self._left_stall_timer_s += dt
            else:
                self._left_stall_timer_s = max(0.0, self._left_stall_timer_s - 2.0 * dt)

            if (
                abs(pwm_right) >= self.cfg.stall_pwm_threshold
                and abs(meas_r) <= self.cfg.stall_speed_threshold_rad_s
            ):
                self._right_stall_timer_s += dt
            else:
                self._right_stall_timer_s = max(0.0, self._right_stall_timer_s - 2.0 * dt)

            if self._left_stall_timer_s >= self.cfg.stall_detect_time_s:
                self.fault = FaultState.LEFT_STALL_OR_TACH_FAULT
                return self._emergency_cutoff(meas_l, meas_r, body_v_meas, yaw_meas)
            if self._right_stall_timer_s >= self.cfg.stall_detect_time_s:
                self.fault = FaultState.RIGHT_STALL_OR_TACH_FAULT
                return self._emergency_cutoff(meas_l, meas_r, body_v_meas, yaw_meas)

        return ControllerOutput(
            pwm_left=pwm_left,
            pwm_right=pwm_right,
            ref_left_rad_s=profiled.left_rad_s,
            ref_right_rad_s=profiled.right_rad_s,
            meas_left_rad_s=meas_l,
            meas_right_rad_s=meas_r,
            body_v_ref=profiled.body_linear_v,
            body_v_meas=body_v_meas,
            yaw_rate_ref=profiled.body_yaw_rate,
            yaw_rate_meas=yaw_meas,
            locked_curvature=self._locked_curvature if self._in_coast_state else profiled.curvature,
            cc_compensation=u_cc,
            saturated=saturated,
            active_mode=active_mode,
            fault=self.fault,
            auto_hold_brake=False,
            aeb_brake_strength=0.0,
        )

    def _standby_zero_output(
        self,
        meas_l: float,
        meas_r: float,
        body_v_meas: float,
        yaw_meas: float,
        active_mode: DriveMode,
    ) -> ControllerOutput:
        self.left_pid.reset(meas_l)
        self.right_pid.reset(meas_r)
        self._cc_heading_err_int = 0.0
        self._prev_profiled_curvature = 0.0
        self._prev_pwm_left = 0.0
        self._prev_pwm_right = 0.0
        hold = self.cfg.enable_hill_auto_hold
        self._auto_hold_engaged = hold
        return ControllerOutput(
            pwm_left=0.0,
            pwm_right=0.0,
            ref_left_rad_s=0.0,
            ref_right_rad_s=0.0,
            meas_left_rad_s=meas_l,
            meas_right_rad_s=meas_r,
            body_v_ref=0.0,
            body_v_meas=body_v_meas,
            yaw_rate_ref=0.0,
            yaw_rate_meas=yaw_meas,
            locked_curvature=0.0,
            cc_compensation=0.0,
            saturated=False,
            active_mode=active_mode,
            fault=self.fault,
            auto_hold_brake=hold,
            aeb_brake_strength=0.0,
        )

    def _emergency_cutoff(
        self,
        meas_l: float,
        meas_r: float,
        body_v_meas: float,
        yaw_meas: float,
    ) -> ControllerOutput:
        self.left_pid.reset(meas_l)
        self.right_pid.reset(meas_r)
        self._cc_heading_err_int = 0.0
        self._prev_profiled_curvature = 0.0
        self._prev_pwm_left = 0.0
        self._prev_pwm_right = 0.0
        return ControllerOutput(
            pwm_left=0.0,
            pwm_right=0.0,
            ref_left_rad_s=0.0,
            ref_right_rad_s=0.0,
            meas_left_rad_s=meas_l,
            meas_right_rad_s=meas_r,
            body_v_ref=0.0,
            body_v_meas=body_v_meas,
            yaw_rate_ref=0.0,
            yaw_rate_meas=yaw_meas,
            locked_curvature=0.0,
            cc_compensation=0.0,
            saturated=False,
            active_mode=DriveMode.ESTOP,
            fault=self.fault,
        )

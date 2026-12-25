"""PWM 硬件接口适配层（完全可选，保持核心算法与硬件寄存器解耦）。

覆盖两种常见硬件 PWM 形态：
1. 输入侧：若遥控接收机/电门脚踏板给的是标准 RC PWM 脉宽（1000~2000 us，中位 1500 us），
   将其干净解码为归一化电门/转向信号，并识别“松电门”进入怠速保轨模式；
2. 输出侧：将系统2输出的归一化占空比 [-1.0, 1.0] 转换为 H 桥驱动板所需的
   (方向引脚 DIR, 定时器占空比 CCR 计数)。
"""

from dataclasses import dataclass


@dataclass
class HBridgePwmOutput:
    """单路 H 桥驱动输出（适配 TB6612 / L298N / DRV8871 / BTN7971 等）。"""
    direction: int        # +1 正转, -1 反转, 0 停止
    duty_cycle: float     # 0.0 ~ 1.0
    timer_compare: int    # 映射后的单片机定时器 ARR 比较值


def to_hbridge_pwm(normalized_pwm: float, timer_period_arr: int = 1000) -> HBridgePwmOutput:
    """将 [-1.0, 1.0] 归一化控制量转换为方向 + 占空比 + 定时器 CCR 数值。"""
    clamped = max(-1.0, min(1.0, float(normalized_pwm)))
    if abs(clamped) < 1e-4:
        return HBridgePwmOutput(direction=0, duty_cycle=0.0, timer_compare=0)
    direction = 1 if clamped > 0.0 else -1
    duty = abs(clamped)
    return HBridgePwmOutput(
        direction=direction,
        duty_cycle=duty,
        timer_compare=int(round(duty * timer_period_arr)),
    )


class RcPwmMapper:
    """标准 RC 航模/车模接收机 PWM 脉宽（1000~2000 us）解码器。"""

    def __init__(
        self,
        min_us: float = 1000.0,
        center_us: float = 1500.0,
        max_us: float = 2000.0,
        deadband_us: float = 25.0,
        failsafe_min_us: float = 850.0,
        failsafe_max_us: float = 2150.0,
    ) -> None:
        self.min_us = min_us
        self.center_us = center_us
        self.max_us = max_us
        self.deadband_us = deadband_us
        self.failsafe_min_us = failsafe_min_us
        self.failsafe_max_us = failsafe_max_us

    def decode(self, pulse_us: float) -> tuple[float, bool]:
        """解码脉宽 -> (归一化值 [-1.0, 1.0], 信号是否有效)。"""
        if pulse_us < self.failsafe_min_us or pulse_us > self.failsafe_max_us:
            return 0.0, False

        delta = pulse_us - self.center_us
        if abs(delta) <= self.deadband_us:
            return 0.0, True

        if delta > 0.0:
            span = max(1.0, self.max_us - self.center_us - self.deadband_us)
            val = (delta - self.deadband_us) / span
        else:
            span = max(1.0, self.center_us - self.min_us - self.deadband_us)
            val = (delta + self.deadband_us) / span
        return max(-1.0, min(1.0, val)), True


@dataclass
class ZsX11fPins:
    """ZS-X11F 无感 BLDC 驱动板物理引脚控制输出。

    引脚极性严格对齐 ZS-X11F 实板说明：
    - pwm_duty: 接「控制输入」端（0~100% 占空比，兼容 3.3V/5V PWM，板载电位器旋到最小或断开）
    - dir_low_active: True 表示拉低 DIR 脚（反转），False 表示高电平/悬空（正转）
    - brake_low_active: True 表示拉低 BRAKE 脚（启动有源刹车），False 表示释放刹车
    - stop_low_active: True 表示拉低 STOP(SOTP) 脚（硬停止），False 表示允许运行
    """
    pwm_duty: float
    timer_compare: int
    dir_low_active: bool
    brake_low_active: bool
    stop_low_active: bool
    driver_dir_sign: int        # 当前驱动器实际生效方向（+1 正转 / -1 反转），可供 SC 解码器参考
    interlock_state: str        # "RUN" / "BRAKE_BEFORE_REVERSE" / "REVERSE_DEADTIME" / "STOPPED"


class ZsX11fBldcDriverAdapter:
    """ZS-X11F 无感三相 BLDC 驱动器专用安全适配层（含换向互锁与有源刹车协同）。

    为什么必须有这一层：
    - ZS-X11F 是无感方波驱动器，没有换向电流闭环。如果轮子正以 10 rad/s 前进时直接翻转 DIR 引脚，
      反电动势叠加电源电压会产生极大反向冲击电流，轻则触发堵转保护打嗝，重则直接烧毁 MOS 管！
    - 本适配器自动完成安全换向状态机：
      检测到指令方向与当前轮速方向相反 -> 立刻 PWM=0 并拉低 BRAKE 刹车 ->
      等待转速计确认 |omega| <= safe_reverse_omega -> 额外等待 reverse_deadtime_s 退磁死区 ->
      安全翻转 DIR 并释放 BRAKE 起步！
    """

    def __init__(
        self,
        timer_period_arr: int = 1000,
        invert_dir_pin: bool = False,
        safe_reverse_omega_rad_s: float = 0.45,
        reverse_deadtime_s: float = 0.08,
        min_kickstart_duty: float = 0.08,
        use_active_brake_on_decel: bool = True,
    ) -> None:
        self.timer_period_arr = int(timer_period_arr)
        self.invert_dir_pin = bool(invert_dir_pin)
        self.safe_reverse_omega_rad_s = max(0.05, float(safe_reverse_omega_rad_s))
        self.reverse_deadtime_s = max(0.01, float(reverse_deadtime_s))
        self.min_kickstart_duty = max(0.0, float(min_kickstart_duty))
        self.use_active_brake_on_decel = bool(use_active_brake_on_decel)

        self._active_dir: int = 1       # +1 正转, -1 反转
        self._state: str = "RUN"
        self._deadtime_accum_s: float = 0.0
        self._pending_target_dir: int = 1

    def reset(self) -> None:
        self._active_dir = 1
        self._state = "RUN"
        self._deadtime_accum_s = 0.0
        self._pending_target_dir = 1

    def _dir_to_pin(self, dir_sign: int) -> bool:
        """正转默认高电平(False)，反转默认拉低(True)，支持左右对称轮镜像取反。"""
        low_active = dir_sign < 0
        return (not low_active) if self.invert_dir_pin else low_active

    def update(
        self,
        normalized_pwm: float,
        meas_omega_rad_s: float,
        dt: float,
        ref_omega_rad_s: float | None = None,
        estop: bool = False,
        force_brake: bool = False,
    ) -> ZsX11fPins:
        """将系统2输出的 [-1.0, 1.0] PWM 转换为 ZS-X11F 安全的硬件引脚状态。

        关键工程细节：
        - 前进过程中 PID 为了微调降速可能输出微小负值（例如 -0.05），这绝不是“要倒车”，
          此时应把 PWM 降为 0（或在负值很大时短时启用 BRAKE 有源减速），严禁误触发 DIR 换向！
        - 只有当目标转速 ref_omega_rad_s 明确反向（或未提供 ref 时反向占空比显著超过门限）
          才进入安全换向互锁流程（刹停 -> 退磁死区 -> 翻 DIR -> 反向起步）。
        """
        if estop:
            self._state = "STOPPED"
            return ZsX11fPins(
                pwm_duty=0.0,
                timer_compare=0,
                dir_low_active=self._dir_to_pin(self._active_dir),
                brake_low_active=True,
                stop_low_active=True,
                driver_dir_sign=self._active_dir,
                interlock_state="STOPPED",
            )

        if force_brake:
            return ZsX11fPins(
                pwm_duty=0.0,
                timer_compare=0,
                dir_low_active=self._dir_to_pin(self._active_dir),
                brake_low_active=True,
                stop_low_active=False,
                driver_dir_sign=self._active_dir,
                interlock_state="BRAKE_HOLD",
            )

        u = max(-1.0, min(1.0, float(normalized_pwm)))

        # 判断真正的意图方向：优先以规划器目标转速 ref_omega_rad_s 为准，避免 PID 减速微调误翻 DIR
        if ref_omega_rad_s is not None and abs(ref_omega_rad_s) > 0.08:
            intent_dir = 1 if ref_omega_rad_s > 0.0 else -1
        elif abs(u) > 0.15:
            intent_dir = 1 if u > 0.0 else -1
        else:
            intent_dir = self._active_dir

        # 状态1：换向退磁死区等待
        if self._state == "REVERSE_DEADTIME":
            self._deadtime_accum_s += dt
            if self._deadtime_accum_s >= self.reverse_deadtime_s:
                self._active_dir = self._pending_target_dir
                self._state = "RUN"
            else:
                return ZsX11fPins(
                    pwm_duty=0.0,
                    timer_compare=0,
                    dir_low_active=self._dir_to_pin(self._active_dir),
                    brake_low_active=False,
                    stop_low_active=False,
                    driver_dir_sign=self._active_dir,
                    interlock_state="REVERSE_DEADTIME",
                )

        # 状态2：检测是否需要“安全换向互锁”
        need_dir_flip = intent_dir != self._active_dir
        if self._state == "BRAKE_BEFORE_REVERSE" and not need_dir_flip:
            # 刹车中途意图切回原方向，立刻恢复运行
            self._state = "RUN"

        if self._state == "BRAKE_BEFORE_REVERSE" or need_dir_flip:
            self._pending_target_dir = intent_dir
            # 如果真实转速还没降下来，绝对禁止翻 DIR！先关 PWM 并启动有源刹车
            if abs(meas_omega_rad_s) > self.safe_reverse_omega_rad_s:
                self._state = "BRAKE_BEFORE_REVERSE"
                return ZsX11fPins(
                    pwm_duty=0.0,
                    timer_compare=0,
                    dir_low_active=self._dir_to_pin(self._active_dir),
                    brake_low_active=self.use_active_brake_on_decel,
                    stop_low_active=False,
                    driver_dir_sign=self._active_dir,
                    interlock_state="BRAKE_BEFORE_REVERSE",
                )
            # 转速已安全归零，进入退磁死区等待后再切 DIR
            if self._active_dir != self._pending_target_dir:
                self._state = "REVERSE_DEADTIME"
                self._deadtime_accum_s = 0.0
                return ZsX11fPins(
                    pwm_duty=0.0,
                    timer_compare=0,
                    dir_low_active=self._dir_to_pin(self._active_dir),
                    brake_low_active=False,
                    stop_low_active=False,
                    driver_dir_sign=self._active_dir,
                    interlock_state="REVERSE_DEADTIME",
                )
            self._state = "RUN"

        # 状态3：正常运行期（同向驱动，或同向行驶中的轻微减速微调）
        if u * self._active_dir < 0.0:
            # 行进中 PID 给出反向减速请求（不翻 DIR）：轻度减速仅撤油门，重度减速拉有源刹车
            use_brake = self.use_active_brake_on_decel and (abs(u) >= 0.30) and (abs(meas_omega_rad_s) > 0.5)
            return ZsX11fPins(
                pwm_duty=0.0,
                timer_compare=0,
                dir_low_active=self._dir_to_pin(self._active_dir),
                brake_low_active=use_brake,
                stop_low_active=False,
                driver_dir_sign=self._active_dir,
                interlock_state="DECEL_BRAKE" if use_brake else "RUN",
            )

        duty = abs(u)
        if duty > 1e-4 and abs(meas_omega_rad_s) < 0.2 and duty < self.min_kickstart_duty:
            duty = self.min_kickstart_duty if duty > 0.03 else 0.0

        return ZsX11fPins(
            pwm_duty=duty,
            timer_compare=int(round(duty * self.timer_period_arr)),
            dir_low_active=self._dir_to_pin(self._active_dir),
            brake_low_active=False,
            stop_low_active=False,
            driver_dir_sign=self._active_dir,
            interlock_state="RUN",
        )

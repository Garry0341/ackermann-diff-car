"""通用电机驱动硬件抽象层（HAL）+ SC神秘接口逆向标定 + 速度仪表盘遥测。

设计目标（“换各种鬼驱动，核心算法一行不改”）：
- 把不同驱动板五花八门的引脚极性（DIR高低有效、BRAKE高低有效/线性刹车、STOP使能、
  是否需要过零安全换向互锁、最低起转占空比）全部封装在 `MotorDriverProfile` 档案里；
- 内置 4 套开箱即用预设档案：
  1. `zs_x11h_hall()`       ：红色 DC 6-60V 400W 有霍尔板（支持 2.5-5V 线性 BRAKE + 零速强扭）
  2. `zs_x11f_sensorless()` ：黄色 DC 5-50V 380W 无霍尔板（低有效开关 BRAKE + 防打嗝门限）
  3. `generic_hbridge()`    ：普通有刷/双向 H 桥（TB6612 / BTN7971 等）
  4. `foc_bridge()`         ：未来升级 ODrive / VESC / 手搓小 FOC 预留接口
- 附带：
  - `ScMysteryPortCalibrator`：手转 N 圈一键逆向标定无技术支持的 `SC` 转速脉冲接口；
  - `SpeedometerDisplay`：输出实时车速 (m/s & km/h)、双轮 RPM、里程、过弯半径与侧翻风险百分比，
    可直接驱动 OLED / 串口屏 / 网页仪表盘。
"""

from dataclasses import dataclass
import math
from typing import Optional


@dataclass
class MotorDriverProfile:
    """电机驱动板硬件特征档案（切换不同驱动板只需替换此档案）。"""
    name: str
    has_hall_commutation: bool = True
    # 引脚电平极性定义（True=低电平有效，False=高电平有效）
    dir_active_low: bool = True             # True: 反转拉低 DIR，正转高电平/悬空
    brake_active_low: bool = False          # 注意：ZS-X11H 高有效(False)，ZS-X11F 低有效(True)！
    brake_is_proportional: bool = True      # True: BRAKE 支持 0~100% 模拟/PWM 线性调力（ZS-X11H 特性）
    stop_active_low: bool = True            # True: 拉低 STOP 停机，高电平允许运行
    # 换向与起转保护特性
    require_zero_speed_reversal: bool = True
    safe_reverse_omega_rad_s: float = 0.45
    reverse_deadtime_s: float = 0.06
    # 有霍尔驱动器在斜坡低速倒溜时（例如 |meas| <= 12 rad/s ≈ 1.2 m/s），
    # 允许直接施加正向驱动力矩像两轮电动车一样“顶停再上坡”，避免在坡上等刹停死锁！
    hill_recovery_max_rollback_rad_s: float = 0.0
    min_kickstart_duty: float = 0.03
    pwm_freq_hz: int = 10000                # 推荐 PWM 频率（ZS-X11H 标称 50Hz-20kHz）
    invert_wheel_mount: bool = False        # 差动小车左右轮镜像安装时，其中一侧设为 True

    @classmethod
    def zs_x11h_hall(cls, invert_wheel_mount: bool = False) -> "MotorDriverProfile":
        """红色 DC 6-60V 400W 有霍尔驱动板（ZS-X11H）档案。
        要点：
        - 接 P/G 外接 PWM（2.5-5V，50Hz-20kHz），蓝色电位器调到最小并短接板载 PWM 短接点；
        - DIR / STOP 低电平有效；
        - BRAKE 为高电平有效（2.5V-5V，电压/占空比越高刹车力度越大！）。
        """
        return cls(
            name="ZS-X11H (6-60V 400W 有霍尔)",
            has_hall_commutation=True,
            dir_active_low=True,
            brake_active_low=False,
            brake_is_proportional=True,
            stop_active_low=True,
            require_zero_speed_reversal=True,
            safe_reverse_omega_rad_s=0.45,
            reverse_deadtime_s=0.05,
            hill_recovery_max_rollback_rad_s=12.0,  # 有霍尔红板支持 <=1.2m/s 低速溜坡直接正向给油顶上去！
            min_kickstart_duty=0.02,        # 有霍尔零速平稳，起转死区极小
            pwm_freq_hz=12000,
            invert_wheel_mount=invert_wheel_mount,
        )

    @classmethod
    def zs_x11f_sensorless(cls, invert_wheel_mount: bool = False) -> "MotorDriverProfile":
        """黄色 DC 5-50V 380W 无霍尔驱动板（ZS-X11F）档案。
        要点：
        - DIR / BRAKE / STOP 全部低电平有效；
        - 无感起步需更高起转门限与稍长退磁死区。
        """
        return cls(
            name="ZS-X11F (5-50V 380W 无霍尔)",
            has_hall_commutation=False,
            dir_active_low=True,
            brake_active_low=True,
            brake_is_proportional=False,
            stop_active_low=True,
            require_zero_speed_reversal=True,
            safe_reverse_omega_rad_s=0.45,
            reverse_deadtime_s=0.08,
            min_kickstart_duty=0.08,
            pwm_freq_hz=10000,
            invert_wheel_mount=invert_wheel_mount,
        )

    @classmethod
    def generic_hbridge(cls, invert_wheel_mount: bool = False) -> "MotorDriverProfile":
        """通用双象限有刷/双向 H 桥（无换向死区互锁限制）。"""
        return cls(
            name="Generic H-Bridge",
            has_hall_commutation=True,
            dir_active_low=False,
            brake_active_low=False,
            brake_is_proportional=False,
            stop_active_low=False,
            require_zero_speed_reversal=False,
            safe_reverse_omega_rad_s=0.0,
            reverse_deadtime_s=0.0,
            min_kickstart_duty=0.02,
            pwm_freq_hz=16000,
            invert_wheel_mount=invert_wheel_mount,
        )

    @classmethod
    def foc_bridge(cls, invert_wheel_mount: bool = False) -> "MotorDriverProfile":
        """FOC 驱动器（如 VESC / ODrive / 平衡车主板 FOC 固件）统一抽象接口。"""
        return cls(
            name="FOC Bidirectional Driver",
            has_hall_commutation=True,
            dir_active_low=False,
            brake_active_low=False,
            brake_is_proportional=True,
            stop_active_low=False,
            require_zero_speed_reversal=False,
            safe_reverse_omega_rad_s=0.0,
            reverse_deadtime_s=0.0,
            min_kickstart_duty=0.0,
            pwm_freq_hz=20000,
            invert_wheel_mount=invert_wheel_mount,
        )


@dataclass
class DriverPinCommand:
    """统一物理引脚输出（直接映射到单片机 GPIO + 定时器 PWM CCR）。"""
    pwm_duty: float               # 油门通道占空比 [0.0, 1.0]
    pwm_ccr: int                  # 对应定时器比较寄存器值
    dir_gpio_high: bool           # DIR 引脚输出电平（True=高电平 3.3V/5V，False=低电平 GND）
    brake_gpio_high: bool         # BRAKE 引脚数字电平（已自动处理高低有效极性！）
    brake_duty: float             # 线性刹车力度 [0.0, 1.0]（ZS-X11H 可接 DAC/RC滤波PWM 实现线性刹车）
    stop_gpio_high: bool          # STOP 引脚数字电平（已自动处理高低有效极性！）
    active_dir_sign: int          # 当前驱动板实际生效的逻辑方向（+1/-1），供 SC 无方向测速参考
    interlock_state: str          # "RUN" / "DECEL_BRAKE" / "BRAKE_BEFORE_REVERSE" / "REVERSE_DEADTIME" / "STOPPED"


class UniversalMotorDriverHAL:
    """统一驱动板硬件抽象执行器（屏蔽 ZS-X11H / ZS-X11F / H桥 / FOC 一切底层差异）。"""

    def __init__(self, profile: MotorDriverProfile, timer_period_arr: int = 1000) -> None:
        self.profile = profile
        self.timer_period_arr = int(timer_period_arr)
        self._active_dir: int = 1
        self._pending_dir: int = 1
        self._state: str = "RUN"
        self._deadtime_s: float = 0.0

    def reset(self) -> None:
        self._active_dir = 1
        self._pending_dir = 1
        self._state = "RUN"
        self._deadtime_s = 0.0

    def _encode_dir_gpio(self, logic_dir: int) -> bool:
        """返回 DIR 引脚是否输出高电平。"""
        physical_rev = (logic_dir < 0) ^ self.profile.invert_wheel_mount
        # 若 dir_active_low=True，反转拉低(False)，正转拉高(True)
        return (not physical_rev) if self.profile.dir_active_low else physical_rev

    def _encode_active_gpio(self, active: bool, active_low: bool) -> bool:
        """把逻辑使能（active=True）转换为实际引脚电平（True=高电平）。"""
        return (not active) if active_low else active

    def update(
        self,
        normalized_pwm: float,
        meas_omega_rad_s: float,
        dt: float,
        ref_omega_rad_s: Optional[float] = None,
        estop: bool = False,
        force_brake_strength: float = 0.0,
    ) -> DriverPinCommand:
        """将系统2标准 [-1.0, 1.0] 控制量编译为当前驱动板绝对安全的物理引脚指令。"""
        p = self.profile
        u = max(-1.0, min(1.0, float(normalized_pwm)))

        if estop:
            self._state = "STOPPED"
            return DriverPinCommand(
                pwm_duty=0.0,
                pwm_ccr=0,
                dir_gpio_high=self._encode_dir_gpio(self._active_dir),
                brake_gpio_high=self._encode_active_gpio(True, p.brake_active_low),
                brake_duty=1.0,
                stop_gpio_high=self._encode_active_gpio(True, p.stop_active_low),
                active_dir_sign=self._active_dir,
                interlock_state="STOPPED",
            )

        if force_brake_strength > 1e-3:
            b = min(1.0, float(force_brake_strength))
            return DriverPinCommand(
                pwm_duty=0.0,
                pwm_ccr=0,
                dir_gpio_high=self._encode_dir_gpio(self._active_dir),
                brake_gpio_high=self._encode_active_gpio(True, p.brake_active_low),
                brake_duty=b if p.brake_is_proportional else 1.0,
                stop_gpio_high=self._encode_active_gpio(False, p.stop_active_low),
                active_dir_sign=self._active_dir,
                interlock_state="DECEL_BRAKE",
            )

        # 不需要过零互锁的双象限驱动（H桥 / FOC）：直接双向输出
        if not p.require_zero_speed_reversal:
            self._active_dir = 1 if u >= 0.0 else -1
            duty = abs(u)
            return DriverPinCommand(
                pwm_duty=duty,
                pwm_ccr=int(round(duty * self.timer_period_arr)),
                dir_gpio_high=self._encode_dir_gpio(self._active_dir),
                brake_gpio_high=self._encode_active_gpio(False, p.brake_active_low),
                brake_duty=0.0,
                stop_gpio_high=self._encode_active_gpio(False, p.stop_active_low),
                active_dir_sign=self._active_dir,
                interlock_state="RUN",
            )

        # --- 单向 DIR+PWM BLDC 驱动器（ZS-X11H / ZS-X11F）换向安全互锁状态机 ---
        if ref_omega_rad_s is not None and abs(ref_omega_rad_s) > 0.08:
            intent_dir = 1 if ref_omega_rad_s > 0.0 else -1
        elif abs(u) > 0.15:
            intent_dir = 1 if u > 0.0 else -1
        else:
            intent_dir = self._active_dir

        if self._state == "REVERSE_DEADTIME":
            self._deadtime_s += dt
            if self._deadtime_s >= p.reverse_deadtime_s:
                self._active_dir = self._pending_dir
                self._state = "RUN"
            else:
                return DriverPinCommand(
                    pwm_duty=0.0,
                    pwm_ccr=0,
                    dir_gpio_high=self._encode_dir_gpio(self._active_dir),
                    brake_gpio_high=self._encode_active_gpio(False, p.brake_active_low),
                    brake_duty=0.0,
                    stop_gpio_high=self._encode_active_gpio(False, p.stop_active_low),
                    active_dir_sign=self._active_dir,
                    interlock_state="REVERSE_DEADTIME",
                )

        need_flip = intent_dir != self._active_dir
        if self._state == "BRAKE_BEFORE_REVERSE" and not need_flip:
            self._state = "RUN"

        if self._state == "BRAKE_BEFORE_REVERSE" or need_flip:
            self._pending_dir = intent_dir
            # 有霍尔驱动器特权：若真实轮速方向与当前想要前进的方向相反（例如斜坡低速后溜 meas<0, intent=+1），
            # 且倒溜速度低于安全顶坡门限，允许直接安全切方向输出顶坡力矩（类似两轮电动车给油直接上坡）！
            is_low_speed_rollback = (
                p.has_hall_commutation
                and p.hill_recovery_max_rollback_rad_s > 0.0
                and (meas_omega_rad_s * intent_dir < 0.0)
                and (abs(meas_omega_rad_s) <= p.hill_recovery_max_rollback_rad_s)
            )
            if abs(meas_omega_rad_s) > p.safe_reverse_omega_rad_s and not is_low_speed_rollback:
                self._state = "BRAKE_BEFORE_REVERSE"
                # ZS-X11H 支持线性刹车：按当前车速自适应刹车力度，平稳不抱死！
                brake_strength = min(1.0, max(0.35, abs(meas_omega_rad_s) / 15.0)) if p.brake_is_proportional else 1.0
                return DriverPinCommand(
                    pwm_duty=0.0,
                    pwm_ccr=0,
                    dir_gpio_high=self._encode_dir_gpio(self._active_dir),
                    brake_gpio_high=self._encode_active_gpio(True, p.brake_active_low),
                    brake_duty=brake_strength,
                    stop_gpio_high=self._encode_active_gpio(False, p.stop_active_low),
                    active_dir_sign=self._active_dir,
                    interlock_state="BRAKE_BEFORE_REVERSE",
                )
            if self._active_dir != self._pending_dir:
                self._state = "REVERSE_DEADTIME"
                self._deadtime_s = 0.0
                return DriverPinCommand(
                    pwm_duty=0.0,
                    pwm_ccr=0,
                    dir_gpio_high=self._encode_dir_gpio(self._active_dir),
                    brake_gpio_high=self._encode_active_gpio(False, p.brake_active_low),
                    brake_duty=0.0,
                    stop_gpio_high=self._encode_active_gpio(False, p.stop_active_low),
                    active_dir_sign=self._active_dir,
                    interlock_state="REVERSE_DEADTIME",
                )
            self._state = "RUN"

        # 同向行驶中的减速微调：不翻 DIR；仅在需要显著减速时柔和介入线性刹车，避免轻度降速误急刹
        if u * self._active_dir < 0.0:
            neg_mag = abs(u)
            if p.brake_is_proportional and neg_mag > 0.26 and abs(meas_omega_rad_s) > 0.4:
                return DriverPinCommand(
                    pwm_duty=0.0,
                    pwm_ccr=0,
                    dir_gpio_high=self._encode_dir_gpio(self._active_dir),
                    brake_gpio_high=self._encode_active_gpio(True, p.brake_active_low),
                    brake_duty=min(0.85, (neg_mag - 0.22) * 1.1),
                    stop_gpio_high=self._encode_active_gpio(False, p.stop_active_low),
                    active_dir_sign=self._active_dir,
                    interlock_state="DECEL_BRAKE",
                )
            use_switch_brake = (not p.brake_is_proportional) and (neg_mag >= 0.35) and (abs(meas_omega_rad_s) > 0.5)
            return DriverPinCommand(
                pwm_duty=0.0,
                pwm_ccr=0,
                dir_gpio_high=self._encode_dir_gpio(self._active_dir),
                brake_gpio_high=self._encode_active_gpio(use_switch_brake, p.brake_active_low),
                brake_duty=1.0 if use_switch_brake else 0.0,
                stop_gpio_high=self._encode_active_gpio(False, p.stop_active_low),
                active_dir_sign=self._active_dir,
                interlock_state="DECEL_BRAKE" if use_switch_brake else "RUN",
            )

        duty = abs(u)
        if duty > 1e-4 and abs(meas_omega_rad_s) < 0.2 and duty < p.min_kickstart_duty:
            duty = p.min_kickstart_duty if duty > 0.025 else 0.0

        return DriverPinCommand(
            pwm_duty=duty,
            pwm_ccr=int(round(duty * self.timer_period_arr)),
            dir_gpio_high=self._encode_dir_gpio(self._active_dir),
            brake_gpio_high=self._encode_active_gpio(False, p.brake_active_low),
            brake_duty=0.0,
            stop_gpio_high=self._encode_active_gpio(False, p.stop_active_low),
            active_dir_sign=self._active_dir,
            interlock_state="RUN",
        )


@dataclass
class ScCalibrationResult:
    """SC 神秘转速接口标定结果。"""
    measured_pulses_per_rev: float
    inferred_mode: str
    recommended_encoder_ticks_per_rev: float


class ScMysteryPortCalibrator:
    """ZS-X11H / ZS-X11F 底部“预留 SC 转速脉冲口”一键逆向标定器。

    实车标定方法（30 秒搞定）：
    1. 车轮架空，用白漆笔在轮胎侧面画一道基准线；
    2. 上电（不给油，或极慢点动）用手匀速将轮子整整转动 N 圈（推荐 N=5 圈）；
    3. 把单片机外部中断数到的 SC 上升沿总数 `total_pulses` 传入本函数，
       立即得到精确每圈脉冲数，直接填进 `System2Config.encoder_ticks_per_rev`！
    """

    @staticmethod
    def calibrate(total_sc_pulses: int, known_wheel_revolutions: float, pole_pairs: int = 15) -> ScCalibrationResult:
        if known_wheel_revolutions <= 0.0 or total_sc_pulses <= 0:
            raise ValueError("脉冲数与旋转圈数必须大于 0")
        ppr = total_sc_pulses / known_wheel_revolutions
        ratio = ppr / max(1, pole_pairs)
        if abs(ratio - 1.0) < 0.15:
            mode = f"1x 极对数单相脉冲 (JY01 常见每电周期1脉，{pole_pairs} PPR)"
            rec = float(pole_pairs)
        elif abs(ratio - 3.0) < 0.25:
            mode = f"3x 极对数三相合成脉冲 (JY01 常见每电周期3脉，{3 * pole_pairs} PPR)"
            rec = float(3 * pole_pairs)
        elif abs(ratio - 6.0) < 0.35:
            mode = f"6x 极对数全边沿换相脉冲 (完整6步霍尔，{6 * pole_pairs} PPR)"
            rec = float(6 * pole_pairs)
        else:
            mode = f"非标准倍频 (实测 {ppr:.2f} 脉冲/圈，直接使用实测值)"
            rec = round(ppr, 2)
        return ScCalibrationResult(
            measured_pulses_per_rev=round(ppr, 2),
            inferred_mode=mode,
            recommended_encoder_ticks_per_rev=rec,
        )


@dataclass
class SpeedometerReading:
    """实时仪表盘速度显示数据结构体（适配 OLED / 串口屏 / 手机网页遥测）。"""
    speed_m_s: float
    speed_km_h: float
    left_rpm: float
    right_rpm: float
    yaw_rate_deg_s: float
    turning_radius_m: float
    trip_odometer_m: float
    lateral_g: float
    rollover_risk_pct: float        # 0%~100%，超过 65% 提示高速过弯风险


class SpeedometerDisplay:
    """基于双轮转速计反馈的实时车速/RPM/里程/侧翻预警显示器。"""

    def __init__(
        self,
        wheel_radius_m: float = 0.10,
        track_width_m: float = 0.42,
        cg_height_m: float = 0.22,
        display_lpf_hz: float = 5.0,
    ) -> None:
        self.wheel_radius_m = wheel_radius_m
        self.track_width_m = track_width_m
        self.cg_height_m = cg_height_m
        self.display_lpf_hz = display_lpf_hz
        self.trip_odometer_m: float = 0.0
        self._smooth_v_m_s: float = 0.0

    def reset_trip(self) -> None:
        self.trip_odometer_m = 0.0
        self._smooth_v_m_s = 0.0

    def update(self, meas_left_rad_s: float, meas_right_rad_s: float, dt: float) -> SpeedometerReading:
        """更新仪表盘读数（平滑防数字闪烁，方便直接打印到屏幕）。"""
        v_inst = 0.5 * self.wheel_radius_m * (meas_left_rad_s + meas_right_rad_s)
        yaw_rad_s = (self.wheel_radius_m / self.track_width_m) * (meas_right_rad_s - meas_left_rad_s)

        if dt > 0.0:
            self.trip_odometer_m += abs(v_inst) * dt
            tau = 1.0 / (2.0 * math.pi * max(0.5, self.display_lpf_hz))
            alpha = dt / (tau + dt)
            self._smooth_v_m_s += alpha * (v_inst - self._smooth_v_m_s)
        else:
            self._smooth_v_m_s = v_inst

        rad_to_rpm = 60.0 / (2.0 * math.pi)
        turn_r = abs(v_inst / yaw_rad_s) if abs(yaw_rad_s) > 1e-3 else float("inf")
        lat_accel = abs(v_inst * yaw_rad_s)
        lat_g = lat_accel / 9.81
        ltr = (2.0 * self.cg_height_m * lat_accel) / max(0.01, 9.81 * self.track_width_m)

        return SpeedometerReading(
            speed_m_s=round(self._smooth_v_m_s, 3),
            speed_km_h=round(self._smooth_v_m_s * 3.6, 2),
            left_rpm=round(meas_left_rad_s * rad_to_rpm, 1),
            right_rpm=round(meas_right_rad_s * rad_to_rpm, 1),
            yaw_rate_deg_s=round(math.degrees(yaw_rad_s), 1),
            turning_radius_m=round(turn_r, 2) if math.isfinite(turn_r) else float("inf"),
            trip_odometer_m=round(self.trip_odometer_m, 3),
            lateral_g=round(lat_g, 3),
            rollover_risk_pct=round(min(100.0, ltr * 100.0), 1),
        )

"""高保真万向轮差动小车机电物理仿真模型（用于虚拟测试，与控制算法彻底独立）。

涵盖真实世界导致差动小车跑偏和失稳的关键物理现象：
1. 左右直流电机增益、阻尼、静摩擦不对称；
2. 电池电压跌落导致的 PWM 驱动能力下降与饱和；
3. 万向轮偏心回正（Caster Swivel）带来的起步/变向瞬态偏航力矩扰动；
4. 外部单侧阻力突变（如单轮压地毯/减速带/斜坡侧倾）；
5. 真实编码器离散脉冲量化、测量白噪声、单周期电磁毛刺与传感器断线故障；
6. 2D 平面运动学积分 + 横向加速度与侧倾载荷转移率（LTR）翻车风险评估。
"""

from dataclasses import dataclass
import math
import random
from typing import Optional

from system2_speed_control.tachometer import TachometerSample


@dataclass
class VehiclePlantConfig:
    """被控小车真实物理参数（可与控制器名义参数故意错配，以测试鲁棒性）。"""
    wheel_radius_m: float = 0.065
    track_width_m: float = 0.30
    cg_height_m: float = 0.16               # 重心离地高度 h (m)
    friction_mu: float = 0.75               # 轮胎-地面附着系数
    encoder_ticks_per_rev: float = 600.0

    # 电机一阶机电动力学：d(omega)/dt = (K_m * u_eff - omega - load_drag) / tau_m
    motor_kv_left: float = 40.5             # 左电机满占空比空载转速 (rad/s)
    motor_kv_right: float = 37.8            # 右电机故意比左电机弱 ~6.7%，模拟硬件一致性误差
    motor_tau_left_s: float = 0.085         # 左电机机电时间常数 (s)
    motor_tau_right_s: float = 0.095        # 右电机时间常数略慢
    stiction_pwm_left: float = 0.055        # 左轮静摩擦死区（低于此 PWM 静止不动）
    stiction_pwm_right: float = 0.068       # 右轮静摩擦略大
    coast_drag_left: float = 1.6            # 断电自由滑行时的等效机械阻尼 (rad/s^2 级别)
    coast_drag_right: float = 2.4           # 右轮轴承/齿轮阻力比左轮大 50%（自由滑行必跑偏！）

    battery_voltage_scale: float = 1.0      # 电池电量系数（1.0满电，0.72模拟亏电饱和）

    # 万向轮偏心偏航扰动参数
    caster_initial_angle_rad: float = 0.0   # 初始万向轮偏角 (rad)
    caster_disturbance_gain: float = 1.8    # 偏心甩尾对左右轮差速扰动的强度
    caster_align_distance_m: float = 0.35   # 万向轮走过多远距离基本回正

    # 外部可动态注入的阻力扰动（等效占空比负荷）
    road_slope_deg: float = 0.0             # 道路坡度角（正值=上坡，车会受重力 g*sin(slope) 向下溜！）
    # 编码器噪声与故障注入
    tach_noise_std_rad_s: float = 0.06
    use_discrete_encoder: bool = False      # True=真实离散脉冲计数；False=连续转速+噪声
    left_tach_disconnected: bool = False
    right_tach_disconnected: bool = False


@dataclass
class PlantState:
    """仿真单步输出的真值状态。"""
    t: float
    x: float
    y: float
    theta: float
    omega_left: float
    omega_right: float
    v_linear: float
    a_linear: float
    yaw_rate: float
    curvature: float
    lateral_accel: float
    load_transfer_ratio: float              # LTR >= 1.0 意味着内侧轮离地翻车！
    caster_angle_rad: float


class DiffCarPlant:
    """万向轮差动小车物理仿真器。"""

    def __init__(self, cfg: Optional[VehiclePlantConfig] = None, seed: int = 42) -> None:
        self.cfg = cfg or VehiclePlantConfig()
        self.rng = random.Random(seed)
        self.reset()

    def reset(self, x: float = 0.0, y: float = 0.0, theta: float = 0.0) -> None:
        self.t: float = 0.0
        self.x: float = x
        self.y: float = y
        self.theta: float = theta
        self.omega_left: float = 0.0
        self.omega_right: float = 0.0
        self.prev_v: float = 0.0
        self.caster_angle: float = self.cfg.caster_initial_angle_rad
        # 离散编码器小数脉冲累积器
        self._left_tick_accum: float = 0.0
        self._right_tick_accum: float = 0.0
        # 外部可动态注入的阻力扰动（等效占空比负荷）
        self.extra_drag_left: float = 0.0
        self.extra_drag_right: float = 0.0
        # 外部可注入的单周期电磁干扰毛刺
        self._spike_left_rad_s: float = 0.0
        self._spike_right_rad_s: float = 0.0

    def inject_tach_spike(self, left_spike: float = 0.0, right_spike: float = 0.0) -> None:
        self._spike_left_rad_s = left_spike
        self._spike_right_rad_s = right_spike

    def _effective_motor_drive(self, pwm: float, stiction: float, omega: float) -> float:
        """扣除静摩擦死区后的有效驱动量。"""
        u = max(-1.0, min(1.0, pwm)) * self.cfg.battery_voltage_scale
        if abs(omega) < 0.08:
            if abs(u) <= stiction:
                return 0.0
            return math.copysign(abs(u) - stiction, u)
        # 运动中存在库仑动摩擦（约为静摩擦的 70%）
        coulomb = 0.70 * stiction
        return u - math.copysign(coulomb, omega)

    def step(
        self,
        pwm_left: float,
        pwm_right: float,
        dt: float,
        brake_left: float = 0.0,
        brake_right: float = 0.0,
    ) -> tuple[PlantState, TachometerSample, TachometerSample]:
        """推进物理仿真一步，返回 (真值状态, 左轮转速计样本, 右轮转速计样本)。"""
        c = self.cfg
        self.t += dt

        # 1. 万向轮偏心回正动力学：随着车辆前进，偏角按行进距离衰减并产生偏航扰动力矩
        v_curr = 0.5 * c.wheel_radius_m * (self.omega_left + self.omega_right)
        ds = abs(v_curr) * dt
        caster_yaw_disturb = 0.0
        if abs(self.caster_angle) > 1e-4 and abs(v_curr) > 0.02:
            # 偏心侧向力引发一侧减载、一侧重载的等效偏航扰动
            caster_yaw_disturb = c.caster_disturbance_gain * math.sin(self.caster_angle) * min(1.0, abs(v_curr) / 0.5)
            # 走过对齐特征距离后偏角指数衰减回正，叠加轻微高频摆振（shimmy）
            decay = math.exp(-ds / max(0.05, c.caster_align_distance_m))
            self.caster_angle *= decay

        # 2. 左右电机动力学更新（含斜坡重力下滑分量 + 电子刹车锁轮力矩）
        slope_rad = math.radians(c.road_slope_deg)
        # 重力沿斜坡下拉引起的轮角加速度下滑分量：-g * sin(slope) / R
        gravity_alpha_rad_s2 = -(9.81 * math.sin(slope_rad)) / max(0.02, c.wheel_radius_m)

        def update_wheel(
            omega: float,
            pwm: float,
            kv: float,
            tau: float,
            stiction: float,
            coast_drag: float,
            extra_drag: float,
            caster_term: float,
            brake_strength: float,
        ) -> float:
            if brake_strength > 1e-3:
                # 电子刹车（ZS-X11H 高电平线性/满力刹车）：强阻尼 + 静驻车锁止力矩
                brake_hold_alpha = 28.0 * brake_strength
                net_gravity = gravity_alpha_rad_s2
                if abs(omega) < 0.15 and abs(net_gravity) <= brake_hold_alpha:
                    # 驻车刹车完全顶住斜坡重力，车轮锁死不后溜！
                    return 0.0
                brake_decel = (16.0 + 3.0 * abs(omega)) * brake_strength
                d_omega = -math.copysign(brake_decel, omega) + net_gravity if abs(omega) > 0.05 else net_gravity
                new_w = omega + d_omega * dt
                if omega * new_w < 0.0 and abs(net_gravity) <= brake_hold_alpha:
                    return 0.0
                return new_w

            if abs(pwm) < 1e-4:
                # 真正断电自由滑行（PWM=0）：受各自机械阻力 + 斜坡重力下拉
                drag = -math.copysign(coast_drag + 2.5 * extra_drag, omega) if abs(omega) > 0.05 else 0.0
                d_omega = drag + gravity_alpha_rad_s2 + caster_term * 0.5
                new_w = omega + d_omega * dt
                if abs(gravity_alpha_rad_s2) < coast_drag and omega * new_w < 0.0:
                    return 0.0
                return new_w

            u_eff = self._effective_motor_drive(pwm, stiction, omega)
            # 驱动稳态转速受额外负载、斜坡重力与万向轮侧向拖曳影响
            # 等效重力负载折算到加速度项直接叠加
            target_omega = kv * (u_eff - extra_drag) + caster_term * 2.2
            d_omega = (target_omega - omega) / max(1e-3, tau) + gravity_alpha_rad_s2
            return omega + d_omega * dt

        self.omega_left = update_wheel(
            self.omega_left,
            pwm_left,
            c.motor_kv_left,
            c.motor_tau_left_s,
            c.stiction_pwm_left,
            c.coast_drag_left,
            self.extra_drag_left,
            -caster_yaw_disturb,
            brake_left,
        )
        self.omega_right = update_wheel(
            self.omega_right,
            pwm_right,
            c.motor_kv_right,
            c.motor_tau_right_s,
            c.stiction_pwm_right,
            c.coast_drag_right,
            self.extra_drag_right,
            +caster_yaw_disturb,
            brake_right,
        )

        # 3. 车辆平面 2D 运动学积分（中点积分精度更高）
        v = 0.5 * c.wheel_radius_m * (self.omega_left + self.omega_right)
        yaw_rate = (c.wheel_radius_m / c.track_width_m) * (self.omega_right - self.omega_left)
        a_linear = (v - self.prev_v) / dt
        self.prev_v = v

        theta_mid = self.theta + 0.5 * yaw_rate * dt
        self.x += v * math.cos(theta_mid) * dt
        self.y += v * math.sin(theta_mid) * dt
        self.theta += yaw_rate * dt

        curvature = yaw_rate / v if abs(v) > 0.05 else 0.0
        lateral_accel = v * yaw_rate
        # 静态侧倾载荷转移率 LTR = (2 * h * |a_y|) / (g * W)
        # LTR = 0 表示左右轮载荷均衡；LTR >= 1.0 表示内侧轮完全离地（侧翻！）
        g = 9.81
        ltr = (2.0 * c.cg_height_m * abs(lateral_accel)) / (g * c.track_width_m)

        # 4. 构造转速计传感器反馈样本
        left_sample = self._make_tach_sample(
            omega=0.0 if c.left_tach_disconnected else self.omega_left,
            dt=dt,
            is_left=True,
            spike=self._spike_left_rad_s,
        )
        right_sample = self._make_tach_sample(
            omega=0.0 if c.right_tach_disconnected else self.omega_right,
            dt=dt,
            is_left=False,
            spike=self._spike_right_rad_s,
        )
        self._spike_left_rad_s = 0.0
        self._spike_right_rad_s = 0.0

        state = PlantState(
            t=self.t,
            x=self.x,
            y=self.y,
            theta=self.theta,
            omega_left=self.omega_left,
            omega_right=self.omega_right,
            v_linear=v,
            a_linear=a_linear,
            yaw_rate=yaw_rate,
            curvature=curvature,
            lateral_accel=lateral_accel,
            load_transfer_ratio=ltr,
            caster_angle_rad=self.caster_angle,
        )
        return state, left_sample, right_sample

    def _make_tach_sample(
        self,
        omega: float,
        dt: float,
        is_left: bool,
        spike: float,
    ) -> TachometerSample:
        c = self.cfg
        if c.use_discrete_encoder:
            ticks_per_rad = c.encoder_ticks_per_rev / (2.0 * math.pi)
            delta_exact = (omega + spike) * dt * ticks_per_rad
            if is_left:
                self._left_tick_accum += delta_exact
                ticks = int(self._left_tick_accum)
                self._left_tick_accum -= ticks
            else:
                self._right_tick_accum += delta_exact
                ticks = int(self._right_tick_accum)
                self._right_tick_accum -= ticks
            # 硬件定时器捕获的真实两脉冲边沿间隔 T = 1 / (|omega| * ticks_per_rad)
            if abs(ticks) > 0 and abs(omega + spike) > 1e-3:
                pulse_dt = 1.0 / (abs(omega + spike) * ticks_per_rad)
            else:
                pulse_dt = None
            return TachometerSample(delta_ticks=ticks, last_pulse_dt_s=pulse_dt)

        noise = self.rng.gauss(0.0, c.tach_noise_std_rad_s) if abs(omega) > 1e-4 else 0.0
        return TachometerSample(omega_rad_s=omega + noise + spike)

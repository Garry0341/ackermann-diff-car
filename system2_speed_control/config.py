"""系统2参数配置与枚举定义。

设计原则：
1. 纯数据结构 + 国际单位制（SI：米、秒、弧度），方便直接移植到 C/C++ 结构体。
2. 所有物理含义、安全阈值显式配置，不做隐式魔法数字。
"""

from dataclasses import dataclass
from enum import Enum


class DriveMode(str, Enum):
    """底层运行模式（由上层指令或安全状态机决定）。"""
    DRIVE = "drive"                # 正常给油驱动（跟随系统1或外部目标转速）
    COAST_IDLE = "coast_idle"      # 松电门滑行/怠速保轨模式
    ACTIVE_BRAKE = "active_brake"  # 主动匀减速刹停（仍保持当前曲率不跑偏）
    ESTOP = "estop"                # 紧急停机（立刻切断PWM）


class IdleCoastMode(str, Enum):
    """松电门后的速度衰减策略（两种模式均严格保持原轨迹曲率）。"""
    IDLE_CREEP = "idle_creep"      # 类似自动挡汽车：平滑滑行至预设低怠速，保持原轨迹匀速怠速滑行
    COAST_TO_STOP = "coast_to_stop"  # 模拟空挡/发动机制动：沿原轨迹柔和滑行至平稳停稳


@dataclass
class System2Config:
    """系统2完整配置参数。"""

    # --- 1. 机械几何基础参数（仅用于车身空间匀加速与交叉耦合航向换算） ---
    wheel_radius_m: float = 0.065          # 驱动轮半径 R (m)，默认 130mm 直径轮
    track_width_m: float = 0.30            # 左右驱动轮轮距 W (m)

    # --- 2. 电机与 PWM 物理边界 ---
    max_wheel_rad_s: float = 38.0          # 单轮最大允许角速度 (rad/s)，约 363 RPM / 2.47 m/s
    max_pwm: float = 1.0                   # PWM 归一化幅值上限（[-1.0, 1.0]）
    pwm_deadzone: float = 0.06             # 克服静摩擦的最小起步占空比（死区补偿）
    pwm_slew_rate_per_s: float = 12.0      # PWM 最大变化速率限制（/s），抑制电流尖峰

    # --- 3. 速度前馈与单轮 PID 参数 ---
    # 前馈模型：u_ff = ff_kv * omega_ref + ff_ka * alpha_ref + ff_ks * sign(omega_ref)
    ff_kv: float = 0.024                   # 速度前馈系数（PWM / (rad/s)），约占稳态所需 PWM 的 85%~90%
    ff_ka: float = 0.0022                  # 加速度前馈系数（PWM / (rad/s^2)）
    ff_ks: float = 0.052                   # 摩擦前馈补偿（贴近静摩擦下沿，减少起步黏滑蹿车）

    kp: float = 0.068                      # 单轮速度比例增益
    ki: float = 0.30                       # 单轮速度积分增益
    kd: float = 0.0012                     # 单轮速度微分增益（采用微分先行，避免设定值阶跃冲击）
    integrator_limit: float = 0.50         # 单轮积分项限幅
    anti_windup_kb: float = 3.5            # 反计算抗饱和系数（Back-Calculation）

    # --- 4. Koren-Borenstein 广义交叉耦合同步控制（核心防跑偏算法） ---
    enable_cross_coupling: bool = True
    cc_kp: float = 0.72                    # 偏航角速度同步误差比例增益（对快轮减、慢轮加）
    cc_ki: float = 3.20                    # 累积航向角误差积分增益（消除持续单侧阻力/万向轮偏航的稳态偏移）
    cc_integrator_limit: float = 0.40      # 交叉耦合积分输出限幅
    cc_heading_decay_rate: float = 0.0     # 定曲率/直行时设为0确保零稳态航向漂移；大幅变向时自动温和泄放

    # --- 5. 匀加速曲线规划（车身任务空间，确保加速过程不破坏转弯曲率） ---
    max_linear_accel_m_s2: float = 1.2     # 匀加速上限 (m/s^2)
    max_linear_decel_m_s2: float = 2.0     # 主动减速/刹车上限 (m/s^2)
    max_linear_jerk_m_s3: float = 6.0      # 加加速度限幅 (m/s^3)，<=0 表示退化为纯匀加速梯形曲线
    max_yaw_accel_rad_s2: float = 5.5      # 车身偏航角加速度上限 (rad/s^2)
    max_curvature_rate_1_ms: float = 4.0   # 曲率变化率上限 (1/(m*s))，防猛打方向瞬时打滑

    # --- 6. 松电门怠速/滑行保轨策略 ---
    idle_coast_mode: IdleCoastMode = IdleCoastMode.IDLE_CREEP
    coast_decel_m_s2: float = 0.35         # 松电门柔和滑行减速度（模拟自然滑行阻尼）
    idle_target_speed_m_s: float = 0.35    # IDLE_CREEP 模式的目标怠速车速 (m/s)
    coast_stop_threshold_m_s: float = 0.03 # COAST_TO_STOP 低于此速度后平顺停机防零速抖动
    coast_preserve_curvature: bool = True  # 松电门时锁定松手瞬间的轨迹曲率，沿原轨迹行驶
    coast_allow_steer_update: bool = False # 若为True，滑行中允许跟随方向盘曲率微调；False则严格锁定原轨迹
    zero_cmd_triggers_coast: bool = False  # 当显式 throttle_active 未提供时，双轮指令归零是否自动触发滑行

    # --- 7. 转速计滤波与硬件容错保护 ---
    encoder_ticks_per_rev: float = 600.0   # 编码器/转速计每圈脉冲数（若直接传转速则仅作参考）
    tach_lpf_cutoff_hz: float = 18.0       # 转速计一阶低通滤波截止频率 (Hz)
    tach_max_slew_rad_s2: float = 250.0    # 测速异常尖峰限幅（超过物理可能的角加速度则判定为干扰毛刺）

    cmd_timeout_s: float = 0.35            # 上层指令超时看门狗时间 (s)
    stall_pwm_threshold: float = 0.45      # 堵转/编码器断线检测：PWM 高于此值
    stall_speed_threshold_rad_s: float = 0.25  # 且转速持续低于此值
    stall_detect_time_s: float = 0.60      # 持续超过该时长即触发故障安全停机
    enable_stall_protection: bool = True
    enable_pwm_desaturation: bool = True   # PWM 饱和时按比例/保差值缩减，避免一侧触顶引起弯道推头

    # --- 8. 轮毂电机与 ZS-X11H / ZS-X11F 驱动器专项参数 ---
    motor_pole_pairs: int = 15             # 平衡车 200x50 轮毂电机常见 15 极对（30 极）
    hall_steps_per_rev: float = 60.0       # 推荐 2线 Ha+Hb 伪正交（4 * 15 = 60 步/圈，ESP32-S3 硬件 PCNT 零开销）
    sc_pulses_per_rev: float = 15.0        # 备选 SC 引脚每机械圈脉冲数（实测标定）
    sensorless_min_stable_rad_s: float = 2.5  # 仅无感板 ZS-X11F 的低速反电动势下限

    # --- 9. 坡道自动驻车与防倒溜起步辅助（HSA / Auto-Hold） ---
    enable_hill_auto_hold: bool = True     # 静止无油门时自动触发 BRAKE 电子手刹锁车防溜坡
    hill_hold_speed_threshold_rad_s: float = 0.20  # 低于此轮速且无油门即拉起自动驻车
    hill_start_preload_pwm: float = 0.16   # 从驻车状态给油起步时，短时正向预顶力矩（防松刹瞬间后溜）
    hill_start_preload_time_s: float = 0.08  # 预顶持续时间 (s)

    @classmethod
    def for_esp32s3_zs_x11h_2wire(
        cls,
        track_width_m: float = 0.42,
        wheel_radius_m: float = 0.10,
    ) -> "System2Config":
        """【最终推荐预设】ESP32-S3 + 红色 ZS-X11H (有霍尔) + 2线 Ha/Hb 硬件 PCNT（60步/圈）。

        特点：
        - 2线伪正交 100% 辨正反转：斜坡溜车、上坡左转、甚至主电断开滑行都能精准测向；
        - 有霍尔零速高扭：怠速可平滑低至 0.25 m/s 不抖动；
        - 默认开启 HSA 坡道自动驻车（停稳自动拉高 ZS-X11H BRAKE 脚锁车）。
        """
        return cls(
            wheel_radius_m=wheel_radius_m,
            track_width_m=track_width_m,
            max_wheel_rad_s=35.0,
            ff_kv=0.024,
            ff_ka=0.0024,
            ff_ks=0.048,
            pwm_deadzone=0.045,
            kp=0.055,
            ki=0.36,
            kd=0.0008,
            integrator_limit=0.65,         # 留足积分裕度用于爬坡持续对抗重力分量
            cc_kp=0.32,
            cc_ki=1.35,
            cc_integrator_limit=0.45,
            max_linear_accel_m_s2=1.2,
            max_linear_decel_m_s2=2.2,
            max_linear_jerk_m_s3=5.0,
            idle_coast_mode=IdleCoastMode.IDLE_CREEP,
            coast_decel_m_s2=0.35,
            idle_target_speed_m_s=0.35,    # 有霍尔可稳稳低速怠速爬行
            coast_stop_threshold_m_s=0.04,
            encoder_ticks_per_rev=60.0,    # 2线 Ha+Hb PCNT: 4 * 15极对 = 60 步/圈
            tach_lpf_cutoff_hz=8.0,        # 60 PPR 配合 8Hz 滤波彻底平滑离散台阶
            motor_pole_pairs=15,
            hall_steps_per_rev=60.0,
            enable_hill_auto_hold=True,
        )

    @classmethod
    def for_hoverboard_zs_x11f(
        cls,
        track_width_m: float = 0.42,
        use_hall_tach: bool = True,
        sc_pulses_per_rev: float = 15.0,
    ) -> "System2Config":
        """一键预设：8寸 200x50 平衡车轮毂电机（R=0.10m, 15极对）+ ZS-X11F 无感驱动器。

        参数说明：
        - 200x50 轮外径 200mm -> wheel_radius_m = 0.10m；
        - 36V 供电下典型空载最高约 350~450 RPM（36~47 rad/s，即 3.6~4.7 m/s）；
        - 怠速车速设在 0.50 m/s（5.0 rad/s ≈ 48 RPM），确保高于无感驱动器低速反电动势盲区，
          松电门怠速保轨丝滑不打嗝；
        - 优先建议接入电机自带 5 针霍尔线（use_hall_tach=True），每圈 90 步且自带正反转方向。
        """
        ticks = 90.0 if use_hall_tach else sc_pulses_per_rev
        return cls(
            wheel_radius_m=0.10,
            track_width_m=track_width_m,
            max_wheel_rad_s=35.0,          # 对应 3.5 m/s 最高车速
            ff_kv=0.024,
            ff_ka=0.0025,
            ff_ks=0.060,                   # 无感 BLDC 起步需略高占空比跨过强拖切闭环门限
            pwm_deadzone=0.065,
            kp=0.062,
            ki=0.28,
            kd=0.0010,
            cc_kp=0.68,
            cc_ki=2.80,
            max_linear_accel_m_s2=1.2,
            max_linear_decel_m_s2=2.0,
            max_linear_jerk_m_s3=5.0,
            idle_coast_mode=IdleCoastMode.IDLE_CREEP,
            coast_decel_m_s2=0.35,
            idle_target_speed_m_s=0.50,    # 5.0 rad/s，稳居 ZS-X11F 反电动势稳定区
            coast_stop_threshold_m_s=0.08,
            encoder_ticks_per_rev=ticks,
            tach_lpf_cutoff_hz=14.0 if use_hall_tach else 10.0,
            motor_pole_pairs=15,
            hall_steps_per_rev=90.0,
            sc_pulses_per_rev=sc_pulses_per_rev,
            sensorless_min_stable_rad_s=2.5,
        )

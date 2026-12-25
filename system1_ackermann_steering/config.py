"""系统1参数配置：底盘几何、阿克曼转向标定、高中低速手感偏移与高速安全边界。"""

from dataclasses import dataclass


@dataclass
class System1Config:
    """系统1完整配置结构体（所有几何与手感参数均可随时动态调整）。"""

    # --- 1. 底盘与虚拟阿克曼几何参数 ---
    wheelbase_m: float = 0.45               # 虚拟轴距 L (m) —— 决定转弯半径 R = L / tan(delta)
    track_width_m: float = 0.30             # 左右驱动轮轮距 W (m)
    wheel_radius_m: float = 0.065           # 驱动轮半径 R_w (m)
    cg_height_m: float = 0.16               # 整车重心离地高度 h (m)，用于防侧翻物理计算
    friction_mu: float = 0.75               # 轮胎-地面附着系数 mu，用于防侧滑物理计算

    # --- 2. 方向盘与等效前轮转角标定 ---
    max_steering_wheel_deg: float = 180.0   # 方向盘单侧最大打角（如 ±180° 或真车 ±450°）
    max_front_wheel_deg: float = 38.0       # 对应的最大等效前轮转角 delta_max (度)
    max_vehicle_speed_m_s: float = 2.4      # 油门满开时的默认最高目标车速 (m/s)
    max_reverse_speed_m_s: float = 1.0      # 倒车最高目标车速 (m/s)
    max_wheel_rad_s: float = 38.0           # 单轮转速物理上限（超限时保曲率等比缩车速）

    # --- 3. 转向手感塑形（Steering Feel） ---
    steering_deadband_deg: float = 2.5      # 方向盘中心死区（度），滤除中位手抖和机械虚位
    steering_expo: float = 0.35             # Expo 非线性手感系数 [0, 1]：0=纯线性，0.35=中位细腻、大角敏捷
    steering_rate_limit_deg_s: float = 260.0  # 等效前轮转角最大变化率（deg/s），防猛甩方向盘抽搐
    steering_lpf_cutoff_hz: float = 8.0     # 转向阻尼低通截止频率（Hz），模拟真实助力转向回正韧性

    # --- 4. 高中低速差异化偏移与自然转向特性 ---
    low_speed_threshold_m_s: float = 0.6    # 低速域分界线 (m/s)
    high_speed_threshold_m_s: float = 1.8   # 高速域分界线 (m/s)

    # 随速可变转向增益（Speed-Sensitive Steering Ratio）：
    # 低速 > 1.0 更灵活省手，中速 = 1.0 忠实几何，高速 < 1.0 更沉稳不发贼
    low_speed_steering_gain: float = 1.15
    mid_speed_steering_gain: float = 1.00
    high_speed_steering_gain: float = 0.62

    # 自然动力学偏移（经典 2-DOF 自行车模型不足转向梯度 K_us，单位 s^2/m^2）：
    # kappa_natural = tan(delta) / (L_eff * (1 + K_us * v^2))
    # 效果：低速几乎无偏移（纯阿克曼几何）；中速极轻微柔和；高速自然呈现真车般的温和不足转向/沉稳弧线
    understeer_gradient_k: float = 0.085
    # 低速满舵灵活辅助：在低速大角度转向时适度缩短虚拟轴距（如 0.15 表示最多缩短 15%），提升掉头灵活度
    low_speed_wheelbase_shrink: float = 0.12
    # 极低速接近原地微调允许的最小防死锁虚拟轴距比例
    enable_reverse_ackermann_sign: bool = True  # 倒车时遵循真实汽车几何（向左打方向车尾向左、车头向右）

    # --- 5. 高速防侧翻 & 防侧滑动力学安全卫士（ESP/Rollover Guard） ---
    enable_high_speed_safety_guard: bool = True
    rollover_safety_factor: float = 0.65    # 防翻车安全裕度（允许最大横向加速度 = 0.65 * g * W/(2h)，即 LTR <= 0.65）
    slip_safety_factor: float = 0.75        # 防侧滑安全裕度（允许最大横向加速度 = 0.75 * mu * g）
    comfort_max_lat_accel_m_s2: float = 4.5 # 舒适性横向加速度天花板 (m/s^2)
    enable_corner_speed_assist: bool = True # 进弯超限时不仅限制转角，还温和协同降速，既防翻车又防严重推头
    corner_speed_assist_gain: float = 0.65  # 弯道协同降速权重 [0, 1]

    @classmethod
    def for_hoverboard_8inch(
        cls,
        wheelbase_m: float = 0.55,
        track_width_m: float = 0.42,
        cg_height_m: float = 0.22,
    ) -> "System1Config":
        """一键预设：适配 200x50（8寸 R=0.10m）平衡车轮毂电机底盘。"""
        return cls(
            wheelbase_m=wheelbase_m,
            track_width_m=track_width_m,
            wheel_radius_m=0.10,
            cg_height_m=cg_height_m,
            friction_mu=0.72,
            max_steering_wheel_deg=180.0,
            max_front_wheel_deg=36.0,
            max_vehicle_speed_m_s=3.2,
            max_reverse_speed_m_s=1.2,
            max_wheel_rad_s=35.0,
            low_speed_threshold_m_s=0.8,
            high_speed_threshold_m_s=2.4,
            understeer_gradient_k=0.065,
            rollover_safety_factor=0.65,
            slip_safety_factor=0.72,
            comfort_max_lat_accel_m_s2=4.2,
        )

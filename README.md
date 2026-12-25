# 万向轮差动小车：模拟阿克曼转向（系统 1）+ 速度闭环与怠速保轨（系统 2）

本项目面向**两轮独立驱动 + 万向轮支撑**的差动底盘（已原生适配 8 寸 `200×50` 平衡车轮毂电机 + `ZS-X11H` 有霍尔 / `ZS-X11F` 无霍尔驱动板及后续任意 H 桥 / FOC 驱动），提供**两套彻底解耦的核心算法、统一驱动硬件抽象层（HAL）、高保真物理仿真环境与完整测试/调研报告**。

## 1. 两套系统解耦架构

```text
 方向盘转角 / 油门 / 电门状态                仅需：左右轮转速计(三相霍尔 或 SC脉冲)
            │                                            │
            ▼                                            │
┌────────────────────────────────────┐                   │
│ 【系统 1】模拟阿克曼转向分配器       │                   │
│  system1_ackermann_steering/       │                   │
│  1. 死区 + Expo + 随速可变转向比     │                   │
│  2. 可设虚拟轴距 L / 指定前轮转角    │                   │
│  3. 高中低速自然不足转向偏移         │                   │
│  4. 高速防翻车(SSF)与防侧滑安全卫士  │                   │
└─────────────────┬──────────────────┘                   │
                  │ 唯一解耦契约：WheelSpeedCommand        │
                  │ (left_rad_s, right_rad_s, mode, ts)  │
                  ▼                                      ▼
┌──────────────────────────────────────────────────────────┐
│ 【系统 2】双轮速度闭环、匀加速曲线与松电门怠速保轨控制器      │
│  system2_speed_control/                                  │
│  1. M/T 混合防毛刺测速（支持三相霍尔 6 步解码 & SC 解码）   │
│  2. 车身任务空间匀加速 / S 曲线规划（加速不歪弯道曲率）      │
│  3. 松电门曲率锁定怠速巡航 / 柔和滑行保轨状态机              │
│  4. 前馈 + 抗饱和 PID + Koren-Borenstein 广义交叉耦合同步   │
│  5. 亏电 PWM 保比例去饱和 + 断线/堵转/超时看门狗            │
└───────────────────────────┬──────────────────────────────┘
                            │ 归一化控制量 pwm_left/right ∈ [-1, 1]
                            ▼
┌──────────────────────────────────────────────────────────┐
│ 【统一硬件抽象层 HAL】driver_hal.py                        │
│  换板不改算法：一键切换 ZS-X11H(有霍尔线性刹车) /           │
│  ZS-X11F(无霍尔低有效刹车) / 通用H桥 / FOC + 换向安全互锁   │
└──────────────────────────────────────────────────────────┘
```

## 2. 目录结构与产物索引

| 路径 | 说明 |
| :--- | :--- |
| `system1_ackermann_steering/` | **系统 1 代码**：配置、转向手感塑形、高速防翻车安全卫士、阿克曼差动映射器 |
| `system2_speed_control/` | **系统 2 代码**：配置、霍尔/SC 测速与滤波、匀加速规划、交叉耦合速度闭环、统一驱动 HAL、SC 标定器与速度仪表盘 |
| `simulation/` | **高保真虚拟测试**：含左右电机不对称、静摩擦死区、万向轮偏心甩尾扰动、离散脉冲/毛刺仿真器、零依赖 SVG 绘图器与 14 项自动化测试 |
| `docs/system2_design_and_reliability.md` | **系统 2 设计、怠速保轨原理、可靠性工程与 ZS-X11H/F 接线实操手册** |
| `docs/system1_ackermann_manual.md` | **系统 1 模拟阿克曼转向说明与手感调参手册** |
| `docs/esp32s3_wiring_and_architecture.md` | **ESP32-S3 实车接线指南（2线霍尔PCNT分压电路、引脚分配、双核隔离架构与雷达AEB接口）** |
| `docs/ppt_showcase_material.md` | **PPT 路演/汇报高可读素材包（逐页 Slide 拆解、对比传统 FOC 降维成本账与大字 KPI 卡片）** |
| `docs/high_speed_dynamics_research.md` | **高速工况转向限幅防翻车、动力学增强系统与开源/硬件替代路线调研报告** |
| `docs/virtual_test_report.md` | **虚拟测试完整验证报告（含 18 项测试数据与 10 张仿真曲线图）** |
| `reports/` | 运行测试后生成的 10 张高清矢量 SVG 图表与 JSON 量化指标 |

## 3. 一键运行全部虚拟测试

核心算法**零第三方依赖**（纯 Python 标准库，数据结构风格贴近嵌入式 C 结构体，便于直接移植到 ESP32-S3 / STM32）：

```powershell
# 1. 运行系统 2 独立专项测试（8 项）
python -m simulation.test_system2

# 2. 运行系统 1 + 系统 2 + 驱动 HAL 联调测试（6 项）
python -m simulation.test_integrated

# 3. 运行斜坡驻车/倒溜顶坡/上坡左转 + 2线霍尔PCNT + 雷达AEB 专项测试（4 项）
python -m simulation.test_slope_and_esp32
```

## 4. 最小调用示例（两套系统彻底解耦）

```python
from system1_ackermann_steering import System1Config, AckermannDiffMapper, DriverInput
from system2_speed_control import (
    System2Config, DriveMode, WheelSpeedCommand, DualWheelSpeedController,
    TachometerSample, MotorDriverProfile, UniversalMotorDriverHAL, SpeedometerDisplay,
)

# 1. 适配 8 寸 200x50 平衡车轮毂电机 + 红色 ZS-X11H 有霍尔板（换黄板只改下面一行 Profile！）
mapper = AckermannDiffMapper(System1Config.for_hoverboard_8inch(wheelbase_m=0.55, track_width_m=0.42))
ctrl = DualWheelSpeedController(System2Config.for_hoverboard_zs_x11f(track_width_m=0.42, use_hall_tach=True))
hal_left = UniversalMotorDriverHAL(MotorDriverProfile.zs_x11h_hall(invert_wheel_mount=False))
hal_right = UniversalMotorDriverHAL(MotorDriverProfile.zs_x11h_hall(invert_wheel_mount=True))
dash = SpeedometerDisplay(wheel_radius_m=0.10, track_width_m=0.42, cg_height_m=0.22)

# 2. 100Hz 主循环（dt = 0.01s）
dt = 0.01
cur_v = 0.0
s1 = mapper.compute(DriverInput(steering_wheel_deg=45.0, throttle=0.5, throttle_active=True), cur_v, dt)
cmd = WheelSpeedCommand(s1.left_rad_s, s1.right_rad_s, DriveMode(s1.recommended_mode), timestamp_s=0.01)
s2 = ctrl.step(cmd, TachometerSample(delta_ticks=2), TachometerSample(delta_ticks=2), dt, now_s=0.01)

# 3. 硬件抽象输出引脚电平与定时器 CCR + 仪表盘速度显示
pins_l = hal_left.update(s2.pwm_left, s2.meas_left_rad_s, dt, ref_omega_rad_s=s2.ref_left_rad_s)
pins_r = hal_right.update(s2.pwm_right, s2.meas_right_rad_s, dt, ref_omega_rad_s=s2.ref_right_rad_s)
speed_ui = dash.update(s2.meas_left_rad_s, s2.meas_right_rad_s, dt)
```

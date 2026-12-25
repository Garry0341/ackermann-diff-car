# 万向轮差动小车（`ackermann-diff-car`）

> **一句话看懂它是干嘛的**
> 这是一套让“两轮驱动 + 万向轮支撑”的小车**开起来像真汽车一样稳**的控制算法、物理仿真和 ESP32-S3 实车固件工程。它直接解决普通差动小车**跑不直、过弯甩尾、加速歪轨道、松油门突然顿挫、上坡溜车**五大痛点。

---

## 1. 一分钟大白话看懂：为什么难开？两套算法各管啥？

### 万向轮差动小车为什么难开？
两轮独立驱动 + 前面/后面一个万向轮，结构便宜省事，但天生有 3 个“脾气”：
1. **左右电机脾气不一样**：同样给一半油门，左轮快一点、右轮慢一点，结果直行慢慢画弧线。
2. **万向轮偏心会“踹车屁股”**：方向一变或压到缝隙，万向轮甩动产生侧向扰动，车身扭一下。
3. **像遥控坦克不像真车**：直接把方向盘当“左右轮差速”，低速贼灵、高速一打方向就容易翻车；松油门时两轮降速不同步，弯道直接甩偏。

### 两套彻底解耦的算法分别解决了什么？
可以把整套系统想象成汽车里的**“转向盘大脑”**和**“油门刹车管家”**：

- **系统 1（`system1_ackermann_steering/`）：模拟阿克曼转向大脑**
  - 干的活：接收“方向盘转多少、油门踩多深”，算出左右轮**各自应该转多快**。
  - 机械类比：把笨拙的差动底盘“伪装”成带前轮转向的汽车——有虚拟轴距、中心死区、随速可变转向比（低速好拐弯、高速不发飘），外加防侧翻/防侧滑“电子稳定程序”，还支持原地坦克掉头（`PIVOT`）。
- **系统 2（`system2_speed_control/`）：双轮速度闭环与怠速保轨管家**
  - 干的活：盯着左右轮转速传感器，把系统 1 给出的目标转速**稳稳执行出来**。
  - 机械类比：相当于给左右轮配了两个会互相通气的“定速巡航司机”——匀加速时保持弯道弧度不变歪、松电门能顺着当前弯道柔和怠速/滑行、上坡防溜车（HSA）、一方卡顿另一方自动配合同步（交叉耦合）。
- **统一硬件抽象层（HAL）**：
  - 干的活：隔离具体电机驱动板。换板子不改算法，改一行配置就能切换红色 `ZS-X11H`（有霍尔）、黄色 `ZS-X11F`（无霍尔）、通用 H 桥或 FOC 驱动。

### 与 `differential-deskcar` 的演进关系
- 本仓库（`ackermann-diff-car`）是**算法验证与完整实车参考平台**：包含纯 Python 物理仿真、18 项自动化测试、SVG 曲线报告，以及一套完整的 ESP32-S3 双核 C++17 固件（`firmware_esp32s3/`）。
- **`differential-deskcar`**（另行维护的桌面小车演进仓库）可在本仓库已跑通的“系统 1 + 系统 2 + 驱动 HAL”双解耦契约之上做具体车型/桌面化迭代；修改核心控制律时，建议先在本仓库用仿真验证曲线，再同步到实车工程。

---

## 2. 它是怎么运转的？（两套系统解耦架构）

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

---

## 3. 怎么跑起来？（一键跑仿真出图 & 固件编译）

### 3.1 零依赖 Python 物理仿真（推荐先跑这个）
核心算法**零第三方依赖**（纯 Python 标准库，数据结构风格贴近嵌入式 C 结构体，便于直接移植到 ESP32-S3 / STM32）。在仓库根目录执行：

```powershell
# 1. 运行系统 2 独立专项测试（8 项）
python -m simulation.test_system2

# 2. 运行系统 1 + 系统 2 + 驱动 HAL 联调测试（6 项）
python -m simulation.test_integrated

# 3. 运行斜坡驻车/倒溜顶坡/上坡左转 + 2线霍尔PCNT + 雷达AEB 专项测试（4 项）
python -m simulation.test_slope_and_esp32
```

**预期结果**：终端打印各项测试通过结果，并在 `reports/` 目录下生成/更新 **10 张高清矢量 SVG 曲线图**（如 `sys2_01_uniform_accel.svg`、`int_04_s_curve_trajectory.svg`、`slope_02_rollback_recovery.svg`）和 3 个 JSON 量化指标文件（`system2_metrics.json`、`integrated_metrics.json`、`slope_esp32_metrics.json`）。

### 3.2 ESP32-S3 实车固件编译与宿主单测
进入 `firmware_esp32s3/` 目录，使用 PlatformIO 执行：

```powershell
# PC 宿主纯 C++17 核心算法单元测试（不需要插板子）
pio test -e native

# 编译并烧录到 ESP32-S3-DevKitC-1（详见 firmware_esp32s3/README.md）
pio run -e esp32s3 -t upload
pio device monitor -b 115200
```

> 接线、首次架空一键标定流程、板载 OLED 与手机 WebUI（默认热点 `AckermannCar-S3` / `http://192.168.4.1`）请详见 [firmware_esp32s3/README.md](firmware_esp32s3/README.md)。

### 3.3 最小调用示例（两套系统彻底解耦）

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

---

## 4. 文件夹大白话地图

| 路径 | 大白话说明 |
| :--- | :--- |
| `system1_ackermann_steering/` | **转向大脑（Python 版）**：配置、手感塑形（`steering_feel.py`）、防翻车安全卫士（`dynamics_guard.py`）、阿克曼差动映射器（`ackermann_mapper.py`） |
| `system2_speed_control/` | **速度管家（Python 版）**：配置、霍尔/SC 测速与滤波（`tachometer.py`）、匀加速规划（`motion_profile.py`）、交叉耦合速度闭环（`controller.py`）、统一驱动 HAL（`driver_hal.py`）、PWM 适配（`pwm_adapter.py`） |
| `simulation/` | **虚拟试车场**：含左右电机不对称/静摩擦/万向轮甩尾仿真模型（`vehicle_plant.py`）、零依赖 SVG 绘图器（`svg_plotter.py`）和 3 个专项测试入口脚本 |
| `firmware_esp32s3/` | **实车 ESP32-S3 完整固件**：PlatformIO 工程 |
| `firmware_esp32s3/include/pin_config.h` | 完整硬件引脚与电气安全定义（已避开启动敏感脚和 Wi-Fi/ADC2 冲突） |
| `firmware_esp32s3/lib/kinematics_core/` | 纯 C++17 核心算法库（零 Arduino 依赖，直接跑 PC 单测） |
| `firmware_esp32s3/src/` | ESP32-S3 双核驱动层（PCNT 硬件测速、ADC 踏板、超声波、OLED、WS2812B 车灯、内嵌 WebUI） |
| `firmware_esp32s3/test/test_kinematics_core/` | 核心算法与交互状态机纯 C++ 单元测试套件 |
| `reports/` | 仿真跑完输出的 **10 张 SVG 矢量曲线图**与 **3 个 JSON 指标文件** |
| `docs/` | 详尽设计、接线、调研与路演文档：<br>• `system1_ackermann_manual.md`：系统 1 说明与手感调参手册<br>• `system2_design_and_reliability.md`：系统 2 原理、可靠性与 ZS-X11H/F 接线手册<br>• `esp32s3_wiring_and_architecture.md`：ESP32-S3 实车接线、分压电路与双核隔离架构<br>• `esp32s3_firmware_spec.md`：固件规格书<br>• `high_speed_dynamics_research.md`：高速防翻车与动力学增强调研<br>• `virtual_test_report.md`：虚拟测试完整验证报告（18 项数据 + 10 张图）<br>• `ppt_showcase_material.md`：路演/汇报 PPT 素材包 |

---

## 5. 版本与未入库说明

- **当前版本 Tag**：`v1.0.0`
- **未入库说明**：
  - Python 缓存（`__pycache__/`、`*.pyc`）与 PlatformIO 编译缓存（`.pio/`）等临时产物均已通过 `.gitignore` 忽略，拉取仓库后直接运行对应命令即可重新生成。
  - 本仓库为纯开源算法与通用硬件参考方案，不含个人凭据或私有密钥。

---

## 6. 给未来 AI 的接手卡片

- **核心入口文件**：
  - Python 仿真入口：`simulation/test_system2.py`、`simulation/test_integrated.py`、`simulation/test_slope_and_esp32.py`
  - 算法契约：`system1_ackermann_steering/ackermann_mapper.py` → `system2_speed_control/controller.py` → `system2_speed_control/driver_hal.py`
  - 固件配置与引脚：`firmware_esp32s3/platformio.ini`、`firmware_esp32s3/include/pin_config.h`、`firmware_esp32s3/src/main.cpp`
- **依赖的本机工具链**：
  - Python 3（仅用标准库，无需 `pip install`）
  - PlatformIO（编译 ESP32-S3 固件，默认 `espressif32@^6.9.0`；宿主单测 `native` 需本机 `g++`/MinGW）
- **修改后怎么验证**：
  1. 改 Python 算法 → 依次跑完上面 3 条 `python -m simulation.test_*` 命令，确认全部通过并检查 `reports/*.json` 指标变化。
  2. 改 C++ 核心库（`lib/kinematics_core/`）→ 在 `firmware_esp32s3/` 跑 `pio test -e native`。
  3. 改硬件层（`src/` 或 `pin_config.h`）→ 跑 `pio run -e esp32s3` 确认编译无报错。
- **绝对不能踩的坑**：
  - **严禁破坏 5V→3.3V 分压红线**：霍尔 `Ha/Hb` 与超声波 `ECHO` 是 5V 信号，ESP32-S3 仅耐压 3.3V，必须经 `1kΩ + 2kΩ` 分压再接 GPIO，且驱动板 `G` 脚必须与 ESP32-S3 共地。
  - **不要把模拟输入改到 ADC2**：开启 Wi-Fi 时 ADC2 会失效，油门/刹车/电池采样必须留在 ADC1（`GPIO 1/2/10`）。
  - **不要把核心算法耦合进 Arduino 头文件**：`firmware_esp32s3/lib/kinematics_core/` 必须保持零 Arduino 依赖，否则 `native` 宿主单测会挂。
  - **N16R8 与无 PSRAM 模组区别**：`platformio.ini` 默认开启 `board_build.arduino.memory_type = qio_opi`，换无 PSRAM 模组时需注释该行。

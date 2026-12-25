# ESP32-S3 实车落地指南：2 线霍尔 PCNT 接线 + ZS-X11H 驱动 + 双核任务架构

本指南面向最终选定的高鲁棒方案：**ESP32-S3 主控 + 两块红色 `ZS-X11H`（6-60V 400W 有霍尔驱动板）+ 两颗 8 寸 `200×50` 平衡车轮毂电机（15 极对）+ 2 线霍尔（`Ha + Hb`）硬件 PCNT 伪正交测速**，并为后续 **WebUI、超声波、激光雷达与 AEB 紧急制动** 预留完整引脚与算力隔离架构。

---

## 1. 必看硬件安全红线（接错会烧 ESP32-S3！）

> **致命警告：`ZS-X11H` 的霍尔接口是 5V 电平，而 ESP32-S3 的 GPIO 最高耐压仅 3.3V（不耐 5V）！**
> 绝不能把 `Ha / Hb` 直接捅进 ESP32-S3 的 GPIO，必须串联极简**电阻分压电路**（成本 1 毛钱，或用 4 路双向电平转换模块）：

```text
轮毂电机 5 针霍尔线 ──直接插在──> ZS-X11H 驱动板 5 针霍尔座 (5V, Ha, Hb, Hc, GND)
                                      │        │
                   仅从座子并联引出 2 根信号线（高阻偷听，不抢驱动板供电！）
                                      │        │
                                     Ha       Hb
                                      │        │
                                  [R1 = 1kΩ] [R1 = 1kΩ]
                                      ├───> GPIO_PCNT_A (3.3V 安全输入!)
                                      │        ├───> GPIO_PCNT_B (3.3V 安全输入!)
                                  [R2 = 2kΩ] [R2 = 2kΩ]
                                      │        │
                                     GND ─────┴────── 共地连接到 ESP32-S3 GND！
```
- **分压计算**：$5\text{ V} \times \frac{2\text{ k}\Omega}{1\text{ k}\Omega + 2\text{ k}\Omega} = 3.33\text{ V}$，完美落入 ESP32-S3 高电平识别区（$>2.48\text{ V}$）且绝不超压；并联总阻值 `3 kΩ` 不会拉垮驱动板内部霍尔信号。
- **如果想在主电池断电时也测滑行方向**：只需通过二极管防倒灌给霍尔 5V 轨供来自 ESP32-S3 侧的 5V（仅耗几毫安），主电池断开时也能 100% 精准读出推车/溜坡方向。

### `ZS-X11H` 驱动板实板跳线 Checklist（两块板都要做！）
1. **外接 PWM 短接点**：用焊锡或跳线帽**短接板子左上角标注的 PWM 短接焊盘**；
2. **板载蓝色电位器**：用小螺丝刀**逆时针拧到最小（最底）**；
3. **调速信号线**：ESP32-S3 的 PWM 接底部 **`P` 脚**，地线接 **`G` 脚**（ZS-X11H 标称 `2.5~5V` 均可识别，ESP32-S3 的 `3.3V` 直连完全兼容！推荐 PWM 频率 `10~12 kHz`）；
4. **刹车脚 `BRAKE`**：高电平有效（`2.5~5V`，且电压越高刹车越猛！）——ESP32-S3 的 `3.3V` GPIO/LEDC PWM 经简单 RC 低通（`1 kΩ + 1 μF`）或直接高电平即可实现线性和满力电子刹车；
5. **共地原则**：左驱动板控制地 `G`、右驱动板控制地 `G`、ESP32-S3 的 `GND` 必须**星型共地**，避免大电流主动力地环路干扰测速信号。

---

## 2. ESP32-S3 推荐引脚分配表（零冲突，已为雷达/超声波/WebUI 预留）

> 已严格避开 ESP32-S3 的 Strapping 启动脚（`GPIO0, 3, 45, 46`）、USB-JTAG（`GPIO19, 20`）及常见 N16R8 模组 Octal PSRAM 占用脚（`GPIO33~37`）。

| 功能分组 | 信号名 | 推荐 GPIO | 硬件外设 | 备注 |
| :--- | :--- | :---: | :--- | :--- |
| **左轮控制（ZS-X11H #1）** | `L_PWM` | `GPIO 4` | LEDC Ch0 (12kHz) | 接左板底部 `P` 脚 |
| | `L_DIR` | `GPIO 5` | GPIO Output | 接左板 `DIR`（低有效反转） |
| | `L_BRAKE` | `GPIO 6` | LEDC Ch2 / GPIO | 接左板 `BRAKE`（高有效线性刹车） |
| | `L_STOP` | `GPIO 7` | GPIO Output | 接左板 `STOP`（低有效硬停机） |
| **左轮 2线霍尔测速** | `L_HALL_A` | `GPIO 8` | **PCNT Unit 0 ChA** | 经 1k/2k 分压接左电机 `Ha` |
| | `L_HALL_B` | `GPIO 9` | **PCNT Unit 0 ChB** | 经 1k/2k 分压接左电机 `Hb` |
| **右轮控制（ZS-X11H #2）** | `R_PWM` | `GPIO 10` | LEDC Ch1 (12kHz) | 接右板底部 `P` 脚 |
| | `R_DIR` | `GPIO 11` | GPIO Output | 接右板 `DIR`（HAL 设 `invert_wheel_mount=True`） |
| | `R_BRAKE` | `GPIO 12` | LEDC Ch3 / GPIO | 接右板 `BRAKE`（高有效线性刹车） |
| | `R_STOP` | `GPIO 13` | GPIO Output | 接右板 `STOP`（低有效硬停机） |
| **右轮 2线霍尔测速** | `R_HALL_A` | `GPIO 14` | **PCNT Unit 1 ChA** | 经 1k/2k 分压接右电机 `Ha` |
| | `R_HALL_B` | `GPIO 15` | **PCNT Unit 1 ChB** | 经 1k/2k 分压接右电机 `Hb` |
| **后续激光雷达（预留）** | `LIDAR_TX / RX` | `GPIO 17 / 18` | UART1 (230400bps) | 适配 RPLIDAR / LD19 等主流单线雷达 |
| **后续超声波阵列（预留）** | `US_TRIG / ECHO` | `GPIO 1, 2, 21, 38` | GPIO / RMT | 推荐用硬件 RMT 精确测回波脉宽 |
| **后续 OLED / IMU（预留）** | `I2C_SDA / SCL` | `GPIO 41 / 42` | I2C0 (400kHz) | 挂 OLED 速度屏 + MPU6050(L2升级) |
| **物理急停按钮（强烈推荐）** | `HW_ESTOP_BTN` | `GPIO 16` | GPIO Input Pullup | 串联常闭蘑菇头急停开关，按下拉低锁死 |

---

## 3. ESP32-S3 双核 FreeRTOS 隔离架构（运动学模块占 CPU < 1%）

为了保证将来 **WebUI 卡顿、Wi-Fi 断线重连或雷达点云暴增** 时，底盘速度闭环与 AEB 刹车依然绝对实时、绝不丢帧飞车，采用严格的 **双核职责隔离**：

```mermaid
flowchart LR
    subgraph Core0["Core 0：网络、UI 与感知决策核（软实时）"]
        WebUI["WebUI / WebSocket 仪表盘 & 调参"]
        Radar["激光雷达 UART1 点云解析"]
        Ultra["超声波 RMT 障碍测距"]
        SafetyArb["安全仲裁节点<br/>生成 SafetyOverride"]
        Radar --> SafetyArb
        Ultra --> SafetyArb
    end

    subgraph IPC["无锁双缓冲 / 队列（单向清晰契约）"]
        DriverQ["DriverInput (方向盘/油门/电门状态)"]
        OverrideQ["SafetyOverride (NONE / SPEED_CAP / SOFT_STOP / HARD_AEB)"]
        TelemQ["SpeedometerReading (km/h, RPM, 里程, LTR, 故障码)"]
    end

    subgraph Core1["Core 1：确定性实时运动学核（100Hz 硬定时，CPU < 1%）"]
        PCNT["硬件 PCNT Unit 0 & 1<br/>2线 Ha+Hb 零开销正反转计数"]
        Sys1["系统 1：模拟阿克曼 + 手感 + 防翻车卫士"]
        Sys2["系统 2：匀加速 + 怠速保轨 + 交叉耦合 + HSA"]
        HAL["统一驱动 HAL：ZS-X11H 换向互锁 + LEDC PWM"]
        PCNT --> Sys2
        Sys1 -->|"WheelSpeedCommand"| Sys2
        Sys2 --> HAL
    end

    WebUI --> DriverQ --> Sys1
    SafetyArb --> OverrideQ --> Sys2
    Sys2 --> TelemQ --> WebUI
```

### 为什么这套架构极度适合 ESP32-S3？
1. **硬件 PCNT 卸载中断风暴**：轮毂电机高速旋转时，两路霍尔每秒几百上千次边沿跳变全部由 ESP32-S3 硬件 PCNT 自动加减计数，**Core 1 每 10 ms 只需读一次计数器并清零**（参见 `Hall2WireQuadDecoder.from_esp32_pcnt_delta()`），完全不打断 Wi-Fi 协议栈！
2. **安全抢占最高优先级**：无论 WebUI 或遥控器在干嘛，只要 Core 0 的超声波/雷达把 `SafetyOverrideLevel.HARD_AEB` 写入共享结构体，Core 1 最多在 **10 ms（1 个控制周期）** 内立刻切断油门并拉满两块 `ZS-X11H` 的 `BRAKE` 脚，**0.26 秒内将 2 m/s 车速完全刹停**（见斜坡/ESP32 专项测试 4）。
3. **调参热更新接口**：WebUI 可直接向 Core 1 推送 `System1Config`（轴距、Expo、高中低速手感）与 `System2Config`（加速度、怠速车速、PID/交叉耦合增益），实时把 `SpeedometerReading` 通过 WebSocket 以 10 Hz 推回浏览器仪表盘。

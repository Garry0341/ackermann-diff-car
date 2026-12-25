# ESP32-S3 模拟阿克曼差动移动桌板车 完整固件工程

本工程基于已通过仿真验证的 **系统 1（模拟阿克曼转向 + 手感 + 防翻车卫士 + 原地转向）** 与 **系统 2（匀加速 + 松电门曲率锁定怠速保轨 + 交叉耦合 + HSA 坡道驻车 + 统一驱动 HAL）**，采用纯 C++17 核心算法库与 ESP32-S3 双核 FreeRTOS 隔离架构，开箱即用。

---

## 1. 工程结构速览

```text
firmware_esp32s3/
├── platformio.ini                   # PlatformIO 配置（esp32s3 实车固件 + native PC 单测）
├── include/
│   └── pin_config.h                 # 完整 ESP32-S3 引脚与电气定义（已避开 Strapping/USB/PSRAM/ADC2）
├── lib/kinematics_core/             # 【纯 C++17 核心库，零 Arduino 依赖，可直接单测】
│   ├── kinematics_types.h           # 系统 1/2 配置结构体与公共数学工具
│   ├── steering_feel.h / .cpp       # 中心死区 + RC Expo + 随速可变转向比 + 阻尼滤波
│   ├── dynamics_guard.h / .cpp      # SSF 防侧翻 + 摩擦圆防侧滑 + 弯道协同降速
│   ├── ackermann_mapper.h / .cpp    # 模拟阿克曼 + 2-DOF 自然不足转向 + 原地转向 (PIVOT)
│   ├── tachometer.h / .cpp          # M/T 混合测速 + 尖峰滤除 + 2线霍尔伪正交解码
│   ├── motion_profile.h / .cpp      # 车身任务空间匀加速/S曲线 + 曲率保形规划
│   ├── speed_controller.h / .cpp    # 前馈抗饱和 PID + Koren-Borenstein 交叉耦合 + 保比例去饱和 + HSA
│   ├── driver_hal.h / .cpp          # 统一驱动 HAL（ZS-X11H/ZS-X11F/H桥/FOC）+ 过零互锁 + 仪表盘
│   └── drive_state_machine.h / .cpp # 非满量程踏板保护 + 刹停再踩倒车(D<->R) + 前限速/后AEB + 急停归零解锁
├── src/                             # 【ESP32-S3 硬件驱动与双核应用层】
│   ├── app_shared.h                 # Core 0 <-> Core 1 线程安全共享数据总线
│   ├── hal_esp32_pcnt.h / .cpp      # 原生硬件 PCNT：左/右轮 2线霍尔(Unit0/1) + 方向盘编码器(Unit2)
│   ├── hal_inputs.h / .cpp          # ADC1 踏板/电池滤波 + 急停/模式按键 + NVS Preferences 掉电保存
│   ├── hal_ultrasonic.h / .cpp      # 前/后超声波非阻塞中断捕获 + 5点中值滤波
│   ├── ui_oled.h / .cpp             # 128x64 I2C OLED 仪表盘与四步标定向导页
│   ├── fx_lights_buzzer.h / .cpp    # WS2812B 汽车级联动车灯 + 有源蜂鸣器倒车变频雷达
│   ├── web_ui_html.h                # 内嵌 PROGMEM 响应式 WebUI（无需刷 SPIFFS）
│   ├── web_server.h / .cpp          # Wi-Fi AP + HTTP + WebSocket 10Hz 遥测与热调参服务
│   └── main.cpp                     # 双核 FreeRTOS 调度（Core 1 100Hz 硬定时闭环 / Core 0 UI与网络）
└── test/test_kinematics_core/
    └── test_main.cpp                # 核心算法与交互状态机纯 C++ 单元测试套件
```

---

## 2. 硬件与趣味外设 BOM 清单（不含原底盘电机/驱动板）

| 类别 | 器件 | 数量 | 参考单价 | 用途说明 |
| :--- | :--- | :---: | :---: | :--- |
| **主控** | ESP32-S3-DevKitC-1 (N16R8 或 N8R2) | 1 | ¥25 | 双核主控 + 3 路硬件 PCNT + Wi-Fi WebUI |
| **驱动与动力** | 红色 `ZS-X11H` 400W 有霍尔驱动板 + 8 寸 `200×50` 轮毂电机 | 各 2 | 已有 | 15 极对有霍尔零速高扭 + 线性电子刹车 |
| **方向盘输入** | 增量光电/机械编码器（摩擦轮传动，如 360~600 PPR） | 1 | ¥15 | 接 PCNT2，支持一键回正校零（预留换电位器接口） |
| **双踏板** | 电动滑板车/卡丁车霍尔油门踏板 & 刹车踏板 | 各 1 | 已有 | 非满量程（如 0.8~2.9V），固件一键标定存 NVS |
| **避障感知** | 超声波模块（HC-SR04 / RCWL-1601，前 1 后 1） | 2 | ¥4 | 前方渐进限速防点头，后方 `<0.45m` 倒车 AEB |
| **屏幕交互** | 0.96 寸 128×64 I2C OLED（SSD1306，4 针） | 1 | ¥8 | 大字车速、档位、电量、前后障碍条、标定提示 |
| **安全急停** | 常闭（NC）蘑菇头急停按钮 | 1 | ¥6 | 最高优先级硬断力，解除后需油门刹车归零解锁 |
| **趣味车灯** | WS2812B 5V 灯带（16 颗：前8+后8） | 1 条 | ¥6 | 转向流水、刹车红灯、倒车白灯、原地呼吸双闪、急停爆闪 |
| **声音反馈** | 5V 有源蜂鸣器模块（低/高电平触发） | 1 | ¥2 | 倒车距离变频“嘀嘀”声、切挡/标定提示音、急停报警 |
| **电量与电平保护** | `1kΩ`/`2kΩ` 电阻若干 + `100kΩ`/`4.7kΩ` 电阻各 1 | 1 包 | ¥1 | 霍尔 & 超声 ECHO 5V→3.3V 分压 + 36V/48V 电池电压采样 |

> 新增趣味外设（WS2812B 灯带 + 有源蜂鸣器 + 电池分压电阻）总 BOM **不到 ¥10**！

---

## 3. 完整 ESP32-S3 接线汇总表（零冲突、零 ADC2/Wi-Fi 冲突）

> **致命电气安全红线**：ESP32-S3 GPIO 最高耐压 **3.3V**！所有 **5V 信号输出端**（左右电机霍尔 `Ha/Hb`、前后超声波 `ECHO`）必须串联 **`1kΩ` 上拉 + `2kΩ` 下拉电阻分压**（`5V × 2 / 3 = 3.33V`）后再接入 GPIO，并且驱动板 `G` 脚、霍尔地、电源地必须与 ESP32-S3 `GND` **星型共地**！

| 功能模块 | 信号名 | ESP32-S3 GPIO | 硬件外设 | 接线与注意事项 |
| :--- | :--- | :---: | :--- | :--- |
| **模拟输入（全在 ADC1，不与 Wi-Fi 冲突）** | `ADC_THROTTLE` | `GPIO 1` | ADC1_CH0 | 接油门踏板信号线（0.5~3.2V 任意范围皆可标定） |
| | `ADC_BRAKE` | `GPIO 2` | ADC1_CH1 | 接刹车踏板信号线 |
| | `ADC_BATTERY` | `GPIO 10` | ADC1_CH9 | 主电池正极经 `100kΩ`(上) + `4.7kΩ`(下) 分压接入（自动识别 36V/48V） |
| **左轮 ZS-X11H #1** | `L_PWM` | `GPIO 4` | LEDC Ch0 | 接左板底部 `P` 脚（板载短接 PWM 焊盘、蓝色电位器拧到底） |
| | `L_DIR` | `GPIO 5` | GPIO OUT | 接左板 `DIR`（低有效反转） |
| | `L_BRAKE` | `GPIO 6` | LEDC Ch2 | 接左板 `BRAKE`（高有效线性电子刹车，推荐加 `1kΩ+1μF` RC 滤波） |
| | `MOTORS_STOP` | `GPIO 7` | GPIO OUT | **同时并联接左板与右板 `STOP` 脚**（低有效，确保双轮同步硬停） |
| **左轮 2线霍尔测速** | `L_HALL_A` | `GPIO 8` | PCNT Unit 0 | 经 `1kΩ/2kΩ` 分压接左电机 `Ha` |
| | `L_HALL_B` | `GPIO 9` | PCNT Unit 0 | 经 `1kΩ/2kΩ` 分压接左电机 `Hb` |
| **右轮 ZS-X11H #2** | `R_PWM` | `GPIO 11` | LEDC Ch1 | 接右板底部 `P` 脚 |
| | `R_DIR` | `GPIO 12` | GPIO OUT | 接右板 `DIR`（固件已默认设 `invert_wheel_mount = true`） |
| | `R_BRAKE` | `GPIO 13` | LEDC Ch3 | 接右板 `BRAKE` |
| **右轮 2线霍尔测速** | `R_HALL_A` | `GPIO 14` | PCNT Unit 1 | 经 `1kΩ/2kΩ` 分压接右电机 `Ha` |
| | `R_HALL_B` | `GPIO 15` | PCNT Unit 1 | 经 `1kΩ/2kΩ` 分压接右电机 `Hb` |
| **方向盘摩擦轮编码器** | `STEER_ENC_A` | `GPIO 39` | PCNT Unit 2 | 摩擦轮 A 相（若 5V 输出需分压） |
| | `STEER_ENC_B` | `GPIO 40` | PCNT Unit 2 | 摩擦轮 B 相 |
| **前/后超声波** | `US_COMMON_TRIG` | `GPIO 21` | GPIO OUT | 并联接前、后两颗超声波的 `TRIG`（180°背向安装零串扰） |
| | `US_FRONT_ECHO` | `GPIO 38` | EXTI 中断 | 经 `1kΩ/2kΩ` 分压接前方超声波 `ECHO` |
| | `US_REAR_ECHO` | `GPIO 47` | EXTI 中断 | 经 `1kΩ/2kΩ` 分压接后方超声波 `ECHO` |
| **OLED / 预留 IMU** | `I2C_SDA / SCL` | `GPIO 41 / 42` | I2C0 400kHz | 接 128×64 SSD1306 OLED（可并联预留 MPU6050 IMU） |
| **安全急停与模式键** | `BTN_ESTOP` | `GPIO 16` | GPIO PULLUP | 接急停蘑菇头按钮到 GND（实车装常闭开关时请将 `pin_config.h` 中 `ESTOP_NC_SWITCH` 改为 `true`） |
| | `BTN_MODE` | `GPIO 0` | GPIO PULLUP | 复用 DevKitC-1 板载 `BOOT` 键（启动后有效）：短按翻页 / 双击原地转向 / 长按 1.5s 标定 |
| **趣味车灯与蜂鸣器** | `WS2812B` | `GPIO 48` | NeoPixel | 兼顾板载 RGB；外接 16 颗灯带时 `[0..7]` 前灯、`[8..15]` 后灯 |
| | `BUZZER` | `GPIO 17` | GPIO OUT | 接有源蜂鸣器控制脚（高电平响） |
| **预留单线雷达** | `LIDAR_RX` | `GPIO 18` | UART1 RX | 预留 LD19 / STL-27L 激光雷达单向点云输入 |

---

## 4. PlatformIO 编译、单测与烧录步骤

### 4.1 安装依赖与一键烧录（VS Code PlatformIO）
1. 用 VS Code 打开 `firmware_esp32s3` 目录（已安装 PlatformIO IDE 插件）。
2. PlatformIO 会根据 `platformio.ini` 自动拉取 `U8g2`、`Adafruit NeoPixel`、`WebSockets` 三个轻量化库。
3. 用 USB-C 线连接 ESP32-S3，点击底部工具栏 **Build（编译）** → **Upload（烧录）**，或执行命令：
   ```bash
   pio run -e esp32s3 -t upload
   pio device monitor -b 115200
   ```
4. **注意模组 PSRAM 类型**：`platformio.ini` 默认配置适配常见的 `N16R8`（`qio_opi`）。如果你的板子是无 PSRAM 的普通 ESP32-S3，注释掉 `board_build.arduino.memory_type = qio_opi` 即可。

### 4.2 运行纯 C++ 核心算法宿主单元测试（无需插板子）
在已安装 `g++` / `MinGW` 的电脑上直接运行：
```bash
pio test -e native
```
单测将自动验证：非满量程踏板重映射与断线保护、一脚刹停再踩切倒车（`D <-> R`）、原地转向安全边界、前超声渐进限速 + 后超声倒车 AEB、物理急停归零解锁、Web 遥控 350ms 看门狗、系统 1/2 核心数值对齐。

---

## 5. 首次上电一键标定流程（必做，30 秒搞定）

**标定前务必先把两个驱动轮架空离地！** 支持两种方式任选其一：

### 方式 A：板载模式键 + OLED 屏幕引导（免手机）
1. **长按 `BTN_MODE`（板载 BOOT 键）1.5 秒**，OLED 自动弹出 `CALIBRATION` 页面。
2. **第 1 步**：双脚完全松开油门和刹车踏板 → 短按一下 `BTN_MODE`（记录松开基准 `raw_min`）。
3. **第 2 步**：把**油门踏板踩到底**并保持 → 短按一下 `BTN_MODE`（记录油门满程 `raw_max`）。
4. **第 3 步**：把**刹车踏板踩到底**并保持 → 短按一下 `BTN_MODE`（记录刹车满程 `raw_max`）。
5. **第 4 步**：把**方向盘摆正到直行中位** → 短按一下 `BTN_MODE`（方向盘归零，并自动写入 NVS Flash 掉电保存！）。

### 方式 B：手机连 WebUI 一键点选（更直观）
1. 手机连接 Wi-Fi 热点：
   - **SSID**：`AckermannCar-S3`
   - **密码**：`12345678`
2. 手机浏览器打开 **`http://192.168.4.1`**（内嵌在 ESP32 Flash 中，无需额外上传文件系统）。
3. 在「非满量程踏板 & 方向盘标定」卡片中按 `1 -> 2 -> 3 -> 4 -> 保存到 Flash` 依次点击，同时可在顶部实时看到油门/刹车原始 ADC 数值与百分比跳变。

---

## 6. 驾驶交互手感说明

- **前进（`D`）**：静止 `HOLD` 下踩油门直接起步；松油门自动进入**曲率锁定怠速/滑行保轨**（可在 WebUI 切换「自动挡怠速爬行」或「滑行至停稳」）。
- **一脚刹停，停稳再踩切倒车（`D <-> R`）**：
  - `D` 挡前进中踩刹车 → 平顺保轨刹停；**就算一直踩着刹车不放也牢牢锁在 `HOLD`，绝不会突然窜成倒车**；
  - 停稳后**松开刹车，再次踩下刹车踏板** → 自动切入 `R` 挡比例倒车（默认限速 `1.0 m/s`，蜂鸣器随障碍距离变频“嘀嘀”响，尾灯亮白灯）；
  - `R` 挡倒车中踩油门 → 先刹停再切回 `D` 挡。
- **原地转向（`PIVOT` 坦克掉头）**：车速停稳后，**双击 `BTN_MODE` 键**或在 WebUI 点 **「原地转向」** 进入 `PIVOT` 挡（全车琥珀黄呼吸双闪），转动方向盘即可左右轮反向等速柔和原地旋转；再次双击或点按钮退出。
- **物理急停与归零解锁**：拍下急停蘑菇头（或 WebUI 点急停）瞬间切断双轮动力并满力电子刹车；解除急停后，**必须油门和刹车同时完全松开保持 0.25s** 才会解锁，彻底杜绝误窜车。
- **实车架空首试检查项**：
  1. 手动向前转动左轮、右轮，在 OLED 第 2 页（短按 `BTN_MODE`）或 WebUI 确认 `L RPM` 与 `R RPM` **同时为正数**；若右轮显示负数，把 `main.cpp` 中 `right_tach_sample` 的 `invert_dir` 取反即可。
  2. 轻踩油门确认左右轮旋转方向均为向前；若某轮反转，反转对应 `MotorDriverProfile::zs_x11h_hall(invert_wheel_mount)` 即可。
  3. 用手遮挡后方超声波（`< 0.45m`）并挂入 `R` 挡，确认立刻触发 `REAR AEB` 红灯爆闪、蜂鸣器长鸣且轮子瞬间刹停。

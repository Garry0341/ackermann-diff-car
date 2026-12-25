/**
 * @file pin_config.h
 * @brief ESP32-S3 完整硬件引脚分配与电气安全定义
 *
 * 引脚规划铁律（已全部核验，零冲突）：
 * 1. 严避 Strapping 启动脚：GPIO 3, 45, 46（GPIO 0 仅在启动后复用为板载多功能轻触按键）
 * 2. 严避 USB-JTAG/CDC：GPIO 19, 20；严避串口日志：GPIO 43, 44
 * 3. 严避 SPI Flash / N16R8 Octal PSRAM：GPIO 26 ~ 37
 * 4. 所有模拟采样（油门/刹车/电池电压）全部锁定在 ADC1（GPIO 1~10），
 *    彻底避免 Wi-Fi 开启时 ADC2 无法采样的经典坑！
 *
 * 致命安全提醒：
 * - ZS-X11H 霍尔 Ha/Hb 与超声波 ECHO 均为 5V 电平，ESP32-S3 仅耐压 3.3V！
 *   必须串联 1kΩ + 2kΩ 电阻分压（5V * 2/3 = 3.33V）或使用电平转换模块后再接入！
 */

#pragma once

#include <stdint.h>

namespace PinConfig {

// ============================================================================
// 1. 模拟输入（全部位于 ADC1：GPIO 1~10，与 Wi-Fi 100% 共存零冲突）
// ============================================================================
constexpr int ADC_THROTTLE_PIN  = 1;   // ADC1_CH0：油门踏板模拟输入（非满量程，支持 NVS 标定）
constexpr int ADC_BRAKE_PIN     = 2;   // ADC1_CH1：刹车踏板模拟输入（非满量程，支持 NVS 标定）
constexpr int ADC_BATTERY_PIN   = 10;  // ADC1_CH9：主电池分压采样（推荐 100kΩ + 4.7kΩ，适配 24V~60V）

// 若未来把方向盘从摩擦轮编码器切换为模拟电位器，可将此开关改为 1 并指定 ADC1 空脚
#ifndef STEERING_USE_ADC_POT
#define STEERING_USE_ADC_POT 0
#endif

// ============================================================================
// 2. 左轮控制（ZS-X11H #1）与 2 线霍尔 PCNT0
// ============================================================================
constexpr int L_PWM_PIN         = 4;   // LEDC 12kHz -> 左板底部 P 脚
constexpr int L_DIR_PIN         = 5;   // GPIO 输出  -> 左板 DIR（低有效反转）
constexpr int L_BRAKE_PIN       = 6;   // LEDC 线性刹车 -> 左板 BRAKE（高有效，2.5~5V 越高压越猛）
constexpr int MOTORS_STOP_PIN   = 7;   // GPIO 输出  -> 同时并联接左/右板 STOP（低有效硬停机，同步断力更安全）

constexpr int L_HALL_A_PIN      = 8;   // PCNT Unit 0 ChA -> 经 1k/2k 分压接左电机 Ha
constexpr int L_HALL_B_PIN      = 9;   // PCNT Unit 0 ChB -> 经 1k/2k 分压接左电机 Hb

// ============================================================================
// 3. 右轮控制（ZS-X11H #2）与 2 线霍尔 PCNT1
// ============================================================================
constexpr int R_PWM_PIN         = 11;  // LEDC 12kHz -> 右板底部 P 脚
constexpr int R_DIR_PIN         = 12;  // GPIO 输出  -> 右板 DIR（HAL 内设 invert_wheel_mount=true）
constexpr int R_BRAKE_PIN       = 13;  // LEDC 线性刹车 -> 右板 BRAKE（高有效）

constexpr int R_HALL_A_PIN      = 14;  // PCNT Unit 1 ChA -> 经 1k/2k 分压接右电机 Ha
constexpr int R_HALL_B_PIN      = 15;  // PCNT Unit 1 ChB -> 经 1k/2k 分压接右电机 Hb

// ============================================================================
// 4. 方向盘摩擦轮增量编码器（PCNT2）
// ============================================================================
constexpr int STEER_ENC_A_PIN   = 39;  // PCNT Unit 2 ChA -> 摩擦轮 A 相（3.3V 或分压）
constexpr int STEER_ENC_B_PIN   = 40;  // PCNT Unit 2 ChB -> 摩擦轮 B 相

// ============================================================================
// 5. 前/后超声波避障（180° 背向安装，共用 TRIG 无串扰、独立 ECHO）
// ============================================================================
constexpr int US_COMMON_TRIG_PIN = 21; // 前/后超声波共用 10us TRIG 触发脚
constexpr int US_FRONT_ECHO_PIN  = 38; // 前方超声波 ECHO（5V 务必经 1k/2k 分压！）
constexpr int US_REAR_ECHO_PIN   = 47; // 后方超声波 ECHO（5V 务必经 1k/2k 分压！）

// ============================================================================
// 6. 人机交互：I2C OLED、安全急停、模式/校准键、WS2812B 车灯、有源蜂鸣器
// ============================================================================
constexpr int I2C_SDA_PIN       = 41;  // I2C0 SDA -> 128x64 SSD1306 OLED（同时预留挂载 MPU6050 IMU）
constexpr int I2C_SCL_PIN       = 42;  // I2C0 SCL -> 400kHz

constexpr int BTN_ESTOP_PIN     = 16;  // 物理急停蘑菇头按钮（默认推荐常闭触点接 GND，断开=触发急停）
constexpr bool ESTOP_NC_SWITCH  = false; // false=常开按钮(按下拉低触发急停，方便裸板测试)；实车装常闭蘑菇头改为 true！

constexpr int BTN_MODE_PIN      = 0;   // 多功能轻触键（复用 DevKitC-1 板载 BOOT 键，启动后有效：短按翻页/双击原地转向/长按校准）

constexpr int WS2812B_PIN       = 48;  // WS2812B 车灯带数据脚（兼顾 DevKitC-1 板载 RGB，实车外接灯带直接从此脚引出）
constexpr uint16_t WS2812B_COUNT = 16; // 默认 16 颗灯珠（前 8 颗：左4+右4；后 8 颗：左4+右4；无外接灯带时板载1颗也正常显示）

constexpr int BUZZER_PIN        = 17;  // 有源蜂鸣器（高电平响，建议经 1k 电阻接 S8050 NPN 三极管驱动）
constexpr bool BUZZER_ACTIVE_HIGH = true;

// ============================================================================
// 7. 未来 L2 激光雷达预留接口（LD19 / STL-27L 单向串口吐点云仅需 RX）
// ============================================================================
constexpr int LIDAR_RX_PIN      = 18;  // UART1 RX（230400bps，预留单线雷达点云接收）

// ============================================================================
// 8. LEDC PWM 通道与电气参数
// ============================================================================
constexpr uint32_t MOTOR_PWM_FREQ_HZ = 12000; // ZS-X11H 推荐 10~12kHz
constexpr uint8_t  MOTOR_PWM_RES_BITS = 10;   // 10-bit 分辨率（0 ~ 1023）
constexpr uint16_t MOTOR_PWM_MAX_CCR  = (1U << MOTOR_PWM_RES_BITS) - 1U;

constexpr uint8_t LEDC_CH_L_PWM   = 0;
constexpr uint8_t LEDC_CH_R_PWM   = 1;
constexpr uint8_t LEDC_CH_L_BRAKE = 2;
constexpr uint8_t LEDC_CH_R_BRAKE = 3;

// 电池电压分压比：V_bat = V_adc * BATTERY_DIVIDER_RATIO
// 推荐电阻：上拉 R_top = 100kΩ，下拉 R_bot = 4.7kΩ -> (100 + 4.7) / 4.7 = 22.2766
// 满电 54.6V (13S/48V) 时 ADC 仅 2.45V，安全留余量
constexpr float BATTERY_DIVIDER_RATIO = (100.0f + 4.7f) / 4.7f;

} // namespace PinConfig

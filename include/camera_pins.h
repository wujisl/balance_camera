/**
 * @file camera_pins.h
 * @brief GC2145 摄像头 DVP 引脚映射
 *
 * 适用硬件：Hiwonder ESP32-CAM carrier board V1.0
 * 主控：ESP32-S3-WROOM-1U-N8R8
 * 传感器：GC2145 (2 MP, 8-bit 并行 DVP)
 *
 * @note
 * 本引脚映射参考 Hiwonder 官方 Arduino 例程中使用的 ESP32S3-EYE 兼容定义，
 * 并结合该载板原理图中的 DVP 信号走线整理得出。
 *
 * ⚠️ 以下引脚需根据实际载板原理图/丝印核对；
 *    若后续用户提供具体 GPIO 表，请直接替换此处宏定义。
 */

#pragma once

// 选择摄像头板型（仅用于引用统一命名，实际引脚由下方宏指定）
#define CAMERA_MODEL_HIWONDER_ESP32S3_CAM_V1

// -------------------------------------------------------------------------
// 电源/复位控制
// -------------------------------------------------------------------------
// PWDN: 高有效（GC2145 掉电控制）；板上若已硬件固定，可设为 -1
#define PWDN_GPIO_NUM    -1
// RESETB: 低有效（GC2145 复位）；板上若已硬件固定，可设为 -1
#define RESET_GPIO_NUM   -1

// -------------------------------------------------------------------------
// SCCB / I2C（在载板排针上标为 SDA/SCL）
// GC2145 7-bit 地址：0x3C（写 0x78 / 读 0x79）
// -------------------------------------------------------------------------
#define SIOD_GPIO_NUM    4   // SDA
#define SIOC_GPIO_NUM    5   // SCL

// -------------------------------------------------------------------------
// DVP 时钟
// -------------------------------------------------------------------------
#define XCLK_GPIO_NUM    15  // 传感器主时钟输入（LEDC 生成，默认 15 MHz）
#define PCLK_GPIO_NUM    13  // 像素时钟输出

// -------------------------------------------------------------------------
// DVP 同步信号
// -------------------------------------------------------------------------
#define VSYNC_GPIO_NUM   6   // 帧同步
#define HREF_GPIO_NUM    7   // 行同步（HSYNC/HREF）

// -------------------------------------------------------------------------
// DVP 8-bit 数据（GC2145 使用 Y2~Y9 作为 8-bit 输出）
// -------------------------------------------------------------------------
#define Y2_GPIO_NUM      11  // D0
#define Y3_GPIO_NUM      9   // D1
#define Y4_GPIO_NUM      8   // D2
#define Y5_GPIO_NUM      10  // D3
#define Y6_GPIO_NUM      12  // D4
#define Y7_GPIO_NUM      18  // D5
#define Y8_GPIO_NUM      17  // D6
#define Y9_GPIO_NUM      16  // D7

// XCLK 输出频率（典型值 15 MHz；GC2145 可支持 10~24 MHz）
#define XCLK_FREQ_HZ     15000000

// -------------------------------------------------------------------------
// 图像分辨率选择（影响帧率与网络负载）
// -------------------------------------------------------------------------
// 取消下面一行的注释使用 QQVGA（160x120，帧率更高，推荐首次测试）：
// #define CAMERA_USE_QQVGA

#ifdef CAMERA_USE_QQVGA
#define CAMERA_FRAME_SIZE   FRAMESIZE_QQVGA   // 160x120
#define CAMERA_FRAME_WIDTH  160
#define CAMERA_FRAME_HEIGHT 120
#else
#define CAMERA_FRAME_SIZE   FRAMESIZE_QVGA    // 320x240
#define CAMERA_FRAME_WIDTH  320
#define CAMERA_FRAME_HEIGHT 240
#endif

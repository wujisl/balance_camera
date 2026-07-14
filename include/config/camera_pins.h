/**
 * @file camera_pins.h
 * @brief GC2145 camera pin mapping and frame-size selection.
 */
#pragma once

#define CAMERA_MODEL_HIWONDER_ESP32S3_CAM_V1

#define PWDN_GPIO_NUM    -1
#define RESET_GPIO_NUM   -1
#define SIOD_GPIO_NUM    4
#define SIOC_GPIO_NUM    5
#define XCLK_GPIO_NUM    15
#define PCLK_GPIO_NUM    13
#define VSYNC_GPIO_NUM   6
#define HREF_GPIO_NUM    7
#define Y2_GPIO_NUM      11
#define Y3_GPIO_NUM      9
#define Y4_GPIO_NUM      8
#define Y5_GPIO_NUM      10
#define Y6_GPIO_NUM      12
#define Y7_GPIO_NUM      18
#define Y8_GPIO_NUM      17
#define Y9_GPIO_NUM      16
#define XCLK_FREQ_HZ     15000000

// Define CAMERA_USE_QQVGA only when the lower 160x120 resolution is required.
// Calibration is resolution-specific: recalibrate after changing this switch.
#ifdef CAMERA_USE_QQVGA
#define CAMERA_FRAME_SIZE   FRAMESIZE_QQVGA
#define CAMERA_FRAME_WIDTH  160
#define CAMERA_FRAME_HEIGHT 120
#else
#define CAMERA_FRAME_SIZE   FRAMESIZE_QVGA
#define CAMERA_FRAME_WIDTH  320
#define CAMERA_FRAME_HEIGHT 240
#endif

/**
 * @file vision_i2c.h
 * @brief 相机 ESP32-S3 到主板的 I2C 视觉结果从机接口。
 */

#pragma once

#include <stdint.h>
#include "vision_algorithm.h"

// 相机模块扩展接口：IO47、IO48，独立于 GC2145 的 SCCB GPIO4/GPIO5。
#define VISION_I2C_ADDRESS 0x42
#define VISION_I2C_SDA     47
#define VISION_I2C_SCL     48
#define VISION_I2C_FREQ    400000
#define VISION_I2C_MAGIC   0xA5
#define VISION_I2C_VERSION 1
#define VISION_I2C_PACKET_SIZE 16

#define VISION_I2C_FLAG_FOUND       0x01
#define VISION_I2C_FLAG_HELD        0x02
#define VISION_I2C_FLAG_TARGET_VALID 0x04

#pragma pack(push, 1)
typedef struct {
    uint8_t  magic;
    uint8_t  version;
    uint16_t sequence;
    uint8_t  flags;
    int16_t  center_error_permille;
    int16_t  target_error_permille;
    int16_t  angle_cdeg;
    uint8_t  valid_rows;
    uint8_t  missed_frames;
    uint8_t  threshold_used;
    uint8_t  reserved;
    uint8_t  crc8;
} VisionI2cPacket;
#pragma pack(pop)

static_assert(sizeof(VisionI2cPacket) == VISION_I2C_PACKET_SIZE,
              "VisionI2cPacket must remain 16 bytes");

/** 初始化 GPIO47/48 上的 I2C 从机。 */
bool vision_i2c_begin(void);

/** 将当前帧的视觉结果原子发布给下次 I2C 主机读取。 */
void vision_i2c_publish(const VisionResult *result, uint16_t image_width);

/** CRC-8/ATM（poly=0x07, init=0x00），供主板侧复用。 */
uint8_t vision_i2c_crc8(const uint8_t *data, uint8_t len);

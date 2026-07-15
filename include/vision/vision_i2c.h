/** @file vision_i2c.h @brief Version-2 bidirectional camera I2C protocol. */
#pragma once

#include <stdint.h>
#include "vision/vision_algorithm.h"

#define VISION_I2C_ADDRESS 0x42
#define VISION_I2C_SDA 47
#define VISION_I2C_SCL 48
#define VISION_I2C_FREQ 400000
#define VISION_I2C_VERSION 2
#define VISION_I2C_CHASSIS_MAGIC 0xB6
#define VISION_I2C_TRACKING_MAGIC 0xB7
#define VISION_I2C_CHASSIS_PACKET_SIZE 20
#define VISION_I2C_TRACKING_PACKET_SIZE 24
#define VISION_CHASSIS_FLAG_BALANCING 0x01
#define VISION_CHASSIS_FLAG_TRACKING_ENABLED 0x02
#define VISION_CHASSIS_FLAG_WHEEL_SPEED_VALID 0x04
#define VISION_TRACKING_FLAG_VALID 0x01
#define VISION_TRACKING_FLAG_HELD 0x02
#define VISION_TRACKING_FLAG_CALIBRATED 0x04
#define VISION_TRACKING_FLAG_QUALITY_OK 0x08
#define VISION_TRACKING_FLAG_FOUND 0x10

#pragma pack(push, 1)
typedef struct {
    uint8_t magic, version; uint16_t sequence; uint8_t flags;
    int16_t left_speed_mmps, right_speed_mmps, forward_target_mmps;
    uint32_t timestamp_ms; uint8_t reserved[4]; uint8_t crc8;
} VisionChassisPacket;
typedef struct {
    uint8_t magic, version; uint16_t vision_sequence, chassis_sequence; uint8_t flags;
    int16_t lateral_error_mm, heading_error_cdeg, curvature_milliper_m, delta_speed_target_mmps;
    uint8_t quality, valid_rows, missed_frames; uint16_t lookahead_mm;
    uint8_t threshold_used; int16_t target_x; uint8_t crc8;
} VisionTrackingPacket;
#pragma pack(pop)
static_assert(sizeof(VisionChassisPacket) == VISION_I2C_CHASSIS_PACKET_SIZE, "Chassis packet must be 20 bytes");
static_assert(sizeof(VisionTrackingPacket) == VISION_I2C_TRACKING_PACKET_SIZE, "Tracking packet must be 24 bytes");

bool vision_i2c_begin(void);
void vision_i2c_publish(const VisionResult *result, const VisionParams *params,
                        uint16_t image_width, uint16_t image_height);
uint8_t vision_i2c_crc8(const uint8_t *data, uint8_t len);

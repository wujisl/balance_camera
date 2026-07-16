#pragma once

#include <stdint.h>

#include "vision/vision_pipeline.h"

#define VISION_I2C_ADDRESS 0x42
#define VISION_I2C_SDA 47
#define VISION_I2C_SCL 48
#define VISION_I2C_FREQ 400000
#define VISION_I2C_VERSION 2
#define VISION_I2C_CHASSIS_MAGIC 0xB6
#define VISION_I2C_TRACKING_MAGIC 0xB7
#define VISION_CHASSIS_FLAG_BALANCING 0x01
#define VISION_CHASSIS_FLAG_TRACKING_ENABLED 0x02
#define VISION_CHASSIS_FLAG_WHEEL_SPEED_VALID 0x04
#define VISION_TRACKING_FLAG_VALID 0x01
#define VISION_TRACKING_FLAG_HELD 0x02
#define VISION_TRACKING_FLAG_CALIBRATED 0x04
#define VISION_TRACKING_FLAG_QUALITY_OK 0x08
#define VISION_TRACKING_FLAG_FOUND 0x10

#pragma pack(push, 1)
struct VisionChassisPacket {
    uint8_t magic, version;
    uint16_t sequence;
    uint8_t flags;
    int16_t left_speed_mmps, right_speed_mmps, forward_target_mmps;
    uint32_t timestamp_ms;
    uint8_t reserved[4];
    uint8_t crc8;
};

struct VisionTrackingPacket {
    uint8_t magic, version;
    uint16_t vision_sequence, chassis_sequence;
    uint8_t flags;
    int16_t lateral_error_mm, heading_error_cdeg, curvature_milliper_m;
    int16_t delta_speed_target_mmps;
    uint8_t quality, valid_rows, missed_frames;
    uint16_t lookahead_mm;
    uint8_t threshold_used;
    int16_t target_x;
    uint8_t crc8;
};
#pragma pack(pop)

static_assert(sizeof(VisionChassisPacket) == 20, "I2C chassis packet must remain 20 bytes");
static_assert(sizeof(VisionTrackingPacket) == 24, "I2C tracking packet must remain 24 bytes");

uint8_t vision_i2c_crc8(const uint8_t *data, uint8_t length);
bool vision_i2c_begin();
VisionChassisInput vision_i2c_chassis();
void vision_i2c_publish(const VisionPipelineResult &result);

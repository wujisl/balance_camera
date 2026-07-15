/** @file vision_geometry.h @brief Ground geometry and differential-speed setpoint. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "vision/vision_algorithm.h"

typedef struct {
    bool wheel_speed_valid;
    bool tracking_enabled;
    uint16_t sequence;
    int16_t left_speed_mmps;
    int16_t right_speed_mmps;
    uint32_t timestamp_ms;
} VisionChassisState;

typedef struct {
    bool calibrated;
    bool track_valid;
    bool quality_ok;
    int16_t lateral_error_mm;
    int16_t heading_error_cdeg;
    int16_t curvature_milliper_m;
    int16_t delta_speed_target_mmps;
    uint16_t lookahead_mm;
    uint8_t quality;
} VisionTrackingGeometry;

bool vision_geometry_compute(const VisionResult *result, const VisionParams *params,
                             uint16_t lookahead_y,
                             uint16_t image_width, uint16_t image_height,
                             const VisionChassisState *chassis,
                             VisionTrackingGeometry *geometry);

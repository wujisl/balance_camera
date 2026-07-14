/**
 * @file vision_calibration.h
 * @brief Generated camera calibration constants.
 *
 * This checked-in fallback deliberately remains invalid.  The host calibration
 * wizard overwrites this file only after intrinsic and ground validation pass.
 */
#pragma once

#include <stdint.h>

typedef struct {
    bool valid;
    uint16_t image_width;
    uint16_t image_height;
    float camera_matrix[9];       // row-major K
    float distortion[5];          // k1, k2, p1, p2, k3
    float ground_homography[9];   // undistorted pixel -> ground metres
    float wheel_track_m;
    float max_delta_speed_mps;
} VisionCalibration;

static constexpr VisionCalibration kVisionCalibration = {
    false, 320, 240,
    {1.0F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F, 0.0F, 0.0F, 1.0F},
    {0.0F, 0.0F, 0.0F, 0.0F, 0.0F},
    {1.0F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F, 0.0F, 0.0F, 1.0F},
    0.200F, 0.080F,
};

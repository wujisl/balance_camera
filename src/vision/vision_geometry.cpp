/**
 * @file vision_geometry.cpp
 * @brief Converts a detected image lookahead point into a safe wheel-speed
 *        difference setpoint.  It intentionally contains no motor control.
 */

#include <math.h>
#include <stdint.h>

#include "config/vision_calibration.h"
#include "vision/vision_geometry.h"

namespace {

static float clampf(float value, float low, float high)
{
    return value < low ? low : (value > high ? high : value);
}

static int16_t clamp_i16(float value)
{
    if (value > 32767.0F) return 32767;
    if (value < -32768.0F) return -32768;
    return (int16_t)lroundf(value);
}

// Iterative inverse of OpenCV's 5-coefficient radial/tangential distortion.
static bool undistort_pixel(float u, float v, float *undistorted_u, float *undistorted_v)
{
    const VisionCalibration &c = kVisionCalibration;
    const float fx = c.camera_matrix[0];
    const float fy = c.camera_matrix[4];
    const float cx = c.camera_matrix[2];
    const float cy = c.camera_matrix[5];
    if (fx <= 1.0F || fy <= 1.0F) return false;

    const float xd = (u - cx) / fx;
    const float yd = (v - cy) / fy;
    float x = xd;
    float y = yd;
    const float k1 = c.distortion[0], k2 = c.distortion[1], p1 = c.distortion[2];
    const float p2 = c.distortion[3], k3 = c.distortion[4];
    for (uint8_t i = 0; i < 5; ++i) {
        const float r2 = x * x + y * y;
        const float radial = 1.0F + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;
        if (fabsf(radial) < 0.0001F) return false;
        const float dx = 2.0F * p1 * x * y + p2 * (r2 + 2.0F * x * x);
        const float dy = p1 * (r2 + 2.0F * y * y) + 2.0F * p2 * x * y;
        x = (xd - dx) / radial;
        y = (yd - dy) / radial;
    }
    *undistorted_u = x * fx + cx;
    *undistorted_v = y * fy + cy;
    return true;
}

static bool pixel_to_ground(float u, float v, float *ground_x, float *ground_y)
{
    float uu, vv;
    if (!undistort_pixel(u, v, &uu, &vv)) return false;
    const float *h = kVisionCalibration.ground_homography;
    const float w = h[6] * uu + h[7] * vv + h[8];
    if (fabsf(w) < 0.00001F) return false;
    *ground_x = (h[0] * uu + h[1] * vv + h[2]) / w;
    *ground_y = (h[3] * uu + h[4] * vv + h[5]) / w;
    return isfinite(*ground_x) && isfinite(*ground_y);
}
} // namespace

bool vision_geometry_compute(const VisionResult *result, uint16_t lookahead_y,
                             uint16_t image_width, uint16_t image_height,
                             const VisionChassisState *chassis,
                             VisionTrackingGeometry *geometry)
{
    if (geometry == nullptr) return false;
    *geometry = {};
    geometry->calibrated = kVisionCalibration.valid &&
                            kVisionCalibration.image_width == image_width &&
                            kVisionCalibration.image_height == image_height;
    if (result == nullptr || chassis == nullptr || !geometry->calibrated ||
        !result->found || result->is_held || result->target_x < 0 ||
        !chassis->tracking_enabled || !chassis->wheel_speed_valid ||
        lookahead_y >= image_height || result->valid_rows < 8) {
        return true;
    }

    float x = 0.0F, y = 0.0F;
    if (!pixel_to_ground((float)result->target_x, (float)lookahead_y, &x, &y) || y <= 0.02F) {
        return true;
    }

    const float denom = x * x + y * y;
    if (denom < 0.0004F) return true;
    // Ground +X points right, while positive curvature / positive delta-v is a
    // left turn (right wheel faster), hence the required minus sign.
    const float curvature = -2.0F * x / denom;
    const float forward_speed = 0.5F * ((float)chassis->left_speed_mmps +
                                         (float)chassis->right_speed_mmps) / 1000.0F;
    const float delta_mps = clampf(forward_speed * kVisionCalibration.wheel_track_m * curvature,
                                   -kVisionCalibration.max_delta_speed_mps,
                                   kVisionCalibration.max_delta_speed_mps);
    geometry->lateral_error_mm = clamp_i16(x * 1000.0F);
    geometry->heading_error_cdeg = clamp_i16(result->angle_deg * 100.0F);
    geometry->curvature_milliper_m = clamp_i16(curvature * 1000.0F);
    geometry->delta_speed_target_mmps = clamp_i16(delta_mps * 1000.0F);
    geometry->lookahead_mm = (uint16_t)clampf(sqrtf(denom) * 1000.0F, 0.0F, 65535.0F);
    geometry->quality = (uint8_t)clampf((float)result->valid_rows * 2.0F, 0.0F, 100.0F);
    geometry->quality_ok = geometry->quality >= 20;
    geometry->track_valid = geometry->quality_ok;
    if (!geometry->track_valid) geometry->delta_speed_target_mmps = 0;
    return true;
}

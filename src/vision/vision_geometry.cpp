/**
 * @file vision_geometry.cpp
 * @brief Converts local image line error into a safe wheel-speed difference.
 *        It intentionally contains no motor control or terrain estimation.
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

} // namespace

bool vision_geometry_compute(const VisionResult *result, const VisionParams *params,
                             uint16_t lookahead_y,
                             uint16_t image_width, uint16_t image_height,
                             const VisionChassisState *chassis,
                             VisionTrackingGeometry *geometry)
{
    if (geometry == nullptr) return false;
    *geometry = {};
    geometry->calibrated = kVisionCalibration.intrinsics_valid &&
                            kVisionCalibration.alignment_valid &&
                            kVisionCalibration.image_width == image_width &&
                            kVisionCalibration.image_height == image_height;
    if (result == nullptr || params == nullptr || chassis == nullptr || !geometry->calibrated ||
        !result->found || result->is_held || result->target_x < 0 || result->target_y < 0 ||
        !chassis->wheel_speed_valid ||
        lookahead_y >= image_height || lookahead_y != kVisionCalibration.lookahead_y ||
        result->valid_rows < 8) {
        return true;
    }

    float target_u = 0.0F, ignored_v = 0.0F;
    float zero_u = 0.0F, zero_v = 0.0F;
    const float target_y = (float)result->target_y;
    const float theta_zero_rad = kVisionCalibration.theta_zero_deg *
                                 (3.14159265358979323846F / 180.0F);
    // Move the calibrated straight-line zero to the actual fallback row.
    const float zero_x_at_target = kVisionCalibration.x_zero + tanf(theta_zero_rad) *
                                   ((float)lookahead_y - target_y);
    if (!undistort_pixel((float)result->target_x, target_y, &target_u, &ignored_v) ||
        !undistort_pixel(zero_x_at_target, target_y, &zero_u, &zero_v)) {
        return true;
    }
    const float lateral_normalized = (target_u - zero_u) / (0.5F * (float)image_width);
    const float heading_rad = (result->angle_deg - kVisionCalibration.theta_zero_deg) *
                              (3.14159265358979323846F / 180.0F);
    // Positive image X means line right. Positive delta-v means turn left,
    // hence the explicit minus sign.  This local image law does not assume a
    // flat ground plane and remains valid as perspective changes on a slope.
    const float lateral_gain = (float)params->tracking_lateral_gain_x100 / 100.0F;
    const float heading_gain = (float)params->tracking_heading_gain_x100 / 100.0F;
    const float max_delta_mps = (float)params->tracking_max_delta_mmps / 1000.0F;
    const float speed_feedback_gain =
        (float)params->tracking_speed_feedback_gain_x100 / 100.0F;
    const float steering = lateral_gain * lateral_normalized + heading_gain * heading_rad;
    const float forward_speed = 0.5F * ((float)chassis->left_speed_mmps +
                                         (float)chassis->right_speed_mmps) / 1000.0F;
    // Preserve the former visual range while reserving extra output for tire
    // friction/differential-loop steady-state droop compensation.
    const float nominal_limit = speed_feedback_gain > 0.0F
        ? max_delta_mps / (1.0F + speed_feedback_gain * 0.6667F)
        : max_delta_mps;
    const float visual_delta_mps = clampf(-forward_speed * steering,
                                          -nominal_limit, nominal_limit);
    const float measured_delta_mps = ((float)chassis->right_speed_mmps -
                                      (float)chassis->left_speed_mmps) / 1000.0F;
    const float differential_error_mps = visual_delta_mps - measured_delta_mps;
    const float delta_mps = clampf(visual_delta_mps +
                                   speed_feedback_gain * differential_error_mps,
                                   -max_delta_mps, max_delta_mps);
    // Legacy packet fields are retained for I2C compatibility.  Their debug
    // units are normalized-x*1000 and steering*1000 respectively, not metres.
    geometry->lateral_error_mm = clamp_i16(lateral_normalized * 1000.0F);
    geometry->heading_error_cdeg = clamp_i16(heading_rad * 100.0F);
    geometry->curvature_milliper_m = clamp_i16(steering * 1000.0F);
    geometry->delta_speed_target_mmps = clamp_i16(delta_mps * 1000.0F);
    geometry->lookahead_mm = 0;  // No false physical-distance claim on non-flat terrain.
    geometry->quality = (uint8_t)clampf((float)result->valid_rows * 2.0F, 0.0F, 100.0F);
    geometry->quality_ok = geometry->quality >= 20;
    geometry->track_valid = geometry->quality_ok;
    if (!geometry->track_valid) geometry->delta_speed_target_mmps = 0;
    return true;
}

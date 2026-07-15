/** @file vision_algorithm.h @brief Public black-line detector interface. */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <esp_camera.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VISION_MODE_RAW 0
#define VISION_MODE_PROCESSED 1
#define VISION_MODE_BINARY 2
#define VISION_MODE_EDGE 3
#define VISION_MODE_GRAY 4
#define VISION_MODE_GRAY_RAW 5

typedef struct {
    uint8_t mode, threshold;
    uint16_t roi_y1, roi_y2, min_line_width, max_line_width;
    bool invert;
    uint8_t contrast100;
    bool use_otsu;
    uint8_t otsu_min_threshold, otsu_max_threshold, otsu_max_step, otsu_alpha;
    uint16_t foreground_min_x10pct, foreground_max_x10pct;
    uint8_t edge_threshold;
    uint16_t lookahead_y;
    bool smooth_filter, morph_clean;
    uint8_t smooth_alpha, max_row_gap, max_hold_frames;
    // Runtime visual steering law: gains are scaled by 100, speed limit is mm/s.
    uint16_t tracking_lateral_gain_x100, tracking_heading_gain_x100;
    uint16_t tracking_max_delta_mmps;
    // Compensates measured right-minus-left differential-speed droop.
    uint16_t tracking_speed_feedback_gain_x100;
} VisionParams;

typedef struct {
    int16_t center_x, center_y, line_left, line_right;
    uint16_t valid_rows;
    bool found;
    int16_t target_x;
    // Row actually used by the dynamic lookahead estimator.
    int16_t target_y;
    float angle_deg;
    uint8_t threshold_used;
    bool is_held;
    uint8_t missed_frames;
} VisionResult;

VisionParams vision_get_default_params(void);
void vision_process(const camera_fb_t *fb, uint8_t *out_buf,
                    const VisionParams *params, VisionResult *result);
void vision_params_copy(VisionParams *dst, const VisionParams *src);

#ifdef __cplusplus
}
#endif

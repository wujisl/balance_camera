#pragma once

#include <Arduino.h>
#include <stdint.h>

enum CameraViewMode : uint8_t {
    CAMERA_VIEW_RAW = 0,
    CAMERA_VIEW_MASK = 1,
    CAMERA_VIEW_OVERLAY = 2,
};

enum VisionPathState : uint8_t {
    VISION_PATH_STRAIGHT = 0,
    VISION_PATH_CURVE = 1,
    VISION_PATH_S_TRANSITION = 2,
    VISION_PATH_LOST = 3,
};

struct CameraRuntimeConfig {
    uint8_t jpeg_quality;
    uint8_t stream_fps;
    uint8_t view_mode;

    uint8_t fixed_threshold;
    bool use_otsu;
    uint8_t otsu_min;
    uint8_t otsu_max;
    uint8_t black_max_channel;
    uint8_t chroma_max;
    uint8_t local_contrast_min;

    uint16_t roi_top;
    uint16_t roi_bottom;
    uint8_t min_line_width;
    uint8_t max_line_width;
    uint8_t max_row_gap;
    uint8_t min_vertical_span;
    uint8_t minimum_quality;

    uint8_t straight_deadband_px;
    uint16_t heading_deadband_cdeg;
    uint16_t straight_max_delta_mmps;
    uint16_t straight_filter_ms;

    uint16_t curve_reference_delta_mmps;
    uint16_t s_reference_delta_mmps;
    uint16_t reference_speed_mmps;
    uint16_t visual_trim_limit_mmps;
    uint16_t maximum_delta_mmps;

    uint16_t curve_enter_ms;
    uint16_t curve_exit_ms;
    uint16_t curve_memory_ms;
    uint16_t s_reverse_confirm_ms;
    uint16_t attack_filter_ms;
    uint16_t release_filter_ms;
};

struct CameraRuntimeStatus {
    uint32_t frame_sequence;
    uint32_t frame_timestamp_ms;
    uint16_t capture_fps_x10;
    uint16_t vision_fps_x10;
    bool found;
    bool valid;
    uint8_t quality;
    uint8_t threshold_used;
    uint8_t path_state;
    int16_t near_x;
    int16_t middle_x;
    int16_t far_x;
    int16_t near_error_px;
    int16_t middle_error_px;
    int16_t far_error_px;
    int16_t heading_error_cdeg;
    int16_t curvature_proxy;
    int16_t raw_delta_mmps;
    int16_t feedforward_delta_mmps;
    int16_t final_delta_mmps;
    uint16_t valid_rows;
    uint16_t vertical_span;
    bool chassis_fresh;
    bool tracking_enabled;
    bool wheel_speed_valid;
    int16_t left_speed_mmps;
    int16_t right_speed_mmps;
    int16_t forward_target_mmps;
};

CameraRuntimeConfig camera_default_config();
bool camera_config_validate(const CameraRuntimeConfig &config, String &error);
void camera_config_begin();
CameraRuntimeConfig camera_config_get(uint32_t *revision = nullptr, bool *saved = nullptr);
bool camera_config_apply(const CameraRuntimeConfig &config, uint32_t expected_revision,
                         uint32_t &new_revision, String &error);
bool camera_config_save(String &error);
bool camera_config_reload(String &error);
void camera_config_reset();

CameraRuntimeStatus camera_status_get();
void camera_status_set(const CameraRuntimeStatus &status);

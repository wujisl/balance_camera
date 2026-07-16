#pragma once

#include <stdint.h>

#include "app/runtime_config.h"

struct VisionChassisInput {
    bool fresh;
    bool tracking_enabled;
    bool wheel_speed_valid;
    uint16_t sequence;
    int16_t left_speed_mmps;
    int16_t right_speed_mmps;
    int16_t forward_target_mmps;
};

struct VisionPipelineResult {
    bool found;
    bool valid;
    bool quality_ok;
    uint8_t quality;
    uint8_t threshold_used;
    uint8_t path_state;
    uint16_t valid_rows;
    uint16_t vertical_span;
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
};

bool vision_pipeline_begin(uint16_t width, uint16_t height);
bool vision_pipeline_process(const uint8_t *rgb565, uint8_t *display_rgb565,
                             uint16_t width, uint16_t height,
                             const CameraRuntimeConfig &config,
                             const VisionChassisInput &chassis,
                             uint32_t now_ms,
                             VisionPipelineResult &result);


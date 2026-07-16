#pragma once

#include <stdint.h>

bool camera_server_begin(uint16_t width, uint16_t height);
void camera_server_loop();
void camera_server_publish_display(const uint8_t *rgb565, uint32_t sequence,
                                   uint32_t timestamp_ms, bool valid,
                                   uint8_t path_state, int16_t final_delta_mmps);

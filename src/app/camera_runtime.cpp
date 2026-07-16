#include "app/camera_runtime.h"

#include <Arduino.h>
#include <esp_camera.h>
#include <freertos/semphr.h>
#include <string.h>

#include "app/runtime_config.h"
#include "config/camera_pins.h"
#include "transport/camera_server.h"
#include "vision/vision_i2c.h"
#include "vision/vision_pipeline.h"

namespace {
SemaphoreHandle_t g_raw_mutex = nullptr;
uint8_t *g_latest_raw = nullptr;
uint8_t *g_vision_input = nullptr;
uint8_t *g_vision_display = nullptr;
uint32_t g_raw_sequence = 0U;
uint32_t g_raw_timestamp = 0U;
uint16_t g_capture_fps_x10 = 0U;
size_t g_rgb_bytes = 0U;

bool initialize_camera()
{
    camera_config_t config = {};
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;
    config.xclk_freq_hz = XCLK_FREQ_HZ;
    config.frame_size = CAMERA_FRAME_SIZE;
    config.pixel_format = PIXFORMAT_RGB565;
    config.jpeg_quality = 12;
    config.fb_count = 2;
    config.grab_mode = CAMERA_GRAB_LATEST;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    return esp_camera_init(&config) == ESP_OK;
}

void capture_task(void *)
{
    uint32_t count = 0U;
    uint32_t window_start = millis();
    while (true) {
        camera_fb_t *frame = esp_camera_fb_get();
        if (frame == nullptr) { vTaskDelay(pdMS_TO_TICKS(5)); continue; }
        if (frame->width == CAMERA_FRAME_WIDTH && frame->height == CAMERA_FRAME_HEIGHT &&
            frame->len >= g_rgb_bytes && xSemaphoreTake(g_raw_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            memcpy(g_latest_raw, frame->buf, g_rgb_bytes);
            g_raw_sequence++;
            g_raw_timestamp = millis();
            xSemaphoreGive(g_raw_mutex);
        }
        esp_camera_fb_return(frame);
        count++;
        const uint32_t now = millis();
        if (now - window_start >= 1000U) {
            g_capture_fps_x10 = static_cast<uint16_t>(count * 10000U / (now - window_start));
            count = 0U;
            window_start = now;
        }
        // capture_task has a higher priority than vision_task on Core 1.
        // A real delay is required here; taskYIELD alone only yields to equal
        // priorities and can starve both vision and the Arduino loop.
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void vision_task(void *)
{
    uint32_t processed_sequence = 0U;
    uint32_t count = 0U;
    uint32_t window_start = millis();
    uint16_t vision_fps_x10 = 0U;
    while (true) {
        uint32_t sequence = 0U, timestamp = 0U;
        if (xSemaphoreTake(g_raw_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            sequence = g_raw_sequence;
            timestamp = g_raw_timestamp;
            if (sequence != processed_sequence) memcpy(g_vision_input, g_latest_raw, g_rgb_bytes);
            xSemaphoreGive(g_raw_mutex);
        }
        if (sequence == 0U || sequence == processed_sequence) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        const CameraRuntimeConfig config = camera_config_get();
        const VisionChassisInput chassis = vision_i2c_chassis();
        VisionPipelineResult result;
        vision_pipeline_process(g_vision_input, g_vision_display,
                                CAMERA_FRAME_WIDTH, CAMERA_FRAME_HEIGHT,
                                config, chassis, millis(), result);
        vision_i2c_publish(result);
        camera_server_publish_display(g_vision_display, sequence, timestamp,
                                      result.valid, result.path_state,
                                      result.final_delta_mmps);
        processed_sequence = sequence;
        count++;
        const uint32_t now = millis();
        if (now - window_start >= 1000U) {
            vision_fps_x10 = static_cast<uint16_t>(count * 10000U / (now - window_start));
            count = 0U;
            window_start = now;
        }
        CameraRuntimeStatus status = {};
        status.frame_sequence = sequence;
        status.frame_timestamp_ms = timestamp;
        status.capture_fps_x10 = g_capture_fps_x10;
        status.vision_fps_x10 = vision_fps_x10;
        status.found = result.found;
        status.valid = result.valid;
        status.quality = result.quality;
        status.threshold_used = result.threshold_used;
        status.path_state = result.path_state;
        status.near_x = result.near_x;
        status.middle_x = result.middle_x;
        status.far_x = result.far_x;
        status.near_error_px = result.near_error_px;
        status.middle_error_px = result.middle_error_px;
        status.far_error_px = result.far_error_px;
        status.heading_error_cdeg = result.heading_error_cdeg;
        status.curvature_proxy = result.curvature_proxy;
        status.raw_delta_mmps = result.raw_delta_mmps;
        status.feedforward_delta_mmps = result.feedforward_delta_mmps;
        status.final_delta_mmps = result.final_delta_mmps;
        status.valid_rows = result.valid_rows;
        status.vertical_span = result.vertical_span;
        status.chassis_fresh = chassis.fresh;
        status.tracking_enabled = chassis.tracking_enabled;
        status.wheel_speed_valid = chassis.wheel_speed_valid;
        status.left_speed_mmps = chassis.left_speed_mmps;
        status.right_speed_mmps = chassis.right_speed_mmps;
        status.forward_target_mmps = chassis.forward_target_mmps;
        camera_status_set(status);
        // Do not let the vision task monopolise Core 1 between consecutive
        // latest frames. Old frames are intentionally discarded if needed.
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
} // namespace

bool camera_runtime_initialize()
{
    if (!initialize_camera()) return false;
    g_rgb_bytes = static_cast<size_t>(CAMERA_FRAME_WIDTH) * CAMERA_FRAME_HEIGHT * 2U;
    g_latest_raw = static_cast<uint8_t *>(ps_malloc(g_rgb_bytes));
    g_vision_input = static_cast<uint8_t *>(ps_malloc(g_rgb_bytes));
    g_vision_display = static_cast<uint8_t *>(ps_malloc(g_rgb_bytes));
    g_raw_mutex = xSemaphoreCreateMutex();
    if (g_latest_raw == nullptr || g_vision_input == nullptr || g_vision_display == nullptr ||
        g_raw_mutex == nullptr) return false;
    return vision_pipeline_begin(CAMERA_FRAME_WIDTH, CAMERA_FRAME_HEIGHT);
}

bool camera_runtime_start()
{
    BaseType_t capture_ok = xTaskCreatePinnedToCore(capture_task, "camera-capture-v2", 4096,
                                                    nullptr, 2, nullptr, 1);
    BaseType_t vision_ok = xTaskCreatePinnedToCore(vision_task, "camera-vision-v2", 8192,
                                                   nullptr, 1, nullptr, 1);
    return capture_ok == pdPASS && vision_ok == pdPASS;
}

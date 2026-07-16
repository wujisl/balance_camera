#include "transport/camera_server.h"

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <img_converters.h>
#include <esp_camera.h>
#include <freertos/semphr.h>
#include <string.h>

#include "app/runtime_config.h"
#include "config/vision_calibration.h"
// Mobile browser UI is intentionally disabled during desktop UDP tuning.
// Keeping only the small configuration API reduces HTTP contention.

namespace {
constexpr char kWifiSsid[] = "ESP32S3-B10";
constexpr char kWifiPassword[] = "12345678";
constexpr uint16_t kHttpPort = 80U;
constexpr uint16_t kUdpImagePort = 8888U;
constexpr uint16_t kUdpSubscribePort = 8889U;
constexpr uint32_t kUdpMagic = 0x324D4143U; // CAM2, little endian
// 38-byte application header + 1400-byte payload remains below Ethernet MTU
// after UDP/IP headers and reduces the number of lossy Wi-Fi fragments.
constexpr size_t kUdpPayload = 1400U;
constexpr size_t kMaximumJpeg = 96U * 1024U;

#pragma pack(push, 1)
struct UdpFrameHeaderV2 {
    uint32_t magic;
    uint8_t version;
    uint8_t view_mode;
    uint16_t header_size;
    uint32_t frame_id;
    uint32_t timestamp_ms;
    uint32_t total_size;
    uint16_t fragment_index;
    uint16_t fragment_count;
    uint16_t payload_size;
    uint16_t width;
    uint16_t height;
    uint32_t frame_crc32;
    uint8_t vision_valid;
    uint8_t path_state;
    int16_t final_delta_mmps;
};
#pragma pack(pop)
static_assert(sizeof(UdpFrameHeaderV2) == 38U, "UDP v2 header must be 38 bytes");

WebServer g_http(kHttpPort);
WiFiUDP g_udp_image;
WiFiUDP g_udp_subscribe;
SemaphoreHandle_t g_display_mutex = nullptr;
uint8_t *g_display = nullptr;
uint8_t *g_encode = nullptr;
uint8_t *g_jpeg_workspace = nullptr;
uint16_t g_width = 0U, g_height = 0U;
uint32_t g_display_sequence = 0U, g_display_timestamp = 0U;
bool g_display_valid = false;
uint8_t g_display_path_state = VISION_PATH_LOST;
int16_t g_display_delta_mmps = 0;
IPAddress g_subscriber_ip;
uint16_t g_subscriber_port = kUdpImagePort;
uint32_t g_subscriber_lease_ms = 0U;

struct JpegWorkspace {
    uint8_t *data;
    size_t capacity;
    size_t length;
};

size_t write_jpeg_to_workspace(void *arg, size_t index, const void *data, size_t length)
{
    JpegWorkspace *workspace = static_cast<JpegWorkspace *>(arg);
    if (workspace == nullptr || data == nullptr || index > workspace->capacity ||
        length > workspace->capacity - index) return 0U;
    memcpy(workspace->data + index, data, length);
    const size_t end = index + length;
    if (end > workspace->length) workspace->length = end;
    return length;
}

void communication_task(void *)
{
    while (true) {
        camera_server_loop();
        // Let the Wi-Fi/TCP-IP tasks and JPEG sender use Core 0 too.
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

uint32_t crc32(const uint8_t *data, size_t length)
{
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8U; ++bit)
            crc = (crc >> 1U) ^ (0xEDB88320U & (0U - (crc & 1U)));
    }
    return ~crc;
}

String config_json(bool ok = true, const String &error = "")
{
    uint32_t revision;
    bool saved;
    const CameraRuntimeConfig c = camera_config_get(&revision, &saved);
    String json;
    json.reserve(1600);
    json += "{\"ok\":"; json += ok ? "true" : "false";
    if (!ok) { json += ",\"error\":\""; json += error; json += "\""; }
    json += ",\"revision\":" + String(revision);
    json += ",\"saved\":"; json += saved ? "true" : "false";
    json += ",\"config\":{";
#define JSON_FIELD(name) json += "\"" #name "\":" + String(c.name) + ","
    JSON_FIELD(jpeg_quality); JSON_FIELD(stream_fps); JSON_FIELD(view_mode);
    JSON_FIELD(fixed_threshold); JSON_FIELD(use_otsu); JSON_FIELD(otsu_min); JSON_FIELD(otsu_max);
    JSON_FIELD(black_max_channel); JSON_FIELD(chroma_max); JSON_FIELD(local_contrast_min);
    JSON_FIELD(roi_top); JSON_FIELD(roi_bottom); JSON_FIELD(min_line_width); JSON_FIELD(max_line_width);
    JSON_FIELD(max_row_gap); JSON_FIELD(min_vertical_span); JSON_FIELD(minimum_quality);
    JSON_FIELD(straight_deadband_px); JSON_FIELD(heading_deadband_cdeg);
    JSON_FIELD(straight_max_delta_mmps); JSON_FIELD(straight_filter_ms);
    JSON_FIELD(curve_reference_delta_mmps); JSON_FIELD(s_reference_delta_mmps);
    JSON_FIELD(reference_speed_mmps); JSON_FIELD(visual_trim_limit_mmps);
    JSON_FIELD(maximum_delta_mmps); JSON_FIELD(curve_enter_ms); JSON_FIELD(curve_exit_ms);
    JSON_FIELD(curve_memory_ms); JSON_FIELD(s_reverse_confirm_ms); JSON_FIELD(attack_filter_ms);
    json += "\"release_filter_ms\":" + String(c.release_filter_ms) + "}";
#undef JSON_FIELD
    json += ",\"calibration\":{\"intrinsics_valid\":";
    json += kVisionCalibration.intrinsics_valid ? "true" : "false";
    json += ",\"alignment_valid\":";
    json += kVisionCalibration.alignment_valid ? "true" : "false";
    json += ",\"image_width\":" + String(kVisionCalibration.image_width);
    json += ",\"image_height\":" + String(kVisionCalibration.image_height);
    json += ",\"reprojection_error_px\":0.158031";
    json += ",\"x_zero\":" + String(kVisionCalibration.x_zero, 6);
    json += ",\"theta_zero_deg\":" + String(kVisionCalibration.theta_zero_deg, 6) + "}}";
    return json;
}

String status_json()
{
    const CameraRuntimeStatus s = camera_status_get();
    String json;
    json.reserve(900);
    json = "{\"ok\":true";
#define STATUS_FIELD(name) json += ",\"" #name "\":" + String(s.name)
    STATUS_FIELD(frame_sequence); STATUS_FIELD(frame_timestamp_ms);
    STATUS_FIELD(capture_fps_x10); STATUS_FIELD(vision_fps_x10);
    STATUS_FIELD(found); STATUS_FIELD(valid); STATUS_FIELD(quality); STATUS_FIELD(threshold_used);
    STATUS_FIELD(path_state); STATUS_FIELD(near_x); STATUS_FIELD(middle_x); STATUS_FIELD(far_x);
    STATUS_FIELD(near_error_px); STATUS_FIELD(middle_error_px); STATUS_FIELD(far_error_px);
    STATUS_FIELD(heading_error_cdeg); STATUS_FIELD(curvature_proxy);
    STATUS_FIELD(raw_delta_mmps);
    STATUS_FIELD(feedforward_delta_mmps); STATUS_FIELD(final_delta_mmps);
    STATUS_FIELD(valid_rows); STATUS_FIELD(vertical_span); STATUS_FIELD(chassis_fresh);
    STATUS_FIELD(tracking_enabled); STATUS_FIELD(wheel_speed_valid);
    STATUS_FIELD(left_speed_mmps); STATUS_FIELD(right_speed_mmps); STATUS_FIELD(forward_target_mmps);
#undef STATUS_FIELD
    json += "}";
    return json;
}

bool read_number(const char *name, long &value, String &error)
{
    if (!g_http.hasArg(name)) { error = String("missing ") + name; return false; }
    const String text = g_http.arg(name);
    char *end = nullptr;
    value = strtol(text.c_str(), &end, 10);
    if (end == text.c_str() || *end != '\0') { error = String("invalid ") + name; return false; }
    if (value < 0) { error = String("negative ") + name; return false; }
    return true;
}

bool parse_config(CameraRuntimeConfig &c, uint32_t &expected, String &error)
{
    long value;
#define READ_FIELD(name, type) do { if (!read_number(#name, value, error)) return false; c.name = static_cast<type>(value); } while (0)
    if (!read_number("expected_revision", value, error) || value < 0) return false;
    expected = static_cast<uint32_t>(value);
    READ_FIELD(jpeg_quality, uint8_t); READ_FIELD(stream_fps, uint8_t); READ_FIELD(view_mode, uint8_t);
    READ_FIELD(fixed_threshold, uint8_t); READ_FIELD(use_otsu, bool); READ_FIELD(otsu_min, uint8_t);
    READ_FIELD(otsu_max, uint8_t); READ_FIELD(black_max_channel, uint8_t);
    READ_FIELD(chroma_max, uint8_t); READ_FIELD(local_contrast_min, uint8_t);
    READ_FIELD(roi_top, uint16_t); READ_FIELD(roi_bottom, uint16_t);
    READ_FIELD(min_line_width, uint8_t); READ_FIELD(max_line_width, uint8_t);
    READ_FIELD(max_row_gap, uint8_t); READ_FIELD(min_vertical_span, uint8_t);
    READ_FIELD(minimum_quality, uint8_t); READ_FIELD(straight_deadband_px, uint8_t);
    READ_FIELD(heading_deadband_cdeg, uint16_t); READ_FIELD(straight_max_delta_mmps, uint16_t);
    READ_FIELD(straight_filter_ms, uint16_t); READ_FIELD(curve_reference_delta_mmps, uint16_t);
    READ_FIELD(s_reference_delta_mmps, uint16_t); READ_FIELD(reference_speed_mmps, uint16_t);
    READ_FIELD(visual_trim_limit_mmps, uint16_t); READ_FIELD(maximum_delta_mmps, uint16_t);
    READ_FIELD(curve_enter_ms, uint16_t); READ_FIELD(curve_exit_ms, uint16_t);
    READ_FIELD(curve_memory_ms, uint16_t); READ_FIELD(s_reverse_confirm_ms, uint16_t);
    READ_FIELD(attack_filter_ms, uint16_t);
    READ_FIELD(release_filter_ms, uint16_t);
#undef READ_FIELD
    return true;
}

void send_json(int code, const String &json)
{
    g_http.sendHeader("Cache-Control", "no-store");
    g_http.sendHeader("Connection", "close");
    g_http.send(code, "application/json; charset=utf-8", json);
}

void handle_put_config()
{
    CameraRuntimeConfig candidate = camera_config_get();
    uint32_t expected = 0U, revision = 0U;
    String error;
    if (!parse_config(candidate, expected, error) ||
        !camera_config_apply(candidate, expected, revision, error)) {
        send_json(error == "revision conflict" ? 409 : 400, config_json(false, error));
        return;
    }
    send_json(200, config_json());
}

void send_udp_frame(const uint8_t *jpeg, size_t length, uint32_t frame_id,
                    uint32_t timestamp_ms, uint8_t view_mode, bool valid,
                    uint8_t path_state, int16_t final_delta_mmps)
{
    if (millis() - g_subscriber_lease_ms > 3000U || length == 0U) return;
    const uint16_t fragments = static_cast<uint16_t>((length + kUdpPayload - 1U) / kUdpPayload);
    const uint32_t checksum = crc32(jpeg, length);
    for (uint16_t index = 0U; index < fragments; ++index) {
        const size_t offset = static_cast<size_t>(index) * kUdpPayload;
        const uint16_t payload = static_cast<uint16_t>((length - offset) > kUdpPayload
            ? kUdpPayload : (length - offset));
        UdpFrameHeaderV2 header = {};
        header.magic = kUdpMagic; header.version = 2U; header.view_mode = view_mode;
        header.header_size = sizeof(header); header.frame_id = frame_id;
        header.timestamp_ms = timestamp_ms; header.total_size = length;
        header.fragment_index = index; header.fragment_count = fragments;
        header.payload_size = payload; header.width = g_width; header.height = g_height;
        header.frame_crc32 = checksum;
        header.vision_valid = valid ? 1U : 0U;
        header.path_state = path_state;
        header.final_delta_mmps = final_delta_mmps;
        g_udp_image.beginPacket(g_subscriber_ip, g_subscriber_port);
        g_udp_image.write(reinterpret_cast<const uint8_t *>(&header), sizeof(header));
        g_udp_image.write(jpeg + offset, payload);
        g_udp_image.endPacket();
        // Leave regular airtime for the HTTP parameter/status channel instead
        // of monopolising the Wi-Fi stack with a complete JPEG burst.
        if ((index & 3U) == 3U) vTaskDelay(pdMS_TO_TICKS(1));
        else taskYIELD();
    }
}

void encoder_task(void *)
{
    uint32_t last_sequence = 0U;
    uint32_t last_encode_ms = 0U;
    while (true) {
        // JPEG conversion is only a desktop-debug feature. Do not continuously
        // consume CPU/PSRAM when no PyQt client has an active subscription.
        if (millis() - g_subscriber_lease_ms > 3000U) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        const CameraRuntimeConfig config = camera_config_get();
        const uint32_t interval = 1000U / config.stream_fps;
        if (millis() - last_encode_ms < interval) { vTaskDelay(pdMS_TO_TICKS(2)); continue; }
        uint32_t sequence = 0U, timestamp = 0U;
        bool valid = false;
        uint8_t path_state = VISION_PATH_LOST;
        int16_t final_delta_mmps = 0;
        if (xSemaphoreTake(g_display_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
            sequence = g_display_sequence;
            timestamp = g_display_timestamp;
            valid = g_display_valid;
            path_state = g_display_path_state;
            final_delta_mmps = g_display_delta_mmps;
            if (sequence != last_sequence)
                memcpy(g_encode, g_display, static_cast<size_t>(g_width) * g_height * 2U);
            xSemaphoreGive(g_display_mutex);
        }
        if (sequence == 0U || sequence == last_sequence) { vTaskDelay(pdMS_TO_TICKS(2)); continue; }
        camera_fb_t frame = {};
        frame.buf = g_encode; frame.len = static_cast<size_t>(g_width) * g_height * 2U;
        frame.width = g_width; frame.height = g_height; frame.format = PIXFORMAT_RGB565;
        JpegWorkspace workspace = {g_jpeg_workspace, kMaximumJpeg, 0U};
        if (frame2jpg_cb(&frame, config.jpeg_quality, write_jpeg_to_workspace, &workspace) &&
            workspace.length > 0U && workspace.length <= kMaximumJpeg) {
            send_udp_frame(workspace.data, workspace.length, sequence, timestamp, config.view_mode,
                           valid, path_state, final_delta_mmps);
        }
        last_sequence = sequence;
        last_encode_ms = millis();
    }
}
} // namespace

bool camera_server_begin(uint16_t width, uint16_t height)
{
    g_width = width; g_height = height;
    const size_t rgb_bytes = static_cast<size_t>(width) * height * 2U;
    g_display = static_cast<uint8_t *>(ps_malloc(rgb_bytes));
    g_encode = static_cast<uint8_t *>(ps_malloc(rgb_bytes));
    g_jpeg_workspace = static_cast<uint8_t *>(ps_malloc(kMaximumJpeg));
    g_display_mutex = xSemaphoreCreateMutex();
    if (g_display == nullptr || g_encode == nullptr || g_jpeg_workspace == nullptr ||
        g_display_mutex == nullptr) return false;

    WiFi.mode(WIFI_AP);
    if (!WiFi.softAP(kWifiSsid, kWifiPassword)) return false;
    WiFi.setSleep(false);
    g_udp_subscribe.begin(kUdpSubscribePort);
    // Desktop PyQt uses UDP for images. Do not register the mobile page or
    // /frame route while prioritising desktop Wi-Fi bandwidth and HTTP slots.
    g_http.on("/api/v1/config", HTTP_GET, [] { send_json(200, config_json()); });
    g_http.on("/api/v1/config", HTTP_PUT, handle_put_config);
    g_http.on("/api/v1/status", HTTP_GET, [] { send_json(200, status_json()); });
    g_http.on("/api/v1/config/save", HTTP_POST, [] {
        String error; const bool ok = camera_config_save(error);
        send_json(ok ? 200 : 500, config_json(ok, error));
    });
    g_http.on("/api/v1/config/reload", HTTP_POST, [] {
        String error; const bool ok = camera_config_reload(error);
        send_json(ok ? 200 : 404, config_json(ok, error));
    });
    g_http.on("/api/v1/config/reset", HTTP_POST, [] {
        camera_config_reset(); send_json(200, config_json());
    });
    g_http.onNotFound([] { send_json(404, "{\"ok\":false,\"error\":\"not found\"}"); });
    g_http.begin();
    const BaseType_t encoder_ok = xTaskCreatePinnedToCore(
        encoder_task, "jpeg-v2", 8192, nullptr, 1, nullptr, 0);
    const BaseType_t communication_ok = xTaskCreatePinnedToCore(
        communication_task, "camera-net-v2", 4096, nullptr, 2, nullptr, 0);
    if (encoder_ok != pdPASS || communication_ok != pdPASS) return false;
    Serial.printf("[CAM] AP=%s IP=%s HTTP=%u UDP=%u SUB=%u\n", kWifiSsid,
                  WiFi.softAPIP().toString().c_str(), kHttpPort, kUdpImagePort, kUdpSubscribePort);
    Serial.println("[CAM] mobile HTTP page/frame disabled; desktop UDP priority enabled");
    return true;
}

void camera_server_loop()
{
    g_http.handleClient();
    const int packet_size = g_udp_subscribe.parsePacket();
    if (packet_size > 0) {
        char request[48] = {};
        const int length = g_udp_subscribe.read(reinterpret_cast<uint8_t *>(request), sizeof(request) - 1U);
        if (length > 0 && strncmp(request, "SUB2", 4) == 0) {
            unsigned port = kUdpImagePort;
            sscanf(request, "SUB2,%u", &port);
            if (port > 0U && port <= 65535U) g_subscriber_port = static_cast<uint16_t>(port);
            g_subscriber_ip = g_udp_subscribe.remoteIP();
            g_subscriber_lease_ms = millis();
        }
    }
}

void camera_server_publish_display(const uint8_t *rgb565, uint32_t sequence,
                                   uint32_t timestamp_ms, bool valid,
                                   uint8_t path_state, int16_t final_delta_mmps)
{
    if (rgb565 == nullptr || g_display_mutex == nullptr) return;
    if (xSemaphoreTake(g_display_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        memcpy(g_display, rgb565, static_cast<size_t>(g_width) * g_height * 2U);
        g_display_sequence = sequence;
        g_display_timestamp = timestamp_ms;
        g_display_valid = valid;
        g_display_path_state = path_state;
        g_display_delta_mmps = final_delta_mmps;
        xSemaphoreGive(g_display_mutex);
    }
}

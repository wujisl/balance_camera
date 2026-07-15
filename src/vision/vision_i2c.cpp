/** @file vision_i2c.cpp @brief Atomic I2C v2 state exchange for the camera. */
#include <Arduino.h>
#include <Wire.h>
#include <string.h>

#include "vision/vision_i2c.h"
#include "vision/vision_geometry.h"

namespace {
portMUX_TYPE g_packet_mux = portMUX_INITIALIZER_UNLOCKED;
VisionTrackingPacket g_tracking_packet = {};
VisionChassisState g_chassis_state = {};
uint16_t g_vision_sequence = 0;
uint32_t g_last_chassis_receive_ms = 0;
uint32_t g_last_log_ms = 0;

bool chassis_packet_valid(const VisionChassisPacket &packet)
{
    return packet.magic == VISION_I2C_CHASSIS_MAGIC && packet.version == VISION_I2C_VERSION &&
           packet.crc8 == vision_i2c_crc8((const uint8_t *)&packet, sizeof(packet) - 1);
}

void on_i2c_request()
{
    VisionTrackingPacket packet;
    portENTER_CRITICAL(&g_packet_mux);
    memcpy(&packet, &g_tracking_packet, sizeof(packet));
    portEXIT_CRITICAL(&g_packet_mux);
    Wire.write((const uint8_t *)&packet, sizeof(packet));
}

void on_i2c_receive(int received)
{
    if (received != (int)sizeof(VisionChassisPacket)) {
        while (Wire.available()) Wire.read();
        return;
    }
    VisionChassisPacket packet = {};
    uint8_t *raw = (uint8_t *)&packet;
    for (size_t i = 0; i < sizeof(packet) && Wire.available(); ++i) raw[i] = (uint8_t)Wire.read();
    if (!chassis_packet_valid(packet)) return;

    VisionChassisState state = {};
    state.sequence = packet.sequence;
    state.tracking_enabled = (packet.flags & VISION_CHASSIS_FLAG_TRACKING_ENABLED) != 0;
    state.wheel_speed_valid = (packet.flags & VISION_CHASSIS_FLAG_WHEEL_SPEED_VALID) != 0;
    state.left_speed_mmps = packet.left_speed_mmps;
    state.right_speed_mmps = packet.right_speed_mmps;
    state.timestamp_ms = packet.timestamp_ms;
    portENTER_CRITICAL(&g_packet_mux);
    g_chassis_state = state;
    g_last_chassis_receive_ms = millis();
    portEXIT_CRITICAL(&g_packet_mux);
}
} // namespace

uint8_t vision_i2c_crc8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; ++bit)
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
    return crc;
}

bool vision_i2c_begin(void)
{
    memset(&g_tracking_packet, 0, sizeof(g_tracking_packet));
    g_tracking_packet.magic = VISION_I2C_TRACKING_MAGIC;
    g_tracking_packet.version = VISION_I2C_VERSION;
    g_tracking_packet.crc8 = vision_i2c_crc8((const uint8_t *)&g_tracking_packet,
                                              sizeof(g_tracking_packet) - 1);
    if (!Wire.begin(VISION_I2C_ADDRESS, VISION_I2C_SDA, VISION_I2C_SCL, VISION_I2C_FREQ)) {
        Serial.println("[E] I2C vision slave init failed");
        return false;
    }
    Wire.onReceive(on_i2c_receive);
    Wire.onRequest(on_i2c_request);
    Serial.printf("[I] I2C vision v2 slave: addr=0x%02X SDA=%d SCL=%d %uHz\n",
                  VISION_I2C_ADDRESS, VISION_I2C_SDA, VISION_I2C_SCL, VISION_I2C_FREQ);
    return true;
}

void vision_i2c_publish(const VisionResult *result, const VisionParams *params,
                        uint16_t image_width, uint16_t image_height)
{
    if (result == nullptr || params == nullptr) return;
    VisionChassisState chassis;
    uint32_t received_ms;
    portENTER_CRITICAL(&g_packet_mux);
    chassis = g_chassis_state;
    received_ms = g_last_chassis_receive_ms;
    portEXIT_CRITICAL(&g_packet_mux);

    // State is accepted only while the physical I2C source remains fresh.
    if ((uint32_t)(millis() - received_ms) > 100U) chassis.wheel_speed_valid = false;

    VisionTrackingGeometry geometry;
    vision_geometry_compute(result, params, params->lookahead_y, image_width, image_height,
                            &chassis, &geometry);

    VisionTrackingPacket packet = {};
    packet.magic = VISION_I2C_TRACKING_MAGIC;
    packet.version = VISION_I2C_VERSION;
    packet.vision_sequence = ++g_vision_sequence;
    packet.chassis_sequence = chassis.sequence;
    if (geometry.track_valid) packet.flags |= VISION_TRACKING_FLAG_VALID;
    if (result->is_held) packet.flags |= VISION_TRACKING_FLAG_HELD;
    if (geometry.calibrated) packet.flags |= VISION_TRACKING_FLAG_CALIBRATED;
    if (geometry.quality_ok) packet.flags |= VISION_TRACKING_FLAG_QUALITY_OK;
    if (result->found) packet.flags |= VISION_TRACKING_FLAG_FOUND;
    packet.lateral_error_mm = geometry.lateral_error_mm;
    packet.heading_error_cdeg = geometry.heading_error_cdeg;
    packet.curvature_milliper_m = geometry.curvature_milliper_m;
    packet.delta_speed_target_mmps = geometry.delta_speed_target_mmps;
    packet.quality = geometry.quality;
    packet.valid_rows = result->valid_rows > 255 ? 255 : (uint8_t)result->valid_rows;
    packet.missed_frames = result->missed_frames;
    packet.lookahead_mm = geometry.lookahead_mm;
    packet.threshold_used = result->threshold_used;
    packet.target_x = result->target_x;
    packet.crc8 = vision_i2c_crc8((const uint8_t *)&packet, sizeof(packet) - 1);
    portENTER_CRITICAL(&g_packet_mux);
    g_tracking_packet = packet;
    portEXIT_CRITICAL(&g_packet_mux);

    const uint32_t now = millis();
    if (now - g_last_log_ms >= 1000U) {
        g_last_log_ms = now;
        Serial.printf("[I2C] vseq=%u cseq=%u found=%u held=%u rows=%u target=(%d,%d) track_en=%u wheel_ok=%u "
                      "vL=%d vR=%d x=%d y=%u k=%d dv=%d q=%u flags=0x%02X\n",
                      packet.vision_sequence, packet.chassis_sequence,
                      result->found ? 1U : 0U, result->is_held ? 1U : 0U, result->valid_rows,
                      result->target_x, result->target_y, chassis.tracking_enabled ? 1U : 0U,
                      chassis.wheel_speed_valid ? 1U : 0U, chassis.left_speed_mmps, chassis.right_speed_mmps,
                      packet.lateral_error_mm, packet.lookahead_mm,
                      packet.curvature_milliper_m, packet.delta_speed_target_mmps,
                      packet.quality, packet.flags);
    }
}

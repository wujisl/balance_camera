#include "vision/vision_i2c.h"

#include <Arduino.h>
#include <Wire.h>
#include <string.h>

#include "config/vision_calibration.h"

namespace {
portMUX_TYPE g_i2c_mux = portMUX_INITIALIZER_UNLOCKED;
VisionTrackingPacket g_tracking = {};
VisionChassisInput g_chassis = {};
uint32_t g_last_chassis_ms = 0U;
uint16_t g_vision_sequence = 0U;

bool chassis_packet_valid(const VisionChassisPacket &packet)
{
    return packet.magic == VISION_I2C_CHASSIS_MAGIC &&
           packet.version == VISION_I2C_VERSION &&
           packet.crc8 == vision_i2c_crc8(reinterpret_cast<const uint8_t *>(&packet),
                                           sizeof(packet) - 1U);
}

void on_receive(int received)
{
    if (received != static_cast<int>(sizeof(VisionChassisPacket))) {
        while (Wire.available()) Wire.read();
        return;
    }
    VisionChassisPacket packet = {};
    uint8_t *raw = reinterpret_cast<uint8_t *>(&packet);
    for (size_t i = 0; i < sizeof(packet) && Wire.available(); ++i)
        raw[i] = static_cast<uint8_t>(Wire.read());
    if (!chassis_packet_valid(packet)) return;

    VisionChassisInput chassis = {};
    chassis.fresh = true;
    chassis.tracking_enabled = (packet.flags & VISION_CHASSIS_FLAG_TRACKING_ENABLED) != 0U;
    chassis.wheel_speed_valid = (packet.flags & VISION_CHASSIS_FLAG_WHEEL_SPEED_VALID) != 0U;
    chassis.sequence = packet.sequence;
    chassis.left_speed_mmps = packet.left_speed_mmps;
    chassis.right_speed_mmps = packet.right_speed_mmps;
    chassis.forward_target_mmps = packet.forward_target_mmps;
    portENTER_CRITICAL(&g_i2c_mux);
    g_chassis = chassis;
    g_last_chassis_ms = millis();
    portEXIT_CRITICAL(&g_i2c_mux);
}

void on_request()
{
    VisionTrackingPacket packet;
    portENTER_CRITICAL(&g_i2c_mux);
    packet = g_tracking;
    portEXIT_CRITICAL(&g_i2c_mux);
    Wire.write(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
}
} // namespace

uint8_t vision_i2c_crc8(const uint8_t *data, uint8_t length)
{
    uint8_t crc = 0U;
    for (uint8_t index = 0U; index < length; ++index) {
        crc ^= data[index];
        for (uint8_t bit = 0U; bit < 8U; ++bit)
            crc = (crc & 0x80U) != 0U ? static_cast<uint8_t>((crc << 1U) ^ 0x07U)
                                      : static_cast<uint8_t>(crc << 1U);
    }
    return crc;
}

bool vision_i2c_begin()
{
    g_tracking = {};
    g_tracking.magic = VISION_I2C_TRACKING_MAGIC;
    g_tracking.version = VISION_I2C_VERSION;
    g_tracking.target_x = -1;
    g_tracking.crc8 = vision_i2c_crc8(reinterpret_cast<const uint8_t *>(&g_tracking),
                                      sizeof(g_tracking) - 1U);
    if (!Wire.begin(VISION_I2C_ADDRESS, VISION_I2C_SDA, VISION_I2C_SCL, VISION_I2C_FREQ))
        return false;
    Wire.onReceive(on_receive);
    Wire.onRequest(on_request);
    return true;
}

VisionChassisInput vision_i2c_chassis()
{
    VisionChassisInput chassis;
    uint32_t received_ms;
    portENTER_CRITICAL(&g_i2c_mux);
    chassis = g_chassis;
    received_ms = g_last_chassis_ms;
    portEXIT_CRITICAL(&g_i2c_mux);
    chassis.fresh = received_ms != 0U && millis() - received_ms <= 100U;
    if (!chassis.fresh) chassis.wheel_speed_valid = false;
    return chassis;
}

void vision_i2c_publish(const VisionPipelineResult &result)
{
    const VisionChassisInput chassis = vision_i2c_chassis();
    VisionTrackingPacket packet = {};
    packet.magic = VISION_I2C_TRACKING_MAGIC;
    packet.version = VISION_I2C_VERSION;
    packet.vision_sequence = ++g_vision_sequence;
    packet.chassis_sequence = chassis.sequence;
    if (result.valid) packet.flags |= VISION_TRACKING_FLAG_VALID;
    if (kVisionCalibration.intrinsics_valid && kVisionCalibration.alignment_valid)
        packet.flags |= VISION_TRACKING_FLAG_CALIBRATED;
    if (result.quality_ok) packet.flags |= VISION_TRACKING_FLAG_QUALITY_OK;
    if (result.found) packet.flags |= VISION_TRACKING_FLAG_FOUND;
    packet.lateral_error_mm = static_cast<int16_t>(constrain(
        static_cast<long>(result.far_error_px) * 1000L / 160L, -32768L, 32767L));
    packet.heading_error_cdeg = result.heading_error_cdeg;
    packet.curvature_milliper_m = result.curvature_proxy;
    packet.delta_speed_target_mmps = result.valid ? result.final_delta_mmps : 0;
    packet.quality = result.quality;
    packet.valid_rows = result.valid_rows > 255U ? 255U : static_cast<uint8_t>(result.valid_rows);
    packet.missed_frames = result.valid ? 0U : 1U;
    packet.lookahead_mm = 0U;
    packet.threshold_used = result.threshold_used;
    packet.target_x = result.far_x;
    packet.crc8 = vision_i2c_crc8(reinterpret_cast<const uint8_t *>(&packet),
                                  sizeof(packet) - 1U);
    portENTER_CRITICAL(&g_i2c_mux);
    g_tracking = packet;
    portEXIT_CRITICAL(&g_i2c_mux);
}

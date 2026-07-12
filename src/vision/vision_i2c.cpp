/**
 * @file vision_i2c.cpp
 * @brief 视觉模块 I2C 从机：只返回已经准备好的最新视觉结果包。
 */

#include <Arduino.h>
#include <Wire.h>
#include <string.h>
#include "vision_i2c.h"

static portMUX_TYPE g_i2c_packet_mux = portMUX_INITIALIZER_UNLOCKED;
static VisionI2cPacket g_i2c_packet = {};
static uint16_t g_i2c_sequence = 0;
static unsigned long g_i2c_last_log_ms = 0;

uint8_t vision_i2c_crc8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; ++i)
    {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; ++bit)
        {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

static int16_t to_permille(int16_t x, uint16_t width)
{
    if (x < 0 || width < 2)
    {
        return 0;
    }
    int32_t half = width / 2;
    int32_t value = ((int32_t)x - half) * 1000 / half;
    if (value > 1000) value = 1000;
    if (value < -1000) value = -1000;
    return (int16_t)value;
}

static void on_i2c_request(void)
{
    VisionI2cPacket packet;
    portENTER_CRITICAL(&g_i2c_packet_mux);
    memcpy(&packet, &g_i2c_packet, sizeof(packet));
    portEXIT_CRITICAL(&g_i2c_packet_mux);
    Wire.write((const uint8_t *)&packet, sizeof(packet));
}

bool vision_i2c_begin(void)
{
    memset(&g_i2c_packet, 0, sizeof(g_i2c_packet));
    g_i2c_packet.magic = VISION_I2C_MAGIC;
    g_i2c_packet.version = VISION_I2C_VERSION;
    g_i2c_packet.crc8 = vision_i2c_crc8((const uint8_t *)&g_i2c_packet,
                                         sizeof(g_i2c_packet) - 1);

    // Arduino-ESP32 的从机 begin(address, sda, scl, frequency) 重载。
    if (!Wire.begin(VISION_I2C_ADDRESS, VISION_I2C_SDA, VISION_I2C_SCL, VISION_I2C_FREQ))
    {
        Serial.println("[E] I2C vision slave init failed");
        return false;
    }
    Wire.onRequest(on_i2c_request);
    Serial.printf("[I] I2C vision slave: addr=0x%02X SDA=%d SCL=%d %uHz\n",
                  VISION_I2C_ADDRESS, VISION_I2C_SDA, VISION_I2C_SCL, VISION_I2C_FREQ);
    return true;
}

void vision_i2c_publish(const VisionResult *result, uint16_t image_width)
{
    if (result == nullptr)
    {
        return;
    }

    VisionI2cPacket packet = {};
    packet.magic = VISION_I2C_MAGIC;
    packet.version = VISION_I2C_VERSION;
    packet.sequence = ++g_i2c_sequence;
    if (result->found) packet.flags |= VISION_I2C_FLAG_FOUND;
    if (result->is_held) packet.flags |= VISION_I2C_FLAG_HELD;
    if (result->target_x >= 0) packet.flags |= VISION_I2C_FLAG_TARGET_VALID;
    packet.center_error_permille = to_permille(result->center_x, image_width);
    packet.target_error_permille = to_permille(result->target_x, image_width);
    float angle_cdeg = result->angle_deg * 100.0f;
    if (angle_cdeg > 32767.0f) angle_cdeg = 32767.0f;
    if (angle_cdeg < -32768.0f) angle_cdeg = -32768.0f;
    packet.angle_cdeg = (int16_t)angle_cdeg;
    packet.valid_rows = result->valid_rows > 255 ? 255 : (uint8_t)result->valid_rows;
    packet.missed_frames = result->missed_frames;
    packet.threshold_used = result->threshold_used;
    packet.crc8 = vision_i2c_crc8((const uint8_t *)&packet, sizeof(packet) - 1);

    portENTER_CRITICAL(&g_i2c_packet_mux);
    g_i2c_packet = packet;
    portEXIT_CRITICAL(&g_i2c_packet_mux);

    unsigned long now = millis();
    if (now - g_i2c_last_log_ms >= 1000)
    {
        g_i2c_last_log_ms = now;
        Serial.printf("[I2C] seq=%u flags=0x%02X center=%d target=%d angle=%d valid=%u miss=%u\n",
                      packet.sequence, packet.flags, packet.center_error_permille,
                      packet.target_error_permille, packet.angle_cdeg,
                      packet.valid_rows, packet.missed_frames);
    }
}

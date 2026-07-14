/**
 * @file image_transmit.cpp
 * @brief 传输模块：早期 Wi-Fi AP + TCP 图像回传实现
 *
 * 数据协议：
 *   帧头（12 字节，小端）：
 *     magic   : uint32_t = 0x43414D31 ('CAM1')
 *     width   : uint16_t
 *     height  : uint16_t
 *     format  : uint16_t (2 = RGB565)
 *     length  : uint32_t (后续像素数据字节数)
 *   数据：length 字节的 RGB565 原始像素
 *
 * 默认 Wi-Fi：
 *   SSID     : ESP32S3-B10
 *   Password : 12345678
 *   IP       : 192.168.4.1（AP 默认网关）
 *   TCP Port : 8888
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_camera.h>
#include "transport/image_transmit.h"

// -------------------------------------------------------------------------
// Wi-Fi AP 配置
// -------------------------------------------------------------------------
static const char *WIFI_SSID = "ESP32S3-B10";
static const char *WIFI_PASSWORD = "12345678";

static WiFiServer tcp_server(8888);
static WiFiClient tcp_client;

// -------------------------------------------------------------------------
// 帧头结构
// -------------------------------------------------------------------------
#pragma pack(push, 1)
struct FrameHeader
{
    uint32_t magic;  // 'CAM1'
    uint16_t width;  // 图像宽度
    uint16_t height; // 图像高度
    uint16_t format; // 2 = RGB565
    uint32_t length; // 像素数据字节数
};
#pragma pack(pop)

static const uint32_t FRAME_MAGIC = 0x43414D31; // 'CAM1'

/**
 * @brief 向已连接的 TCP 客户端发送一帧图像
 */
static bool send_one_frame(WiFiClient &client)
{
    if (!client || !client.connected())
    {
        return false;
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (fb == nullptr)
    {
        Serial.println("[E] Failed to get frame buffer");
        return false;
    }

    FrameHeader header;
    header.magic = FRAME_MAGIC;
    header.width = fb->width;
    header.height = fb->height;
    header.format = 2; // RGB565
    header.length = fb->len;

    size_t sent = 0;

    // 发送帧头
    sent = client.write((const uint8_t *)&header, sizeof(header));
    if (sent != sizeof(header))
    {
        Serial.println("[E] Failed to send frame header");
        esp_camera_fb_return(fb);
        return false;
    }

    // 发送像素数据
    sent = client.write(fb->buf, fb->len);
    if (sent != fb->len)
    {
        Serial.printf("[E] Incomplete frame data: sent %u / %u\n", sent, fb->len);
        esp_camera_fb_return(fb);
        return false;
    }

    Serial.printf("[I] Sent frame %ux%u, %u bytes\n", fb->width, fb->height, fb->len);
    esp_camera_fb_return(fb);
    return true;
}

void setup_image_transmit(void)
{
    Serial.println();
    Serial.println("===== Image Transmit Setup =====");

    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_SSID, WIFI_PASSWORD);

    IPAddress ip = WiFi.softAPIP();
    Serial.print("Wi-Fi AP SSID : ");
    Serial.println(WIFI_SSID);
    Serial.print("Wi-Fi AP IP   : ");
    Serial.println(ip);
    Serial.println("TCP Port      : 8888");
    Serial.println("Connect to AP and open TCP client to receive RGB565 frames.");

    tcp_server.begin();
    Serial.println("================================");
}

void loop_image_transmit(void)
{
    // 若当前无客户端或已断开，尝试接受新连接
    if (!tcp_client || !tcp_client.connected())
    {
        tcp_client = tcp_server.available();
        if (tcp_client)
        {
            Serial.println("[I] Image transmit client connected");
        }
        return;
    }

    // 有客户端连接时发送一帧，约 10 FPS
    send_one_frame(tcp_client);
    delay(100);
}

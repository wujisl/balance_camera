/**
 * @file main.cpp
 * @brief 应用入口：ESP32-S3 + GC2145 摄像头识别测试程序
 *
 * 功能：
 *   1. 通过 CH340 转串口打印芯片/Flash/PSRAM 信息
 *   2. 初始化 GC2145 摄像头
 *   3. 初始化摄像头并启动 HTTP 图像服务器（MJPEG / JPEG 流）
 */

#include <Arduino.h>
#include <esp_camera.h>
#include "config/camera_pins.h"
#include "transport/http_image_server.h"
#include "vision/vision_i2c.h"

// 简化日志宏
#define LOG_I(fmt, ...) Serial.printf("[I] " fmt "\r\n", ##__VA_ARGS__)
#define LOG_W(fmt, ...) Serial.printf("[W] " fmt "\r\n", ##__VA_ARGS__)
#define LOG_E(fmt, ...) Serial.printf("[E] " fmt "\r\n", ##__VA_ARGS__)

/**
 * @brief 打印芯片与内存基本信息
 */
static void print_chip_info(void)
{
    Serial.println();
    Serial.println("===== ESP32-S3 Camera Test =====");
    LOG_I("Chip model     : %s", ESP.getChipModel());
    LOG_I("CPU frequency  : %u MHz", ESP.getCpuFreqMHz());
    LOG_I("Flash size     : %u bytes (%u MB)",
          ESP.getFlashChipSize(), ESP.getFlashChipSize() / (1024 * 1024));
    LOG_I("PSRAM detected : %s", psramFound() ? "YES" : "NO");
    LOG_I("PSRAM total    : %u bytes (%u MB)",
          ESP.getPsramSize(), ESP.getPsramSize() / (1024 * 1024));
    LOG_I("PSRAM free     : %u bytes", ESP.getFreePsram());
    Serial.println("================================");
}

/**
 * @brief 配置并初始化摄像头
 * @return true 成功，false 失败
 */
static bool init_camera(void)
{
    camera_config_t config = {};

    // LEDC 用于生成 XCLK
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer   = LEDC_TIMER_0;

    // 电源/复位（若已硬件固定则保持 -1）
    config.pin_pwdn  = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;

    // SCCB/I2C（板上排针 SDA/SCL）
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;

    // DVP 时钟
    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;

    // DVP 同步信号
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href  = HREF_GPIO_NUM;

    // DVP 8-bit 数据：Y2~Y9 对应 D0~D7
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;

    // 时钟与图像参数
    config.xclk_freq_hz = XCLK_FREQ_HZ;     // 15 MHz
    config.frame_size   = CAMERA_FRAME_SIZE; // 由 camera_pins.h 决定
    config.pixel_format = PIXFORMAT_RGB565; // GC2145 当前 SDK 不支持 JPEG，先用 RGB565
    config.jpeg_quality = 12;               // JPEG 参数保留，当前格式下无效
    config.fb_count     = 2;                // 双缓冲，配合后台抓帧任务提高帧率
    config.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;
    config.fb_location  = CAMERA_FB_IN_PSRAM;

    LOG_I("Initializing camera...");
    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK)
    {
        LOG_E("Camera init failed, error = 0x%X (%d)", err, err);
        return false;
    }

    return true;
}

/**
 * @brief 打印 sensor 识别信息
 */
static void print_sensor_info(void)
{
    sensor_t *s = esp_camera_sensor_get();
    if (s == nullptr)
    {
        LOG_E("Failed to get sensor handle");
        return;
    }

    LOG_I("Sensor PID = 0x%04X", s->id.PID);
    LOG_I("Sensor MIDH = 0x%02X, MIDL = 0x%02X", s->id.MIDH, s->id.MIDL);
    LOG_I("Sensor VER = 0x%04X", s->id.VER);

    if (s->id.PID == GC2145_PID)
    {
        LOG_I("Sensor recognized as GC2145");
    }
    else
    {
        LOG_W("Sensor PID does not match GC2145 (expected 0x%04X)", GC2145_PID);
    }
}

/**
 * @brief 抓取一帧并打印信息
 */
static bool capture_one_frame(void)
{
    LOG_I("Capturing one frame...");

    camera_fb_t *fb = esp_camera_fb_get();
    if (fb == nullptr)
    {
        LOG_E("Frame buffer capture failed");
        return false;
    }

    Serial.println("===== Frame Info =====");
    LOG_I("Width      : %u", fb->width);
    LOG_I("Height     : %u", fb->height);
    LOG_I("Format     : %u (PIXFORMAT_RGB565 = %d)", fb->format, PIXFORMAT_RGB565);
    LOG_I("Buffer len : %u bytes (expected %u for RGB565)", fb->len, fb->width * fb->height * 2);
    LOG_I("Buffer addr: 0x%08X", (uint32_t)fb->buf);
    Serial.println("======================");

    esp_camera_fb_return(fb);
    return true;
}

void setup()
{
    Serial.begin(115200);

    // 等待 CH340 串口就绪，最多 5 秒
    unsigned long start = millis();
    while (!Serial && (millis() - start < 5000))
    {
        delay(10);
    }
    delay(200);

    print_chip_info();

    if (!init_camera())
    {
        Serial.println();
        LOG_E("Camera initialization failed. Troubleshooting:");
        Serial.println("  1. Check camera_pins.h GPIO mapping against the actual board schematic.");
        Serial.println("  2. Ensure 5V/2A power supply to avoid water-ripple noise.");
        Serial.println("  3. If PID read fails, esp32-camera in this SDK may not support GC2145.");
        Serial.println("     In that case add to platformio.ini:");
        Serial.println("       lib_deps = https://github.com/espressif/esp32-camera.git");
        Serial.println();
        return;
    }

    LOG_I("Camera initialized successfully");
    print_sensor_info();

    // 可选：调整图像方向/镜像（根据实际安装方向开启）
    // sensor_t *s = esp_camera_sensor_get();
    // s->set_vflip(s, 1);    // 垂直翻转
    // s->set_hmirror(s, 1);  // 水平镜像

    if (!capture_one_frame())
    {
        LOG_E("Frame capture failed");
    }

    // 独立于 GC2145 SCCB 的 I2C 从机，用于向主板提供最新视觉结果。
    if (!vision_i2c_begin())
    {
        LOG_W("Vision I2C slave is unavailable; image streaming remains available");
    }

    // 初始化 Wi-Fi AP + HTTP 图像回传（第二阶段）
    setup_http_image_server();

    LOG_I("Setup complete, entering loop...");
}

void loop()
{
    // HTTP 图像回传处理
    loop_http_image_server();

    static unsigned long last_alive = 0;

    if (millis() - last_alive >= 5000)
    {
        last_alive = millis();
        LOG_I("Alive | free heap: %u | free PSRAM: %u",
              ESP.getFreeHeap(), ESP.getFreePsram());
    }

    delay(100);
}

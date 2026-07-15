/**
 * @file http_image_server.cpp
 * @brief 传输模块：HTTP + UDP 图像服务器实现
 *
 * 访问方式：
 *   1. 连接 Wi-Fi AP: ESP32S3-B10 / 12345678
 *   2. 浏览器打开 http://192.168.4.1/ 查看 MJPEG 流
 *   3. Python 上位机可连接 UDP 8888 端口接收裸二进制 JPEG 流
 *   4. Python 上位机可向 UDP 8889 端口发送命令
 *      （Q=质量, I=间隔, M=0/1/2/3/4 流模式, T=阈值, R=ROI, W=线宽约束,
 *       G=对比度增强, O=Otsu, E=边缘阈值, F=平滑滤波, C=形态学清理, S=平滑系数）
 *
 * 性能优化：
 *   - GC2145 在当前 SDK 中不支持硬件 JPEG，后台任务先把 RGB565 帧软编码为 JPEG。
 *   - 编码后的 JPEG 存放在 PSRAM 共享缓冲区，HTTP/UDP 直接发送，无需每次请求都编码。
 *   - HTTP 提供 /stream（MJPEG 连续流）和 /frame（单帧 JPEG）两个端点。
 *   - UDP 以广播方式发送，上位机只需监听 8888 端口即可收图。
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <esp_camera.h>
#include <img_converters.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <string.h>
#include "transport/http_image_server.h"
#include "config/camera_pins.h"
#include "vision/vision_algorithm.h"
#include "vision/vision_i2c.h"

// -------------------------------------------------------------------------
// Wi-Fi AP 配置
// -------------------------------------------------------------------------
static const char *WIFI_SSID     = "ESP32S3-B10";
static const char *WIFI_PASSWORD = "12345678";

// -------------------------------------------------------------------------
// HTTP Server
// -------------------------------------------------------------------------
static WebServer http_server(80);

// MJPEG 流分隔符
#define PART_BOUNDARY "123456789000000000000987654321"
static const char *_STREAM_CONTENT_TYPE =
    "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;

// -------------------------------------------------------------------------
// UDP 流配置
// -------------------------------------------------------------------------
#define UDP_STREAM_PORT    8888
#define UDP_CMD_PORT       8889
#define UDP_MAX_PAYLOAD    1400
#define UDP_MAGIC          0x55445043u   // "UDPC"

#pragma pack(push, 1)
struct UdpPacketHeader {
    uint32_t magic;        // 'UDPC'
    uint32_t frame_id;     // 单调递增帧号
    uint16_t pkt_id;       // 当前包序号（从 0 开始）
    uint16_t pkt_cnt;      // 当前帧总包数
    uint16_t payload_len;  // 本包有效载荷字节数
    uint16_t reserved;     // 保留
};
#pragma pack(pop)

static WiFiUDP udp_stream;   // 用于发送图像流（UDP 广播 / 单播）
static WiFiUDP udp_cmd;      // 用于接收上位机命令

static IPAddress       g_target_ip;      // 上位机 IP（收到命令后记录）
static volatile bool   g_target_set = false;

// -------------------------------------------------------------------------
// JPEG 质量与发送间隔（可通过 UDP 命令动态修改）
// -------------------------------------------------------------------------
// JPEG 质量默认值：30~50 是帧率与画质较好的平衡点，QVGA 下单帧约 8~20 KB
#define JPEG_QUALITY_DEFAULT 30

// 共享 JPEG 缓冲区大小（QVGA quality 40 通常 < 30 KB，留足余量）
static const size_t JPEG_BUF_MAX = 80 * 1024;

// -------------------------------------------------------------------------
// 后台抓帧 + JPEG 编码共享缓冲区
// -------------------------------------------------------------------------
static uint8_t        *g_jpeg_buf   = nullptr;   // PSRAM 共享 JPEG 缓冲区
static size_t          g_jpeg_len   = 0;         // 当前 JPEG 有效字节数
static SemaphoreHandle_t g_jpeg_mutex = nullptr; // 保护共享缓冲区与运行参数
static TaskHandle_t    g_capture_task = nullptr; // 后台抓帧任务句柄
static volatile bool   g_capture_running = false;// 任务运行标志
// Vision/I2C runs continuously. JPEG encoding is enabled only after a host
// actually requests an image stream, so unattended tracking is not burdened
// by needless software JPEG work and UDP broadcasts.
static volatile bool   g_stream_enabled = false;

static uint8_t         g_jpeg_quality = JPEG_QUALITY_DEFAULT;
static uint32_t        g_send_interval_ms = 5;   // 每帧发送后让出 CPU 的时间
static uint8_t         g_stream_divider = 1;     // Debug stream: encode every available vision frame.
static uint32_t        g_frame_id = 0;           // UDP 帧号

// -------------------------------------------------------------------------
// C++ 视觉算法参数与处理缓冲区
// -------------------------------------------------------------------------
static VisionParams      g_vision_params;        // 当前算法参数
static SemaphoreHandle_t g_params_mutex = nullptr; // 保护 g_vision_params
static uint8_t          *g_proc_rgb565_buf = nullptr; // 算法输出 RGB565 缓冲区

// -------------------------------------------------------------------------
// HTML 页面（浏览器通过 <img> 原生显示 MJPEG）
// -------------------------------------------------------------------------
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta charset="UTF-8">
  <title>ESP32-S3 CAM JPEG Viewer</title>
  <style>
    body { font-family: sans-serif; text-align: center; background: #222; color: #eee; }
    img { border: 1px solid #555; image-rendering: pixelated; width: 640px; height: 480px; background: #111; }
    #status { margin: 10px; font-size: 14px; color: #aaa; }
    a { color: #6cf; }
  </style>
</head>
<body>
  <h2>ESP32-S3 + GC2145 JPEG Live View</h2>
  <div id="status">Connecting MJPEG stream...</div>
  <img src="/stream" id="stream" width="640" height="480" alt="Camera stream">
  <div style="margin: 15px;">
    <a href="/frame" target="_blank">Download single JPEG frame</a>
  </div>
  <script>
    const img = document.getElementById('stream');
    const status = document.getElementById('status');
    img.onload = () => { status.textContent = 'MJPEG stream connected'; };
    img.onerror = () => { status.textContent = 'MJPEG stream error'; };
  </script>
</body>
</html>
)rawliteral";

// -------------------------------------------------------------------------
// 读取当前运行参数（线程安全）
// -------------------------------------------------------------------------
static void read_run_params(uint8_t &quality, uint32_t &interval_ms, uint8_t &stream_divider)
{
    if (xSemaphoreTake(g_jpeg_mutex, portMAX_DELAY) == pdTRUE)
    {
        quality     = g_jpeg_quality;
        interval_ms = g_send_interval_ms;
        stream_divider = g_stream_divider;
        xSemaphoreGive(g_jpeg_mutex);
    }
    else
    {
        quality     = JPEG_QUALITY_DEFAULT;
        interval_ms = 5;
        stream_divider = 2;
    }
}

// -------------------------------------------------------------------------
// 读取 / 写入 C++ 算法参数（线程安全）
// -------------------------------------------------------------------------
static void read_vision_params(VisionParams &p)
{
    if (g_params_mutex != nullptr &&
        xSemaphoreTake(g_params_mutex, portMAX_DELAY) == pdTRUE)
    {
        p = g_vision_params;
        xSemaphoreGive(g_params_mutex);
    }
    else
    {
        p = vision_get_default_params();
    }
}

static void write_vision_params(const VisionParams &p)
{
    if (g_params_mutex != nullptr &&
        xSemaphoreTake(g_params_mutex, portMAX_DELAY) == pdTRUE)
    {
        g_vision_params = p;
        xSemaphoreGive(g_params_mutex);
    }
}

// -------------------------------------------------------------------------
// 通过 UDP 发送一帧 JPEG
// -------------------------------------------------------------------------
static void udp_send_frame(const uint8_t *data, size_t len)
{
    if (data == nullptr || len == 0)
    {
        return;
    }

    uint32_t frame_id = ++g_frame_id;
    size_t offset = 0;
    uint16_t pkt_cnt = (uint16_t)((len + UDP_MAX_PAYLOAD - 1) / UDP_MAX_PAYLOAD);
    if (pkt_cnt == 0)
    {
        pkt_cnt = 1;
    }

    IPAddress target = g_target_set ? g_target_ip : WiFi.softAPBroadcastIP();

    for (uint16_t i = 0; i < pkt_cnt; i++)
    {
        size_t payload_len = len - offset;
        if (payload_len > UDP_MAX_PAYLOAD)
        {
            payload_len = UDP_MAX_PAYLOAD;
        }

        UdpPacketHeader hdr;
        hdr.magic       = UDP_MAGIC;
        hdr.frame_id    = frame_id;
        hdr.pkt_id      = i;
        hdr.pkt_cnt     = pkt_cnt;
        hdr.payload_len = (uint16_t)payload_len;
        hdr.reserved    = 0;

        udp_stream.beginPacket(target, UDP_STREAM_PORT);
        udp_stream.write((const uint8_t *)&hdr, sizeof(UdpPacketHeader));
        udp_stream.write(data + offset, payload_len);
        udp_stream.endPacket();

        offset += payload_len;
    }
}

// -------------------------------------------------------------------------
// 解析上位机通过 UDP 发送的命令
// -------------------------------------------------------------------------
static void parse_udp_commands(void)
{
    int pkt_size = udp_cmd.parsePacket();
    if (pkt_size <= 0)
    {
        return;
    }

    char buf[64];
    int n = udp_cmd.read(buf, sizeof(buf) - 1);
    if (n <= 0)
    {
        return;
    }
    buf[n] = '\0';

    // 只要收到任何命令，就记录上位机 IP，后续改为单播发送
    g_target_ip   = udp_cmd.remoteIP();
    g_target_set  = true;
    g_stream_enabled = true;

    int val = 0;
    if (sscanf(buf, "Q=%d", &val) == 1)
    {
        if (val >= 10 && val <= 100)
        {
            if (xSemaphoreTake(g_jpeg_mutex, portMAX_DELAY) == pdTRUE)
            {
                g_jpeg_quality = (uint8_t)val;
                xSemaphoreGive(g_jpeg_mutex);
            }
            Serial.printf("[I] UDP cmd: JPEG quality = %d, target = ", val);
            Serial.println(g_target_ip);
        }
    }
    else if (sscanf(buf, "I=%d", &val) == 1)
    {
        if (val >= 0 && val <= 1000)
        {
            if (xSemaphoreTake(g_jpeg_mutex, portMAX_DELAY) == pdTRUE)
            {
                g_send_interval_ms = (uint32_t)val;
                xSemaphoreGive(g_jpeg_mutex);
            }
            Serial.printf("[I] UDP cmd: send interval = %d ms, target = ", val);
            Serial.println(g_target_ip);
        }
    }
    else if (sscanf(buf, "N=%d", &val) == 1)
    {
        if (val >= 0 && val <= 30)
        {
            if (xSemaphoreTake(g_jpeg_mutex, portMAX_DELAY) == pdTRUE)
            {
                g_stream_divider = (uint8_t)val;
                xSemaphoreGive(g_jpeg_mutex);
            }
            Serial.printf("[I] UDP cmd: stream divider = %d, target = ", val);
            Serial.println(g_target_ip);
        }
    }
    else if (sscanf(buf, "M=%d", &val) == 1)
    {
        VisionParams p;
        read_vision_params(p);
        if (val == VISION_MODE_RAW)
        {
            p.mode = VISION_MODE_RAW;
        }
        else if (val == VISION_MODE_BINARY)
        {
            p.mode = VISION_MODE_BINARY;
        }
        else if (val == VISION_MODE_EDGE)
        {
            p.mode = VISION_MODE_EDGE;
        }
        else if (val == VISION_MODE_GRAY)
        {
            p.mode = VISION_MODE_GRAY;
        }
        else if (val == VISION_MODE_GRAY_RAW)
        {
            p.mode = VISION_MODE_GRAY_RAW;
        }
        else
        {
            p.mode = VISION_MODE_PROCESSED;
        }
        write_vision_params(p);
        const char *mode_name = (p.mode == VISION_MODE_RAW) ? "raw" :
                                (p.mode == VISION_MODE_BINARY) ? "binary" :
                                (p.mode == VISION_MODE_EDGE) ? "edge" :
                                (p.mode == VISION_MODE_GRAY) ? "gray" :
                                (p.mode == VISION_MODE_GRAY_RAW) ? "gray_raw" : "processed";
        Serial.printf("[I] UDP cmd: vision mode = %s, target = ", mode_name);
        Serial.println(g_target_ip);
    }
    else if (sscanf(buf, "G=%d", &val) == 1)
    {
        if (val >= 0 && val <= 200)
        {
            VisionParams p;
            read_vision_params(p);
            p.contrast100 = (uint8_t)val;
            write_vision_params(p);
            Serial.printf("[I] UDP cmd: contrast100 = %d, target = ", val);
            Serial.println(g_target_ip);
        }
    }
    else if (sscanf(buf, "O=%d", &val) == 1)
    {
        VisionParams p;
        read_vision_params(p);
        p.use_otsu = (val != 0);
        write_vision_params(p);
        Serial.printf("[I] UDP cmd: use_otsu = %d, target = ", p.use_otsu ? 1 : 0);
        Serial.println(g_target_ip);
    }
    else if (strncmp(buf, "L=", 2) == 0)
    {
        int low = 0, high = 0;
        if (sscanf(buf + 2, "%d,%d", &low, &high) == 2 &&
            low >= 0 && high <= 255 && low < high)
        {
            VisionParams p;
            read_vision_params(p);
            p.otsu_min_threshold = (uint8_t)low;
            p.otsu_max_threshold = (uint8_t)high;
            write_vision_params(p);
        }
    }
    else if (sscanf(buf, "J=%d", &val) == 1)
    {
        if (val >= 1 && val <= 50)
        {
            VisionParams p;
            read_vision_params(p);
            p.otsu_max_step = (uint8_t)val;
            write_vision_params(p);
        }
    }
    else if (sscanf(buf, "A=%d", &val) == 1)
    {
        if (val >= 1 && val <= 100)
        {
            VisionParams p;
            read_vision_params(p);
            p.otsu_alpha = (uint8_t)val;
            write_vision_params(p);
        }
    }
    else if (strncmp(buf, "P=", 2) == 0)
    {
        int low = 0, high = 0;
        if (sscanf(buf + 2, "%d,%d", &low, &high) == 2 &&
            low >= 0 && high <= 1000 && low <= high)
        {
            VisionParams p;
            read_vision_params(p);
            p.foreground_min_x10pct = (uint16_t)low;
            p.foreground_max_x10pct = (uint16_t)high;
            write_vision_params(p);
        }
    }
    else if (sscanf(buf, "E=%d", &val) == 1)
    {
        if (val >= 0 && val <= 255)
        {
            VisionParams p;
            read_vision_params(p);
            p.edge_threshold = (uint8_t)val;
            write_vision_params(p);
            Serial.printf("[I] UDP cmd: edge_threshold = %d, target = ", val);
            Serial.println(g_target_ip);
        }
    }
    else if (sscanf(buf, "F=%d", &val) == 1)
    {
        VisionParams p;
        read_vision_params(p);
        p.smooth_filter = (val != 0);
        write_vision_params(p);
        Serial.printf("[I] UDP cmd: smooth_filter = %d, target = ", p.smooth_filter ? 1 : 0);
        Serial.println(g_target_ip);
    }
    else if (sscanf(buf, "C=%d", &val) == 1)
    {
        VisionParams p;
        read_vision_params(p);
        p.morph_clean = (val != 0);
        write_vision_params(p);
        Serial.printf("[I] UDP cmd: morph_clean = %d, target = ", p.morph_clean ? 1 : 0);
        Serial.println(g_target_ip);
    }
    else if (sscanf(buf, "S=%d", &val) == 1)
    {
        if (val >= 1 && val <= 100)
        {
            VisionParams p;
            read_vision_params(p);
            p.smooth_alpha = (uint8_t)val;
            write_vision_params(p);
            Serial.printf("[I] UDP cmd: smooth_alpha = %d, target = ", val);
            Serial.println(g_target_ip);
        }
    }
    else if (sscanf(buf, "D=%d", &val) == 1)
    {
        if (val >= 0 && val <= 30)
        {
            VisionParams p;
            read_vision_params(p);
            p.max_row_gap = (uint8_t)val;
            write_vision_params(p);
        }
    }
    else if (sscanf(buf, "H=%d", &val) == 1)
    {
        if (val >= 0 && val <= 60)
        {
            VisionParams p;
            read_vision_params(p);
            p.max_hold_frames = (uint8_t)val;
            write_vision_params(p);
        }
    }
    else if (strncmp(buf, "K=", 2) == 0)
    {
        int lateral_x100 = 0, heading_x100 = 0, max_delta_mmps = 0;
        int speed_feedback_x100 = 0;
        const int parsed = sscanf(buf + 2, "%d,%d,%d,%d", &lateral_x100,
                                  &heading_x100, &max_delta_mmps,
                                  &speed_feedback_x100);
        if ((parsed == 3 || parsed == 4) &&
            lateral_x100 >= 0 && lateral_x100 <= 400 &&
            heading_x100 >= 0 && heading_x100 <= 400 &&
            max_delta_mmps >= 0 && max_delta_mmps <= 200 &&
            (parsed == 3 || (speed_feedback_x100 >= 0 && speed_feedback_x100 <= 200)))
        {
            VisionParams p;
            read_vision_params(p);
            p.tracking_lateral_gain_x100 = (uint16_t)lateral_x100;
            p.tracking_heading_gain_x100 = (uint16_t)heading_x100;
            p.tracking_max_delta_mmps = (uint16_t)max_delta_mmps;
            if (parsed == 4)
                p.tracking_speed_feedback_gain_x100 = (uint16_t)speed_feedback_x100;
            write_vision_params(p);
            Serial.printf("[I] UDP cmd: track K_e=%.2f K_theta=%.2f max_dv=%dmm/s speed_fb=%.2f, target = ",
                          lateral_x100 / 100.0F, heading_x100 / 100.0F,
                          max_delta_mmps,
                          p.tracking_speed_feedback_gain_x100 / 100.0F);
            Serial.println(g_target_ip);
        }
    }
    else if (strncmp(buf, "W=", 2) == 0)
    {
        int wmin = 0, wmax = 0;
        if (sscanf(buf + 2, "%d,%d", &wmin, &wmax) == 2)
        {
            if (wmin >= 0 && wmax > wmin && wmax <= CAMERA_FRAME_WIDTH)
            {
                VisionParams p;
                read_vision_params(p);
                p.min_line_width = (uint16_t)wmin;
                p.max_line_width = (uint16_t)wmax;
                write_vision_params(p);
                Serial.printf("[I] UDP cmd: line width = [%d, %d], target = ", wmin, wmax);
                Serial.println(g_target_ip);
            }
        }
    }
    else if (sscanf(buf, "T=%d", &val) == 1)
    {
        if (val >= 0 && val <= 255)
        {
            VisionParams p;
            read_vision_params(p);
            p.threshold = (uint8_t)val;
            write_vision_params(p);
            Serial.printf("[I] UDP cmd: threshold = %d, target = ", val);
            Serial.println(g_target_ip);
        }
    }
    else if (strncmp(buf, "R=", 2) == 0)
    {
        int y1 = 0, y2 = 0;
        if (sscanf(buf + 2, "%d,%d", &y1, &y2) == 2)
        {
            if (y1 >= 0 && y2 > y1 && y2 <= CAMERA_FRAME_HEIGHT)
            {
                VisionParams p;
                read_vision_params(p);
                p.roi_y1 = (uint16_t)y1;
                p.roi_y2 = (uint16_t)y2;
                write_vision_params(p);
                Serial.printf("[I] UDP cmd: ROI = [%d, %d), target = ", y1, y2);
                Serial.println(g_target_ip);
            }
        }
    }
    else if (sscanf(buf, "Y=%d", &val) == 1)
    {
        if (val >= 0 && val < CAMERA_FRAME_HEIGHT)
        {
            VisionParams p;
            read_vision_params(p);
            p.lookahead_y = (uint16_t)val;
            write_vision_params(p);
            Serial.printf("[I] UDP cmd: lookahead_y = %d, target = ", val);
            Serial.println(g_target_ip);
        }
    }
}

// -------------------------------------------------------------------------
// 后台抓帧 + JPEG 编码任务
// -------------------------------------------------------------------------
static void capture_task(void *param)
{
    (void)param;

    while (g_capture_running)
    {
        uint8_t  quality     = JPEG_QUALITY_DEFAULT;
        uint32_t interval_ms = 5;
        uint8_t  stream_divider = 2;
        read_run_params(quality, interval_ms, stream_divider);

        camera_fb_t *fb = esp_camera_fb_get();
        if (fb == nullptr)
        {
            Serial.println("[E] capture_task: esp_camera_fb_get() returned null");
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        if (fb->format != PIXFORMAT_RGB565)
        {
            Serial.printf("[E] capture_task: invalid frame format=%u\n", fb->format);
            esp_camera_fb_return(fb);
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        // 读取 C++ 算法参数
        VisionParams vparams;
        read_vision_params(vparams);

        // 运行 C++ 视觉算法，生成输出 RGB565 缓冲区
        // g_proc_rgb565_buf 大小已在 setup 中按当前分辨率分配
        VisionResult vision_result;
        if (g_proc_rgb565_buf != nullptr)
        {
            vision_process(fb, g_proc_rgb565_buf, &vparams, &vision_result);
            vision_i2c_publish(&vision_result, &vparams, fb->width, fb->height);
        }

        // 视觉算法保持逐帧运行；JPEG 编码和 Wi-Fi 图传仅用于调试，允许降频或关闭。
        static uint32_t vision_frame_count = 0;
        vision_frame_count++;
        if (!g_stream_enabled || stream_divider == 0 || (vision_frame_count % stream_divider) != 0)
        {
            esp_camera_fb_return(fb);
            vTaskDelay(1);
            continue;
        }

        // 选择编码源：mode=1/2 发送算法处理后的图；mode=0 发送原图
        camera_fb_t encode_fb = *fb;
        if (vparams.mode != VISION_MODE_RAW && g_proc_rgb565_buf != nullptr)
        {
            encode_fb.buf = g_proc_rgb565_buf;
            encode_fb.len = fb->width * fb->height * 2;
        }

        // 软件编码：RGB565 -> JPEG
        uint8_t *jpg_buf = nullptr;
        size_t   jpg_len = 0;
        bool ok = frame2jpg(&encode_fb, quality, &jpg_buf, &jpg_len);
        esp_camera_fb_return(fb);

        if (!ok || jpg_buf == nullptr || jpg_len == 0)
        {
            Serial.println("[E] capture_task: frame2jpg failed");
            if (jpg_buf != nullptr)
            {
                free(jpg_buf);
            }
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        if (jpg_len > JPEG_BUF_MAX)
        {
            Serial.printf("[E] capture_task: JPEG too large %u > %u\n", jpg_len, JPEG_BUF_MAX);
            free(jpg_buf);
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        // 先通过 UDP 发送（单播/广播）
        udp_send_frame(jpg_buf, jpg_len);

        // 再拷贝到共享缓冲区，供 HTTP 使用
        if (xSemaphoreTake(g_jpeg_mutex, portMAX_DELAY) == pdTRUE)
        {
            memcpy(g_jpeg_buf, jpg_buf, jpg_len);
            g_jpeg_len = jpg_len;
            xSemaphoreGive(g_jpeg_mutex);
        }

        free(jpg_buf);

        // 短暂让出 CPU，实际帧率由 camera 驱动 + JPEG 编码时间决定
        vTaskDelay(pdMS_TO_TICKS(interval_ms));
    }

    vTaskDelete(nullptr);
}

// -------------------------------------------------------------------------
// HTTP 处理函数
// -------------------------------------------------------------------------
static void handle_root(void)
{
    http_server.send(200, "text/html", INDEX_HTML);
}

static void handle_frame(void)
{
    if (g_jpeg_buf == nullptr || g_jpeg_mutex == nullptr)
    {
        http_server.send(503, "text/plain", "JPEG buffer not ready");
        return;
    }

    size_t len = 0;
    if (xSemaphoreTake(g_jpeg_mutex, portMAX_DELAY) != pdTRUE)
    {
        http_server.send(503, "text/plain", "JPEG busy");
        Serial.println("[E] /frame: mutex timeout");
        return;
    }

    len = g_jpeg_len;

    http_server.setContentLength(len);
    http_server.send(200, "image/jpeg", "");
    size_t sent = http_server.client().write(g_jpeg_buf, len);

    xSemaphoreGive(g_jpeg_mutex);

    if (sent != len)
    {
        Serial.printf("[E] /frame incomplete: sent %u / %u\n", sent, len);
    }
    else
    {
        Serial.printf("[I] /frame sent JPEG %u bytes\n", len);
    }
}

static void handle_stream(void)
{
    g_stream_enabled = true;
    if (g_jpeg_buf == nullptr || g_jpeg_mutex == nullptr)
    {
        http_server.send(503, "text/plain", "JPEG buffer not ready");
        return;
    }

    WiFiClient client = http_server.client();

    String header = "HTTP/1.1 200 OK\r\n";
    header += "Content-Type: ";
    header += _STREAM_CONTENT_TYPE;
    header += "\r\n";
    header += "Cache-Control: no-cache, no-store, must-revalidate\r\n";
    header += "Pragma: no-cache\r\n";
    header += "Expires: 0\r\n\r\n";
    client.write(header.c_str(), header.length());

    Serial.println("[I] /stream client connected");

    while (client.connected())
    {
        size_t len = 0;
        uint8_t *snapshot = nullptr;
        if (xSemaphoreTake(g_jpeg_mutex, portMAX_DELAY) == pdTRUE)
        {
            len = g_jpeg_len;
            if (len > 0)
            {
                // Never perform a potentially slow TCP write while this lock
                // is held.  Otherwise an HTTP client can freeze the capture
                // task, which also freezes vision_process() and I2C updates.
                snapshot = (uint8_t *)malloc(len);
                if (snapshot != nullptr) memcpy(snapshot, g_jpeg_buf, len);
            }
            xSemaphoreGive(g_jpeg_mutex);
        }

        if (snapshot != nullptr)
        {
            char part_header[128];
            int part_header_len = snprintf(part_header, sizeof(part_header),
                "\r\n--" PART_BOUNDARY "\r\n"
                "Content-Type: image/jpeg\r\n"
                "Content-Length: %u\r\n\r\n", len);
            client.write(part_header, part_header_len);
            client.write(snapshot, len);
            free(snapshot);
        }

        // 控制流速率，约 30 FPS 上限；实际由后台编码速率决定
        vTaskDelay(pdMS_TO_TICKS(33));
    }

    Serial.println("[I] /stream client disconnected");
}

// -------------------------------------------------------------------------
// 公共接口
// -------------------------------------------------------------------------
void setup_http_image_server(void)
{
    Serial.println();
    Serial.println("===== HTTP / UDP Image Server Setup =====");

    // 分配 PSRAM 共享 JPEG 缓冲区
    g_jpeg_buf = (uint8_t *)ps_malloc(JPEG_BUF_MAX);
    if (g_jpeg_buf == nullptr)
    {
        Serial.printf("[E] Failed to allocate PSRAM JPEG buffer (%u bytes)\n", JPEG_BUF_MAX);
        return;
    }

    g_jpeg_mutex = xSemaphoreCreateMutex();
    if (g_jpeg_mutex == nullptr)
    {
        Serial.println("[E] Failed to create JPEG mutex");
        free(g_jpeg_buf);
        g_jpeg_buf = nullptr;
        return;
    }

    // 分配 C++ 算法输出 RGB565 缓冲区
    size_t rgb565_buf_size = (size_t)CAMERA_FRAME_WIDTH * CAMERA_FRAME_HEIGHT * 2;
    g_proc_rgb565_buf = (uint8_t *)ps_malloc(rgb565_buf_size);
    if (g_proc_rgb565_buf == nullptr)
    {
        Serial.printf("[E] Failed to allocate PSRAM RGB565 buffer (%u bytes)\n", rgb565_buf_size);
        vSemaphoreDelete(g_jpeg_mutex);
        free(g_jpeg_buf);
        g_jpeg_buf = nullptr;
        g_jpeg_mutex = nullptr;
        return;
    }

    // 创建算法参数互斥锁并初始化默认值
    g_params_mutex = xSemaphoreCreateMutex();
    if (g_params_mutex == nullptr)
    {
        Serial.println("[E] Failed to create vision params mutex");
        free(g_proc_rgb565_buf);
        g_proc_rgb565_buf = nullptr;
        vSemaphoreDelete(g_jpeg_mutex);
        free(g_jpeg_buf);
        g_jpeg_buf = nullptr;
        g_jpeg_mutex = nullptr;
        return;
    }
    g_vision_params = vision_get_default_params();

    // 启动后台抓帧 + JPEG 编码任务，绑定到 Core 0
    g_capture_running = true;
    BaseType_t ret = xTaskCreatePinnedToCore(
        capture_task,
        "capture_task",
        8192,
        nullptr,
        2,
        &g_capture_task,
        0);
    if (ret != pdPASS)
    {
        Serial.println("[E] Failed to create capture task");
        vSemaphoreDelete(g_params_mutex);
        g_params_mutex = nullptr;
        free(g_proc_rgb565_buf);
        g_proc_rgb565_buf = nullptr;
        vSemaphoreDelete(g_jpeg_mutex);
        free(g_jpeg_buf);
        g_jpeg_buf = nullptr;
        g_jpeg_mutex = nullptr;
        return;
    }

    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_SSID, WIFI_PASSWORD);

    udp_stream.begin(0);          // 仅用于发送，绑定任意本地端口
    udp_cmd.begin(UDP_CMD_PORT);  // 监听上位机命令

    IPAddress ip = WiFi.softAPIP();
    Serial.print("Wi-Fi AP SSID : ");
    Serial.println(WIFI_SSID);
    Serial.print("Wi-Fi AP IP   : ");
    Serial.println(ip);
    Serial.println("HTTP Port     : 80");
    Serial.print("UDP stream port : ");
    Serial.println(UDP_STREAM_PORT);
    Serial.print("UDP command port: ");
    Serial.println(UDP_CMD_PORT);
    Serial.println("Open http://192.168.4.1/ in browser");

    http_server.on("/", handle_root);
    http_server.on("/frame", handle_frame);
    http_server.on("/stream", handle_stream);
    http_server.begin();

    Serial.println("=========================================");
}

void loop_http_image_server(void)
{
    parse_udp_commands();
    http_server.handleClient();
}

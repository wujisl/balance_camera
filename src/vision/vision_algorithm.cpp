/**
 * @file vision_algorithm.cpp
 * @brief 视觉模块：赛道线检测 C++ 实现（黑线白底）
 *
 * 处理流程：
 *   1. RGB565 -> 灰度
 *   2. CLAHE 自适应对比度增强（限幅自适应直方图均衡）
 *   3. 可选 3x3 高斯平滑（抑制随机噪声、柔和反光）
 *   4. ROI 内阈值分割（固定阈值或受质量约束、时序稳定的 Otsu）
 *   5. 可选 3x3 形态学清理（去除孤立噪声点、填补线内小洞）
 *   6. 从近到远连续跟踪黑线段，用位置连续性与宽度约束过滤噪声
 *   7. 计算连续有效线段中线 x 坐标，并做整帧平均
 *   8. 对连续中线点做局部平滑和前瞻行估计，输出 target_x 与局部偏角 angle_deg
 *   9. 对输出结果做时序指数平滑；短时失线时保持最近有效结果
 *  10. 支持五种输出：
 *      - 原图 (VISION_MODE_RAW)
 *      - 带 overlays 的可视化图 (VISION_MODE_PROCESSED)：绿色掩膜、红色行中线、
 *        蓝色平均中线、白色 ROI 边框、黄色局部中心线、黄色前瞻点
 *      - 纯二值化图 (VISION_MODE_BINARY)：白线黑底（已做形态学清理）
 *      - Sobel 边缘图 (VISION_MODE_EDGE)：白边黑底
 *      - 对比度增强灰度图 (VISION_MODE_GRAY)：便于观察增强效果
 *
 * 所有计算都在 ESP32-S3 上完成；输出图可再经 frame2jpg() 编码回传。
 */

#include "vision/vision_algorithm.h"
#include "config/camera_pins.h"
#include <Arduino.h>
#include <esp_camera.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <esp_heap_caps.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// 最大支持的图像宽度（QVGA 320，也兼容 QQVGA 160）
#define VISION_MAX_WIDTH 320
#define VISION_MAX_HEIGHT 240

// RGB565 常用颜色
#define COLOR_RED    0xF800u
#define COLOR_GREEN  0x07E0u
#define COLOR_BLUE   0x001Fu
#define COLOR_WHITE  0xFFFFu
#define COLOR_BLACK  0x0000u
#define COLOR_YELLOW 0xFFE0u
#define COLOR_CYAN   0x07FFu

// CLAHE  tile 大小（320x240 正好分为 10x10 个 tile；160x120 分为 5x5）
#define CLAHE_TILE_W 32
#define CLAHE_TILE_H 24

// PSRAM 灰度缓冲区（可复用，避免每帧分配）
static uint8_t  *g_gray_buf      = nullptr;
static size_t    g_gray_buf_size = 0;

// 第二个灰度缓冲区，用于平滑滤波 / 形态学清理的临时输出
static uint8_t  *g_gray_buf2      = nullptr;
static size_t    g_gray_buf2_size = 0;

VisionParams vision_get_default_params(void)
{
    VisionParams p;
    p.mode           = VISION_MODE_PROCESSED; // 默认输出处理效果，方便上位机直接看到
    p.threshold      = 100;                   // 黑线白底推荐起点
    p.roi_y1         = 4;                     // Keep the far end of the short 18--28 cm view.
    p.roi_y2         = CAMERA_FRAME_HEIGHT - 4;
    p.min_line_width = 2;                     // 保留远端约 3 像素的黑线
    p.max_line_width = 64;                    // 过滤大片阴影/纸外深色区域
    p.invert         = false;
    p.contrast100    = 130;
    p.use_otsu       = true;                  // 默认使用受质量约束的稳定 Otsu
    p.otsu_min_threshold = 60;
    p.otsu_max_threshold = 150;
    p.otsu_max_step      = 6;
    p.otsu_alpha         = 25;
    p.foreground_min_x10pct = 5;   // 0.5%
    p.foreground_max_x10pct = 300; // 30%
    p.edge_threshold = 80;                    // Sobel 边缘图默认阈值
    p.lookahead_y    = 112;                   // 对应约 0.6~0.8 m 前瞻距离的初始估计
    p.smooth_filter  = true;
    p.morph_clean    = true;
    p.smooth_alpha   = 82;
    p.max_row_gap    = 8;
    p.max_hold_frames = 5;
    p.tracking_lateral_gain_x100 = 180; // K_e = 1.80
    p.tracking_heading_gain_x100 = 200; // K_theta = 2.00
    p.tracking_max_delta_mmps = 120;
    p.tracking_speed_feedback_gain_x100 = 75;
    return p;
}

void vision_params_copy(VisionParams *dst, const VisionParams *src)
{
    if (dst == nullptr || src == nullptr)
    {
        return;
    }
    *dst = *src;
}

/**
 * @brief 将 RGB565 像素（大端字节序，与 GC2145 实际输出一致）展开为 8-bit 灰度值
 *
 * GC2145 通过 DVP 输出时，每个像素以“高字节在前、低字节在后”的方式存储：
 *   高字节：R[4:0] G[5:3]
 *   低字节：G[2:0] B[4:0]
 * 因此不能直接用 uint16_t* 按小端读取，必须按字节解析。
 */
static inline uint8_t rgb565_to_gray(const uint8_t *pix)
{
    uint8_t high = pix[0];
    uint8_t low  = pix[1];

    uint8_t r5 = high >> 3;
    uint8_t g6 = ((high & 0x07) << 3) | (low >> 5);
    uint8_t b5 = low & 0x1F;

    // 扩展到 8-bit
    uint16_t r8 = (r5 << 3) | (r5 >> 2);
    uint16_t g8 = (g6 << 2) | (g6 >> 4);
    uint16_t b8 = (b5 << 3) | (b5 >> 2);

    // ITU-R BT.601 亮度公式
    return (uint8_t)((r8 * 77 + g8 * 150 + b8 * 29) >> 8);
}

static inline void rgb565_to_rgb888(const uint8_t *pix,
                                    uint8_t *red, uint8_t *green, uint8_t *blue)
{
    const uint8_t high = pix[0];
    const uint8_t low = pix[1];
    const uint8_t r5 = high >> 3;
    const uint8_t g6 = (uint8_t)(((high & 0x07) << 3) | (low >> 5));
    const uint8_t b5 = low & 0x1F;
    *red = (uint8_t)((r5 << 3) | (r5 >> 2));
    *green = (uint8_t)((g6 << 2) | (g6 >> 4));
    *blue = (uint8_t)((b5 << 3) | (b5 >> 2));
}

/**
 * @brief 判断一个像素是否属于“黑线”
 */
static inline bool is_line_pixel(uint8_t gray, uint8_t threshold, bool invert)
{
    bool dark = (gray < threshold);
    return invert ? !dark : dark;
}

/**
 * @brief Black-line colour mask.
 *
 * A grayscale-only threshold treats dark red printing as a black object.
 * The track is close to neutral black, while red lettering has a large RGB
 * channel spread.  Require both low luminance and low chroma so red text is
 * rejected before connected-line tracking.
 */
static inline bool is_black_color_pixel(const uint8_t *rgb565,
                                        uint8_t processed_gray,
                                        uint8_t threshold)
{
    uint8_t r, g, b;
    rgb565_to_rgb888(rgb565, &r, &g, &b);
    const uint8_t maximum = max(r, max(g, b));
    const uint8_t minimum = min(r, min(g, b));
    const uint8_t chroma = maximum - minimum;
    const uint16_t channel_limit_u16 = (uint16_t)threshold + 35U;
    const uint8_t channel_limit = (uint8_t)(channel_limit_u16 < 170U
        ? channel_limit_u16
        : 170U);
    const uint8_t chroma_limit = 38U;
    return processed_gray < threshold && maximum <= channel_limit && chroma <= chroma_limit;
}

/**
 * @brief 设置输出图中的一个 RGB565 像素（按 GC2145 大端字节序写入）
 */
static inline void set_pixel(uint8_t *out_buf, uint16_t x, uint16_t y,
                             uint16_t width, uint16_t color)
{
    size_t idx = ((size_t)y * width + x) * 2;
    out_buf[idx]     = (uint8_t)(color >> 8);   // 高字节
    out_buf[idx + 1] = (uint8_t)(color & 0xFF); // 低字节
}

/**
 * @brief 获取可复用的 PSRAM 灰度缓冲区
 */
static uint8_t *get_gray_buf(uint16_t width, uint16_t height)
{
    size_t need = (size_t)width * height;
    if (need == 0)
    {
        return nullptr;
    }
    if (g_gray_buf == nullptr || need > g_gray_buf_size)
    {
        if (g_gray_buf != nullptr)
        {
            free(g_gray_buf);
        }
        g_gray_buf = (uint8_t *)ps_malloc(need);
        g_gray_buf_size = g_gray_buf ? need : 0;
    }
    return g_gray_buf;
}

/**
 * @brief 获取第二个可复用 PSRAM 灰度缓冲区（用于平滑滤波/形态学清理）
 */
static uint8_t *get_gray_buf2(uint16_t width, uint16_t height)
{
    size_t need = (size_t)width * height;
    if (need == 0)
    {
        return nullptr;
    }
    if (g_gray_buf2 == nullptr || need > g_gray_buf2_size)
    {
        if (g_gray_buf2 != nullptr)
        {
            free(g_gray_buf2);
        }
        g_gray_buf2 = (uint8_t *)ps_malloc(need);
        g_gray_buf2_size = g_gray_buf2 ? need : 0;
    }
    return g_gray_buf2;
}

// CLAHE 各 tile 的 LUT 缓冲区（可复用）
static uint8_t  *g_clahe_lut      = nullptr;
static size_t    g_clahe_lut_size = 0;

/**
 * @brief 获取可复用的 CLAHE tile LUT 缓冲区
 */
static uint8_t *get_clahe_lut(uint16_t tiles_x, uint16_t tiles_y)
{
    size_t need = (size_t)tiles_x * tiles_y * 256;
    if (need == 0)
    {
        return nullptr;
    }
    if (g_clahe_lut == nullptr || need > g_clahe_lut_size)
    {
        if (g_clahe_lut != nullptr)
        {
            free(g_clahe_lut);
        }
        g_clahe_lut = (uint8_t *)ps_malloc(need);
        g_clahe_lut_size = g_clahe_lut ? need : 0;
    }
    return g_clahe_lut;
}

/**
 * @brief 为每个 tile 构建 CLAHE 的 256 级 LUT
 *
 * contrast100：增强强度 x100（通常 >100 才生效）。
 *   100 = 原始灰度（不做 CLAHE）
 *   150 = 中等增强
 *   200 = 最强增强
 */
static void build_clahe_lut(const uint8_t *gray, uint16_t width, uint16_t height,
                            uint8_t contrast100, uint8_t *lut)
{
    uint16_t tiles_x = (width  + CLAHE_TILE_W - 1) / CLAHE_TILE_W;
    uint16_t tiles_y = (height + CLAHE_TILE_H - 1) / CLAHE_TILE_H;

    float contrast = 0.0f;
    if (contrast100 > 100)
    {
        contrast = (contrast100 - 100) / 100.0f;
    }
    if (contrast < 0.0f)
    {
        contrast = 0.0f;
    }
    else if (contrast > 1.0f)
    {
        contrast = 1.0f;
    }
    // contrast=0 -> clip_factor=4.0（很温和），contrast=1 -> 1.0（标准 CLAHE 上限）
    float clip_factor = 4.0f - 3.0f * contrast;
    if (clip_factor < 1.0f)
    {
        clip_factor = 1.0f;
    }

    for (uint16_t ty = 0; ty < tiles_y; ++ty)
    {
        uint16_t y0 = ty * CLAHE_TILE_H;
        uint16_t y1 = (y0 + CLAHE_TILE_H < height) ? (y0 + CLAHE_TILE_H) : height;
        for (uint16_t tx = 0; tx < tiles_x; ++tx)
        {
            uint16_t x0 = tx * CLAHE_TILE_W;
            uint16_t x1 = (x0 + CLAHE_TILE_W < width) ? (x0 + CLAHE_TILE_W) : width;

            uint32_t hist[256];
            memset(hist, 0, sizeof(hist));

            for (uint16_t y = y0; y < y1; ++y)
            {
                const uint8_t *row = gray + (size_t)y * width;
                for (uint16_t x = x0; x < x1; ++x)
                {
                    hist[row[x]]++;
                }
            }

            uint32_t tile_pixels = (uint32_t)(y1 - y0) * (x1 - x0);
            if (tile_pixels == 0)
            {
                continue;
            }

            float limit_f = clip_factor * (float)tile_pixels / 256.0f;
            if (limit_f < 1.0f)
            {
                limit_f = 1.0f;
            }
            int limit = (int)limit_f;

            // 限幅并重新分配被裁剪的像素
            uint32_t clipped = 0;
            for (int i = 0; i < 256; i++)
            {
                if (hist[i] > (uint32_t)limit)
                {
                    clipped += hist[i] - (uint32_t)limit;
                    hist[i] = (uint32_t)limit;
                }
            }
            int add = (int)(clipped / 256);
            int rem = (int)(clipped % 256);
            for (int i = 0; i < 256; i++)
            {
                hist[i] += (uint32_t)add;
            }
            for (int i = 0; i < rem; i++)
            {
                hist[i]++;
            }

            uint8_t *tile_lut = lut + ((size_t)ty * tiles_x + tx) * 256;
            uint32_t cum = 0;
            float scale = 255.0f / (float)tile_pixels;
            for (int i = 0; i < 256; i++)
            {
                cum += hist[i];
                int v = (int)(cum * scale + 0.5f);
                if (v > 255)
                {
                    v = 255;
                }
                tile_lut[i] = (uint8_t)v;
            }
        }
    }
}

/**
 * @brief 用四个相邻 tile 的 LUT 对灰度图做双线性插值映射（原地处理）
 */
static void apply_clahe_lut(uint8_t *gray, const uint8_t *lut,
                            uint16_t width, uint16_t height)
{
    uint16_t tiles_x = (width  + CLAHE_TILE_W - 1) / CLAHE_TILE_W;
    uint16_t tiles_y = (height + CLAHE_TILE_H - 1) / CLAHE_TILE_H;

    for (uint16_t y = 0; y < height; ++y)
    {
        uint16_t ty  = y / CLAHE_TILE_H;
        uint16_t ty2 = (ty + 1 < tiles_y) ? (ty + 1) : ty;
        uint16_t y_base = ty * CLAHE_TILE_H;
        uint16_t tile_h = (y_base + CLAHE_TILE_H < height)
                              ? CLAHE_TILE_H
                              : (height - y_base);
        uint16_t fy = 0;
        if (tile_h > 1)
        {
            fy = ((uint16_t)(y - y_base) * 255u) / (tile_h - 1);
        }

        uint8_t *row = gray + (size_t)y * width;

        for (uint16_t x = 0; x < width; ++x)
        {
            uint16_t tx  = x / CLAHE_TILE_W;
            uint16_t tx2 = (tx + 1 < tiles_x) ? (tx + 1) : tx;
            uint16_t x_base = tx * CLAHE_TILE_W;
            uint16_t tile_w = (x_base + CLAHE_TILE_W < width)
                                  ? CLAHE_TILE_W
                                  : (width - x_base);
            uint16_t fx = 0;
            if (tile_w > 1)
            {
                fx = ((uint16_t)(x - x_base) * 255u) / (tile_w - 1);
            }

            uint8_t v = row[x];
            const uint8_t *lut_tl = lut + ((size_t)ty  * tiles_x + tx)  * 256;
            const uint8_t *lut_tr = lut + ((size_t)ty  * tiles_x + tx2) * 256;
            const uint8_t *lut_bl = lut + ((size_t)ty2 * tiles_x + tx)  * 256;
            const uint8_t *lut_br = lut + ((size_t)ty2 * tiles_x + tx2) * 256;

            uint32_t top = (uint32_t)lut_tl[v] * (255u - fx)
                         + (uint32_t)lut_tr[v] * fx;
            uint32_t bot = (uint32_t)lut_bl[v] * (255u - fx)
                         + (uint32_t)lut_br[v] * fx;
            uint32_t val = top * (255u - fy) + bot * fy;

            // 权重和为 255*255 = 65025，归一化
            row[x] = (uint8_t)((val + 32512u) / 65025u);
        }
    }
}

/**
 * @brief 对 src 做 3x3 高斯平滑，结果写入 dst（边界像素直接拷贝）
 *
 * 核：
 *   [1 2 1]
 *   [2 4 2] / 16
 *   [1 2 1]
 */
static void smooth_filter_3x3(const uint8_t *src, uint8_t *dst,
                              uint16_t width, uint16_t height)
{
    if (src == nullptr || dst == nullptr || width < 3 || height < 3)
    {
        return;
    }

    // 边界直接拷贝，避免越界
    memcpy(dst, src, (size_t)width * height);

    for (uint16_t y = 1; y + 1 < height; ++y)
    {
        uint8_t *drow = dst + (size_t)y * width;
        const uint8_t *row_m1 = src + (size_t)(y - 1) * width;
        const uint8_t *row_0  = src + (size_t)y     * width;
        const uint8_t *row_p1 = src + (size_t)(y + 1) * width;
        for (uint16_t x = 1; x + 1 < width; ++x)
        {
            int sum = row_m1[x - 1] + 2 * row_m1[x] + row_m1[x + 1]
                    + 2 * row_0 [x - 1] + 4 * row_0 [x] + 2 * row_0 [x + 1]
                    + row_p1[x - 1] + 2 * row_p1[x] + row_p1[x + 1];
            drow[x] = (uint8_t)((sum + 8) >> 4);
        }
    }
}

/**
 * @brief 对二值掩膜 src 做 3x3 形态学清理：
 *        - 孤立的线像素（邻居中少于 3 个线像素）被清除
 *        - 被线包围的背景像素（邻居中不少于 7 个线像素）被填充
 *        结果写入 dst。
 */
static void morph_clean_3x3(const uint8_t *src, uint8_t *dst,
                            uint16_t width, uint16_t height,
                            uint16_t y1, uint16_t y2)
{
    if (src == nullptr || dst == nullptr || width < 3 || height < 3)
    {
        return;
    }

    memcpy(dst, src, (size_t)width * height);

    uint16_t y_start = (y1 > 0) ? y1 : 1;
    uint16_t y_end   = (y2 < height) ? y2 : height;
    if (y_start >= y_end - 1)
    {
        return;
    }

    for (uint16_t y = y_start; y + 1 < y_end; ++y)
    {
        uint8_t *drow = dst + (size_t)y * width;
        for (uint16_t x = 1; x + 1 < width; ++x)
        {
            int count = 0;
            for (int dy = -1; dy <= 1; ++dy)
            {
                const uint8_t *srow = src + (size_t)(y + dy) * width;
                for (int dx = -1; dx <= 1; ++dx)
                {
                    if (srow[x + dx] != 0)
                    {
                        count++;
                    }
                }
            }

            bool on = (src[(size_t)y * width + x] != 0);
            if (on && count < 3)
            {
                drow[x] = 0;
            }
            else if (!on && count >= 7)
            {
                drow[x] = 255;
            }
        }
    }
}

typedef struct {
    uint8_t threshold;
    uint16_t foreground_x10pct;
    uint16_t separation_x1000;
} OtsuStats;

typedef struct {
    bool threshold_valid;
    uint8_t stable_threshold;
    uint8_t invalid_otsu_frames;
    bool track_valid;
    VisionResult last_result;
    uint16_t width;
    uint16_t height;
    uint16_t roi_y1;
    uint16_t roi_y2;
} VisionState;

static VisionState g_vision_state = {};

/**
 * @brief 计算 ROI Otsu 阈值、二值前景比例和归一化类间方差。
 */
static OtsuStats compute_otsu_stats(const uint8_t *gray, uint16_t width,
                                    uint16_t y1, uint16_t y2)
{
    OtsuStats stats = {128, 0, 0};
    uint32_t hist[256];
    memset(hist, 0, sizeof(hist));

    for (uint16_t y = y1; y < y2; ++y)
    {
        const uint8_t *row = gray + (size_t)y * width;
        for (uint16_t x = 0; x < width; ++x)
        {
            hist[row[x]]++;
        }
    }

    uint32_t total = (uint32_t)(y2 - y1) * width;
    if (total == 0)
    {
        return stats;
    }

    double sum = 0.0;
    for (int i = 0; i < 256; i++)
    {
        sum += (double)i * hist[i];
    }

    double sumB = 0.0;
    uint32_t wB = 0;
    double max_var = 0.0;
    uint8_t threshold = 0;

    for (int i = 0; i < 256; i++)
    {
        wB += hist[i];
        if (wB == 0)
        {
            continue;
        }
        uint32_t wF = total - wB;
        if (wF == 0)
        {
            break;
        }
        sumB += (double)i * hist[i];
        double mB = sumB / wB;
        double mF = (sum - sumB) / wF;
        double var = (double)wB * (double)wF * (mB - mF) * (mB - mF);
        if (var > max_var)
        {
            max_var = var;
            threshold = (uint8_t)i;
        }
    }

    uint32_t foreground = 0;
    for (uint16_t i = 0; i < threshold; ++i)
    {
        foreground += hist[i];
    }

    // max_var / (total^2 * 255^2) 归一化到约 0~250，便于质量门限判断。
    double denom = (double)total * (double)total * 255.0 * 255.0;
    double normalized = (denom > 0.0) ? (max_var * 1000.0 / denom) : 0.0;
    if (normalized > 65535.0)
    {
        normalized = 65535.0;
    }

    stats.threshold = threshold;
    stats.foreground_x10pct = (uint16_t)((foreground * 1000u + total / 2u) / total);
    stats.separation_x1000 = (uint16_t)(normalized + 0.5);
    return stats;
}

static void reset_tracking_state(void)
{
    g_vision_state.track_valid = false;
    g_vision_state.last_result = {};
}

static uint8_t select_stable_threshold(const VisionParams *params,
                                       const uint8_t *gray, uint16_t width,
                                       uint16_t y1, uint16_t y2,
                                       OtsuStats *out_stats)
{
    OtsuStats stats = {params->threshold, 0, 0};
    if (!params->use_otsu)
    {
        g_vision_state.threshold_valid = false;
        g_vision_state.invalid_otsu_frames = 0;
        if (out_stats != nullptr)
        {
            *out_stats = stats;
        }
        return params->threshold;
    }

    stats = compute_otsu_stats(gray, width, y1, y2);
    uint8_t min_thr = params->otsu_min_threshold;
    uint8_t max_thr = params->otsu_max_threshold;
    if (min_thr >= max_thr)
    {
        min_thr = 60;
        max_thr = 150;
    }
    uint16_t min_fg = params->foreground_min_x10pct;
    uint16_t max_fg = params->foreground_max_x10pct;
    if (min_fg > max_fg || max_fg > 1000)
    {
        min_fg = 5;
        max_fg = 300;
    }

    // separation_x1000=5 对应明显的双峰分布；均匀阴影或单色画面会被拒绝。
    bool valid = stats.threshold >= min_thr && stats.threshold <= max_thr &&
                 stats.foreground_x10pct >= min_fg && stats.foreground_x10pct <= max_fg &&
                 stats.separation_x1000 >= 5;
    if (valid)
    {
        uint8_t candidate = stats.threshold;
        if (g_vision_state.threshold_valid)
        {
            int diff = (int)candidate - (int)g_vision_state.stable_threshold;
            uint8_t max_step = params->otsu_max_step == 0 ? 6 : params->otsu_max_step;
            if (diff > (int)max_step) candidate = g_vision_state.stable_threshold + max_step;
            if (diff < -(int)max_step) candidate = g_vision_state.stable_threshold - max_step;

            uint8_t alpha = params->otsu_alpha > 100 ? 25 : params->otsu_alpha;
            int blended = ((int)candidate * alpha +
                           (int)g_vision_state.stable_threshold * (100 - alpha) + 50) / 100;
            g_vision_state.stable_threshold = (uint8_t)blended;
        }
        else
        {
            g_vision_state.stable_threshold = candidate;
            g_vision_state.threshold_valid = true;
        }
        g_vision_state.invalid_otsu_frames = 0;
    }
    else if (g_vision_state.invalid_otsu_frames < 255)
    {
        g_vision_state.invalid_otsu_frames++;
    }

    if (out_stats != nullptr)
    {
        *out_stats = stats;
    }
    if (g_vision_state.threshold_valid &&
        g_vision_state.invalid_otsu_frames <= params->max_hold_frames)
    {
        return g_vision_state.stable_threshold;
    }
    return params->threshold;
}

/**
 * @brief 对近端到远端排列的中线点做 5 点中值平滑。
 * 二次全局拟合无法表示 S 弯，且容易被远端误检拉偏；中值平滑保留真实局部轨迹。
 */
static void smooth_centerline_5(const int16_t *xs, uint16_t n, int16_t *out_xs)
{
    for (uint16_t i = 0; i < n; ++i)
    {
        int16_t values[5];
        uint8_t count = 0;
        int start = (int)i - 2;
        int end = (int)i + 2;
        for (int j = start; j <= end; ++j)
        {
            if (j >= 0 && j < (int)n)
            {
                values[count++] = xs[j];
            }
        }
        for (uint8_t a = 1; a < count; ++a)
        {
            int16_t v = values[a];
            int b = (int)a - 1;
            while (b >= 0 && values[b] > v)
            {
                values[b + 1] = values[b];
                --b;
            }
            values[b + 1] = v;
        }
        out_xs[i] = values[count / 2];
    }
}

/**
 * @brief 从局部中心线插值出前瞻点，并用近端到前瞻点的方向计算航向角。
 */
static bool estimate_local_lookahead(const int16_t *xs, const int16_t *ys,
                                     uint16_t n, uint16_t width,
                                     uint16_t lookahead_y,
                                     int16_t *out_target_x, float *out_angle_deg)
{
    *out_target_x = -1;
    *out_angle_deg = 0.0f;
    if (n < 2)
    {
        return false;
    }

    int16_t target_x = -1;
    bool has_target = false;
    uint16_t best_dist = 0xFFFF;
    for (uint16_t i = 0; i + 1 < n; ++i)
    {
        int16_t y0 = ys[i];
        int16_t y1 = ys[i + 1];
        if ((y0 >= (int16_t)lookahead_y && y1 <= (int16_t)lookahead_y) ||
            (y0 <= (int16_t)lookahead_y && y1 >= (int16_t)lookahead_y))
        {
            int16_t dy = y1 - y0;
            if (dy != 0)
            {
                int32_t num = (int32_t)(xs[i + 1] - xs[i]) * ((int16_t)lookahead_y - y0);
                target_x = (int16_t)(xs[i] + num / dy);
                has_target = true;
                break;
            }
        }
    }

    // 前瞻行落在少量断行处时，使用最近中线点；距离过大则判定为无效。
    if (!has_target)
    {
        for (uint16_t i = 0; i < n; ++i)
        {
            uint16_t dist = (uint16_t)abs((int)ys[i] - (int)lookahead_y);
            if (dist < best_dist)
            {
                best_dist = dist;
                target_x = xs[i];
                has_target = true;
            }
        }
        if (best_dist > 12)
        {
            return false;
        }
    }

    if (!has_target) return false;
    if (target_x < 0) target_x = 0;
    if (target_x >= (int16_t)width) target_x = (int16_t)width - 1;
    *out_target_x = target_x;

    // xs[0]/ys[0] 为最靠近小车的有效中线点。
    float dx = (float)(target_x - xs[0]);
    float dy = (float)(ys[0] - (int16_t)lookahead_y);
    if (dy < 1.0f) dy = 1.0f;
    *out_angle_deg = atan2f(dx, dy) * 180.0f / (float)M_PI;
    return true;
}

// Dynamic lookahead for the very short installed view.  The legacy helper
// required a point within 12 pixels of a fixed row, which made a still-visible
// 65 cm arc invalid as soon as its far end left the frame.
static bool estimate_dynamic_lookahead(const int16_t *xs, const int16_t *ys,
                                       uint16_t n, uint16_t width,
                                       uint16_t preferred_y,
                                       int16_t *out_x, int16_t *out_y,
                                       float *out_angle_deg)
{
    *out_x = -1;
    *out_y = -1;
    *out_angle_deg = 0.0F;
    if (n < 6 || ys[0] - ys[n - 1] < 16) return false;

    int16_t target_x = -1;
    int16_t target_y = (int16_t)preferred_y;
    for (uint16_t i = 0; i + 1 < n; ++i)
    {
        const int16_t y0 = ys[i];
        const int16_t y1 = ys[i + 1];
        if (y0 >= (int16_t)preferred_y && y1 <= (int16_t)preferred_y)
        {
            const int16_t dy = y1 - y0;
            if (dy != 0)
            {
                const int32_t dx = (int32_t)(xs[i + 1] - xs[i]);
                target_x = (int16_t)(xs[i] + dx * ((int16_t)preferred_y - y0) / dy);
                break;
            }
        }
    }

    if (target_x < 0)
    {
        // Average the five farthest points.  They are fresh observations; no
        // historical result is substituted here.
        const uint16_t count = n < 5 ? n : 5;
        int32_t sum_x = 0;
        int32_t sum_y = 0;
        for (uint16_t i = n - count; i < n; ++i)
        {
            sum_x += xs[i];
            sum_y += ys[i];
        }
        target_x = (int16_t)(sum_x / count);
        target_y = (int16_t)(sum_y / count);
    }

    if (target_x < 0) target_x = 0;
    if (target_x >= (int16_t)width) target_x = (int16_t)width - 1;

    const uint16_t near_count = n < 5 ? n : 5;
    int32_t near_x_sum = 0;
    int32_t near_y_sum = 0;
    for (uint16_t i = 0; i < near_count; ++i)
    {
        near_x_sum += xs[i];
        near_y_sum += ys[i];
    }
    const float near_x = (float)near_x_sum / (float)near_count;
    const float near_y = (float)near_y_sum / (float)near_count;
    float vertical_span = near_y - (float)target_y;
    if (vertical_span < 1.0F) vertical_span = 1.0F;

    *out_x = target_x;
    *out_y = target_y;
    *out_angle_deg = atan2f((float)target_x - near_x, vertical_span) *
                     180.0F / (float)M_PI;
    return true;
}

static void draw_centerline_segment(uint8_t *out_buf, uint16_t width, uint16_t height,
                                    int16_t x0, int16_t y0, int16_t x1, int16_t y1)
{
    int dx = abs((int)x1 - (int)x0);
    int sx = x0 < x1 ? 1 : -1;
    int dy = -abs((int)y1 - (int)y0);
    int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    while (true)
    {
        if (x0 >= 0 && x0 < (int16_t)width && y0 >= 0 && y0 < (int16_t)height)
        {
            set_pixel(out_buf, (uint16_t)x0, (uint16_t)y0, width, COLOR_YELLOW);
        }
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

/**
 * @brief 在 out_buf 上绘制 Sobel 边缘图（白边黑底）
 */
static void draw_sobel_edges(const uint8_t *gray, uint8_t *out_buf,
                             uint16_t width, uint16_t height,
                             uint16_t y1, uint16_t y2, uint8_t edge_threshold)
{
    if (gray == nullptr || out_buf == nullptr)
    {
        return;
    }

    for (uint16_t y = y1; y < y2 && y < height; ++y)
    {
        if (y == 0 || y + 1 >= height)
        {
            continue;
        }
        const uint8_t *prev = gray + (size_t)(y - 1) * width;
        const uint8_t *cur  = gray + (size_t)y * width;
        const uint8_t *next = gray + (size_t)(y + 1) * width;

        for (uint16_t x = 1; x + 1 < width; ++x)
        {
            int gx = -prev[x - 1] + prev[x + 1]
                     - 2 * cur[x - 1] + 2 * cur[x + 1]
                     - next[x - 1] + next[x + 1];
            int gy = -prev[x - 1] - 2 * prev[x] - prev[x + 1]
                     + next[x - 1] + 2 * next[x] + next[x + 1];
            int mag = abs(gx) + abs(gy);
            if (mag > edge_threshold)
            {
                set_pixel(out_buf, x, y, width, COLOR_WHITE);
            }
        }
    }
}

void vision_process(const camera_fb_t *fb, uint8_t *out_buf,
                    const VisionParams *params, VisionResult *result)
{
    if (fb == nullptr || fb->buf == nullptr || out_buf == nullptr || params == nullptr)
    {
        return;
    }

    const uint16_t width  = (uint16_t)fb->width;
    const uint16_t height = (uint16_t)fb->height;

    // 当前实现的行中线缓存针对 QQVGA/QVGA；拒绝未知尺寸以避免数组越界。
    if (width == 0 || height == 0 || width > VISION_MAX_WIDTH || height > VISION_MAX_HEIGHT)
    {
        return;
    }

    // 默认 ROI
    uint16_t y1 = params->roi_y1;
    uint16_t y2 = params->roi_y2;
    if (y2 <= y1 || y2 > height)
    {
        y2 = height;
    }
    if (y1 >= height)
    {
        y1 = 0;
    }

    // 分辨率或 ROI 大幅切换后，旧轨迹不能参与新画面的连续性判断。
    if (g_vision_state.width != width || g_vision_state.height != height ||
        g_vision_state.roi_y1 != y1 || g_vision_state.roi_y2 != y2)
    {
        reset_tracking_state();
        g_vision_state.threshold_valid = false;
        g_vision_state.invalid_otsu_frames = 0;
        g_vision_state.width = width;
        g_vision_state.height = height;
        g_vision_state.roi_y1 = y1;
        g_vision_state.roi_y2 = y2;
    }

    // 结果清零
    VisionResult local_result;
    if (result == nullptr)
    {
        result = &local_result;
    }
    memset(result, 0, sizeof(VisionResult));
    result->center_x = -1;
    result->target_x = -1;
    result->target_y = -1;
    result->center_y = (y1 + y2) / 2;

    // ---------- 1) 初始化输出缓冲 ----------
    if (params->mode == VISION_MODE_RAW)
    {
        memcpy(out_buf, fb->buf, (size_t)width * height * 2);
        return;
    }
    else if (params->mode == VISION_MODE_BINARY || params->mode == VISION_MODE_EDGE)
    {
        // 二值化/边缘图先全部置黑，后面只画白像素
        memset(out_buf, 0, (size_t)width * height * 2);
    }
    else
    {
        // PROCESSED：在原图上叠加
        memcpy(out_buf, fb->buf, (size_t)width * height * 2);
    }

    // ---------- 2) 灰度化 + CLAHE 对比度增强 ----------
    uint8_t *gray = get_gray_buf(width, height);
    uint8_t *aux  = get_gray_buf2(width, height);
    if (gray == nullptr || aux == nullptr)
    {
        return;
    }

    const uint8_t *src = (const uint8_t *)fb->buf;
    for (uint16_t y = 0; y < height; ++y)
    {
        uint8_t *dst = gray + (size_t)y * width;
        for (uint16_t x = 0; x < width; ++x)
        {
            dst[x] = rgb565_to_gray(&src[((size_t)y * width + x) * 2]);
        }
    }

    // 原始灰度图：直接输出未做 CLAHE 的灰度（大端 RGB565）
    if (params->mode == VISION_MODE_GRAY_RAW)
    {
        for (uint16_t y = 0; y < height; ++y)
        {
            size_t row = (size_t)y * width;
            for (uint16_t x = 0; x < width; ++x)
            {
                uint8_t v = gray[row + x];
                uint16_t rgb = ((uint16_t)(v & 0xF8) << 8)
                             | ((uint16_t)(v & 0xFC) << 3)
                             | (v >> 3);
                size_t idx = (row + x) * 2;
                out_buf[idx]     = (uint8_t)(rgb >> 8);
                out_buf[idx + 1] = (uint8_t)(rgb & 0xFF);
            }
        }
        return;
    }

    // 可选：CLAHE 自适应对比度增强（contrast100 > 100 时才生效）
    if (params->contrast100 > 100)
    {
        uint16_t tiles_x = (width  + CLAHE_TILE_W - 1) / CLAHE_TILE_W;
        uint16_t tiles_y = (height + CLAHE_TILE_H - 1) / CLAHE_TILE_H;
        uint8_t *lut = get_clahe_lut(tiles_x, tiles_y);
        if (lut != nullptr)
        {
            build_clahe_lut(gray, width, height, params->contrast100, lut);
            apply_clahe_lut(gray, lut, width, height);
        }
    }

    // 灰度增强图：输出 CLAHE 增强后的灰度（大端 RGB565）
    if (params->mode == VISION_MODE_GRAY)
    {
        for (uint16_t y = 0; y < height; ++y)
        {
            size_t row = (size_t)y * width;
            for (uint16_t x = 0; x < width; ++x)
            {
                uint8_t v = gray[row + x];
                uint16_t rgb = ((uint16_t)(v & 0xF8) << 8)
                             | ((uint16_t)(v & 0xFC) << 3)
                             | (v >> 3);
                size_t idx = (row + x) * 2;
                out_buf[idx]     = (uint8_t)(rgb >> 8);
                out_buf[idx + 1] = (uint8_t)(rgb & 0xFF);
            }
        }
        return;
    }

    // ---------- 3) 可选 3x3 高斯平滑 ----------
    uint8_t *cur = gray;
    uint8_t *tmp = aux;
    if (params->smooth_filter)
    {
        smooth_filter_3x3(cur, tmp, width, height);
        uint8_t *swap = cur; cur = tmp; tmp = swap;
    }

    // ---------- 4) 计算有效阈值 ----------
    OtsuStats otsu_stats;
    uint8_t effective_thr = select_stable_threshold(params, cur, width, y1, y2, &otsu_stats);
    result->threshold_used = effective_thr;

    // ---------- 5) 边缘图模式：直接 Sobel，不跑后续扫线 ----------
    if (params->mode == VISION_MODE_EDGE)
    {
        draw_sobel_edges(cur, out_buf, width, height, y1, y2, params->edge_threshold);

        // ROI 边框
        for (uint16_t x = 0; x < width; ++x)
        {
            set_pixel(out_buf, x, y1, width, COLOR_WHITE);
            if (y2 < height)
            {
                set_pixel(out_buf, x, y2 - 1, width, COLOR_WHITE);
            }
        }

        result->found = false;
        result->center_x = -1;
        result->valid_rows = 0;
        return;
    }

    // ---------- 6) 生成黑色颜色掩膜 ----------
    uint8_t *mask = tmp;
    for (uint16_t y = 0; y < height; ++y)
    {
        bool in_roi = (y >= y1 && y < y2);
        uint8_t *mrow = mask + (size_t)y * width;
        const uint8_t *crow = cur + (size_t)y * width;
        for (uint16_t x = 0; x < width; ++x)
        {
            const uint8_t *source_pixel = &src[((size_t)y * width + x) * 2U];
            // Inverted mode is retained for compatibility with white-line
            // experiments. Normal black-line operation uses the colour mask.
            bool line = in_roi && (params->invert
                ? is_line_pixel(crow[x], effective_thr, true)
                : is_black_color_pixel(source_pixel, crow[x], effective_thr));
            mrow[x] = line ? 255 : 0;
        }
    }

    // ---------- 7) 可选 3x3 形态学清理 ----------
    if (params->morph_clean)
    {
        morph_clean_3x3(mask, cur, width, height, y1, y2);
        mask = cur; // 清理后的掩膜放在 cur 缓冲区
    }

    // ---------- 8) 完整掩膜绘制 + 由近到远的连续扫线 ----------
    for (uint16_t y = y1; y < y2; ++y)
    {
        const uint8_t *mrow = mask + (size_t)y * width;
        for (uint16_t x = 0; x < width; ++x)
        {
            if (mrow[x] == 0) continue;
            if (params->mode == VISION_MODE_PROCESSED) set_pixel(out_buf, x, y, width, COLOR_GREEN);
            if (params->mode == VISION_MODE_BINARY) set_pixel(out_buf, x, y, width, COLOR_WHITE);
        }
    }

    int16_t centers_x[VISION_MAX_HEIGHT];
    int16_t centers_y[VISION_MAX_HEIGHT];
    uint16_t n_centers = 0;
    int32_t sum_x = 0;
    uint16_t valid_rows = 0;
    int16_t near_left = -1, near_right = -1;
    // Use the previous near segment, not the whole-line average, as the seed.
    // On a bend the average is displaced toward the far side of the arc.
    int16_t predicted_x = (int16_t)(width / 2);
    if (g_vision_state.track_valid)
    {
        const VisionResult &last = g_vision_state.last_result;
        if (last.line_left >= 0 && last.line_right >= last.line_left)
            predicted_x = (last.line_left + last.line_right) / 2;
        else if (last.center_x >= 0)
            predicted_x = last.center_x;
    }
    int16_t previous_x = predicted_x;
    uint8_t gaps = 0;
    uint8_t max_gap = params->max_row_gap;
    uint16_t min_width = params->min_line_width == 0 ? 1 : params->min_line_width;
    uint16_t max_width = params->max_line_width;
    if (max_width < min_width || max_width > width) max_width = width;

    // 绿色掩膜上标出近端搜索带，红点为实际连续跟踪到的黑线中心。
    if (params->mode == VISION_MODE_PROCESSED)
    {
        int16_t band = g_vision_state.track_valid ? (int16_t)(width / 6) : (int16_t)(width / 2 - 1);
        int16_t lx = predicted_x - band, rx = predicted_x + band;
        for (uint16_t y = y1; y < y2; y += 4)
        {
            if (lx >= 0) set_pixel(out_buf, (uint16_t)lx, y, width, COLOR_CYAN);
            if (rx < (int16_t)width) set_pixel(out_buf, (uint16_t)rx, y, width, COLOR_CYAN);
        }
    }

    for (int16_t yi = (int16_t)y2 - 1; yi >= (int16_t)y1; --yi)
    {
        const uint8_t *mrow = mask + (size_t)yi * width;
        int16_t best_left = -1, best_right = -1;
        int best_score = 0x7FFFFFFF;
        int16_t seg_left = -1;
        int16_t allowed_distance;
        if (valid_rows == 0)
        {
            // Friction can shift the vehicle substantially between frames.
            // Keep continuity preference but widen near-field reacquisition.
            allowed_distance = g_vision_state.track_valid
                ? (int16_t)(width / 4)
                : (int16_t)(width / 2);
        }
        else
        {
            // Adjacent rows of a real track move gradually, including on the
            // 65 cm arc. A much wider jump is more likely a printed character.
            allowed_distance = (int16_t)(width / 10 + gaps * 3);
        }

        for (uint16_t x = 0; x <= width; ++x)
        {
            bool on = x < width && mrow[x] != 0;
            if (on && seg_left < 0)
            {
                seg_left = (int16_t)x;
            }
            if (!on && seg_left >= 0)
            {
                int16_t seg_right = (int16_t)x - 1;
                uint16_t seg_width = (uint16_t)(seg_right - seg_left + 1);
                int16_t cx = (seg_left + seg_right) / 2;
                int distance = abs((int)cx - (int)predicted_x);
                if (seg_width >= min_width && seg_width <= max_width && distance <= allowed_distance)
                {
                    // 距离优先；较窄线段略优先，避免阴影形成的大片黑区。
                    int score = distance * 16 + (int)seg_width;
                    if (score < best_score)
                    {
                        best_score = score;
                        best_left = seg_left;
                        best_right = seg_right;
                    }
                }
                seg_left = -1;
            }
        }

        if (best_left < 0)
        {
            if (++gaps > max_gap) break;
            continue;
        }

        int16_t cx = (best_left + best_right) / 2;
        if (valid_rows == 0)
        {
            near_left = best_left;
            near_right = best_right;
        }
        else
        {
            // 用最近两行的横向变化作短距离预测，适应 S 弯但抑制跳线。
            predicted_x = cx + (cx - previous_x);
            if (predicted_x < 0) predicted_x = 0;
            if (predicted_x >= (int16_t)width) predicted_x = (int16_t)width - 1;
        }
        previous_x = cx;
        if (valid_rows == 0) predicted_x = cx;
        gaps = 0;
        sum_x += cx;
        centers_x[n_centers] = cx;
        centers_y[n_centers] = yi;
        n_centers++;
        valid_rows++;
        if (params->mode == VISION_MODE_PROCESSED) set_pixel(out_buf, (uint16_t)cx, (uint16_t)yi, width, COLOR_RED);
    }

    // ---------- 9) 局部中心线、时序平滑和短时保持 ----------
    int16_t smooth_x[VISION_MAX_HEIGHT];
    if (n_centers > 0)
    {
        smooth_centerline_5(centers_x, n_centers, smooth_x);
    }
    uint16_t required_rows = (uint16_t)((y2 - y1) / 6);
    if (required_rows < 20) required_rows = 20;
    if (required_rows > 40) required_rows = 40;
    const uint16_t vertical_span = n_centers >= 2
        ? (uint16_t)abs((int)centers_y[0] - (int)centers_y[n_centers - 1])
        : 0U;
    uint16_t required_span = (uint16_t)((y2 - y1) / 6);
    if (required_span < 32U) required_span = 32U;
    if (required_span > 48U) required_span = 48U;
    if (valid_rows >= required_rows && vertical_span >= required_span)
    {
        result->found = true;
        result->center_x = (int16_t)(sum_x / valid_rows);
        result->line_left = near_left;
        result->line_right = near_right;
        result->valid_rows = valid_rows;
        uint16_t lookahead_y = params->lookahead_y;
        if (lookahead_y < y1 || lookahead_y >= y2) lookahead_y = y1 + (y2 - y1) / 4;
        const bool target_valid = estimate_dynamic_lookahead(
            smooth_x, centers_y, n_centers, width, lookahead_y,
            &result->target_x, &result->target_y, &result->angle_deg);
        if (!target_valid)
        {
            result->found = false;
            result->target_x = -1;
            result->target_y = -1;
        }

        if (result->found && g_vision_state.track_valid &&
            params->smooth_alpha > 0 && params->smooth_alpha < 100)
        {
            float alpha = params->smooth_alpha / 100.0f;
            float beta = 1.0f - alpha;
            result->center_x = (int16_t)(alpha * result->center_x + beta * g_vision_state.last_result.center_x);
            if (result->target_x >= 0 && g_vision_state.last_result.target_x >= 0 &&
                abs((int)result->target_y - (int)g_vision_state.last_result.target_y) <= 8)
                result->target_x = (int16_t)(alpha * result->target_x + beta * g_vision_state.last_result.target_x);
            result->angle_deg = alpha * result->angle_deg + beta * g_vision_state.last_result.angle_deg;
        }
        if (result->found)
        {
            result->missed_frames = 0;
            g_vision_state.last_result = *result;
            g_vision_state.track_valid = true;
        }
    }
    else if (g_vision_state.track_valid &&
             g_vision_state.last_result.missed_frames < params->max_hold_frames)
    {
        *result = g_vision_state.last_result;
        result->threshold_used = effective_thr;
        result->is_held = true;
        result->missed_frames++;
        g_vision_state.last_result = *result;
    }
    else
    {
        reset_tracking_state();
        result->center_x = -1;
        result->target_x = -1;
        result->target_y = -1;
        result->valid_rows = valid_rows;
        result->threshold_used = effective_thr;
        result->missed_frames = params->max_hold_frames < 255 ? params->max_hold_frames + 1 : 255;
    }

    // ---------- 8) 叠加可视化元素 ----------
    if (params->mode == VISION_MODE_PROCESSED)
    {
        // ROI 上下边界
        for (uint16_t x = 0; x < width; ++x)
        {
            set_pixel(out_buf, x, y1, width, COLOR_WHITE);
            if (y2 < height)
            {
                set_pixel(out_buf, x, y2 - 1, width, COLOR_WHITE);
            }
        }

        if (result->found)
        {
            // 蓝色竖直平均中线
            uint16_t cx = (uint16_t)result->center_x;
            for (uint16_t yy = y1; yy < y2; ++yy)
            {
                set_pixel(out_buf, cx, yy, width, COLOR_BLUE);
            }

            // 黄色真实局部中心线：只连接连续扫描到的点，不强行以二次函数外推 S 弯。
            if (n_centers >= 2)
            {
                for (uint16_t i = 0; i + 1 < n_centers; ++i)
                {
                    if (abs((int)centers_y[i] - (int)centers_y[i + 1]) <= (int)params->max_row_gap + 1)
                    {
                        draw_centerline_segment(out_buf, width, height,
                                                smooth_x[i], centers_y[i],
                                                smooth_x[i + 1], centers_y[i + 1]);
                    }
                }
            }

            // 前瞻点十字
            if (result->target_x >= 0)
            {
                uint16_t ty = result->target_y >= 0 ? (uint16_t)result->target_y
                                                    : params->lookahead_y;
                for (int16_t d = -3; d <= 3; d++)
                {
                    int16_t px = result->target_x + d;
                    int16_t py = (int16_t)ty + d;
                    if (px >= 0 && px < (int16_t)width && py >= 0 && py < (int16_t)height)
                    {
                        set_pixel(out_buf, (uint16_t)px, (uint16_t)py, width, COLOR_YELLOW);
                    }
                }
            }
        }
    }

    // ---------- 9) 串口打印 ----------
    static unsigned long last_print = 0;
    unsigned long now = millis();
    if (now - last_print >= 200)
    {
        last_print = now;
        Serial.printf("[Vision] mode=%u otsu_raw=%u thr=%u fg_x10pct=%u sep=%u held=%d miss=%u contrast=%u smooth=%d morph=%d alpha=%u roi=[%u,%u) w=[%u,%u] cx=%d target=(%d,%d) angle=%.2f valid=%u\n",
                      params->mode, otsu_stats.threshold, effective_thr, otsu_stats.foreground_x10pct,
                      otsu_stats.separation_x1000, result->is_held ? 1 : 0, result->missed_frames,
                      params->contrast100,
                      params->smooth_filter ? 1 : 0,
                      params->morph_clean ? 1 : 0,
                      params->smooth_alpha,
                      y1, y2,
                      params->min_line_width, params->max_line_width,
                      result->center_x, result->target_x, result->target_y, result->angle_deg,
                      valid_rows);
    }
}

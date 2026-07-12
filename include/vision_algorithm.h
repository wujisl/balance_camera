/**
 * @file vision_algorithm.h
 * @brief ESP32-S3 端赛道线检测算法接口
 *
 * 设计目标：
 *   - 所有图像处理在 ESP32 上用 C++ 完成。
 *   - 调试阶段可输出可视化结果（二值化掩膜 + 中线），通过 UDP 发给上位机显示。
 *   - 比赛阶段直接调用 process() 得到的中线/偏差结果，无需再传图。
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <esp_camera.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 流模式：回传原图 */
#define VISION_MODE_RAW       0
/** 流模式：回传带 overlays 的 C++ 处理可视化图 */
#define VISION_MODE_PROCESSED 1
/** 流模式：回传纯二值化阈值图（白线黑底） */
#define VISION_MODE_BINARY    2
/** 流模式：回传 Sobel 边缘图（白边黑底） */
#define VISION_MODE_EDGE      3
/** 流模式：回传对比度增强后的灰度图 */
#define VISION_MODE_GRAY      4
/** 流模式：回传未经增强的原始灰度图 */
#define VISION_MODE_GRAY_RAW  5

/**
 * @brief 算法运行参数
 *
 * 这些参数可以通过 UDP 命令从上位机动态修改，命令格式见 http_image_server.h。
 */
typedef struct {
    uint8_t  mode;           // 0=原图, 1=C++ 处理可视化图, 2=纯二值化图, 3=边缘图, 4=灰度增强图, 5=原始灰度图
    uint8_t  threshold;      // 灰度阈值（黑线白底：80~120）
    uint16_t roi_y1;         // ROI 上边界（含）
    uint16_t roi_y2;         // ROI 下边界（不含）
    uint16_t min_line_width; // 每行黑线最小宽度（像素），小于此值视为噪声
    uint16_t max_line_width; // 每行黑线最大宽度（像素），大于此值视为异常
    bool     invert;         // 是否反转掩膜（白线黑底时设为 true）
    uint8_t  contrast100;    // 对比度增强强度 x100，默认 100（100=原始灰度，越大对比度越强）
    bool     use_otsu;       // 是否使用 Otsu 自动计算阈值
    uint8_t  otsu_min_threshold; // Otsu 合法阈值下限，越界时沿用稳定阈值/固定阈值
    uint8_t  otsu_max_threshold; // Otsu 合法阈值上限
    uint8_t  otsu_max_step;      // 稳定 Otsu 每帧最大变化量
    uint8_t  otsu_alpha;         // 稳定 Otsu 平滑系数 x100，25=当前帧占 25%
    uint16_t foreground_min_x10pct; // Otsu 二值前景最小占比，单位 0.1%（5=0.5%）
    uint16_t foreground_max_x10pct; // Otsu 二值前景最大占比，单位 0.1%（300=30%）
    uint8_t  edge_threshold; // Sobel 边缘图阈值（0~255），默认 80
    uint16_t lookahead_y;    // 前瞻行 y，用于局部中心线估计的目标点
    bool     smooth_filter;  // 是否在阈值前对灰度图做 3x3 高斯平滑
    bool     morph_clean;    // 是否对二值掩膜做 3x3 形态学清理（去孤点/填小洞）
    uint8_t  smooth_alpha;   // 输出结果时序平滑系数 x100，默认 100（1=最平滑，100=不平滑）
    uint8_t  max_row_gap;    // 连续扫描允许跳过的最大行数
    uint8_t  max_hold_frames; // 未检测到线时最多保持最近有效结果的帧数
} VisionParams;

/**
 * @brief 算法输出结果
 */
typedef struct {
    int16_t  center_x;       // 当前帧 ROI 内黑线中线的平均 x 坐标（-1 表示未找到）
    int16_t  center_y;       // ROI 中心行 y 坐标
    int16_t  line_left;      // 最后一行黑线左边界
    int16_t  line_right;     // 最后一行黑线右边界
    uint16_t valid_rows;     // 成功找到黑线的行数
    bool     found;          // 是否至少找到一行
    int16_t  target_x;       // 局部中心线在 lookahead_y 处的前瞻点 x（-1 表示无效）
    float    angle_deg;      // 近端中心线指向前瞻点的局部航向角（度）
    uint8_t  threshold_used; // 本帧实际二值化阈值（稳定 Otsu 或固定阈值）
    bool     is_held;        // true 表示本帧保持最近一次有效结果
    uint8_t  missed_frames;  // 自最近有效检测以来的连续失效帧数
} VisionResult;

/**
 * @brief 获取默认参数（针对黑线白底）
 */
VisionParams vision_get_default_params(void);

/**
 * @brief 处理一帧 RGB565 图像
 *
 * @param fb        输入帧（RGB565），来自 esp_camera_fb_get()
 * @param out_buf   输出 RGB565 缓冲区，大小需 >= fb->width * fb->height * 2
 * @param params    运行参数
 * @param result    算法结果输出，可为 NULL
 *
 * @note
 *   - 当 params->mode == VISION_MODE_RAW 时，out_buf 被填充为原图拷贝。
 *   - 当 params->mode == VISION_MODE_PROCESSED 时，out_buf 被填充为带二值化掩膜和中线 overlays 的可视化图。
 *   - 当 params->mode == VISION_MODE_BINARY 时，out_buf 被填充为纯二值化图（白线黑底）。
 *   - 当 params->mode == VISION_MODE_EDGE 时，out_buf 被填充为 Sobel 边缘图（白边黑底）。
 *   - 当 params->mode == VISION_MODE_GRAY 时，out_buf 被填充为 CLAHE 对比度增强后的灰度图（RGB565）。
 *   - 当 params->mode == VISION_MODE_GRAY_RAW 时，out_buf 被填充为 原始灰度图（RGB565，不做 CLAHE）。
 */
void vision_process(const camera_fb_t *fb, uint8_t *out_buf,
                    const VisionParams *params, VisionResult *result);

/**
 * @brief 安全拷贝参数（可用于 ISR/任务间传递）
 */
void vision_params_copy(VisionParams *dst, const VisionParams *src);

#ifdef __cplusplus
}
#endif

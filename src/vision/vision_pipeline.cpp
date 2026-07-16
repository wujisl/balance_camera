#include "vision/vision_pipeline.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <esp_heap_caps.h>

#include "config/vision_calibration.h"

namespace {
constexpr uint8_t kMaximumCandidates = 8U;
constexpr uint16_t kMaximumWidth = 320U;
constexpr uint16_t kMaximumHeight = 240U;
constexpr uint16_t kColorRed = 0xF800U;
constexpr uint16_t kColorGreen = 0x07E0U;
constexpr uint16_t kColorYellow = 0xFFE0U;
constexpr uint16_t kColorCyan = 0x07FFU;
constexpr uint16_t kColorWhite = 0xFFFFU;
// A lateral offset from the calibrated zero line is not evidence of a bend.
// Only a sustained change of slope across the near/middle/far zones may enable
// the large curve feed-forward.
constexpr float kStrongBendPx = 4.0F;
constexpr float kFarSlopeTurnPx = 5.0F;
constexpr float kFarSlopeLeadPx = 1.5F;

struct Candidate {
    int16_t left;
    int16_t right;
    int16_t center;
    int16_t predecessor_y;
    int8_t predecessor_index;
    uint8_t contrast;
    uint16_t length;
    int16_t start_y;
    int32_t score;
};

struct ControlState {
    uint8_t state = VISION_PATH_LOST;
    int8_t evidence_sign = 0;
    int8_t last_curve_sign = 0;
    uint32_t evidence_since_ms = 0;
    uint32_t straight_since_ms = 0;
    uint32_t reverse_since_ms = 0;
    uint32_t last_curve_seen_ms = 0;
    uint32_t loss_since_ms = 0;
    uint32_t last_update_ms = 0;
    float filtered_delta = 0.0F;
    float filtered_speed_mmps = 0.0F;
    float raw_history[3] = {};
    uint8_t raw_count = 0;
};

uint8_t *g_gray = nullptr;
uint8_t *g_mask = nullptr;
Candidate *g_candidates = nullptr;
uint8_t g_candidate_count[kMaximumHeight] = {};
size_t g_pixel_capacity = 0;
uint16_t g_width = 0;
uint16_t g_height = 0;
uint8_t g_stable_threshold = 100;
bool g_threshold_valid = false;
int16_t g_last_near_x = -1;
bool g_had_path = false;
ControlState g_control;

float clamp_float(float value, float low, float high)
{
    return value < low ? low : (value > high ? high : value);
}

int16_t clamp_i16(float value)
{
    if (value > 32767.0F) return 32767;
    if (value < -32768.0F) return -32768;
    return static_cast<int16_t>(lroundf(value));
}

void decode_rgb565(const uint8_t *pixel, uint8_t &r, uint8_t &g, uint8_t &b)
{
    const uint8_t high = pixel[0];
    const uint8_t low = pixel[1];
    const uint8_t r5 = high >> 3;
    const uint8_t g6 = static_cast<uint8_t>(((high & 7U) << 3) | (low >> 5));
    const uint8_t b5 = low & 31U;
    r = static_cast<uint8_t>((r5 << 3) | (r5 >> 2));
    g = static_cast<uint8_t>((g6 << 2) | (g6 >> 4));
    b = static_cast<uint8_t>((b5 << 3) | (b5 >> 2));
}

void set_pixel(uint8_t *image, uint16_t width, int16_t x, int16_t y, uint16_t color)
{
    if (x < 0 || y < 0 || x >= static_cast<int16_t>(width) ||
        y >= static_cast<int16_t>(g_height)) return;
    const size_t offset = (static_cast<size_t>(y) * width + x) * 2U;
    image[offset] = static_cast<uint8_t>(color >> 8);
    image[offset + 1U] = static_cast<uint8_t>(color & 0xFFU);
}

uint8_t compute_otsu(const uint8_t *gray, uint16_t width, uint16_t top, uint16_t bottom)
{
    uint32_t histogram[256] = {};
    const uint32_t total = static_cast<uint32_t>(bottom - top) * width;
    if (total == 0U) return 100U;
    uint64_t total_sum = 0U;
    for (uint16_t y = top; y < bottom; ++y) {
        const uint8_t *row = gray + static_cast<size_t>(y) * width;
        for (uint16_t x = 0; x < width; ++x) {
            histogram[row[x]]++;
            total_sum += row[x];
        }
    }
    uint32_t background_count = 0U;
    uint64_t background_sum = 0U;
    double best_variance = -1.0;
    uint8_t best = 100U;
    for (uint16_t threshold = 0; threshold < 255; ++threshold) {
        background_count += histogram[threshold];
        background_sum += static_cast<uint64_t>(threshold) * histogram[threshold];
        if (background_count == 0U) continue;
        const uint32_t foreground_count = total - background_count;
        if (foreground_count == 0U) break;
        const double background_mean = static_cast<double>(background_sum) / background_count;
        const double foreground_mean = static_cast<double>(total_sum - background_sum) / foreground_count;
        const double difference = background_mean - foreground_mean;
        const double variance = static_cast<double>(background_count) * foreground_count *
                                difference * difference;
        if (variance > best_variance) {
            best_variance = variance;
            best = static_cast<uint8_t>(threshold);
        }
    }
    return best;
}

uint8_t select_threshold(const CameraRuntimeConfig &config)
{
    if (!config.use_otsu) {
        g_threshold_valid = false;
        return config.fixed_threshold;
    }
    const uint8_t candidate = compute_otsu(g_gray, g_width, config.roi_top, config.roi_bottom);
    if (candidate < config.otsu_min || candidate > config.otsu_max) {
        return g_threshold_valid ? g_stable_threshold : config.fixed_threshold;
    }
    if (!g_threshold_valid) {
        g_stable_threshold = candidate;
        g_threshold_valid = true;
    } else {
        int difference = static_cast<int>(candidate) - g_stable_threshold;
        if (difference > 6) difference = 6;
        if (difference < -6) difference = -6;
        g_stable_threshold = static_cast<uint8_t>(g_stable_threshold + difference / 4);
    }
    return g_stable_threshold;
}

uint8_t segment_contrast(uint16_t y, int16_t left, int16_t right)
{
    const uint8_t *row = g_gray + static_cast<size_t>(y) * g_width;
    uint32_t line_sum = 0U;
    for (int16_t x = left; x <= right; ++x) line_sum += row[x];
    const uint16_t line_count = static_cast<uint16_t>(right - left + 1);
    uint32_t side_sum = 0U;
    uint16_t side_count = 0U;
    for (int16_t distance = 2; distance <= 7; ++distance) {
        const int16_t lx = left - distance;
        const int16_t rx = right + distance;
        if (lx >= 0) { side_sum += row[lx]; side_count++; }
        if (rx < static_cast<int16_t>(g_width)) { side_sum += row[rx]; side_count++; }
    }
    if (side_count < 4U || line_count == 0U) return 0U;
    const int line_mean = static_cast<int>(line_sum / line_count);
    const int side_mean = static_cast<int>(side_sum / side_count);
    const int contrast = side_mean - line_mean;
    return static_cast<uint8_t>(contrast < 0 ? 0 : (contrast > 255 ? 255 : contrast));
}

void insert_candidate(uint16_t y, const Candidate &candidate)
{
    Candidate *row = g_candidates + static_cast<size_t>(y) * kMaximumCandidates;
    uint8_t &count = g_candidate_count[y];
    if (count < kMaximumCandidates) {
        row[count++] = candidate;
        return;
    }
    uint8_t weakest = 0U;
    for (uint8_t index = 1U; index < count; ++index) {
        if (row[index].contrast < row[weakest].contrast) weakest = index;
    }
    if (candidate.contrast > row[weakest].contrast) row[weakest] = candidate;
}

void enumerate_candidates(const CameraRuntimeConfig &config)
{
    memset(g_candidate_count, 0, sizeof(g_candidate_count));
    for (uint16_t y = config.roi_top; y < config.roi_bottom; ++y) {
        int16_t run_left = -1;
        for (uint16_t x = 0; x <= g_width; ++x) {
            const bool black = x < g_width &&
                g_mask[static_cast<size_t>(y) * g_width + x] != 0U;
            if (black && run_left < 0) run_left = static_cast<int16_t>(x);
            if (!black && run_left >= 0) {
                const int16_t run_right = static_cast<int16_t>(x) - 1;
                const uint16_t run_width = static_cast<uint16_t>(run_right - run_left + 1);
                if (run_width >= config.min_line_width && run_width <= config.max_line_width) {
                    const uint8_t contrast = segment_contrast(y, run_left, run_right);
                    if (contrast >= config.local_contrast_min) {
                        Candidate c = {};
                        c.left = run_left;
                        c.right = run_right;
                        c.center = static_cast<int16_t>((run_left + run_right) / 2);
                        c.predecessor_y = -1;
                        c.predecessor_index = -1;
                        c.contrast = contrast;
                        c.length = 1U;
                        c.start_y = static_cast<int16_t>(y);
                        c.score = static_cast<int32_t>(run_width) - contrast * 4 - 100;
                        insert_candidate(y, c);
                    }
                }
                run_left = -1;
            }
        }
    }
}

void build_mask(const uint8_t *rgb565, const CameraRuntimeConfig &config, uint8_t threshold)
{
    for (uint16_t y = config.roi_top; y < config.roi_bottom; ++y) {
        for (uint16_t x = 0; x < g_width; ++x) {
            const size_t pixel_index = static_cast<size_t>(y) * g_width + x;
            uint8_t r, g, b;
            decode_rgb565(rgb565 + pixel_index * 2U, r, g, b);
            const uint8_t maximum = r > g ? (r > b ? r : b) : (g > b ? g : b);
            const uint8_t minimum = r < g ? (r < b ? r : b) : (g < b ? g : b);
            const bool red_dominant = static_cast<int>(r) > static_cast<int>(g) + 12 &&
                                      static_cast<int>(r) > static_cast<int>(b) + 12;
            const bool black = g_gray[pixel_index] < threshold &&
                               maximum <= config.black_max_channel &&
                               static_cast<uint8_t>(maximum - minimum) <= config.chroma_max &&
                               !red_dominant;
            g_mask[pixel_index] = black ? 255U : 0U;
        }
    }
}

int16_t median_i16(int16_t *values, uint16_t count)
{
    for (uint16_t i = 1; i < count; ++i) {
        const int16_t value = values[i];
        int index = static_cast<int>(i) - 1;
        while (index >= 0 && values[index] > value) {
            values[index + 1] = values[index];
            --index;
        }
        values[index + 1] = value;
    }
    return count == 0U ? -1 : values[count / 2U];
}

bool zone_center(const int16_t *path_x, const int16_t *path_y, uint16_t count,
                 int16_t y_min, int16_t y_max, int16_t &center_x, int16_t &center_y)
{
    int16_t xs[kMaximumHeight];
    int16_t ys[kMaximumHeight];
    uint16_t used = 0U;
    for (uint16_t i = 0; i < count; ++i) {
        if (path_y[i] >= y_min && path_y[i] < y_max) {
            xs[used] = path_x[i];
            ys[used] = path_y[i];
            used++;
        }
    }
    if (used < 3U) { center_x = -1; center_y = -1; return false; }
    center_x = median_i16(xs, used);
    center_y = median_i16(ys, used);
    return true;
}

bool undistort_x(float u, float v, float &result_u)
{
    const float fx = kVisionCalibration.camera_matrix[0];
    const float fy = kVisionCalibration.camera_matrix[4];
    const float cx = kVisionCalibration.camera_matrix[2];
    const float cy = kVisionCalibration.camera_matrix[5];
    if (fx <= 1.0F || fy <= 1.0F) return false;
    const float xd = (u - cx) / fx;
    const float yd = (v - cy) / fy;
    float x = xd, y = yd;
    const float k1 = kVisionCalibration.distortion[0];
    const float k2 = kVisionCalibration.distortion[1];
    const float p1 = kVisionCalibration.distortion[2];
    const float p2 = kVisionCalibration.distortion[3];
    const float k3 = kVisionCalibration.distortion[4];
    for (uint8_t iteration = 0; iteration < 5U; ++iteration) {
        const float r2 = x * x + y * y;
        const float radial = 1.0F + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;
        if (fabsf(radial) < 0.0001F) return false;
        const float dx = 2.0F * p1 * x * y + p2 * (r2 + 2.0F * x * x);
        const float dy = p1 * (r2 + 2.0F * y * y) + 2.0F * p2 * x * y;
        x = (xd - dx) / radial;
        y = (yd - dy) / radial;
    }
    result_u = x * fx + cx;
    return true;
}

int16_t calibrated_error(int16_t x, int16_t y)
{
    const float theta = kVisionCalibration.theta_zero_deg * PI / 180.0F;
    const float zero_x = kVisionCalibration.x_zero + tanf(theta) *
                         (static_cast<float>(y) - kVisionCalibration.lookahead_y);
    float corrected_x = static_cast<float>(x);
    float corrected_zero = zero_x;
    undistort_x(static_cast<float>(x), static_cast<float>(y), corrected_x);
    undistort_x(zero_x, static_cast<float>(y), corrected_zero);
    return clamp_i16(corrected_x - corrected_zero);
}

float median3(float a, float b, float c)
{
    if (a > b) { const float t = a; a = b; b = t; }
    if (b > c) { const float t = b; b = c; c = t; }
    if (a > b) { const float t = a; a = b; b = t; }
    return b;
}

void update_control(const CameraRuntimeConfig &config, const VisionChassisInput &chassis,
                    bool measurement_valid, bool curve_evidence,
                    float straight_control, float curve_control,
                    int16_t near_error, int16_t far_error, int16_t heading_cdeg,
                    uint32_t now_ms, VisionPipelineResult &result)
{
    if (!measurement_valid) {
        if (g_control.loss_since_ms == 0U) g_control.loss_since_ms = now_ms;
        // A short loss is reported as LOST and sends no command, but it must
        // not erase the last reliable curve direction.  That direction is the
        // temporal evidence needed to recognise the opposite half of an S bend
        // after the line is reacquired.
        g_control.evidence_sign = 0;
        g_control.evidence_since_ms = 0U;
        g_control.straight_since_ms = 0U;
        g_control.reverse_since_ms = 0U;
        if (now_ms - g_control.loss_since_ms > config.curve_memory_ms) {
            g_control.state = VISION_PATH_LOST;
            g_control.last_curve_sign = 0;
            g_control.last_curve_seen_ms = 0U;
            g_control.filtered_delta = 0.0F;
            g_control.raw_count = 0U;
        }
        g_control.last_update_ms = now_ms;
        result.path_state = VISION_PATH_LOST;
        result.raw_delta_mmps = 0;
        result.feedforward_delta_mmps = 0;
        result.final_delta_mmps = 0;
        return;
    }
    g_control.loss_since_ms = 0U;

    const bool in_deadband = abs(near_error) <= config.straight_deadband_px &&
                             abs(far_error) <= config.straight_deadband_px &&
                             abs(heading_cdeg) <= config.heading_deadband_cdeg;
    const int8_t sign = curve_control > 0.0F ? 1 : (curve_control < 0.0F ? -1 : 0);

    if (g_control.last_curve_sign != 0 &&
        now_ms - g_control.last_curve_seen_ms > config.curve_memory_ms) {
        g_control.last_curve_sign = 0;
        g_control.last_curve_seen_ms = 0U;
        g_control.reverse_since_ms = 0U;
    }
    if (g_control.state == VISION_PATH_LOST) g_control.state = VISION_PATH_STRAIGHT;

    // S bends are recognised temporally: a reliable curve direction is kept
    // across straight frames and short losses, then an opposite direction must
    // remain stable for s_reverse_confirm_ms.  No single frame is required to
    // contain both halves of the S shape.
    const bool opposite_curve = curve_evidence && sign != 0 &&
                                g_control.last_curve_sign != 0 &&
                                sign != g_control.last_curve_sign;
    bool reversal_confirmed = false;
    if (opposite_curve) {
        if (g_control.reverse_since_ms == 0U) g_control.reverse_since_ms = now_ms;
        if (now_ms - g_control.reverse_since_ms >= config.s_reverse_confirm_ms) {
            g_control.state = VISION_PATH_S_TRANSITION;
            g_control.last_curve_sign = sign;
            g_control.last_curve_seen_ms = now_ms;
            g_control.reverse_since_ms = 0U;
            g_control.evidence_sign = 0;
            g_control.evidence_since_ms = 0U;
            g_control.straight_since_ms = 0U;
            // Do not let the three-sample median keep the previous curve
            // direction after a confirmed S reversal.
            g_control.raw_count = 0U;
            reversal_confirmed = true;
        }
    } else {
        g_control.reverse_since_ms = 0U;
    }

    if (!reversal_confirmed && !opposite_curve &&
        g_control.state == VISION_PATH_STRAIGHT) {
        if (curve_evidence && sign != 0) {
            if (sign != g_control.evidence_sign) {
                g_control.evidence_sign = sign;
                g_control.evidence_since_ms = now_ms;
            } else if (now_ms - g_control.evidence_since_ms >= config.curve_enter_ms) {
                g_control.state = VISION_PATH_CURVE;
                g_control.last_curve_sign = sign;
                g_control.last_curve_seen_ms = now_ms;
                g_control.straight_since_ms = 0U;
            }
        } else {
            g_control.evidence_sign = 0;
            g_control.evidence_since_ms = 0U;
        }
    } else if (!reversal_confirmed && !opposite_curve &&
               g_control.state != VISION_PATH_STRAIGHT) {
        // A straight line can remain far from the zero line while the vehicle
        // is recovering. Lateral error must not keep curve feed-forward on.
        if (!curve_evidence) {
            if (g_control.straight_since_ms == 0U) g_control.straight_since_ms = now_ms;
            if (now_ms - g_control.straight_since_ms >= config.curve_exit_ms) {
                g_control.state = VISION_PATH_STRAIGHT;
            }
        } else {
            g_control.straight_since_ms = 0U;
            if (sign == g_control.last_curve_sign) g_control.last_curve_seen_ms = now_ms;
        }
    }

    const uint32_t elapsed = g_control.last_update_ms == 0U ? 20U : now_ms - g_control.last_update_ms;
    g_control.last_update_ms = now_ms;
    const float measured_average_speed = 0.5F * fabsf(static_cast<float>(
        chassis.left_speed_mmps + chassis.right_speed_mmps));
    const float speed_alpha = clamp_float(static_cast<float>(elapsed) /
                                          (200.0F + static_cast<float>(elapsed)), 0.0F, 1.0F);
    g_control.filtered_speed_mmps += speed_alpha *
        (measured_average_speed - g_control.filtered_speed_mmps);
    const float speed_scale = clamp_float(g_control.filtered_speed_mmps /
                                          static_cast<float>(config.reference_speed_mmps),
                                          0.0F, 1.5F);
    float feedforward = 0.0F;
    float raw = 0.0F;
    if (g_control.state == VISION_PATH_STRAIGHT) {
        raw = in_deadband ? 0.0F : straight_control * config.straight_max_delta_mmps;
        raw = clamp_float(raw, -static_cast<float>(config.straight_max_delta_mmps),
                         static_cast<float>(config.straight_max_delta_mmps));
    } else {
        int8_t command_sign = g_control.last_curve_sign;
        if (command_sign == 0) command_sign = sign;
        const uint16_t reference = g_control.state == VISION_PATH_S_TRANSITION
            ? config.s_reference_delta_mmps : config.curve_reference_delta_mmps;
        feedforward = command_sign * reference * speed_scale;
        // Shape selects the curve direction. Lateral/heading error contributes
        // only a bounded trim and cannot create a curve by itself.
        const float trim_control = clamp_float(0.60F * curve_control +
                                                0.40F * straight_control,
                                                -1.0F, 1.0F);
        const float trim = trim_control *
                           config.visual_trim_limit_mmps;
        raw = feedforward + trim;
    }
    raw = clamp_float(raw, -static_cast<float>(config.maximum_delta_mmps),
                      static_cast<float>(config.maximum_delta_mmps));

    if (g_control.raw_count < 3U) {
        g_control.raw_history[g_control.raw_count++] = raw;
    } else {
        g_control.raw_history[0] = g_control.raw_history[1];
        g_control.raw_history[1] = g_control.raw_history[2];
        g_control.raw_history[2] = raw;
    }
    float filtered_input = raw;
    if (g_control.raw_count >= 3U) {
        filtered_input = median3(g_control.raw_history[0], g_control.raw_history[1],
                                 g_control.raw_history[2]);
    }
    uint16_t tau = config.straight_filter_ms;
    if (g_control.state != VISION_PATH_STRAIGHT) {
        const bool increasing_same_direction = filtered_input * g_control.filtered_delta >= 0.0F &&
                                               fabsf(filtered_input) > fabsf(g_control.filtered_delta);
        tau = increasing_same_direction ? config.attack_filter_ms : config.release_filter_ms;
    }
    const float alpha = tau == 0U ? 1.0F : clamp_float(static_cast<float>(elapsed) /
                                                       (tau + static_cast<float>(elapsed)), 0.0F, 1.0F);
    g_control.filtered_delta += alpha * (filtered_input - g_control.filtered_delta);
    result.path_state = g_control.state;
    result.raw_delta_mmps = clamp_i16(raw);
    result.feedforward_delta_mmps = clamp_i16(feedforward);
    result.final_delta_mmps = clamp_i16(g_control.filtered_delta);
}

void draw_line(uint8_t *image, uint16_t width, int16_t x0, int16_t y0, int16_t x1, int16_t y1,
               uint16_t color)
{
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int error = dx + dy;
    while (true) {
        set_pixel(image, width, x0, y0, color);
        if (x0 == x1 && y0 == y1) break;
        const int twice = 2 * error;
        if (twice >= dy) { error += dy; x0 += sx; }
        if (twice <= dx) { error += dx; y0 += sy; }
    }
}
} // namespace

bool vision_pipeline_begin(uint16_t width, uint16_t height)
{
    if (width == 0U || height == 0U || width > kMaximumWidth || height > kMaximumHeight) return false;
    const size_t pixels = static_cast<size_t>(width) * height;
    g_gray = static_cast<uint8_t *>(ps_malloc(pixels));
    g_mask = static_cast<uint8_t *>(ps_malloc(pixels));
    g_candidates = static_cast<Candidate *>(ps_malloc(static_cast<size_t>(height) *
                                                       kMaximumCandidates * sizeof(Candidate)));
    if (g_gray == nullptr || g_mask == nullptr || g_candidates == nullptr) return false;
    g_pixel_capacity = pixels;
    g_width = width;
    g_height = height;
    g_control = {};
    g_control.state = VISION_PATH_LOST;
    return true;
}

bool vision_pipeline_process(const uint8_t *rgb565, uint8_t *display_rgb565,
                             uint16_t width, uint16_t height,
                             const CameraRuntimeConfig &config,
                             const VisionChassisInput &chassis,
                             uint32_t now_ms,
                             VisionPipelineResult &result)
{
    result = {};
    result.near_x = result.middle_x = result.far_x = -1;
    result.path_state = VISION_PATH_LOST;
    if (rgb565 == nullptr || display_rgb565 == nullptr || width != g_width || height != g_height)
        return false;
    for (size_t index = 0; index < g_pixel_capacity; ++index) {
        uint8_t r, g, b;
        decode_rgb565(rgb565 + index * 2U, r, g, b);
        g_gray[index] = static_cast<uint8_t>((77U * r + 150U * g + 29U * b) >> 8);
    }
    const uint8_t threshold = select_threshold(config);
    result.threshold_used = threshold;
    memset(g_mask, 0, g_pixel_capacity);
    build_mask(rgb565, config, threshold);
    enumerate_candidates(config);

    Candidate *best = nullptr;
    int16_t best_y = -1;
    uint8_t best_index = 0U;
    for (int16_t y = static_cast<int16_t>(config.roi_bottom) - 1;
         y >= static_cast<int16_t>(config.roi_top); --y) {
        Candidate *row = g_candidates + static_cast<size_t>(y) * kMaximumCandidates;
        for (uint8_t index = 0; index < g_candidate_count[y]; ++index) {
            Candidate &current = row[index];
            if (y > static_cast<int16_t>(config.roi_top +
                                         (config.roi_bottom - config.roi_top) * 70U / 100U) &&
                g_had_path && g_last_near_x >= 0) {
                current.score += abs(current.center - g_last_near_x) * 3;
            }
            int32_t best_connection = current.score;
            for (uint8_t gap = 1U; gap <= static_cast<uint8_t>(config.max_row_gap + 1U); ++gap) {
                const int16_t lower_y = y + gap;
                if (lower_y >= static_cast<int16_t>(config.roi_bottom)) break;
                Candidate *lower_row = g_candidates + static_cast<size_t>(lower_y) * kMaximumCandidates;
                for (uint8_t lower_index = 0; lower_index < g_candidate_count[lower_y]; ++lower_index) {
                    const Candidate &lower = lower_row[lower_index];
                    const int distance = abs(current.center - lower.center);
                    const int allowed = 16 + gap * 5;
                    if (distance > allowed) continue;
                    int curvature_cost = 0;
                    if (lower.predecessor_y >= 0 && lower.predecessor_index >= 0) {
                        const Candidate &lower_previous = g_candidates[
                            static_cast<size_t>(lower.predecessor_y) * kMaximumCandidates +
                            lower.predecessor_index];
                        curvature_cost = abs((current.center - lower.center) -
                                             (lower.center - lower_previous.center)) * 4;
                    }
                    const int32_t score = lower.score + current.score + distance * 8 +
                                          abs((current.right - current.left) -
                                              (lower.right - lower.left)) * 3 +
                                          (gap - 1U) * 25 + curvature_cost;
                    if (current.predecessor_y < 0 || score < best_connection) {
                        best_connection = score;
                        current.predecessor_y = lower_y;
                        current.predecessor_index = static_cast<int8_t>(lower_index);
                        current.length = lower.length + 1U;
                        current.start_y = lower.start_y;
                    }
                }
            }
            current.score = best_connection;
            const uint16_t span = static_cast<uint16_t>(current.start_y - y);
            if (span >= config.min_vertical_span &&
                (best == nullptr || current.length > best->length ||
                 (current.length == best->length && current.score < best->score))) {
                best = &current;
                best_y = y;
                best_index = index;
            }
        }
    }

    int16_t path_x[kMaximumHeight];
    int16_t path_y[kMaximumHeight];
    uint16_t path_count = 0U;
    uint32_t contrast_sum = 0U;
    if (best != nullptr) {
        int16_t y = best_y;
        uint8_t index = best_index;
        while (y >= 0 && path_count < kMaximumHeight) {
            const Candidate &candidate = g_candidates[static_cast<size_t>(y) * kMaximumCandidates + index];
            path_x[path_count] = candidate.center;
            path_y[path_count] = y;
            contrast_sum += candidate.contrast;
            path_count++;
            if (candidate.predecessor_y < 0 || candidate.predecessor_index < 0) break;
            y = candidate.predecessor_y;
            index = static_cast<uint8_t>(candidate.predecessor_index);
        }
    }

    const int16_t roi_height = static_cast<int16_t>(config.roi_bottom - config.roi_top);
    int16_t near_y = -1, middle_y = -1, far_y = -1;
    const bool far_ok = zone_center(path_x, path_y, path_count,
        config.roi_top + roi_height * 15 / 100, config.roi_top + roi_height * 30 / 100,
        result.far_x, far_y);
    const bool middle_ok = zone_center(path_x, path_y, path_count,
        config.roi_top + roi_height * 45 / 100, config.roi_top + roi_height * 60 / 100,
        result.middle_x, middle_y);
    const bool near_ok = zone_center(path_x, path_y, path_count,
        config.roi_top + roi_height * 75 / 100, config.roi_top + roi_height * 90 / 100,
        result.near_x, near_y);
    result.valid_rows = path_count;
    result.vertical_span = path_count >= 2U ? static_cast<uint16_t>(path_y[path_count - 1U] - path_y[0]) : 0U;
    const uint8_t zone_count = static_cast<uint8_t>((far_ok ? 1U : 0U) + (middle_ok ? 1U : 0U) +
                                                     (near_ok ? 1U : 0U));
    const float coverage = clamp_float(static_cast<float>(result.vertical_span) /
                                       (config.roi_bottom - config.roi_top), 0.0F, 1.0F);
    const float density = result.vertical_span > 0U
        ? clamp_float(static_cast<float>(path_count) / result.vertical_span, 0.0F, 1.0F) : 0.0F;
    const float contrast_quality = path_count > 0U
        ? clamp_float(static_cast<float>(contrast_sum) / path_count / 40.0F, 0.0F, 1.0F) : 0.0F;
    result.quality = static_cast<uint8_t>(clamp_float(coverage * 45.0F + density * 25.0F +
                                                      contrast_quality * 20.0F + zone_count * 3.33F,
                                                      0.0F, 100.0F));
    result.found = path_count > 0U && near_ok && middle_ok && result.vertical_span >= config.min_vertical_span;
    result.quality_ok = result.found && result.quality >= config.minimum_quality;

    if (result.found) {
        if (!far_ok) { result.far_x = result.middle_x; far_y = middle_y; }
        result.near_error_px = calibrated_error(result.near_x, near_y);
        result.middle_error_px = calibrated_error(result.middle_x, middle_y);
        result.far_error_px = calibrated_error(result.far_x, far_y);
        // Errors are relative to the calibrated zero line at each row. Forming
        // heading from those errors avoids any image-centre assumption and
        // avoids subtracting theta_zero a second time.
        const float near_far_dy = static_cast<float>(near_y - far_y);
        const float heading_deg = atan2f(static_cast<float>(result.far_error_px -
                                                             result.near_error_px),
                                         near_far_dy) * 180.0F / PI;
        result.heading_error_cdeg = clamp_i16(heading_deg * 100.0F);

        // Compare near->middle and middle->far slopes. A displaced or oblique
        // straight line has equal slopes, so bend stays close to zero.
        float bend_px = 0.0F;
        float near_turn_px = 0.0F;
        float far_turn_px = 0.0F;
        if (far_ok && near_y > middle_y && middle_y > far_y) {
            const float near_mid_dy = static_cast<float>(near_y - middle_y);
            const float middle_far_dy = static_cast<float>(middle_y - far_y);
            const float representative_dy = 0.5F * (near_mid_dy + middle_far_dy);
            near_turn_px = -(static_cast<float>(result.middle_error_px -
                                                 result.near_error_px) /
                             near_mid_dy) * representative_dy;
            far_turn_px = -(static_cast<float>(result.far_error_px -
                                                result.middle_error_px) /
                            middle_far_dy) * representative_dy;
            bend_px = far_turn_px - near_turn_px;
        }
        result.curvature_proxy = clamp_i16(bend_px);

        const float center_error = 0.45F * result.near_error_px +
                                   0.35F * result.middle_error_px +
                                   0.20F * result.far_error_px;
        const float straight_control = clamp_float(-(
            0.75F * center_error / 40.0F +
            0.25F * heading_deg / 12.0F), -1.0F, 1.0F);
        // If curvature is visually weak, a far-segment slope may still reveal
        // the curve. It must keep the same direction as the near segment and
        // become stronger; update_control additionally requires this direction
        // to persist for curve_enter_ms before enabling feed-forward.
        const bool same_turn_direction = far_turn_px * near_turn_px >= 0.0F;
        const bool far_slope_leads = fabsf(far_turn_px) >= kFarSlopeTurnPx &&
                                     fabsf(far_turn_px) >= fabsf(near_turn_px) +
                                                                    kFarSlopeLeadPx;
        const bool curve_evidence = far_ok &&
            (fabsf(bend_px) >= kStrongBendPx ||
             (same_turn_direction && far_slope_leads));
        float curve_signal_px = fabsf(bend_px) >= kStrongBendPx ? bend_px : far_turn_px;
        if (!curve_evidence) curve_signal_px = 0.0F;
        const float curve_control = clamp_float(curve_signal_px / 12.0F, -1.5F, 1.5F);
        result.valid = result.quality_ok && chassis.fresh && chassis.wheel_speed_valid &&
                       kVisionCalibration.intrinsics_valid &&
                       kVisionCalibration.alignment_valid &&
                       kVisionCalibration.image_width == width &&
                       kVisionCalibration.image_height == height;
        update_control(config, chassis, result.valid, curve_evidence,
                       straight_control, curve_control,
                       result.near_error_px, result.far_error_px,
                       result.heading_error_cdeg, now_ms, result);
        g_last_near_x = result.near_x;
        g_had_path = true;
    } else {
        result.valid = false;
        update_control(config, chassis, false, false, 0.0F, 0.0F,
                       0, 0, 0, now_ms, result);
        g_had_path = false;
        g_last_near_x = -1;
    }

    if (config.view_mode == CAMERA_VIEW_RAW) {
        memcpy(display_rgb565, rgb565, g_pixel_capacity * 2U);
    } else if (config.view_mode == CAMERA_VIEW_MASK) {
        for (size_t index = 0; index < g_pixel_capacity; ++index) {
            const uint16_t color = g_mask[index] ? kColorWhite : 0U;
            display_rgb565[index * 2U] = static_cast<uint8_t>(color >> 8);
            display_rgb565[index * 2U + 1U] = static_cast<uint8_t>(color & 0xFFU);
        }
    } else {
        memcpy(display_rgb565, rgb565, g_pixel_capacity * 2U);
        for (uint16_t i = 0; i + 1U < path_count; ++i)
            draw_line(display_rgb565, width, path_x[i], path_y[i], path_x[i + 1U], path_y[i + 1U], kColorYellow);
        for (uint16_t x = 0; x < width; ++x) {
            set_pixel(display_rgb565, width, x, config.roi_top, kColorWhite);
            set_pixel(display_rgb565, width, x, config.roi_bottom - 1, kColorWhite);
        }
        if (result.near_x >= 0) set_pixel(display_rgb565, width, result.near_x, near_y, kColorGreen);
        if (result.middle_x >= 0) set_pixel(display_rgb565, width, result.middle_x, middle_y, kColorCyan);
        if (result.far_x >= 0) set_pixel(display_rgb565, width, result.far_x, far_y, kColorRed);
    }
    return true;
}

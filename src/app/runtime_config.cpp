#include "app/runtime_config.h"

#include <Preferences.h>
#include <string.h>

#include "config/camera_pins.h"

namespace {
constexpr uint32_t kBlobMagic = 0x43464732U;  // CFG2
constexpr uint16_t kBlobVersion = 2U;

// Version 1 is kept only for one-time NVS migration.  Its layout must remain
// identical to the runtime configuration used before temporal S-curve memory
// was introduced.
struct LegacyRuntimeConfigV1 {
    uint8_t jpeg_quality, stream_fps, view_mode;
    uint8_t fixed_threshold;
    bool use_otsu;
    uint8_t otsu_min, otsu_max, black_max_channel, chroma_max, local_contrast_min;
    uint16_t roi_top, roi_bottom;
    uint8_t min_line_width, max_line_width, max_row_gap, min_vertical_span, minimum_quality;
    uint8_t straight_deadband_px;
    uint16_t heading_deadband_cdeg, straight_max_delta_mmps, straight_filter_ms;
    uint16_t curve_reference_delta_mmps, s_reference_delta_mmps, reference_speed_mmps;
    uint16_t visual_trim_limit_mmps, maximum_delta_mmps;
    uint16_t curve_enter_ms, curve_exit_ms, reverse_confirm_ms;
    uint16_t attack_filter_ms, release_filter_ms;
};

struct StoredConfig {
    uint32_t magic;
    uint16_t version;
    uint16_t size;
    CameraRuntimeConfig config;
    uint32_t checksum;
};

struct StoredConfigV1 {
    uint32_t magic;
    uint16_t version;
    uint16_t size;
    LegacyRuntimeConfigV1 config;
    uint32_t checksum;
};

portMUX_TYPE g_config_mux = portMUX_INITIALIZER_UNLOCKED;
CameraRuntimeConfig g_config = {};
CameraRuntimeStatus g_status = {};
uint32_t g_revision = 1U;
bool g_saved = false;
Preferences g_preferences;

uint32_t checksum32(const uint8_t *data, size_t length)
{
    uint32_t value = 2166136261U;
    for (size_t i = 0; i < length; ++i) {
        value ^= data[i];
        value *= 16777619U;
    }
    return value;
}

bool load_stored(CameraRuntimeConfig &config)
{
    const size_t stored_length = g_preferences.getBytesLength("runtime");
    if (stored_length == sizeof(StoredConfig)) {
        StoredConfig blob = {};
        if (g_preferences.getBytes("runtime", &blob, sizeof(blob)) != sizeof(blob)) return false;
        if (blob.magic != kBlobMagic || blob.version != kBlobVersion ||
            blob.size != sizeof(CameraRuntimeConfig)) return false;
        const uint32_t actual = checksum32(reinterpret_cast<const uint8_t *>(&blob.config),
                                           sizeof(blob.config));
        if (actual != blob.checksum) return false;
        String error;
        if (!camera_config_validate(blob.config, error)) return false;
        config = blob.config;
        return true;
    }
    if (stored_length != sizeof(StoredConfigV1)) return false;
    StoredConfigV1 old = {};
    if (g_preferences.getBytes("runtime", &old, sizeof(old)) != sizeof(old)) return false;
    if (old.magic != kBlobMagic || old.version != 1U ||
        old.size != sizeof(LegacyRuntimeConfigV1)) return false;
    const uint32_t actual = checksum32(reinterpret_cast<const uint8_t *>(&old.config),
                                       sizeof(old.config));
    if (actual != old.checksum) return false;
    const LegacyRuntimeConfigV1 &v = old.config;
    config = {};
    config.jpeg_quality = v.jpeg_quality; config.stream_fps = v.stream_fps;
    config.view_mode = v.view_mode; config.fixed_threshold = v.fixed_threshold;
    config.use_otsu = v.use_otsu; config.otsu_min = v.otsu_min; config.otsu_max = v.otsu_max;
    config.black_max_channel = v.black_max_channel; config.chroma_max = v.chroma_max;
    config.local_contrast_min = v.local_contrast_min; config.roi_top = v.roi_top;
    config.roi_bottom = v.roi_bottom; config.min_line_width = v.min_line_width;
    config.max_line_width = v.max_line_width; config.max_row_gap = v.max_row_gap;
    config.min_vertical_span = v.min_vertical_span; config.minimum_quality = v.minimum_quality;
    config.straight_deadband_px = v.straight_deadband_px;
    config.heading_deadband_cdeg = v.heading_deadband_cdeg;
    config.straight_max_delta_mmps = v.straight_max_delta_mmps;
    config.straight_filter_ms = v.straight_filter_ms;
    config.curve_reference_delta_mmps = v.curve_reference_delta_mmps;
    config.s_reference_delta_mmps = v.s_reference_delta_mmps;
    config.reference_speed_mmps = v.reference_speed_mmps;
    config.visual_trim_limit_mmps = v.visual_trim_limit_mmps;
    config.maximum_delta_mmps = v.maximum_delta_mmps;
    config.curve_enter_ms = v.curve_enter_ms; config.curve_exit_ms = v.curve_exit_ms;
    config.curve_memory_ms = 900U;
    config.s_reverse_confirm_ms = v.reverse_confirm_ms;
    config.attack_filter_ms = v.attack_filter_ms; config.release_filter_ms = v.release_filter_ms;
    String error;
    return camera_config_validate(config, error);
}
} // namespace

CameraRuntimeConfig camera_default_config()
{
    CameraRuntimeConfig c = {};
    c.jpeg_quality = 30;
    c.stream_fps = 15;
    c.view_mode = CAMERA_VIEW_OVERLAY;
    c.fixed_threshold = 100;
    c.use_otsu = true;
    c.otsu_min = 60;
    c.otsu_max = 150;
    c.black_max_channel = 170;
    c.chroma_max = 38;
    c.local_contrast_min = 18;
    c.roi_top = 4;
    c.roi_bottom = CAMERA_FRAME_HEIGHT - 4;
    c.min_line_width = 2;
    c.max_line_width = 64;
    c.max_row_gap = 8;
    c.min_vertical_span = 40;
    c.minimum_quality = 45;
    c.straight_deadband_px = 5;
    c.heading_deadband_cdeg = 250;
    c.straight_max_delta_mmps = 25;
    c.straight_filter_ms = 200;
    c.curve_reference_delta_mmps = 100;
    c.s_reference_delta_mmps = 83;
    c.reference_speed_mmps = 150;
    c.visual_trim_limit_mmps = 20;
    c.maximum_delta_mmps = 120;
    c.curve_enter_ms = 80;
    c.curve_exit_ms = 250;
    c.curve_memory_ms = 900;
    c.s_reverse_confirm_ms = 70;
    // Curve command growth: with a ~20 ms vision period, 80 ms only moves
    // about 20% of the remaining error per frame. 40 ms raises that to about
    // 33%, allowing the target to establish before the short-view line exits.
    c.attack_filter_ms = 40;
    c.release_filter_ms = 250;
    return c;
}

bool camera_config_validate(const CameraRuntimeConfig &c, String &error)
{
#define CHECK_CONFIG(condition, message) do { if (!(condition)) { error = message; return false; } } while (0)
    CHECK_CONFIG(c.jpeg_quality >= 10 && c.jpeg_quality <= 63, "jpeg_quality must be 10..63");
    CHECK_CONFIG(c.stream_fps >= 1 && c.stream_fps <= 25, "stream_fps must be 1..25");
    CHECK_CONFIG(c.view_mode <= CAMERA_VIEW_OVERLAY, "view_mode must be 0..2");
    CHECK_CONFIG(c.otsu_min < c.otsu_max, "otsu_min must be below otsu_max");
    CHECK_CONFIG(c.black_max_channel >= 40, "black_max_channel is too low");
    CHECK_CONFIG(c.chroma_max <= 120, "chroma_max must be 0..120");
    CHECK_CONFIG(c.local_contrast_min <= 100, "local_contrast_min must be 0..100");
    CHECK_CONFIG(c.roi_top < c.roi_bottom && c.roi_bottom <= CAMERA_FRAME_HEIGHT,
                 "ROI is outside the calibrated frame");
    CHECK_CONFIG(c.min_line_width >= 1 && c.min_line_width < c.max_line_width &&
                 c.max_line_width <= CAMERA_FRAME_WIDTH, "line width range is invalid");
    CHECK_CONFIG(c.max_row_gap <= 20, "max_row_gap must be 0..20");
    CHECK_CONFIG(c.min_vertical_span >= 16 && c.min_vertical_span <= CAMERA_FRAME_HEIGHT,
                 "min_vertical_span must be 16..frame height");
    CHECK_CONFIG(c.minimum_quality <= 100, "minimum_quality must be 0..100");
    CHECK_CONFIG(c.straight_deadband_px <= 40, "straight_deadband_px must be 0..40");
    CHECK_CONFIG(c.heading_deadband_cdeg <= 2000, "heading deadband must be <=20 degrees");
    CHECK_CONFIG(c.straight_max_delta_mmps <= c.maximum_delta_mmps,
                 "straight limit exceeds total limit");
    CHECK_CONFIG(c.reference_speed_mmps >= 20 && c.reference_speed_mmps <= 500,
                 "reference_speed_mmps must be 20..500");
    CHECK_CONFIG(c.curve_reference_delta_mmps <= c.maximum_delta_mmps &&
                 c.s_reference_delta_mmps <= c.maximum_delta_mmps,
                 "curve reference exceeds total limit");
    CHECK_CONFIG(c.visual_trim_limit_mmps <= c.maximum_delta_mmps &&
                 c.maximum_delta_mmps <= 300, "delta limits are invalid");
    CHECK_CONFIG(c.curve_enter_ms >= 20 && c.curve_enter_ms <= 2000,
                 "curve_enter_ms must be 20..2000");
    CHECK_CONFIG(c.curve_exit_ms >= 20 && c.curve_exit_ms <= 3000,
                 "curve_exit_ms must be 20..3000");
    CHECK_CONFIG(c.curve_memory_ms >= 100 && c.curve_memory_ms <= 3000,
                 "curve_memory_ms must be 100..3000");
    CHECK_CONFIG(c.s_reverse_confirm_ms >= 20 && c.s_reverse_confirm_ms <= 1000,
                 "s_reverse_confirm_ms must be 20..1000");
    CHECK_CONFIG(c.straight_filter_ms <= 3000 && c.attack_filter_ms <= 3000 &&
                 c.release_filter_ms <= 3000, "filter time must be 0..3000");
#undef CHECK_CONFIG
    error = "";
    return true;
}

void camera_config_begin()
{
    g_preferences.begin("camera-v2", false);
    CameraRuntimeConfig config;
    const bool loaded = load_stored(config);
    if (!loaded) config = camera_default_config();
    portENTER_CRITICAL(&g_config_mux);
    g_config = config;
    g_revision = 1U;
    g_saved = loaded;
    g_status = {};
    g_status.path_state = VISION_PATH_LOST;
    portEXIT_CRITICAL(&g_config_mux);
}

CameraRuntimeConfig camera_config_get(uint32_t *revision, bool *saved)
{
    CameraRuntimeConfig config;
    portENTER_CRITICAL(&g_config_mux);
    config = g_config;
    if (revision != nullptr) *revision = g_revision;
    if (saved != nullptr) *saved = g_saved;
    portEXIT_CRITICAL(&g_config_mux);
    return config;
}

bool camera_config_apply(const CameraRuntimeConfig &config, uint32_t expected_revision,
                         uint32_t &new_revision, String &error)
{
    if (!camera_config_validate(config, error)) return false;
    portENTER_CRITICAL(&g_config_mux);
    if (expected_revision != g_revision) {
        new_revision = g_revision;
        portEXIT_CRITICAL(&g_config_mux);
        error = "revision conflict";
        return false;
    }
    g_config = config;
    g_revision++;
    g_saved = false;
    new_revision = g_revision;
    portEXIT_CRITICAL(&g_config_mux);
    return true;
}

bool camera_config_save(String &error)
{
    StoredConfig blob = {};
    blob.magic = kBlobMagic;
    blob.version = kBlobVersion;
    blob.size = sizeof(CameraRuntimeConfig);
    portENTER_CRITICAL(&g_config_mux);
    blob.config = g_config;
    portEXIT_CRITICAL(&g_config_mux);
    blob.checksum = checksum32(reinterpret_cast<const uint8_t *>(&blob.config),
                               sizeof(blob.config));
    if (g_preferences.putBytes("runtime", &blob, sizeof(blob)) != sizeof(blob)) {
        error = "failed to write NVS";
        return false;
    }
    portENTER_CRITICAL(&g_config_mux);
    g_saved = true;
    portEXIT_CRITICAL(&g_config_mux);
    error = "";
    return true;
}

bool camera_config_reload(String &error)
{
    CameraRuntimeConfig config;
    if (!load_stored(config)) {
        error = "no valid saved config";
        return false;
    }
    portENTER_CRITICAL(&g_config_mux);
    g_config = config;
    g_revision++;
    g_saved = true;
    portEXIT_CRITICAL(&g_config_mux);
    error = "";
    return true;
}

void camera_config_reset()
{
    portENTER_CRITICAL(&g_config_mux);
    g_config = camera_default_config();
    g_revision++;
    g_saved = false;
    portEXIT_CRITICAL(&g_config_mux);
}

CameraRuntimeStatus camera_status_get()
{
    CameraRuntimeStatus status;
    portENTER_CRITICAL(&g_config_mux);
    status = g_status;
    portEXIT_CRITICAL(&g_config_mux);
    return status;
}

void camera_status_set(const CameraRuntimeStatus &status)
{
    portENTER_CRITICAL(&g_config_mux);
    g_status = status;
    portEXIT_CRITICAL(&g_config_mux);
}

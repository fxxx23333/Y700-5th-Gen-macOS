// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure C logic for baldur-pen-bridge: config parsing, delta display-rotation mapping
// (preserving BaldurTouchHID baldur-touch-rotation for BaldurAudio L/R swap & sm8750-rotated),
// 4096-level pressure normalization, dual-axis tilt rotation, and BLE button action decoding.
#ifndef BALDUR_PEN_BRIDGE_CORE_H
#define BALDUR_PEN_BRIDGE_CORE_H

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BALDUR_PEN_ACT_NONE = 0,
    BALDUR_PEN_ACT_RIGHT_CLICK,
    BALDUR_PEN_ACT_MIDDLE_CLICK,
    BALDUR_PEN_ACT_CMD_Z,
    BALDUR_PEN_ACT_CMD_SHIFT_Z,
    BALDUR_PEN_ACT_ERASER_TOGGLE
} BaldurPenAction;

typedef struct {
    BaldurPenAction single_click;
    BaldurPenAction double_click;
    BaldurPenAction hold_click;
    bool auto_enable_pen;
} BaldurPenConfig;

typedef struct {
    bool valid;
    bool tip;
    bool in_range;
    uint16_t raw_x;
    uint16_t raw_y;
    uint16_t raw_pressure;
    int8_t raw_tilt_x;
    int8_t raw_tilt_y;
    double norm_x;   // [0.0, 1.0] in display space
    double norm_y;   // [0.0, 1.0] in display space
    double pressure; // [0.0, 1.0]
    double tilt_x;   // [-1.0, 1.0] in display space
    double tilt_y;   // [-1.0, 1.0] in display space
} BaldurPenMapped;

static inline void baldur_pen_config_defaults(BaldurPenConfig *cfg) {
    if (!cfg) return;
    cfg->single_click = BALDUR_PEN_ACT_RIGHT_CLICK;
    cfg->double_click = BALDUR_PEN_ACT_CMD_Z;
    cfg->hold_click = BALDUR_PEN_ACT_CMD_SHIFT_Z;
    cfg->auto_enable_pen = true;
}

static inline BaldurPenAction baldur_pen_parse_action(const char *val) {
    if (!val) return BALDUR_PEN_ACT_NONE;
    if (strcmp(val, "right_click") == 0) return BALDUR_PEN_ACT_RIGHT_CLICK;
    if (strcmp(val, "middle_click") == 0) return BALDUR_PEN_ACT_MIDDLE_CLICK;
    if (strcmp(val, "cmd_z") == 0) return BALDUR_PEN_ACT_CMD_Z;
    if (strcmp(val, "cmd_shift_z") == 0) return BALDUR_PEN_ACT_CMD_SHIFT_Z;
    if (strcmp(val, "eraser_toggle") == 0) return BALDUR_PEN_ACT_ERASER_TOGGLE;
    return BALDUR_PEN_ACT_NONE;
}

static inline void baldur_pen_config_parse_line(BaldurPenConfig *cfg, const char *line) {
    if (!cfg || !line) return;
    char buf[256];
    size_t len = strlen(line);
    if (len >= sizeof(buf)) len = sizeof(buf) - 1;
    memcpy(buf, line, len);
    buf[len] = '\0';

    char *p = buf;
    while (*p == ' ' || *p == '\t') ++p;
    if (*p == '#' || *p == '\n' || *p == '\r' || *p == '\0') return;
    char *eq = strchr(p, '=');
    if (!eq) return;
    *eq = '\0';
    char *val = eq + 1;
    char *end = val + strlen(val);
    while (end > val && (end[-1] == '\n' || end[-1] == '\r' || end[-1] == ' ' || end[-1] == '\t')) *--end = '\0';
    while (*val == ' ' || *val == '\t') ++val;
    char *kend = eq;
    while (kend > p && (kend[-1] == ' ' || kend[-1] == '\t')) *--kend = '\0';

    if (strcmp(p, "single") == 0) cfg->single_click = baldur_pen_parse_action(val);
    else if (strcmp(p, "double") == 0) cfg->double_click = baldur_pen_parse_action(val);
    else if (strcmp(p, "hold") == 0) cfg->hold_click = baldur_pen_parse_action(val);
    else if (strcmp(p, "auto_enable_pen") == 0) {
        cfg->auto_enable_pen = (strcmp(val, "0") != 0 && strcmp(val, "false") != 0 && strcmp(val, "no") != 0);
    }
}

static inline bool baldur_pen_bounds_valid(double width, double height) {
    return isfinite(width) && isfinite(height) && width > 0.0 && height > 0.0;
}

static inline int baldur_pen_norm_deg(int deg) {
    int d = (deg % 360 + 360) % 360;
    if (d == 90 || d == 180 || d == 270) return d;
    return 0;
}

// Compute residual clockwise rotation needed to go from the angle already applied by
// BaldurTouchHID (`kernel_rot`, from baldur-touch-rotation) to `display_rot` (CGDisplayRotation).
// When sm8750-rotated keeps baldur-touch-rotation synced with CGDisplayRotation, delta == 0,
// avoiding double-rotation without ever clobbering baldur-touch-rotation (needed by BaldurAudio).
static inline int baldur_pen_rotation_delta(int display_rot, int kernel_rot) {
    return baldur_pen_norm_deg(baldur_pen_norm_deg(display_rot) - baldur_pen_norm_deg(kernel_rot));
}

static inline BaldurPenMapped baldur_pen_decode_and_map(const uint8_t *report, size_t len,
                                                        int display_rot, int kernel_rot) {
    BaldurPenMapped out;
    memset(&out, 0, sizeof(out));
    if (!report || len != 10 || report[0] != 1) return out;

    const uint8_t flags = report[1];
    out.valid = true;
    out.tip = (flags & 1u) != 0;
    out.in_range = (flags & 0x10u) != 0;
    out.raw_x = (uint16_t)(report[2] | ((uint16_t)report[3] << 8));
    out.raw_y = (uint16_t)(report[4] | ((uint16_t)report[5] << 8));
    out.raw_pressure = (uint16_t)(report[6] | ((uint16_t)report[7] << 8));
    out.raw_tilt_x = (int8_t)report[8];
    out.raw_tilt_y = (int8_t)report[9];

    double nx = (double)out.raw_x / 19039.0;
    double ny = (double)out.raw_y / 30399.0;
    if (nx < 0.0) nx = 0.0; else if (nx > 1.0) nx = 1.0;
    if (ny < 0.0) ny = 0.0; else if (ny > 1.0) ny = 1.0;

    double tx = (double)out.raw_tilt_x / 60.0;
    double ty = (double)out.raw_tilt_y / 60.0;
    if (tx < -1.0) tx = -1.0; else if (tx > 1.0) tx = 1.0;
    if (ty < -1.0) ty = -1.0; else if (ty > 1.0) ty = 1.0;

    const int delta = baldur_pen_rotation_delta(display_rot, kernel_rot);
    switch (delta) {
    case 90:
        out.norm_x = 1.0 - ny; out.norm_y = nx;
        out.tilt_x = -ty;      out.tilt_y = tx;
        break;
    case 180:
        out.norm_x = 1.0 - nx; out.norm_y = 1.0 - ny;
        out.tilt_x = -tx;      out.tilt_y = -ty;
        break;
    case 270:
        out.norm_x = ny;       out.norm_y = 1.0 - nx;
        out.tilt_x = ty;       out.tilt_y = -tx;
        break;
    default:
        out.norm_x = nx;       out.norm_y = ny;
        out.tilt_x = tx;       out.tilt_y = ty;
        break;
    }

    double p = out.tip ? ((double)out.raw_pressure / 4095.0) : 0.0;
    if (p < 0.0) p = 0.0; else if (p > 1.0) p = 1.0;
    out.pressure = p;
    return out;
}

static inline BaldurPenAction baldur_pen_ble_action(const BaldurPenConfig *cfg,
                                                    uint32_t report_id,
                                                    const uint8_t *report, size_t len) {
    if (!cfg || report_id != 2 || !report || len < 2 || report[0] != 0x02) return BALDUR_PEN_ACT_NONE;
    switch (report[1]) {
    case 0x01: return cfg->single_click;
    case 0x02: return cfg->double_click;
    case 0x08: return cfg->hold_click;
    default:   return BALDUR_PEN_ACT_NONE;
    }
}

#ifdef __cplusplus
}
#endif
#endif

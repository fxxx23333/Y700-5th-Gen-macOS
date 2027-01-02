// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host unit tests for BaldurPenBridgeCore.h (config parsing, delta rotation math,
// 4096-level pressure/tilt decoding, and Lenovo Tab Pen Plus BLE button mapping).
#include "../BaldurPenBridgeCore.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static int near(double a, double b) { return fabs(a - b) < 1e-4; }

static void testConfigParsing(void) {
    BaldurPenConfig cfg;
    baldur_pen_config_defaults(&cfg);
    assert(cfg.single_click == BALDUR_PEN_ACT_RIGHT_CLICK);
    assert(cfg.double_click == BALDUR_PEN_ACT_CMD_Z);
    assert(cfg.hold_click == BALDUR_PEN_ACT_CMD_SHIFT_Z);
    assert(cfg.auto_enable_pen);

    baldur_pen_config_parse_line(&cfg, "  # comment\n");
    baldur_pen_config_parse_line(&cfg, "single = middle_click\r\n");
    baldur_pen_config_parse_line(&cfg, "double=eraser_toggle\n");
    baldur_pen_config_parse_line(&cfg, "hold = none\n");
    baldur_pen_config_parse_line(&cfg, "auto_enable_pen = 0\n");
    assert(cfg.single_click == BALDUR_PEN_ACT_MIDDLE_CLICK);
    assert(cfg.double_click == BALDUR_PEN_ACT_ERASER_TOGGLE);
    assert(cfg.hold_click == BALDUR_PEN_ACT_NONE);
    assert(!cfg.auto_enable_pen);

    baldur_pen_config_parse_line(&cfg, "auto_enable_pen = 1\n");
    assert(cfg.auto_enable_pen);
}

static void testRotationDeltaAndMapping(void) {
    // 1. When kernel baldur-touch-rotation already matches CGDisplayRotation, delta MUST be 0 (no double rotation!)
    for (int d = 0; d < 360; d += 90) {
        assert(baldur_pen_rotation_delta(d, d) == 0);
    }
    assert(baldur_pen_rotation_delta(90, 0) == 90);
    assert(baldur_pen_rotation_delta(270, 90) == 180);
    assert(baldur_pen_rotation_delta(0, 90) == 270);

    // 2. Decode a 10-byte SPI report at (0.25, 0.75), half pressure (2048/4095), tilt (+30, -15)
    uint16_t rx = 4760;   // ~0.25 * 19039
    uint16_t ry = 22799;  // ~0.75 * 30399
    uint16_t rp = 2048;
    uint8_t rep[10] = {
        1, 0x11, // report ID 1, in_range (0x10) | tip (0x01)
        (uint8_t)(rx & 0xff), (uint8_t)(rx >> 8),
        (uint8_t)(ry & 0xff), (uint8_t)(ry >> 8),
        (uint8_t)(rp & 0xff), (uint8_t)(rp >> 8),
        (uint8_t)(int8_t)30, (uint8_t)(int8_t)(-15)
    };

    // Synced rotation (deg=90, krot=90 -> delta=0): pass-through
    BaldurPenMapped m0 = baldur_pen_decode_and_map(rep, sizeof(rep), 90, 90);
    assert(m0.valid && m0.tip && m0.in_range);
    assert(near(m0.norm_x, 0.25) && near(m0.norm_y, 0.75));
    assert(near(m0.pressure, 2048.0 / 4095.0));
    assert(near(m0.tilt_x, 0.5) && near(m0.tilt_y, -0.25));

    // Unrotated kernel (deg=90, krot=0 -> delta=90): (nx, ny) -> (1-ny, nx), (tx, ty) -> (-ty, tx)
    BaldurPenMapped m90 = baldur_pen_decode_and_map(rep, sizeof(rep), 90, 0);
    assert(m90.valid && near(m90.norm_x, 0.25) && near(m90.norm_y, 0.25));
    assert(near(m90.tilt_x, 0.25) && near(m90.tilt_y, 0.5));

    // Hover only (tip=0): pressure forced to 0
    rep[1] = 0x10;
    BaldurPenMapped mh = baldur_pen_decode_and_map(rep, sizeof(rep), 0, 0);
    assert(mh.valid && !mh.tip && mh.in_range && mh.pressure == 0.0);

    // Invalid report rejected
    rep[0] = 2;
    assert(!baldur_pen_decode_and_map(rep, sizeof(rep), 0, 0).valid);
    assert(!baldur_pen_decode_and_map(rep, 9, 0, 0).valid);
}

static void testBleButtonActions(void) {
    BaldurPenConfig cfg;
    baldur_pen_config_defaults(&cfg);
    uint8_t single[2] = {0x02, 0x01};
    uint8_t dbl[2] = {0x02, 0x02};
    uint8_t hold[2] = {0x02, 0x08};
    uint8_t bogus[2] = {0x02, 0x04};
    assert(baldur_pen_ble_action(&cfg, 2, single, 2) == BALDUR_PEN_ACT_RIGHT_CLICK);
    assert(baldur_pen_ble_action(&cfg, 2, dbl, 2) == BALDUR_PEN_ACT_CMD_Z);
    assert(baldur_pen_ble_action(&cfg, 2, hold, 2) == BALDUR_PEN_ACT_CMD_SHIFT_Z);
    assert(baldur_pen_ble_action(&cfg, 2, bogus, 2) == BALDUR_PEN_ACT_NONE);
    assert(baldur_pen_ble_action(&cfg, 1, single, 2) == BALDUR_PEN_ACT_NONE);
}

static void testBoundsValidation(void) {
    assert(!baldur_pen_bounds_valid(0.0, 0.0));
    assert(!baldur_pen_bounds_valid(0.0, 952.0));
    assert(!baldur_pen_bounds_valid(1520.0, 0.0));
    assert(!baldur_pen_bounds_valid(-1520.0, 952.0));
    assert(!baldur_pen_bounds_valid(1520.0, -952.0));
    assert(!baldur_pen_bounds_valid(NAN, 952.0));
    assert(!baldur_pen_bounds_valid(1520.0, INFINITY));
    assert(baldur_pen_bounds_valid(1520.0, 952.0));
}

int main(void) {
    testConfigParsing();
    testRotationDeltaAndMapping();
    testBleButtonActions();
    testBoundsValidation();
    printf("pen_bridge_host: all checks passed\n");
    return 0;
}

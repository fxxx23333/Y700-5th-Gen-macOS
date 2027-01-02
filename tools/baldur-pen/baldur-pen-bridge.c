// SPDX-License-Identifier: BSD-2-Clause-Patent
// Unified macOS userspace stylus bridge for TB-323FU (baldur) + Lenovo Tab Pen Plus.
// Features:
//   - Auto-enables NT36536 active pen scan (BaldurPenType=1) on boot & wake (configurable)
//   - Computes delta rotation against BaldurTouchHID baldur-touch-rotation (never clobbering it,
//     keeping BaldurAudio stereo channel swap and sm8750-rotated intact) and targets the built-in display
//   - Bridges 4096-level pressure & dual-axis tilt via CGEvent TabletProximity/TabletPoint
//   - Listens to Lenovo Tab Pen Plus BLE HID (0x17ef:0x617f) single/double/hold side-button
//   - Hot-reloads /etc/baldur-pen.conf and auto-reconnects BLE pen after sleep/disconnect
#include "BaldurPenBridgeCore.h"

#include <ApplicationServices/ApplicationServices.h>
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/hid/IOHIDDevice.h>
#include <math.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#define CONF_PATH "/etc/baldur-pen.conf"
#define BLE_VID 0x17ef
#define BLE_PID 0x617f

static BaldurPenConfig g_cfg;
static time_t g_conf_mtime = 0;

static IOHIDDeviceRef g_spi_dev = NULL;
static IOHIDDeviceRef g_ble_dev = NULL;
static uint8_t g_spi_buf[64];
static uint8_t g_ble_buf[64];

static int g_kernel_rot = 0;
static int g_stroke_kernel_rot = 0;
static int g_in_range = 0;
static int g_tip_down = 0;
static int g_eraser_mode = 0;
static uint32_t g_click_count = 1;
static double g_last_down_t = 0;
static CGPoint g_last_down_pt = {0, 0};
static CGPoint g_last_pt = {0, 0};
static int g_has_last_pt = 0;
static int g_exit_code = 0;

static void on_sig(int s) { (void)s; CFRunLoopStop(CFRunLoopGetMain()); }

static void reload_config_if_needed(void) {
    struct stat st;
    if (stat(CONF_PATH, &st) != 0) return;
    if (st.st_mtime == g_conf_mtime) return;
    g_conf_mtime = st.st_mtime;
    FILE *fp = fopen(CONF_PATH, "r");
    if (!fp) return;
    BaldurPenConfig next;
    baldur_pen_config_defaults(&next);
    char line[256];
    while (fgets(line, sizeof(line), fp)) {
        baldur_pen_config_parse_line(&next, line);
    }
    fclose(fp);
    g_cfg = next;
}

static int read_i32(io_service_t dev, CFStringRef key, int32_t *out) {
    CFTypeRef v = IORegistryEntryCreateCFProperty(dev, key, kCFAllocatorDefault, 0);
    if (!v) return 0;
    int32_t raw = 0;
    int ok = (CFGetTypeID(v) == CFNumberGetTypeID()) &&
             CFNumberGetValue((CFNumberRef)v, kCFNumberSInt32Type, &raw);
    CFRelease(v);
    if (ok) *out = raw;
    return ok;
}

static void write_i32(io_service_t dev, CFStringRef key, int32_t val) {
    CFNumberRef num = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &val);
    if (num) {
        IORegistryEntrySetCFProperty(dev, key, num);
        CFRelease(num);
    }
}

static int display_ready(CGDirectDisplayID *out_disp, CGRect *out_bounds) {
    CGDirectDisplayID list[16];
    uint32_t count = 0;
    if (CGGetOnlineDisplayList(16, list, &count) != kCGErrorSuccess || count == 0) {
        return 0;
    }
    CGDirectDisplayID disp = kCGNullDirectDisplay;
    for (uint32_t i = 0; i < count; ++i) {
        if (CGDisplayIsBuiltin(list[i])) {
            disp = list[i];
            break;
        }
    }
    if (disp == kCGNullDirectDisplay) {
        disp = CGMainDisplayID();
    }
    if (disp == kCGNullDirectDisplay) {
        return 0;
    }
    CGRect bounds = CGDisplayBounds(disp);
    if (!baldur_pen_bounds_valid(bounds.size.width, bounds.size.height)) {
        return 0;
    }
    if (out_disp) *out_disp = disp;
    if (out_bounds) *out_bounds = bounds;
    return 1;
}

static int read_kernel_rotation_now(void) {
    io_service_t dev = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("BaldurTouchHID"));
    if (!dev) return g_kernel_rot;
    int32_t rot = g_kernel_rot;
    if (read_i32(dev, CFSTR("baldur-touch-rotation"), &rot)) {
        g_kernel_rot = baldur_pen_norm_deg((int)rot);
    }
    IOObjectRelease(dev);
    return g_kernel_rot;
}

static void sync_touch_props(void) {
    io_service_t dev = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("BaldurTouchHID"));
    if (!dev) return;
    int32_t pen = -1, rot = 0;
    if (g_cfg.auto_enable_pen && read_i32(dev, CFSTR("BaldurPenType"), &pen) && pen == 0) {
        write_i32(dev, CFSTR("BaldurPenType"), 1);
    }
    if (read_i32(dev, CFSTR("baldur-touch-rotation"), &rot)) {
        g_kernel_rot = baldur_pen_norm_deg((int)rot);
    }
    IOObjectRelease(dev);
}

static void post_proximity(int entering) {
    CGEventRef ev = CGEventCreate(NULL);
    if (!ev) return;
    int ptype = g_eraser_mode ? 3 : 1; // 1 = Pen, 3 = Eraser
    CGEventSetType(ev, kCGEventTabletProximity);
    CGEventSetIntegerValueField(ev, kCGTabletProximityEventVendorID, 0x1af4);
    CGEventSetIntegerValueField(ev, kCGTabletProximityEventTabletID, 1);
    CGEventSetIntegerValueField(ev, kCGTabletProximityEventPointerID, g_eraser_mode ? 2 : 1);
    CGEventSetIntegerValueField(ev, kCGTabletProximityEventDeviceID, 1);
    CGEventSetIntegerValueField(ev, kCGTabletProximityEventSystemTabletID, 1);
    CGEventSetIntegerValueField(ev, kCGTabletProximityEventVendorPointerType, ptype);
    CGEventSetIntegerValueField(ev, kCGTabletProximityEventPointerType, ptype);
    CGEventSetIntegerValueField(ev, kCGTabletProximityEventEnterProximity, entering ? 1 : 0);
    CGEventPost(kCGHIDEventTap, ev);
    CFRelease(ev);
}

static CGPoint current_cursor_point(void) {
    CGEventRef cur = CGEventCreate(NULL);
    if (cur) {
        CGPoint p = CGEventGetLocation(cur);
        CFRelease(cur);
        return p;
    }
    return g_has_last_pt ? g_last_pt : CGPointMake(100, 100);
}

static void post_mouse_click(CGEventType downType, CGEventType upType, CGMouseButton btn) {
    CGPoint pt = current_cursor_point();
    CGEventRef dn = CGEventCreateMouseEvent(NULL, downType, pt, btn);
    CGEventRef up = CGEventCreateMouseEvent(NULL, upType, pt, btn);
    if (dn) { CGEventPost(kCGHIDEventTap, dn); CFRelease(dn); }
    usleep(12000);
    if (up) { CGEventPost(kCGHIDEventTap, up); CFRelease(up); }
}

static void release_modifiers(void) {
    CGEventSourceRef src = CGEventSourceCreate(kCGEventSourceStatePrivate);
    CGEventRef sUp = CGEventCreateKeyboardEvent(src, 0x38 /* kVK_Shift */, false);
    CGEventRef cUp = CGEventCreateKeyboardEvent(src, 0x37 /* kVK_Command */, false);
    if (sUp) { CGEventSetFlags(sUp, 0); CGEventPost(kCGHIDEventTap, sUp); CFRelease(sUp); }
    if (cUp) { CGEventSetFlags(cUp, 0); CGEventPost(kCGHIDEventTap, cUp); CFRelease(cUp); }
    if (src) CFRelease(src);
}

static void post_key_combo(CGKeyCode key, CGEventFlags flags) {
    CGEventSourceRef src = CGEventSourceCreate(kCGEventSourceStatePrivate);
    int use_cmd = (flags & kCGEventFlagMaskCommand) != 0;
    int use_shift = (flags & kCGEventFlagMaskShift) != 0;
    CGEventFlags cur = 0;
    if (use_cmd) {
        cur |= kCGEventFlagMaskCommand;
        CGEventRef e = CGEventCreateKeyboardEvent(src, 0x37 /* kVK_Command */, true);
        if (e) { CGEventSetFlags(e, cur); CGEventPost(kCGHIDEventTap, e); CFRelease(e); }
    }
    if (use_shift) {
        cur |= kCGEventFlagMaskShift;
        CGEventRef e = CGEventCreateKeyboardEvent(src, 0x38 /* kVK_Shift */, true);
        if (e) { CGEventSetFlags(e, cur); CGEventPost(kCGHIDEventTap, e); CFRelease(e); }
    }
    usleep(5000);
    CGEventRef dn = CGEventCreateKeyboardEvent(src, key, true);
    CGEventRef up = CGEventCreateKeyboardEvent(src, key, false);
    if (dn) { CGEventSetFlags(dn, cur); CGEventPost(kCGHIDEventTap, dn); CFRelease(dn); }
    usleep(8000);
    if (up) { CGEventSetFlags(up, cur); CGEventPost(kCGHIDEventTap, up); CFRelease(up); }
    usleep(5000);
    if (use_shift) {
        cur &= ~kCGEventFlagMaskShift;
        CGEventRef e = CGEventCreateKeyboardEvent(src, 0x38 /* kVK_Shift */, false);
        if (e) { CGEventSetFlags(e, cur); CGEventPost(kCGHIDEventTap, e); CFRelease(e); }
    }
    if (use_cmd) {
        cur &= ~kCGEventFlagMaskCommand;
        CGEventRef e = CGEventCreateKeyboardEvent(src, 0x37 /* kVK_Command */, false);
        if (e) { CGEventSetFlags(e, 0); CGEventPost(kCGHIDEventTap, e); CFRelease(e); }
    }
    if (src) CFRelease(src);
}

static void run_action(BaldurPenAction act) {
    switch (act) {
    case BALDUR_PEN_ACT_RIGHT_CLICK:
        post_mouse_click(kCGEventRightMouseDown, kCGEventRightMouseUp, kCGMouseButtonRight);
        break;
    case BALDUR_PEN_ACT_MIDDLE_CLICK:
        post_mouse_click(kCGEventOtherMouseDown, kCGEventOtherMouseUp, kCGMouseButtonCenter);
        break;
    case BALDUR_PEN_ACT_CMD_Z:
        post_key_combo(0x06 /* kVK_ANSI_Z */, kCGEventFlagMaskCommand);
        break;
    case BALDUR_PEN_ACT_CMD_SHIFT_Z:
        post_key_combo(0x06 /* kVK_ANSI_Z */, kCGEventFlagMaskCommand | kCGEventFlagMaskShift);
        break;
    case BALDUR_PEN_ACT_ERASER_TOGGLE:
        g_eraser_mode = !g_eraser_mode;
        if (g_in_range) {
            post_proximity(0);
            post_proximity(1);
        }
        break;
    case BALDUR_PEN_ACT_NONE:
    default:
        break;
    }
}

static void on_ble_report(void *ctx, IOReturn res, void *sender, IOHIDReportType type,
                          uint32_t rid, uint8_t *report, CFIndex len) {
    (void)ctx; (void)res; (void)sender; (void)type;
    if (len < 0) return;
    reload_config_if_needed();
    BaldurPenAction act = baldur_pen_ble_action(&g_cfg, rid, report, (size_t)len);
    if (act != BALDUR_PEN_ACT_NONE) run_action(act);
}

static void on_ble_removed(void *ctx, IOReturn res, void *sender) {
    (void)ctx; (void)res; (void)sender;
    if (g_ble_dev) {
        IOHIDDeviceUnscheduleFromRunLoop(g_ble_dev, CFRunLoopGetMain(), kCFRunLoopDefaultMode);
        IOHIDDeviceClose(g_ble_dev, kIOHIDOptionsTypeNone);
        CFRelease(g_ble_dev);
        g_ble_dev = NULL;
    }
}

static void on_spi_removed(void *ctx, IOReturn res, void *sender) {
    (void)ctx; (void)res; (void)sender;
    if (g_spi_dev) {
        IOHIDDeviceUnscheduleFromRunLoop(g_spi_dev, CFRunLoopGetMain(), kCFRunLoopDefaultMode);
        IOHIDDeviceClose(g_spi_dev, kIOHIDOptionsTypeNone);
        CFRelease(g_spi_dev);
        g_spi_dev = NULL;
    }
}

static void on_spi_report(void *ctx, IOReturn res, void *sender, IOHIDReportType type,
                          uint32_t rid, uint8_t *report, CFIndex len) {
    (void)ctx; (void)res; (void)sender; (void)type; (void)rid;
    if (len != 10 || report[0] != 1) return;

    if (!g_in_range) {
        // Match Nt36536.cpp penAngle latch at stroke entry.
        g_stroke_kernel_rot = read_kernel_rotation_now();
    }

    CGDirectDisplayID disp = kCGNullDirectDisplay;
    CGRect bounds = CGRectZero;
    if (!display_ready(&disp, &bounds)) {
        g_in_range = 0;
        g_tip_down = 0;
        fprintf(stderr, "DISPLAY_BOUNDS_INVALID; releasing stylus and exiting for restart.\n");
        fflush(stderr);
        g_exit_code = 75;
        CFRunLoopStop(CFRunLoopGetMain());
        return;
    }
    int deg = (int)llround(CGDisplayRotation(disp));

    BaldurPenMapped m = baldur_pen_decode_and_map(report, (size_t)len, deg, g_stroke_kernel_rot);
    if (!m.valid) return;

    CGPoint pt = CGPointMake(bounds.origin.x + m.norm_x * bounds.size.width,
                             bounds.origin.y + m.norm_y * bounds.size.height);
    g_last_pt = pt;
    g_has_last_pt = 1;

    if (m.in_range && !g_in_range) {
        g_in_range = 1;
        post_proximity(1);
    }

    CGEventType etype;
    if (m.tip && !g_tip_down) {
        etype = kCGEventLeftMouseDown;
        double now = CFAbsoluteTimeGetCurrent();
        double dist = hypot(pt.x - g_last_down_pt.x, pt.y - g_last_down_pt.y);
        if (now - g_last_down_t < 0.35 && dist < 12.0) g_click_count++;
        else g_click_count = 1;
        g_last_down_t = now;
        g_last_down_pt = pt;
        g_tip_down = 1;
    } else if (m.tip && g_tip_down) {
        etype = kCGEventLeftMouseDragged;
    } else if (!m.tip && g_tip_down) {
        etype = kCGEventLeftMouseUp;
        g_tip_down = 0;
    } else if (m.in_range) {
        etype = kCGEventMouseMoved;
    } else {
        if (g_in_range) {
            g_in_range = 0;
            post_proximity(0);
        }
        return;
    }

    CGEventRef ev = CGEventCreateMouseEvent(NULL, etype, pt, kCGMouseButtonLeft);
    if (ev) {
        if (etype == kCGEventLeftMouseDown || etype == kCGEventLeftMouseUp) {
            CGEventSetIntegerValueField(ev, kCGMouseEventClickState, g_click_count);
        }
        CGEventSetIntegerValueField(ev, kCGMouseEventSubtype, kCGEventMouseSubtypeTabletPoint);
        CGEventSetDoubleValueField(ev, kCGMouseEventPressure, m.pressure);
        CGEventSetIntegerValueField(ev, kCGTabletEventDeviceID, 1);
        CGEventSetIntegerValueField(ev, kCGTabletEventPointX, m.raw_x);
        CGEventSetIntegerValueField(ev, kCGTabletEventPointY, m.raw_y);
        CGEventSetIntegerValueField(ev, kCGTabletEventPointButtons, m.tip ? 1 : 0);
        CGEventSetDoubleValueField(ev, kCGTabletEventPointPressure, m.pressure);
        CGEventSetDoubleValueField(ev, kCGTabletEventTiltX, m.tilt_x);
        CGEventSetDoubleValueField(ev, kCGTabletEventTiltY, m.tilt_y);
        CGEventPost(kCGHIDEventTap, ev);
        CFRelease(ev);
    }

    if (!m.in_range && g_in_range) {
        g_in_range = 0;
        post_proximity(0);
    }
}

static void attach_spi_if_needed(void) {
    if (g_spi_dev) return;
    io_service_t svc = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("BaldurStylusHID"));
    if (!svc) return;
    IOHIDDeviceRef dev = IOHIDDeviceCreate(kCFAllocatorDefault, svc);
    IOObjectRelease(svc);
    if (!dev) return;
    if (IOHIDDeviceOpen(dev, kIOHIDOptionsTypeSeizeDevice) != kIOReturnSuccess) {
        CFRelease(dev);
        return;
    }
    IOHIDDeviceRegisterInputReportCallback(dev, g_spi_buf, sizeof(g_spi_buf), on_spi_report, NULL);
    IOHIDDeviceRegisterRemovalCallback(dev, on_spi_removed, NULL);
    IOHIDDeviceScheduleWithRunLoop(dev, CFRunLoopGetMain(), kCFRunLoopDefaultMode);
    g_spi_dev = dev;
}

static void attach_ble_if_needed(void) {
    if (g_ble_dev) return;
    static int logged_err = 0;
    io_iterator_t it = 0;
    if (IOServiceGetMatchingServices(kIOMainPortDefault, IOServiceMatching("IOHIDDevice"), &it) != KERN_SUCCESS) return;
    io_service_t svc = 0;
    while ((svc = IOIteratorNext(it)) != 0) {
        int32_t v = 0, p = 0;
        if (read_i32(svc, CFSTR("VendorID"), &v) && read_i32(svc, CFSTR("ProductID"), &p) &&
            v == BLE_VID && p == BLE_PID) {
            IOHIDDeviceRef dev = IOHIDDeviceCreate(kCFAllocatorDefault, svc);
            IOObjectRelease(svc);
            if (!dev) continue;
            IOReturn rc = IOHIDDeviceOpen(dev, kIOHIDOptionsTypeSeizeDevice);
            if (rc != kIOReturnSuccess) {
                rc = IOHIDDeviceOpen(dev, kIOHIDOptionsTypeNone);
            }
            if (rc == kIOReturnSuccess) {
                IOHIDDeviceRegisterInputReportCallback(dev, g_ble_buf, sizeof(g_ble_buf), on_ble_report, NULL);
                IOHIDDeviceRegisterRemovalCallback(dev, on_ble_removed, NULL);
                IOHIDDeviceScheduleWithRunLoop(dev, CFRunLoopGetMain(), kCFRunLoopDefaultMode);
                g_ble_dev = dev;
                logged_err = 0;
                printf("BLE_PEN_ATTACHED\n");
                fflush(stdout);
                break;
            } else {
                if (!logged_err) {
                    fprintf(stderr, "BLE_PEN_OPEN_ERR=0x%x\n", rc);
                    fflush(stderr);
                    logged_err = 1;
                }
                CFRelease(dev);
            }
            continue;
        }
        IOObjectRelease(svc);
    }
    IOObjectRelease(it);
}

static void on_housekeep_timer(CFRunLoopTimerRef timer, void *info) {
    (void)timer; (void)info;
    reload_config_if_needed();
    sync_touch_props();
    if (display_ready(NULL, NULL)) {
        attach_spi_if_needed();
    }
    attach_ble_if_needed();
}

int main(void) {
    signal(SIGTERM, on_sig);
    signal(SIGINT, on_sig);
    baldur_pen_config_defaults(&g_cfg);

    // Wait for WindowServer to publish an online display with positive bounds before
    // calling any CoreGraphics event APIs or seizing BaldurStylusHID. If this daemon
    // starts before WindowServer, exiting non-zero lets launchd (KeepAlive=true,
    // ThrottleInterval=3) retry in a fresh process with a clean SkyLight/CGS state.
    CGDirectDisplayID init_disp = kCGNullDirectDisplay;
    CGRect init_bounds = CGRectZero;
    if (!display_ready(&init_disp, &init_bounds)) {
        fprintf(stderr, "DISPLAY_NOT_READY; exiting for launchd retry.\n");
        fflush(stderr);
        return 75;
    }

    if (!CGPreflightPostEventAccess()) {
        fprintf(stderr, "Missing kTCCServicePostEvent permission; refusing to seize stylus.\n");
        return 4;
    }
    reload_config_if_needed();
    release_modifiers();
    sync_touch_props();
    attach_spi_if_needed();
    attach_ble_if_needed();

    CFRunLoopTimerRef timer = CFRunLoopTimerCreate(kCFAllocatorDefault,
                                                   CFAbsoluteTimeGetCurrent() + 1.0,
                                                   1.0, 0, 0, on_housekeep_timer, NULL);
    CFRunLoopAddTimer(CFRunLoopGetMain(), timer, kCFRunLoopDefaultMode);

    printf("BALDUR_PEN_BRIDGE_READY spi=%d ble=%d krot=%d disp=%.0fx%.0f\n",
           g_spi_dev != NULL, g_ble_dev != NULL, g_kernel_rot,
           init_bounds.size.width, init_bounds.size.height);
    fflush(stdout);
    CFRunLoopRun();

    CFRunLoopRemoveTimer(CFRunLoopGetMain(), timer, kCFRunLoopDefaultMode);
    CFRelease(timer);
    on_ble_removed(NULL, 0, NULL);
    on_spi_removed(NULL, 0, NULL);
    return g_exit_code;
}

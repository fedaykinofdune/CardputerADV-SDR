/* CYD 2432S028R on-device receiver: three pages on a 320x240 touchscreen.
 *
 *   SPEC  spectrum + waterfall. Tap: marker on the nearest peak; hold:
 *         tune the centre there. Tap the frequency to type one.
 *   CHAN  Wi-Fi channel airtime survey (1-13), quietest of 1/6/11.
 *   HUNT  strongest-signal meter for finding a transmitter, with an
 *         optional sniffer tone on the speaker and a frequency lock.
 *
 * Page tabs sit in the status bar, the buttons along the bottom, MENU holds
 * the rest (display fixes, touch calibration, tone, backlight). The BOOT
 * button opens MENU too (hold it 3 s to recalibrate the touchscreen), in
 * case the touch layer is off. The RGB LED shows the strongest signal's
 * height above the noise. Like the other boards it runs in the command
 * loop's idle slot, one snapshot per frame, and stands aside while a host
 * holds the serial lease.
 *
 * The original ESP32 backend only has snapshot captures, so there is no
 * listen mode or scanner here (they need the S3's continuous IQ runs). */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cyd.h"
#include "esp_private/esp_gpio_reserve.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"

#define W CYD_LCD_W
#define H CYD_LCD_H
#define SH CYD_STRIP_H
#define STATUS_H 20
#define BODY_Y STATUS_H
#define BAR_Y 200
#define BAR_H (H - BAR_Y)
#define BODY_H (BAR_Y - BODY_Y)
#define SPEC_Y BODY_Y
#define SPEC_H 92
#define AXIS_Y (SPEC_Y + SPEC_H)
#define AXIS_H 10
#define WF_Y (AXIS_Y + AXIS_H)
#define WF_H (BAR_Y - WF_Y)
#define TAB_X 194
#define TAB_W 42
#define NBTN 6

#define FRAME_US 40000
#define POLL_US 12000
#define SAVE_US 3000000
#define SCALE_US 1000000
#define NOTE_US 3000000
#define LONG_US 600000
#define REPEAT_US 450000
#define REPEAT_EVERY_US 150000
#define BOOT_CAL_US 3000000
#define CAL_IDLE_US 30000000

#define BAND_MHZ 2442 /* 80 MHz span: 2404.5 - 2479.5 MHz, Wi-Fi channels 1-13 */
#define CHANNELS 13

enum { PAGE_SPEC, PAGE_CHAN, PAGE_HUNT, PAGES };
static const char *const page_names[PAGES] = {"SPEC", "CHAN", "HUNT"};
enum { UI_SPLASH, UI_RUN, UI_MENU, UI_KEYPAD, UI_CAL };
static const unsigned steps[] = {1, 2, 5, 10, 20};
#define NSTEPS 5
static const uint8_t backlights[] = {25, 50, 75, 100};

/* Persistent settings (NVS "cyd"/"cfg"). */
static struct {
    uint16_t freq;
    uint8_t span, step, page, avg, dc_fix, peak_hold, bw;
    int8_t gain; /* -1: hardware AGC */
    int8_t ref_db, range_db;
    uint8_t flip, invert, rgb, backlight, volume, tone;
} cfg = {BAND_MHZ, 0, 2, PAGE_SPEC, 2, 1, 1, 0, -1, -20, 70, 0, 1, 0, 3, 2, 0};

/* Touch calibration: screen = m * (a, b, 1) in unflipped coordinates. The
 * default is the CYD examples' mapping (TFT_eSPI rotation 1). */
static struct {
    uint32_t magic;
    float m[6];
} cal = {0, {320.0f / 3500, 0, -200 * 320.0f / 3500, 0, 240.0f / 3560, -240 * 240.0f / 3560}};
#define CAL_MAGIC 0x43594431u

static bool ok, auto_ref = true, paused, host_shown, dirty_all = true, dirty_bar, dirty_status, dirty_axis, dirty_view;
static int mode = UI_SPLASH;
static int64_t next_frame, save_at, next_scale, note_until, mode_since, next_poll;
static char note[40];
static float *bins, *cols, *peak, *scratch;
static float floor_db = -90, top_db = -90;
static int peak_bin;            /* strongest smoothed bin */
static float marker_mhz;        /* 0: no marker */
static unsigned view_centre;    /* view the smoothed data belongs to */
static uint8_t view_span;
static uint8_t wf[WF_H * W];
static unsigned wf_top;
static bool wf_clear = true;
static uint16_t lut[256];
static unsigned fails;
static int tone_steps = -1;
/* Survey. */
static uint32_t frames, busy_frames[CHANNELS];
static int64_t survey_us, survey_last;
static float live[CHANNELS];
/* Hunt. */
static float lock_mhz, level_db = -90, level_peak = -90;
/* Menu / keypad. */
static char entry[6];
static int confirm_item = -1;
static int pressed_btn = -1; /* bar button or overlay item drawn pressed */
/* Calibration. */
static int cal_step;
static float cal_raw[3][2];
static const int cal_xy[3][2] = {{32, 24}, {288, 120}, {160, 216}};

#define rgb565 sv_rgb
#define C_BG rgb565(0, 0, 0)
#define C_PANEL rgb565(10, 12, 24)
#define C_BAR rgb565(20, 24, 40)
#define C_BTN rgb565(28, 34, 56)
#define C_BTN_HI rgb565(60, 80, 140)
#define C_EDGE rgb565(60, 70, 100)
#define C_TEXT rgb565(230, 240, 255)
#define C_DIM rgb565(130, 140, 170)
#define C_GREEN rgb565(60, 255, 120)
#define C_YELLOW rgb565(255, 210, 0)
#define C_PINK rgb565(255, 80, 200)

/* ---------- display list: rectangles and text, rendered in strips ---------- */
typedef struct { int16_t x, y, w, h; uint16_t c; uint8_t text, scale; char s[48]; } op_t;
static op_t ops[112];
static int nops;
static void ops_reset(void) { nops = 0; }
static void op_rect(int x, int y, int w, int h, uint16_t c) {
    if (nops < (int)(sizeof(ops) / sizeof(ops[0])))
        ops[nops++] = (op_t){(int16_t)x, (int16_t)y, (int16_t)w, (int16_t)h, c, 0, 0, ""};
}
static void op_text(int x, int y, const char *s, uint16_t c, int scale) {
    if (nops >= (int)(sizeof(ops) / sizeof(ops[0]))) return;
    op_t *o = &ops[nops++];
    *o = (op_t){(int16_t)x, (int16_t)y, 0, (int16_t)(8 * scale), c, 1, (uint8_t)scale, ""};
    snprintf(o->s, sizeof(o->s), "%s", s);
}
/* Centred in a box of width w starting at x. */
static void op_text_c(int x, int w, int y, const char *s, uint16_t c, int scale) {
    op_text(x + (w - sv_text_w(s, scale)) / 2, y, s, c, scale);
}
static void op_button(int x, int y, int w, int h, bool hi) {
    op_rect(x, y, w, h, C_EDGE);
    op_rect(x + 1, y + 1, w - 2, h - 2, hi ? C_BTN_HI : C_BTN);
}

static void render_ops(uint16_t *b, int sy, int h) {
    for (int i = 0; i < nops; i++) {
        const op_t *o = &ops[i];
        if (o->text) {sv_text(b, W, h, o->x, o->y - sy, o->s, o->c, o->scale); continue;}
        int y0 = o->y > sy ? o->y : sy, y1 = o->y + o->h < sy + h ? o->y + o->h : sy + h;
        int x0 = o->x > 0 ? o->x : 0, x1 = o->x + o->w < W ? o->x + o->w : W;
        for (int y = y0; y < y1; y++)
            for (int x = x0; x < x1; x++) b[(y - sy) * W + x] = o->c;
    }
}

static void render(int y0, int y1, uint16_t bg) {
    for (int sy = y0; sy < y1; sy += SH) {
        int h = y1 - sy < SH ? y1 - sy : SH;
        uint16_t *b = cyd_lcd_strip();
        sv_fill(b, W, h, bg);
        render_ops(b, sy, h);
        cyd_lcd_blit(0, sy, W, h, b);
    }
}

static void say(const char *s) {
    snprintf(note, sizeof(note), "%s", s);
    note_until = esp_timer_get_time() + NOTE_US;
    dirty_status = true;
}
static void changed(void) { save_at = esp_timer_get_time() + SAVE_US; }

static float column_mhz(int x) { return sv_bin_mhz(view_centre, view_span, (x + 0.5f) * SV_BINS / W - 0.5f); }
static float mhz_column(float mhz) { return (sv_mhz_bin(view_centre, view_span, mhz) + 0.5f) * W / SV_BINS - 0.5f; }

/* ---------- status bar and buttons ---------- */
static unsigned view_freq(void) { return cfg.page == PAGE_CHAN ? BAND_MHZ : cfg.freq; }

static void draw_status(bool host) {
    char s[40];
    ops_reset();
    op_rect(0, 0, W, STATUS_H, C_BAR);
    snprintf(s, sizeof(s), "%u MHz", host ? sdr_local_freq() : view_freq());
    op_text(4, 2, s, host ? C_YELLOW : C_TEXT, 2);
    if (host) {
        op_text(110, 6, "USB host in control", C_YELLOW, 1);
    } else {
        int64_t now = esp_timer_get_time();
        if (now < note_until) op_text(104, 6, note, C_YELLOW, 1);
        else {
            s[0] = 0;
            if (cfg.page != PAGE_CHAN && view_centre && isfinite(bins[peak_bin]))
                snprintf(s, sizeof(s), "pk %.1f %.0f", sv_bin_mhz(view_centre, view_span, (float)peak_bin), bins[peak_bin]);
            op_text(104, 2, s, C_DIM, 1);
            char f[32] = "";
            if (paused) strcat(f, "HOLD ");
            if (cfg.bw) strcat(f, "BW20 ");
            if (cfg.tone) strcat(f, "TONE ");
            if (lock_mhz > 0 && cfg.page == PAGE_HUNT) strcat(f, "LOCK");
            op_text(104, 11, f, C_YELLOW, 1);
        }
        for (int i = 0; i < PAGES; i++) {
            int x = TAB_X + i * TAB_W;
            bool on = i == cfg.page;
            op_rect(x + 1, 2, TAB_W - 2, STATUS_H - 4, on ? C_BTN_HI : C_BTN);
            op_text_c(x, TAB_W, 6, page_names[i], on ? C_TEXT : C_DIM, 1);
        }
    }
    render(0, STATUS_H, C_BAR);
}

typedef struct { const char *label; char value[8]; bool on; } btn_t;
static void bar_buttons(btn_t b[NBTN]) {
    memset(b, 0, sizeof(btn_t) * NBTN);
    if (cfg.page == PAGE_CHAN) {
        b[0].label = "SURVEY"; strcpy(b[0].value, "RST");
        b[1].label = "VIEW"; strcpy(b[1].value, paused ? "HOLD" : "LIVE"); b[1].on = paused;
    } else {
        strcpy(b[0].value, "<");
        strcpy(b[1].value, ">");
        if (cfg.page == PAGE_SPEC) {
            b[2].label = "STEP"; snprintf(b[2].value, 8, "%uM", steps[cfg.step]);
            b[3].label = "SPAN"; snprintf(b[3].value, 8, "%uM", sv_spans[cfg.span].msps);
        } else {
            b[2].label = "LOCK"; strcpy(b[2].value, lock_mhz > 0 ? "ON" : "OFF"); b[2].on = lock_mhz > 0;
            b[3].label = "TONE"; strcpy(b[3].value, cfg.tone ? "ON" : "OFF"); b[3].on = cfg.tone;
        }
    }
    b[4].label = "GAIN";
    if (cfg.gain < 0) strcpy(b[4].value, "AGC");
    else snprintf(b[4].value, 8, "G%d", cfg.gain);
    strcpy(b[5].value, "MENU");
}

static void draw_bar(void) {
    btn_t b[NBTN];
    bar_buttons(b);
    ops_reset();
    for (int i = 0; i < NBTN; i++) {
        int x = i * W / NBTN, w = (i + 1) * W / NBTN - x;
        if (!b[i].label && !b[i].value[0]) continue;
        op_button(x + 1, BAR_Y + 2, w - 2, BAR_H - 3, pressed_btn == i || b[i].on);
        if (!b[i].label) {
            int sc = !strcmp(b[i].value, "<") || !strcmp(b[i].value, ">") ? 3 : 2;
            op_text_c(x, w, BAR_Y + (BAR_H - 8 * sc) / 2 + 1, b[i].value, C_TEXT, sc);
        } else {
            op_text_c(x, w, BAR_Y + 6, b[i].label, C_DIM, 1);
            int sc = sv_text_w(b[i].value, 2) <= w - 6 ? 2 : 1;
            op_text_c(x, w, BAR_Y + 18 + (sc == 1 ? 4 : 0), b[i].value, C_TEXT, sc);
        }
    }
    render(BAR_Y, H, C_BG);
}

/* ---------- SPEC page ---------- */
static int db_to_y(float db, int h) {
    float t = (cfg.ref_db - db) / cfg.range_db;
    int y = (int)(t * (h - 1));
    return y < 0 ? 0 : y > h - 1 ? h - 1 : y;
}

/* Spectrum trace into rows [sy, sy+h) of a panel of height ph at screen y py. */
static void trace(uint16_t *b, int py, int ph, int sy, int h, bool grid_on) {
    uint16_t grid = rgb565(30, 36, 50), fillc = rgb565(0, 70, 40), line = C_GREEN, pk = rgb565(255, 200, 0);
    int mx = marker_mhz > 0 ? (int)lroundf(mhz_column(marker_mhz)) : -1;
    int lx = lock_mhz > 0 && cfg.page == PAGE_HUNT ? (int)lroundf(mhz_column(lock_mhz)) : -1;
    for (int yy = 0; yy < h; yy++) {
        int y = sy + yy - py;
        bool hgrid = grid_on && y % 23 == 0;
        for (int x = 0; x < W; x++) b[yy * W + x] = hgrid || (grid_on && (x % 40 == 0 || x == W / 2)) ? grid : 0;
    }
    for (int x = 0; x < W; x++) {
        if (!isfinite(cols[x])) continue;
        int y = db_to_y(cols[x], ph), prev = x && isfinite(cols[x - 1]) ? db_to_y(cols[x - 1], ph) : y;
        int top = y < prev ? y : prev, bot = y < prev ? prev : y;
        for (int yy = 0; yy < h; yy++) {
            int yl = sy + yy - py;
            uint16_t *p = &b[yy * W + x];
            if (yl > bot) *p = fillc;
            if (yl >= top && yl <= bot) *p = line;
        }
        if (cfg.peak_hold && isfinite(peak[x])) {
            int yp = db_to_y(peak[x], ph) + py - sy;
            if (yp >= 0 && yp < h) b[yp * W + x] = pk;
        }
        if (x == mx || x == lx)
            for (int yy = 0; yy < h; yy++)
                if ((sy + yy) % 3 == 0) b[yy * W + x] = x == lx ? rgb565(255, 40, 40) : C_PINK;
    }
}

static void draw_spectrum(void) {
    char s[32];
    int mx = marker_mhz > 0 ? (int)lroundf(mhz_column(marker_mhz)) : -1;
    if (mx >= 0 && mx < W) {
        float lvl = cols[mx];
        snprintf(s, sizeof(s), "%.2f MHz %.0f dB", marker_mhz, lvl);
    }
    for (int sy = SPEC_Y; sy < SPEC_Y + SPEC_H; sy += SH) {
        int h = SPEC_Y + SPEC_H - sy < SH ? SPEC_Y + SPEC_H - sy : SH;
        uint16_t *b = cyd_lcd_strip();
        trace(b, SPEC_Y, SPEC_H, sy, h, true);
        if (mx >= 0 && mx < W) {
            int tw = sv_text_w(s, 1), tx = mx + 4 + tw > W ? mx - 4 - tw : mx + 4;
            sv_text(b, W, h, tx, SPEC_Y + 3 - sy, s, C_PINK, 1);
        }
        cyd_lcd_blit(0, sy, W, h, b);
    }
}

static void draw_axis(void) {
    char s[16];
    ops_reset();
    for (int i = 0; i < 5; i++) {
        int x = i * (W - 1) / 4;
        snprintf(s, sizeof(s), "%.0f", column_mhz(x));
        int tw = sv_text_w(s, 1), tx = i == 0 ? 0 : i == 4 ? W - tw : x - tw / 2;
        op_text(tx, AXIS_Y + 1, s, rgb565(160, 170, 190), 1);
    }
    snprintf(s, sizeof(s), "%d/%ddB", cfg.ref_db, cfg.range_db);
    op_text(95, AXIS_Y + 1, s, rgb565(90, 110, 90), 1);
    render(AXIS_Y, AXIS_Y + AXIS_H, C_BG);
}

static void draw_waterfall(void) {
    for (int sy = 0; sy < WF_H; sy += SH) {
        int h = WF_H - sy < SH ? WF_H - sy : SH;
        uint16_t *b = cyd_lcd_strip();
        for (int yy = 0; yy < h; yy++) {
            const uint8_t *row = wf + ((wf_top + sy + yy) % WF_H) * W;
            for (int x = 0; x < W; x++) b[yy * W + x] = lut[row[x]];
        }
        cyd_lcd_blit(0, WF_Y + sy, W, h, b);
    }
}

/* ---------- CHAN page ---------- */
static int best_channel(void) {
    static const int candidates[] = {1, 6, 11};
    int best = 1;
    for (int i = 0; i < 3; i++)
        if (busy_frames[candidates[i] - 1] < busy_frames[best - 1]) best = candidates[i];
    return best;
}

static void draw_chan(void) {
    char s[40];
    const int top = BODY_Y + 24, bars = 128, cw = 24, x0 = (W - CHANNELS * cw) / 2;
    int best = best_channel();
    ops_reset();
    if (frames) snprintf(s, sizeof(s), "Wi-Fi airtime   best of 1/6/11: ch%d", best);
    else snprintf(s, sizeof(s), "Wi-Fi airtime");
    op_text(6, BODY_Y + 6, s, C_TEXT, 1);
    snprintf(s, sizeof(s), "%lus", (unsigned long)(survey_us / 1000000));
    op_text(W - 6 - sv_text_w(s, 1), BODY_Y + 6, s, C_DIM, 1);
    for (int c = 0; c < CHANNELS; c++) {
        float air = frames ? (float)busy_frames[c] / frames : 0;
        int x = x0 + c * cw, bh = (int)(air * bars + 0.5f);
        if (air > 0 && bh < 1) bh = 1;
        uint16_t col = air < 0.2f ? rgb565(0, 200, 90) : air < 0.5f ? rgb565(240, 220, 0) : rgb565(255, 60, 0);
        op_rect(x + 3, top, cw - 6, bars, rgb565(16, 20, 30));
        op_rect(x + 3, top + bars - bh, cw - 6, bh, col);
        if (frames) op_rect(x + 3, top + bars - 1 - (int)(live[c] * (bars - 1) + 0.5f), cw - 6, 2, rgb565(255, 255, 255));
        snprintf(s, sizeof(s), "%d", c + 1);
        uint16_t lc = c + 1 == best && frames ? C_GREEN : (c == 0 || c == 5 || c == 10) ? C_TEXT : rgb565(110, 120, 140);
        op_text_c(x, cw, top + bars + 5, s, lc, 1);
        if (frames) {
            snprintf(s, sizeof(s), "%d", (int)(air * 100 + 0.5f));
            op_text_c(x, cw, top + bars + 16, s, rgb565(110, 120, 140), 1);
        }
    }
    render(BODY_Y, BAR_Y, C_BG);
}

/* ---------- HUNT page ---------- */
#define HUNT_SPEC_Y 136
#define HUNT_SPEC_H (BAR_Y - HUNT_SPEC_Y)
static void draw_hunt(void) {
    char s[32];
    float snr = level_db - floor_db;
    float mhz = lock_mhz > 0 ? lock_mhz : sv_bin_mhz(view_centre, view_span, (float)peak_bin);
    ops_reset();
    snprintf(s, sizeof(s), "%.0f", level_db);
    op_text(8, BODY_Y + 8, s, rgb565(255, 255, 255), 5);
    op_text(14 + sv_text_w(s, 5), BODY_Y + 32, "dBFS", C_DIM, 1);
    snprintf(s, sizeof(s), "%+.0f", snr);
    op_text(W - 8 - sv_text_w(s, 4) - 40, BODY_Y + 12, s, C_GREEN, 4);
    op_text(W - 44, BODY_Y + 30, "dB SNR", C_DIM, 1);
    snprintf(s, sizeof(s), "%s %.1f MHz", lock_mhz > 0 ? "lock" : "peak", mhz);
    op_text(8, BODY_Y + 56, s, lock_mhz > 0 ? C_PINK : C_TEXT, 2);
    int mw = W - 16;
    int bar = (int)(snr * mw / 50), pk = (int)((level_peak - floor_db) * mw / 50);
    bar = bar < 0 ? 0 : bar > mw ? mw : bar;
    pk = pk < 0 ? 0 : pk > mw - 2 ? mw - 2 : pk;
    op_rect(7, BODY_Y + 80, mw + 2, 26, rgb565(70, 80, 100));
    op_rect(8, BODY_Y + 81, mw, 24, C_BG);
    int g = mw / 3;
    if (bar) op_rect(8, BODY_Y + 81, bar < g ? bar : g, 24, rgb565(0, 200, 90));
    if (bar > g) op_rect(8 + g, BODY_Y + 81, bar < 2 * g ? bar - g : g, 24, rgb565(240, 220, 0));
    if (bar > 2 * g) op_rect(8 + 2 * g, BODY_Y + 81, bar - 2 * g, 24, rgb565(255, 60, 0));
    op_rect(8 + pk, BODY_Y + 81, 2, 24, rgb565(255, 255, 255));
    render(BODY_Y, HUNT_SPEC_Y, C_PANEL);
    for (int sy = HUNT_SPEC_Y; sy < BAR_Y; sy += SH) {
        int h = BAR_Y - sy < SH ? BAR_Y - sy : SH;
        uint16_t *b = cyd_lcd_strip();
        trace(b, HUNT_SPEC_Y, HUNT_SPEC_H, sy, h, false);
        cyd_lcd_blit(0, sy, W, h, b);
    }
}

/* ---------- overlays ---------- */
enum { M_PEAK, M_AVG, M_DC, M_BW, M_AUTO, M_HOLD, M_REFDN, M_REFUP, M_TONE, M_VOL,
       M_LIGHT, M_FLIP, M_INV, M_RGB, M_CAL, M_EXIT, M_ITEMS };
#define MENU_TOP 24
#define MENU_ROW 27
static void menu_label(int i, char *s, size_t n) {
    static const char *const avg[] = {"off", "low", "mid", "high"};
    switch (i) {
    case M_PEAK: snprintf(s, n, "Peak hold %s", cfg.peak_hold ? "ON" : "off"); break;
    case M_AVG: snprintf(s, n, "Average %s", avg[cfg.avg & 3]); break;
    case M_DC: snprintf(s, n, "DC fix %s", cfg.dc_fix ? "ON" : "off"); break;
    case M_BW: snprintf(s, n, "RF filter %s", cfg.bw ? "20M" : "auto"); break;
    case M_AUTO: snprintf(s, n, "Autoscale"); break;
    case M_HOLD: snprintf(s, n, "Freeze %s", paused ? "ON" : "off"); break;
    case M_REFDN: snprintf(s, n, "Ref -5 dB"); break;
    case M_REFUP: snprintf(s, n, "Ref +5 dB"); break;
    case M_TONE: snprintf(s, n, "Sniff tone %s", cfg.tone ? "ON" : "off"); break;
    case M_VOL: snprintf(s, n, "Volume %u/4", cfg.volume); break;
    case M_LIGHT: snprintf(s, n, "Backlight %u%%", backlights[cfg.backlight & 3]); break;
    case M_FLIP: snprintf(s, n, "Flip screen %s", cfg.flip ? "ON" : "off"); break;
    case M_INV: snprintf(s, n, "Invert %s", cfg.invert ? "ON" : "off"); break;
    case M_RGB: snprintf(s, n, "Colours %s", cfg.rgb ? "RGB" : "BGR"); break;
    case M_CAL: snprintf(s, n, "Touch calibrate"); break;
    case M_EXIT: snprintf(s, n, confirm_item == M_EXIT ? "Tap again: exit" : "Exit to Launcher"); break;
    }
}

static void draw_menu(void) {
    char s[24];
    ops_reset();
    op_rect(0, 0, W, STATUS_H, C_BAR);
    op_text(6, 2, "MENU", C_GREEN, 2);
    op_text(64, 6, "colour test:", C_DIM, 1);
    static const uint8_t bars[][3] = {{255, 0, 0}, {0, 255, 0}, {0, 0, 255}, {255, 255, 255}};
    for (int i = 0; i < 4; i++) op_rect(140 + i * 14, 5, 12, 10, rgb565(bars[i][0], bars[i][1], bars[i][2]));
    op_text(200, 6, "R G B W", C_DIM, 1);
    op_button(W - 64, 1, 62, STATUS_H - 2, pressed_btn == 100);
    op_text_c(W - 64, 62, 6, "CLOSE", C_TEXT, 1);
    for (int i = 0; i < M_ITEMS; i++) {
        int x = (i % 2) * (W / 2), y = MENU_TOP + (i / 2) * MENU_ROW;
        op_button(x + 2, y, W / 2 - 4, MENU_ROW - 3, pressed_btn == i || confirm_item == i);
        menu_label(i, s, sizeof(s));
        op_text(x + 10, y + 8, s, C_TEXT, 1);
    }
    render(0, H, C_PANEL);
}

static int menu_hit(int x, int y) {
    if (y < STATUS_H) return x >= W - 64 ? 100 : -1;
    if (y < MENU_TOP) return -1;
    int i = ((y - MENU_TOP) / MENU_ROW) * 2 + (x >= W / 2);
    return i < M_ITEMS ? i : -1;
}

static const char *const keys[16] = {"1", "2", "3", "DEL", "4", "5", "6", "CLR", "7", "8", "9", "ESC", "", "0", "", "OK"};
#define KEY_TOP 64
#define KEY_H 44
static void draw_keypad(void) {
    char s[24];
    ops_reset();
    op_rect(0, 0, W, STATUS_H, C_BAR);
    op_text(6, 2, "TUNE", C_GREEN, 2);
    op_text(64, 6, "100 - 6000 MHz", C_DIM, 1);
    op_rect(8, 26, W - 16, 32, rgb565(70, 80, 100));
    op_rect(9, 27, W - 18, 30, C_BG);
    snprintf(s, sizeof(s), "%s_ MHz", entry);
    op_text(16, 30, s, C_YELLOW, 3);
    for (int i = 0; i < 16; i++) {
        if (!keys[i][0]) continue;
        int x = (i % 4) * (W / 4), y = KEY_TOP + (i / 4) * KEY_H;
        op_button(x + 3, y + 2, W / 4 - 6, KEY_H - 4, pressed_btn == i);
        op_text_c(x, W / 4, y + 14, keys[i], C_TEXT, 2);
    }
    render(0, H, C_PANEL);
}

static int keypad_hit(int x, int y) {
    if (y < KEY_TOP) return -1;
    int i = ((y - KEY_TOP) / KEY_H) * 4 + x / (W / 4);
    return i < 16 && keys[i][0] ? i : -1;
}

static void draw_cal(void) {
    char s[64];
    ops_reset();
    op_text_c(0, W, 70, "Touch calibration", C_GREEN, 2);
    snprintf(s, sizeof(s), "Tap the centre of the cross (%d/3)", cal_step + 1);
    op_text_c(0, W, 96, s, C_TEXT, 1);
    op_text_c(0, W, 110, "a stylus or fingernail works best", C_DIM, 1);
    op_text_c(0, W, 140, "BOOT button: skip", C_DIM, 1);
    int cx = cal_xy[cal_step][0], cy = cal_xy[cal_step][1];
    op_rect(cx - 12, cy, 25, 1, C_YELLOW);
    op_rect(cx, cy - 12, 1, 25, C_YELLOW);
    op_rect(cx - 3, cy - 3, 7, 7, C_PINK);
    op_rect(cx - 1, cy - 1, 3, 3, C_BG);
    render(0, H, C_BG);
}

static void draw_splash(void) {
    ops_reset();
    op_text_c(0, W, 24, "ESP-SDR", C_GREEN, 3);
    op_text_c(0, W, 52, "Cheap Yellow Display", C_TEXT, 2);
    static const char *const lines[] = {
        "Tap the spectrum: marker on a signal",
        "Hold the spectrum: tune there",
        "Tap the MHz readout: type a frequency",
        "Tabs top right: SPEC  CHAN  HUNT",
        "BOOT button: menu (hold 3 s: touch cal)",
        "USB host apps (web viewer) still work",
    };
    for (int i = 0; i < 6; i++) op_text(20, 90 + i * 16, lines[i], i == 5 ? C_DIM : C_TEXT, 1);
    op_text_c(0, W, 204, "tap to start", C_YELLOW, 2);
    render(0, H, C_PANEL);
}

static void draw_host(void) {
    char s[32];
    ops_reset();
    op_text_c(0, W, 90, "USB host in control", C_YELLOW, 2);
    snprintf(s, sizeof(s), "%u MHz", sdr_local_freq());
    op_text_c(0, W, 120, s, C_TEXT, 2);
    op_text_c(0, W, 150, "back 5 s after the host lets go", C_DIM, 1);
    render(0, H, C_PANEL);
}

/* ---------- measurement ---------- */
static void hue(float t, uint8_t *r, uint8_t *g, uint8_t *b) {
    /* 0: blue, 0.33: green, 0.66: yellow, 1: red */
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    if (t < 0.33f) {float f = t / 0.33f; *r = 0; *g = (uint8_t)(255 * f); *b = (uint8_t)(255 * (1 - f));}
    else if (t < 0.66f) {float f = (t - 0.33f) / 0.33f; *r = (uint8_t)(255 * f); *g = 255; *b = 0;}
    else {float f = (t - 0.66f) / 0.34f; *r = 255; *g = (uint8_t)(255 * (1 - f)); *b = 0;}
}

/* Noise floor for the survey: the 10th percentile of the band. The median
 * lands inside the signals when channels 1, 6 and 11 are all on air. */
static float survey_floor(const float *db) {
    const int k = SV_BINS / 10;
    memcpy(scratch, db, SV_BINS * sizeof(float));
    for (int i = 0; i <= k; i++)
        for (int j = i + 1; j < SV_BINS; j++)
            if (scratch[j] < scratch[i]) {float t = scratch[i]; scratch[i] = scratch[j]; scratch[j] = t;}
    return scratch[k];
}

static void survey(const float *db) {
    int64_t now = esp_timer_get_time();
    const float busy_db = survey_floor(db) + 5;
    if (survey_last) survey_us += now - survey_last < 200000 ? now - survey_last : 200000;
    survey_last = now;
    frames++;
    for (int c = 0; c < CHANNELS; c++) {
        /* Mean power over the central 16 MHz of the 20 MHz channel. */
        float fc = 2412 + 5 * c;
        int a = (int)ceilf(sv_mhz_bin(BAND_MHZ, 0, fc - 8)), z = (int)floorf(sv_mhz_bin(BAND_MHZ, 0, fc + 8));
        if (a < 0) a = 0;
        if (z > SV_BINS - 1) z = SV_BINS - 1;
        float p = 0;
        for (int i = a; i <= z; i++) p += powf(10, db[i] / 10);
        bool busy = 10 * log10f(p / (z - a + 1)) > busy_db;
        busy_frames[c] += busy;
        live[c] += ((float)busy - live[c]) * 0.05f;
    }
}

static void reset_survey(void) {
    frames = 0;
    survey_us = survey_last = 0;
    memset(busy_frames, 0, sizeof(busy_frames));
    memset(live, 0, sizeof(live));
}

static void reset_view(void) {
    for (int i = 0; i < SV_BINS; i++) bins[i] = NAN;
    for (int x = 0; x < W; x++) cols[x] = peak[x] = NAN;
    wf_clear = true;
    next_scale = 0;
    survey_last = 0;
}

/* Sniffer tone: pitch follows the strongest signal's height above the
 * noise floor, in the DAC generator's ~130 Hz steps. */
static void tone_update(float snr) {
    int n = !cfg.tone || snr < 6 ? 0 : 2 + (int)((snr - 6) / 3);
    if (n > 23) n = 23;
    if (n != tone_steps) {tone_steps = n; cyd_tone(n * 130u, cfg.volume);}
}

static bool measure(void) {
    unsigned centre = view_freq();
    uint8_t span = cfg.page == PAGE_CHAN ? 0 : cfg.span;
    /* Every frame: a no-op when already there, and it undoes any retune a
     * host left behind. */
    sdr_local_tune(centre);
    if (centre != view_centre || span != view_span) {
        view_centre = centre; view_span = span;
        reset_view();
        if (lock_mhz > 0 && fabsf(lock_mhz - centre) > sv_spans[span].msps * 0.45f) lock_mhz = 0;
        dirty_all = true;
    }
    cyd_lcd_flush(); /* no LCD DMA while the RF dump owns its SRAM bank */
    const float *db = sv_measure(span, cfg.dc_fix);
    if (!db) {
        if (++fails >= 3) {say("capture failed"); cyd_led_set(255, 0, 0);}
        return false;
    }
    fails = 0;
    static const float alpha[] = {1.0f, 0.5f, 0.3f, 0.15f};
    float a = alpha[cfg.avg & 3];
    int top_bin = 0;
    peak_bin = 0;
    for (int i = 0; i < SV_BINS; i++) {
        bins[i] = isfinite(bins[i]) && a < 1 ? bins[i] + a * (db[i] - bins[i]) : db[i];
        if (db[i] > db[top_bin]) top_bin = i;
        if (bins[i] > bins[peak_bin]) peak_bin = i;
    }
    floor_db = sv_floor(db, SV_BINS, scratch);
    top_db = db[top_bin];
    if (cfg.page == PAGE_CHAN) survey(db);
    float lvl = top_db;
    if (lock_mhz > 0) {
        int c = (int)lroundf(sv_mhz_bin(centre, span, lock_mhz));
        lvl = -200;
        for (int i = c - 3; i <= c + 3; i++)
            if (i >= 0 && i < SV_BINS && db[i] > lvl) lvl = db[i];
    }
    level_db += (lvl - level_db) * 0.5f;
    level_peak = lvl > level_peak ? lvl : level_peak - 0.3f;
    int64_t now = esp_timer_get_time();
    if (auto_ref || (cfg.page != PAGE_SPEC && now >= next_scale)) {
        next_scale = now + SCALE_US;
        sv_autoscale(bins, SV_BINS, scratch, &cfg.ref_db, &cfg.range_db);
        if (auto_ref) {auto_ref = false; changed();}
        dirty_axis = true;
    }
    sv_resample_max(bins, SV_BINS, cols, W);
    for (int x = 0; x < W; x++) {
        if (!cfg.peak_hold || !isfinite(peak[x]) || cols[x] > peak[x]) peak[x] = cols[x];
        else peak[x] -= 0.15f; /* slow decay */
    }
    if (wf_clear) {memset(wf, 0, sizeof(wf)); wf_clear = false;}
    wf_top = (wf_top + WF_H - 1) % WF_H;
    uint8_t *row = wf + wf_top * W;
    float lo = cfg.ref_db - cfg.range_db;
    for (int x = 0; x < W; x++) {
        float t = (cols[x] - lo) / cfg.range_db * 255;
        row[x] = t < 0 ? 0 : t > 255 ? 255 : (uint8_t)t;
    }
    uint8_t r, g, b;
    float snr = (lock_mhz > 0 ? lvl : top_db) - floor_db;
    hue((snr - 6) / 34, &r, &g, &b);
    float dim = cfg.page == PAGE_HUNT ? 1.0f : snr < 6 ? 0.08f : 0.25f;
    cyd_led_set((uint8_t)(r * dim), (uint8_t)(g * dim), (uint8_t)(b * dim));
    tone_update(snr);
    return true;
}

/* ---------- actions ---------- */
static void retune(int mhz) {
    if (mhz < 100) mhz = 100;
    if (mhz > 6000) mhz = 6000;
    if ((unsigned)mhz == cfg.freq) return;
    cfg.freq = (uint16_t)mhz;
    dirty_status = true;
    changed();
}

static void set_gain_next(void) {
    unsigned gm = sdr_local_gain_max();
    if (!gm) cfg.gain = -1;
    else if (cfg.gain < 0) cfg.gain = (int8_t)(gm / 4);
    else if (cfg.gain >= (int)gm) cfg.gain = -1;
    else {int g = cfg.gain + (int)gm / 4; cfg.gain = (int8_t)(g > (int)gm - (int)gm / 8 ? (int)gm : g);}
    sdr_local_set_gain(cfg.gain);
    changed();
}

static void apply_panel(void) {
    const cyd_panel_t p = {.flip = cfg.flip, .invert = cfg.invert, .rgb = cfg.rgb};
    cyd_lcd_panel(&p);
}

static void open_mode(int m) {
    mode = m;
    mode_since = esp_timer_get_time();
    confirm_item = -1;
    pressed_btn = -1;
    dirty_all = true;
}

static void save_now(void) {
    nvs_handle_t h;
    if (nvs_open("cyd", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, "cfg", &cfg, sizeof(cfg)); nvs_commit(h); nvs_close(h);
    }
    save_at = 0;
}

static void menu_action(int i) {
    if (i == 100) {open_mode(UI_RUN); return;}
    if (i != M_EXIT) confirm_item = -1;
    switch (i) {
    case M_PEAK: cfg.peak_hold = !cfg.peak_hold; for (int x = 0; x < W; x++) peak[x] = NAN; break;
    case M_AVG: cfg.avg = (uint8_t)((cfg.avg + 1) & 3); break;
    case M_DC: cfg.dc_fix = !cfg.dc_fix; break;
    case M_BW: cfg.bw = !cfg.bw; sdr_local_set_bandwidth(cfg.bw ? 20 : 0); break;
    case M_AUTO: auto_ref = true; say("autoscale"); open_mode(UI_RUN); break;
    case M_HOLD: paused = !paused; break;
    case M_REFDN: if (cfg.ref_db > -120) cfg.ref_db = (int8_t)(cfg.ref_db - 5); wf_clear = true; break;
    case M_REFUP: if (cfg.ref_db < 20) cfg.ref_db = (int8_t)(cfg.ref_db + 5); wf_clear = true; break;
    case M_TONE: cfg.tone = !cfg.tone; tone_steps = -1; if (!cfg.tone) cyd_tone(0, 0); break;
    case M_VOL: cfg.volume = (uint8_t)(cfg.volume % 4 + 1); tone_steps = -1; break;
    case M_LIGHT: cfg.backlight = (uint8_t)((cfg.backlight + 1) & 3); cyd_backlight(backlights[cfg.backlight]); break;
    case M_FLIP: cfg.flip = !cfg.flip; apply_panel(); break;
    case M_INV: cfg.invert = !cfg.invert; apply_panel(); break;
    case M_RGB: cfg.rgb = !cfg.rgb; apply_panel(); break;
    case M_CAL: cal_step = 0; open_mode(UI_CAL); break;
    case M_EXIT:
        if (confirm_item != M_EXIT) {confirm_item = M_EXIT; break;}
        save_now();
        cyd_tone(0, 0);
        esp_restart(); /* Launcher shows its start screen on every boot */
        break;
    }
    changed();
}

static void keypad_action(int i) {
    size_t n = strlen(entry);
    const char *k = keys[i];
    if (k[0] >= '0' && k[0] <= '9' && !k[1]) {if (n < 4) {entry[n] = k[0]; entry[n + 1] = 0;}}
    else if (!strcmp(k, "DEL")) {if (n) entry[n - 1] = 0;}
    else if (!strcmp(k, "CLR")) entry[0] = 0;
    else if (!strcmp(k, "ESC")) open_mode(UI_RUN);
    else if (!strcmp(k, "OK")) {
        int f = atoi(entry);
        if (f >= 100 && f <= 6000) {
            if (cfg.page == PAGE_CHAN) cfg.page = PAGE_SPEC;
            retune(f);
            open_mode(UI_RUN);
        } else say("out of range");
    }
}

/* Marker on the strongest column within 6 px of the tap. */
static void place_marker(int x) {
    int best = x;
    for (int i = x - 6; i <= x + 6; i++)
        if (i >= 0 && i < W && isfinite(cols[i]) && (!isfinite(cols[best]) || cols[i] > cols[best])) best = i;
    marker_mhz = column_mhz(best);
    dirty_view = dirty_status = true;
}

static void bar_action(int i) {
    if (cfg.page == PAGE_CHAN) {
        if (i == 0) {reset_survey(); say("survey reset");}
        else if (i == 1) paused = !paused;
    } else switch (i) {
    case 0: retune((int)cfg.freq - (int)steps[cfg.step]); break;
    case 1: retune((int)cfg.freq + (int)steps[cfg.step]); break;
    case 2:
        if (cfg.page == PAGE_SPEC) cfg.step = (uint8_t)((cfg.step + 1) % NSTEPS);
        else {lock_mhz = lock_mhz > 0 ? 0 : sv_bin_mhz(view_centre, view_span, (float)peak_bin); level_peak = -200;}
        break;
    case 3:
        if (cfg.page == PAGE_SPEC) {cfg.span = (uint8_t)((cfg.span + 1) % SV_SPANS); auto_ref = true;}
        else {cfg.tone = !cfg.tone; tone_steps = -1; if (!cfg.tone) cyd_tone(0, 0);}
        break;
    }
    if (i == 4) set_gain_next();
    if (i == 5) {open_mode(UI_MENU); return;}
    dirty_bar = dirty_status = true;
    changed();
}

/* ---------- touch ---------- */
static bool touch_xy(int *x, int *y) {
    int a, b;
    if (!cyd_touch_raw(&a, &b)) return false;
    float fx = cal.m[0] * a + cal.m[1] * b + cal.m[2];
    float fy = cal.m[3] * a + cal.m[4] * b + cal.m[5];
    int ix = (int)lroundf(fx), iy = (int)lroundf(fy);
    if (cfg.flip) {ix = W - 1 - ix; iy = H - 1 - iy;}
    *x = ix < 0 ? 0 : ix > W - 1 ? W - 1 : ix;
    *y = iy < 0 ? 0 : iy > H - 1 ? H - 1 : iy;
    return true;
}

static struct {
    bool down, long_fired, repeating;
    int ups;
    int x, y;
    int64_t since, next_repeat;
} tp;

static int bar_hit(int x, int y) { return y >= BAR_Y ? x * NBTN / W : -1; }
static bool bar_repeats(int i) { return cfg.page != PAGE_CHAN && (i == 0 || i == 1); }

static void on_tap(int x, int y) {
    switch (mode) {
    case UI_SPLASH: open_mode(UI_RUN); return;
    case UI_MENU: {int i = menu_hit(x, y); if (i >= 0) menu_action(i); dirty_all = true; return;}
    case UI_KEYPAD: {int i = keypad_hit(x, y); if (i >= 0) keypad_action(i); dirty_all = true; return;}
    default: break;
    }
    if (y < STATUS_H) {
        if (x >= TAB_X) {
            int p = (x - TAB_X) / TAB_W;
            if (p >= PAGES) p = PAGES - 1;
            if (p != cfg.page) {cfg.page = (uint8_t)p; paused = false; dirty_all = true; changed();}
        } else if (x < 100 && cfg.page != PAGE_CHAN) {entry[0] = 0; open_mode(UI_KEYPAD);}
        return;
    }
    int b = bar_hit(x, y);
    if (b >= 0) {bar_action(b); return;}
    if (cfg.page == PAGE_SPEC && y < WF_Y + WF_H) {place_marker(x); return;}
    if (cfg.page == PAGE_HUNT && y >= HUNT_SPEC_Y) {
        place_marker(x);
        lock_mhz = marker_mhz; marker_mhz = 0; level_peak = -200; dirty_bar = dirty_status = dirty_view = true;
    }
}

static void on_long(int x, int y) {
    if (mode != UI_RUN || y < STATUS_H || y >= BAR_Y) return;
    if (cfg.page == PAGE_SPEC || (cfg.page == PAGE_HUNT && y >= HUNT_SPEC_Y)) {
        place_marker(x);
        char s[32];
        retune((int)lroundf(marker_mhz));
        snprintf(s, sizeof(s), "tuned to %u MHz", cfg.freq);
        say(s);
    }
}

static void set_pressed(int i) {
    if (i == pressed_btn) return;
    pressed_btn = i;
    if (mode == UI_RUN) dirty_bar = true;
    else dirty_all = true;
}

static void pressed_target(int x, int y) {
    if (mode == UI_MENU) set_pressed(menu_hit(x, y));
    else if (mode == UI_KEYPAD) set_pressed(keypad_hit(x, y));
    else if (mode == UI_RUN) set_pressed(bar_hit(x, y));
}

static void touch_poll(int64_t now) {
    if (now < next_poll) return;
    next_poll = now + POLL_US;
    int x, y;
    bool down = touch_xy(&x, &y);
    if (down) {
        tp.ups = 0;
        if (!tp.down) {
            tp.down = true; tp.long_fired = tp.repeating = false;
            tp.since = now; tp.x = x; tp.y = y;
            pressed_target(x, y);
            return;
        }
        /* Follow small slides; a long slide cancels the hold. */
        if (abs(x - tp.x) > 12 || abs(y - tp.y) > 12) tp.since = now;
        tp.x = x; tp.y = y;
        int b = mode == UI_RUN ? bar_hit(x, y) : -1;
        if (b >= 0 && bar_repeats(b)) {
            if (!tp.repeating && now - tp.since >= REPEAT_US) {tp.repeating = true; tp.next_repeat = now;}
            if (tp.repeating && now >= tp.next_repeat) {bar_action(b); tp.next_repeat = now + REPEAT_EVERY_US;}
        } else if (!tp.long_fired && now - tp.since >= LONG_US) {
            tp.long_fired = true;
            on_long(x, y);
        }
        return;
    }
    if (!tp.down) return;
    /* Resistive panels drop out for a sample now and then. */
    if (++tp.ups < 3) return;
    tp.down = false;
    set_pressed(-1);
    if (!tp.long_fired && !tp.repeating) on_tap(tp.x, tp.y);
}

/* ---------- calibration ---------- */
static float det3(float a, float b, float c, float d, float e, float f, float g, float h, float i) {
    return a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
}

static bool cal_solve(void) {
    float t[3][2];
    for (int k = 0; k < 3; k++) {
        t[k][0] = cfg.flip ? W - 1 - cal_xy[k][0] : cal_xy[k][0];
        t[k][1] = cfg.flip ? H - 1 - cal_xy[k][1] : cal_xy[k][1];
    }
    const float (*r)[2] = cal_raw;
    float d = det3(r[0][0], r[0][1], 1, r[1][0], r[1][1], 1, r[2][0], r[2][1], 1);
    if (fabsf(d) < 1e5f) return false; /* touches too close together */
    float m[6];
    for (int axis = 0; axis < 2; axis++) {
        float v0 = t[0][axis], v1 = t[1][axis], v2 = t[2][axis];
        m[axis * 3 + 0] = det3(v0, r[0][1], 1, v1, r[1][1], 1, v2, r[2][1], 1) / d;
        m[axis * 3 + 1] = det3(r[0][0], v0, 1, r[1][0], v1, 1, r[2][0], v2, 1) / d;
        m[axis * 3 + 2] = det3(r[0][0], r[0][1], v0, r[1][0], r[1][1], v1, r[2][0], r[2][1], v2) / d;
    }
    /* A panel spans most of the 12-bit range: the screen should take
     * 0.03-0.3 pixels per count along each axis. */
    float sx = fabsf(m[0]) + fabsf(m[1]), sy = fabsf(m[3]) + fabsf(m[4]);
    if (sx < 0.03f || sx > 0.3f || sy < 0.03f || sy > 0.3f) return false;
    memcpy(cal.m, m, sizeof(m));
    cal.magic = CAL_MAGIC;
    nvs_handle_t h;
    if (nvs_open("cyd", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, "cal", &cal, sizeof(cal)); nvs_commit(h); nvs_close(h);
    }
    return true;
}

/* Blocking per point: a press held still for ~0.2 s, averaged, then release. */
static void cal_step_run(int64_t now) {
    int a, b, n = 0;
    float sa = 0, sb = 0;
    if (!cyd_touch_raw(&a, &b)) {
        if (now - mode_since > CAL_IDLE_US) {say("no touch seen: defaults"); open_mode(UI_RUN);}
        return;
    }
    for (int i = 0; i < 24 && n < 16; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
        if (!cyd_touch_raw(&a, &b)) {if (i > 4) break; continue;}
        if (i < 6) continue; /* settle */
        sa += a; sb += b; n++;
    }
    if (n < 6) return;
    cal_raw[cal_step][0] = sa / n;
    cal_raw[cal_step][1] = sb / n;
    for (int up = 0, t = 0; up < 3 && t < 400; t++) {vTaskDelay(pdMS_TO_TICKS(15)); up = cyd_touch_raw(&a, &b) ? 0 : up + 1;}
    mode_since = esp_timer_get_time();
    if (++cal_step < 3) {dirty_all = true; return;}
    static int failed;
    if (cal_solve()) {failed = 0; say("touch calibrated"); open_mode(UI_RUN);}
    else if (++failed >= 3) {failed = 0; say("touch cal failed: defaults"); open_mode(UI_RUN);}
    else {say("calibration failed, again"); cal_step = 0; dirty_all = true;}
}

/* ---------- BOOT button ---------- */
static int64_t boot_at;
static void boot_poll(int64_t now) {
    bool d = cyd_boot_down();
    if (d && !boot_at) boot_at = now;
    if (d && boot_at && now - boot_at >= BOOT_CAL_US && mode != UI_CAL) {cal_step = 0; open_mode(UI_CAL); return;}
    if (!d && boot_at) {
        int64_t held = now - boot_at;
        boot_at = 0;
        if (held < 30000 || held >= BOOT_CAL_US) return;
        if (mode == UI_CAL) {say("calibration skipped"); open_mode(UI_RUN);}
        else open_mode(mode == UI_MENU ? UI_RUN : UI_MENU);
    }
}

/* ---------- entry points ---------- */
void board_ui_init(void) {
    /* Display, touch, LED, speaker, SD, LDR and BOOT pins stay out of the
     * host-controllable GPIO set. */
    esp_gpio_reserve(BIT64(0) | BIT64(2) | BIT64(4) | BIT64(5) | BIT64(12) | BIT64(13) | BIT64(14) | BIT64(15) |
                     BIT64(16) | BIT64(17) | BIT64(18) | BIT64(19) | BIT64(21) | BIT64(23) | BIT64(25) |
                     BIT64(26) | BIT64(32) | BIT64(33) | BIT64(34) | BIT64(36) | BIT64(39));
    bins = malloc(SV_BINS * sizeof(float));
    scratch = malloc(SV_BINS * sizeof(float));
    cols = malloc(W * sizeof(float));
    peak = malloc(W * sizeof(float));
    ok = sv_init() && bins && scratch && cols && peak;
    if (!ok) return;
    nvs_handle_t h;
    bool calibrated = false;
    if (nvs_open("cyd", NVS_READONLY, &h) == ESP_OK) {
        typeof(cfg) saved;
        size_t len = sizeof(cfg);
        if (nvs_get_blob(h, "cfg", &saved, &len) == ESP_OK && len == sizeof(cfg) && saved.span < SV_SPANS &&
            saved.step < NSTEPS && saved.page < PAGES && saved.freq >= 100 && saved.freq <= 6000 &&
            saved.range_db >= 20 && saved.volume >= 1 && saved.volume <= 4)
            cfg = saved;
        typeof(cal) c;
        len = sizeof(cal);
        if (nvs_get_blob(h, "cal", &c, &len) == ESP_OK && len == sizeof(cal) && c.magic == CAL_MAGIC) {
            cal = c;
            calibrated = true;
        }
        nvs_close(h);
    }
    reset_view();
    sv_waterfall_lut(lut);
    cyd_led_init();
    cyd_touch_init();
    const cyd_panel_t p = {.flip = cfg.flip, .invert = cfg.invert, .rgb = cfg.rgb};
    cyd_lcd_init(&p);
    sdr_local_tune(cfg.freq);
    if (cfg.gain >= 0) sdr_local_set_gain(cfg.gain);
    if (cfg.bw) sdr_local_set_bandwidth(20);
    if (!calibrated) {cal_step = 0; open_mode(UI_CAL); draw_cal();}
    else {open_mode(UI_SPLASH); draw_splash();}
    dirty_all = false;
    cyd_lcd_flush();
    cyd_backlight(backlights[cfg.backlight & 3]);
}

bool board_ui_step(bool host_active) {
    if (!ok) return false;
    int64_t now = esp_timer_get_time();
    if (save_at && now >= save_at) save_now();
    if (host_active) {
        if (!host_shown) {
            host_shown = true;
            cyd_tone(0, 0); tone_steps = -1;
            cyd_led_set(80, 0, 160);
            draw_host();
        }
        return false;
    }
    if (host_shown) {
        /* The host may have changed gain or filter: put the UI's back. */
        host_shown = false; reset_view(); dirty_all = true; next_frame = 0;
        sdr_local_set_gain(cfg.gain);
        sdr_local_set_bandwidth(cfg.bw ? 20 : 0);
    }
    boot_poll(now);
    if (mode == UI_CAL) {
        if (dirty_all) {dirty_all = false; draw_cal();}
        cal_step_run(now);
        return false;
    }
    touch_poll(now);
    if (mode == UI_SPLASH) {
        if (dirty_all) {dirty_all = false; draw_splash();}
        if (now - mode_since > 4000000) open_mode(UI_RUN);
        return false;
    }
    if (mode == UI_MENU || mode == UI_KEYPAD) {
        if (dirty_all) {dirty_all = false; mode == UI_MENU ? draw_menu() : draw_keypad();}
        if (tone_steps > 0) {cyd_tone(0, 0); tone_steps = -1;}
        return false;
    }
    if (dirty_bar) {dirty_bar = false; draw_bar();}
    if (now < next_frame) return false;
    next_frame = now + FRAME_US;
    bool fresh = !paused && measure();
    touch_poll(esp_timer_get_time());
    if (mode != UI_RUN) return true; /* a touch during the capture opened an overlay */
    bool redraw = fresh || dirty_all || dirty_view;
    if (dirty_all) {
        dirty_all = false; dirty_status = dirty_axis = true;
        draw_bar();
    }
    dirty_view = false;
    if (dirty_axis && cfg.page == PAGE_SPEC) {dirty_axis = false; draw_axis();}
    if (dirty_status || fresh || esp_timer_get_time() < note_until + FRAME_US) {dirty_status = false; draw_status(false);}
    if (!redraw) return false;
    if (cfg.page == PAGE_SPEC) {
        draw_spectrum();
        touch_poll(esp_timer_get_time());
        draw_waterfall();
    } else if (cfg.page == PAGE_CHAN) draw_chan();
    else draw_hunt();
    vTaskDelay(1);
    return true;
}

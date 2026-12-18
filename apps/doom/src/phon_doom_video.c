/*
 * Phon S40 DOOM Video Subsystem: Double-Buffered 240x160 -> Dual-Core USB CDC Renderer
 *
 * Core 0 renders into g_fb[g_draw_idx] via id Tech 1 and performs a zero-copy
 * pointer swap in I_FinishUpdate_e32().
 * Core 1 encodes and streams frames over Full-Speed USB CDC ACM (12 Mbps) in:
 *   Mode 0: 24-bit TrueColor UTF-8 Half-Block (120x80 px -> 120x40 chars) + delta skip
 *   Mode 1: 256-color ANSI Half-Block (120x80 px -> 120x40 chars) + delta skip
 *   Mode 2: Raw RLE binary stream ("PHDV") at full 240x160 for tools/doom_term.py
 *
 * Also drives S40 Red/White LED PWM feedback on pain/pickup palettes.
 * Pure C11 over phon_hal (zero vendor SDK includes).
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "phon/hal/led.h"
#include "phon/hal/os.h"
#include "phon/hal/pm.h"
#include "phon/hal/usb.h"

#include "doomdef.h"
#include "doomtype.h"
#include "i_system_e32.h"
#include "phon_doom_platform.h"

#define PHON_FB_W          240u
#define PHON_FB_H          160u
#define PHON_FB_BYTES      (PHON_FB_W * PHON_FB_H)

/* Terminal half-block output resolution: 120x80 px = 120 cols x 40 rows */
#define PHON_TERM_W        120u
#define PHON_TERM_H        80u
#define PHON_TERM_ROWS     (PHON_TERM_H / 2u)

static uint8_t  g_fb[PHON_FB_BYTES] __attribute__((aligned(4)));
static uint16_t g_present_pal[256] __attribute__((aligned(4)));
static uint16_t g_active_pal[256] __attribute__((aligned(4)));
static uint32_t g_pal_gen = 1u;
static uint32_t g_prev_pal_gen = 0u;

static volatile bool     g_frame_ready = false;
static volatile uint8_t  g_video_mode = 0u; /* 0=TrueColor, 1=256c, 2=PHDV binary */
static volatile bool     g_force_keyframe = true;

/* Core 1 delta-encoding previous palette-index state (120x80 x 1B = 9.6 KB) */
static uint8_t  g_prev_idx[PHON_TERM_W * PHON_TERM_H];
static bool     g_prev_valid = false;
static uint32_t g_frames_sent = 0u;
static volatile uint32_t g_frames_rendered = 0u;
static uint32_t g_fps_x10 = 0u;
static uint32_t g_fps_window_start_ms = 0u;
static uint32_t g_fps_window_frames = 0u;
static bool     g_cdc_was_open = false;

/* Line output staging buffer (kept static to stay well under -Wframe-larger-than=512) */
static uint8_t  g_tx_buf[2048];
static size_t   g_tx_pos = 0u;

static void tx_flush(void)
{
    if (g_tx_pos > 0u) {
        (void)phon_hal_usb_cdc_write(g_tx_buf, g_tx_pos);
        g_tx_pos = 0u;
    }
}

static void tx_push_bytes(const void *p, size_t n)
{
    const uint8_t *src = (const uint8_t *)p;
    while (n > 0u) {
        if (g_tx_pos >= sizeof(g_tx_buf)) {
            tx_flush();
        }
        size_t take = sizeof(g_tx_buf) - g_tx_pos;
        if (take > n) { take = n; }
        memcpy(&g_tx_buf[g_tx_pos], src, take);
        g_tx_pos += take;
        src += take;
        n -= take;
    }
}

static void tx_push_str(const char *s)
{
    tx_push_bytes(s, strlen(s));
}

static void tx_push_u8_dec(uint8_t v)
{
    char tmp[4];
    size_t n = 0u;
    if (v >= 100u) {
        tmp[n++] = (char)('0' + (v / 100u));
        v = (uint8_t)(v % 100u);
        tmp[n++] = (char)('0' + (v / 10u));
        tmp[n++] = (char)('0' + (v % 10u));
    } else if (v >= 10u) {
        tmp[n++] = (char)('0' + (v / 10u));
        tmp[n++] = (char)('0' + (v % 10u));
    } else {
        tmp[n++] = (char)('0' + v);
    }
    tx_push_bytes(tmp, n);
}

static inline uint8_t rgb15_r(uint16_t c) { return (uint8_t)(((c & 0x1Fu) * 255u) / 31u); }
static inline uint8_t rgb15_g(uint16_t c) { return (uint8_t)((((c >> 5) & 0x1Fu) * 255u) / 31u); }
static inline uint8_t rgb15_b(uint16_t c) { return (uint8_t)((((c >> 10) & 0x1Fu) * 255u) / 31u); }

static inline uint8_t rgb15_to_xterm256(uint16_t c)
{
    const uint32_t r5 = c & 0x1Fu;
    const uint32_t g5 = (c >> 5) & 0x1Fu;
    const uint32_t b5 = (c >> 10) & 0x1Fu;
    const uint32_t r6 = (r5 * 6u) >> 5;
    const uint32_t g6 = (g5 * 6u) >> 5;
    const uint32_t b6 = (b5 * 6u) >> 5;
    return (uint8_t)(16u + 36u * r6 + 6u * g6 + b6);
}

static void tx_cursor_move(uint8_t row1, uint8_t col1)
{
    tx_push_bytes("\x1b[", 2u);
    tx_push_u8_dec(row1);
    tx_push_bytes(";", 1u);
    tx_push_u8_dec(col1);
    tx_push_bytes("H", 1u);
}

static void render_ansi_frame(const uint8_t *fb, const uint16_t *pal, bool truecolor)
{
    const bool pal_changed = (g_prev_pal_gen != g_pal_gen);
    const bool full = g_force_keyframe || !g_prev_valid || pal_changed || ((g_frames_sent % 90u) == 0u);
    g_force_keyframe = false;
    g_prev_pal_gen = g_pal_gen;

    if (full) {
        tx_push_str("\x1b[?25l\x1b[?7l\x1b[H");
    }

    uint16_t cur_fg = 0xFFFFu;
    uint16_t cur_bg = 0xFFFFu;

    for (uint32_t tr = 0u; tr < PHON_TERM_ROWS; ++tr) {
        const uint32_t y_top = (tr * 2u) * 2u;       /* 0..156 in 240x160 */
        const uint32_t y_bot = (tr * 2u + 1u) * 2u;  /* 2..158 in 240x160 */
        const uint8_t *row_top = fb + y_top * PHON_FB_W;
        const uint8_t *row_bot = fb + y_bot * PHON_FB_W;
        uint8_t *prev_top = &g_prev_idx[(tr * 2u) * PHON_TERM_W];
        uint8_t *prev_bot = &g_prev_idx[(tr * 2u + 1u) * PHON_TERM_W];

        bool pen_positioned = full;
        if (full && tr > 0u) {
            tx_push_bytes("\x1b[0m\r\n", 6u);
            cur_fg = 0xFFFFu;
            cur_bg = 0xFFFFu;
        }

        for (uint32_t tx = 0u; tx < PHON_TERM_W; ++tx) {
            const uint32_t sx = tx * 2u;
            const uint8_t idx_top = row_top[sx];
            const uint8_t idx_bot = row_bot[sx];

            if (!full && prev_top[tx] == idx_top && prev_bot[tx] == idx_bot) {
                pen_positioned = false;
                continue;
            }
            prev_top[tx] = idx_top;
            prev_bot[tx] = idx_bot;

            const uint16_t c_top = pal[idx_top];
            const uint16_t c_bot = pal[idx_bot];

            if (!pen_positioned) {
                tx_cursor_move((uint8_t)(tr + 1u), (uint8_t)(tx + 1u));
                pen_positioned = true;
            }

            if (c_top == c_bot) {
                /* Same top & bottom color -> emit space with BG only (cuts ANSI bytes ~40% on floors/ceilings) */
                if (truecolor) {
                    if (c_bot != cur_bg) {
                        tx_push_bytes("\x1b[48;2;", 7u);
                        tx_push_u8_dec(rgb15_r(c_bot));
                        tx_push_bytes(";", 1u);
                        tx_push_u8_dec(rgb15_g(c_bot));
                        tx_push_bytes(";", 1u);
                        tx_push_u8_dec(rgb15_b(c_bot));
                        tx_push_bytes("m", 1u);
                        cur_bg = c_bot;
                    }
                } else {
                    const uint8_t b256 = rgb15_to_xterm256(c_bot);
                    if (b256 != cur_bg) {
                        tx_push_bytes("\x1b[48;5;", 7u);
                        tx_push_u8_dec(b256);
                        tx_push_bytes("m", 1u);
                        cur_bg = b256;
                    }
                }
                tx_push_bytes(" ", 1u);
                continue;
            }

            if (truecolor) {
                if (c_top != cur_fg) {
                    tx_push_bytes("\x1b[38;2;", 7u);
                    tx_push_u8_dec(rgb15_r(c_top));
                    tx_push_bytes(";", 1u);
                    tx_push_u8_dec(rgb15_g(c_top));
                    tx_push_bytes(";", 1u);
                    tx_push_u8_dec(rgb15_b(c_top));
                    tx_push_bytes("m", 1u);
                    cur_fg = c_top;
                }
                if (c_bot != cur_bg) {
                    tx_push_bytes("\x1b[48;2;", 7u);
                    tx_push_u8_dec(rgb15_r(c_bot));
                    tx_push_bytes(";", 1u);
                    tx_push_u8_dec(rgb15_g(c_bot));
                    tx_push_bytes(";", 1u);
                    tx_push_u8_dec(rgb15_b(c_bot));
                    tx_push_bytes("m", 1u);
                    cur_bg = c_bot;
                }
            } else {
                const uint8_t f256 = rgb15_to_xterm256(c_top);
                const uint8_t b256 = rgb15_to_xterm256(c_bot);
                if (f256 != cur_fg) {
                    tx_push_bytes("\x1b[38;5;", 7u);
                    tx_push_u8_dec(f256);
                    tx_push_bytes("m", 1u);
                    cur_fg = f256;
                }
                if (b256 != cur_bg) {
                    tx_push_bytes("\x1b[48;5;", 7u);
                    tx_push_u8_dec(b256);
                    tx_push_bytes("m", 1u);
                    cur_bg = b256;
                }
            }

            /* UTF-8 U+2580 UPPER HALF BLOCK (E2 96 80) */
            static const uint8_t k_half_block[3] = { 0xE2u, 0x96u, 0x80u };
            tx_push_bytes(k_half_block, 3u);
        }
    }

    /* Compact <=78-col status bar below frame (row 41; never wraps/scrolls) */
    tx_cursor_move((uint8_t)(PHON_TERM_ROWS + 1u), 1u);
    char status[96];
    const int sn = snprintf(status, sizeof(status),
        "\x1b[0;30;47m S40 DOOM | %u.%u FPS | Vol %u%% | Gyro:%s | G:Gyro +/-:Vol Q:BT \x1b[0m\x1b[K",
        (unsigned)(g_fps_x10 / 10u),
        (unsigned)(g_fps_x10 % 10u),
        (unsigned)phon_doom_audio_get_volume(),
        phon_doom_input_is_gyro_enabled() ? "ON" : "OFF");
    if (sn > 0) {
        const size_t n = ((size_t)sn < sizeof(status)) ? (size_t)sn : (sizeof(status) - 1u);
        tx_push_bytes(status, n);
    }
    tx_flush();
    g_prev_valid = true;
}

static void render_phdv_binary_frame(const uint8_t *fb, const uint16_t *pal, bool half_res)
{
    /* Binary framed packet for tools/doom_term.py:
     *   [4B "PHDV"][2B w][2B h][2B fps_x10][1B vol_pct][1B flags][512B RGB15 pal][RLE fb]
     * PackBits-style RLE: [0..127]=literal(n+1), [128..255]=repeat(257-b) of next byte.
     * Mode 2 sends 120x80 (~5 KB/frame -> 25-35 FPS, 1:1 with 120x40 terminal half-blocks).
     * Mode 3 sends full 240x160 (~22 KB/frame -> crisp hi-res). */
    const uint16_t out_w = half_res ? (uint16_t)PHON_TERM_W : (uint16_t)PHON_FB_W;
    const uint16_t out_h = half_res ? (uint16_t)PHON_TERM_H : (uint16_t)PHON_FB_H;
    const uint8_t flags = (uint8_t)((phon_doom_input_is_gyro_enabled() ? 1u : 0u) |
                                    ((phon_doom_get_active_bank_num() == 2u) ? 2u : 0u) |
                                    (((uint32_t)phon_doom_get_current_map() & 0x0Fu) << 2));
    uint8_t hdr[12] = {
        'P', 'H', 'D', 'V',
        (uint8_t)(out_w & 0xFFu), (uint8_t)(out_w >> 8),
        (uint8_t)(out_h & 0xFFu), (uint8_t)(out_h >> 8),
        (uint8_t)(g_fps_x10 & 0xFFu), (uint8_t)(g_fps_x10 >> 8),
        phon_doom_audio_get_volume(),
        flags
    };
    tx_push_bytes(hdr, sizeof(hdr));
    tx_push_bytes(pal, 256u * sizeof(uint16_t));

    if (!half_res) {
        size_t i = 0u;
        while (i < PHON_FB_BYTES) {
            size_t run = 1u;
            while ((i + run) < PHON_FB_BYTES && run < 128u && fb[i + run] == fb[i]) {
                run++;
            }
            if (run >= 3u) {
                const uint8_t pkt[2] = { (uint8_t)(257u - run), fb[i] };
                tx_push_bytes(pkt, 2u);
                i += run;
            } else {
                size_t lit = 1u;
                while ((i + lit) < PHON_FB_BYTES && lit < 128u) {
                    if ((i + lit + 2u) < PHON_FB_BYTES &&
                        fb[i + lit] == fb[i + lit + 1u] &&
                        fb[i + lit] == fb[i + lit + 2u]) {
                        break;
                    }
                    lit++;
                }
                const uint8_t tag = (uint8_t)(lit - 1u);
                tx_push_bytes(&tag, 1u);
                tx_push_bytes(&fb[i], lit);
                i += lit;
            }
        }
        static const uint8_t k_phde[4] = { 'P', 'H', 'D', 'E' };
        tx_push_bytes(k_phde, sizeof(k_phde));
        tx_flush();
        return;
    }

    /* Fast 120x80 (2x2 decimated) PackBits RLE row-by-row (zero extra RAM) */
    uint8_t row_buf[PHON_TERM_W];
    for (uint32_t y = 0u; y < PHON_TERM_H; ++y) {
        const uint8_t *src = fb + (y * 2u) * PHON_FB_W;
        for (uint32_t x = 0u; x < PHON_TERM_W; ++x) {
            row_buf[x] = src[x * 2u];
        }
        size_t i = 0u;
        while (i < PHON_TERM_W) {
            size_t run = 1u;
            while ((i + run) < PHON_TERM_W && run < 120u && row_buf[i + run] == row_buf[i]) {
                run++;
            }
            if (run >= 3u) {
                const uint8_t pkt[2] = { (uint8_t)(257u - run), row_buf[i] };
                tx_push_bytes(pkt, 2u);
                i += run;
            } else {
                size_t lit = 1u;
                while ((i + lit) < PHON_TERM_W && lit < 120u) {
                    if ((i + lit + 2u) < PHON_TERM_W &&
                        row_buf[i + lit] == row_buf[i + lit + 1u] &&
                        row_buf[i + lit] == row_buf[i + lit + 2u]) {
                        break;
                    }
                    lit++;
                }
                const uint8_t tag = (uint8_t)(lit - 1u);
                tx_push_bytes(&tag, 1u);
                tx_push_bytes(&row_buf[i], lit);
                i += lit;
            }
        }
    }
    static const uint8_t k_phde[4] = { 'P', 'H', 'D', 'E' };
    tx_push_bytes(k_phde, sizeof(k_phde));
    tx_flush();
}

void phon_doom_video_init(void)
{
    memset(g_fb, 0, sizeof(g_fb));
    memset(g_present_pal, 0, sizeof(g_present_pal));
    memset(g_active_pal, 0, sizeof(g_active_pal));
    g_pal_gen = 1u;
    g_prev_pal_gen = 0u;
    g_frame_ready = false;
    g_prev_valid = false;
    g_force_keyframe = true;
    g_frames_sent = 0u;
    g_frames_rendered = 0u;
    g_fps_x10 = 0u;
    g_fps_window_start_ms = phon_hal_uptime_ms();
    g_fps_window_frames = 0u;
}

void phon_doom_video_cycle_mode(void)
{
    phon_doom_video_set_mode((uint8_t)((g_video_mode + 1u) % 4u));
}

void phon_doom_video_set_mode(uint8_t mode)
{
    g_video_mode = (uint8_t)(mode % 4u);
    g_prev_valid = false;
    g_force_keyframe = true;
}

uint32_t phon_doom_video_get_frames_sent(void)     { return g_frames_sent; }
uint32_t phon_doom_video_get_frames_rendered(void) { return g_frames_rendered; }
uint32_t phon_doom_video_get_fps_x10(void)         { return g_fps_x10; }

void phon_doom_video_present(const uint8_t *fb_240x160, const uint16_t *pal_rgb15)
{
    (void)fb_240x160;
    const uint16_t *src_pal = (pal_rgb15 != NULL) ? pal_rgb15 : g_active_pal;
    if (memcmp(g_present_pal, src_pal, sizeof(g_present_pal)) != 0) {
        memcpy(g_present_pal, src_pal, sizeof(g_present_pal));
        g_pal_gen++;
    }

    /* LED feedback: analyze palette[0] tint for red pain or gold pickup flash */
    const uint16_t bg0 = g_present_pal[0];
    const uint8_t r0 = rgb15_r(bg0);
    const uint8_t g0 = rgb15_g(bg0);
    if (r0 > 40u && g0 < 30u) {
        phon_hal_led_set_pwm(9000u, 0u); /* Red damage flash */
    } else if (r0 > 35u && g0 > 30u) {
        phon_hal_led_set_pwm(0u, 8000u); /* White/gold pickup flash */
    } else {
        phon_hal_led_set_pwm(0u, 5000u); /* Clear 50% white alive glow */
    }

    g_frames_rendered++;
    g_frame_ready = true;
}

void phon_doom_video_core1_step(void)
{
    const bool open = phon_hal_usb_cdc_is_open();
    if (!open) {
        g_cdc_was_open = false;
        g_prev_valid = false;
        g_frame_ready = false;
        phon_hal_os_sleep_ms(20u);
        return;
    }
    if (!g_cdc_was_open) {
        g_cdc_was_open = true;
        g_prev_valid = false;
        g_force_keyframe = true;
    }
    if (!g_frame_ready) {
        phon_hal_delay_us(200u);
        phon_hal_os_yield();
        return;
    }

    g_frame_ready = false;
    const uint8_t mode = g_video_mode;
    if (mode == 0u) {
        render_ansi_frame(g_fb, g_present_pal, true);
    } else if (mode == 1u) {
        render_ansi_frame(g_fb, g_present_pal, false);
    } else if (mode == 2u) {
        render_phdv_binary_frame(g_fb, g_present_pal, true);
    } else {
        render_phdv_binary_frame(g_fb, g_present_pal, false);
    }

    g_frames_sent++;
    g_fps_window_frames++;
    const uint32_t now_ms = phon_hal_uptime_ms();
    const uint32_t dt = now_ms - g_fps_window_start_ms;
    if (dt >= 1000u) {
        g_fps_x10 = (g_fps_window_frames * 10000u) / dt;
        g_fps_window_frames = 0u;
        g_fps_window_start_ms = now_ms;
    }
}

/* -------------------------------------------------------------------------
 * id Tech 1 Video Hooks (i_system_e32.h)
 * ------------------------------------------------------------------------- */
void I_InitScreen_e32(void)
{
    phon_doom_video_init();
}

void I_CreateBackBuffer_e32(void) {}
int I_GetVideoWidth_e32(void)  { return SCREENWIDTH; }
int I_GetVideoHeight_e32(void) { return SCREENHEIGHT; }

unsigned short *I_GetBackBuffer(void)
{
    return (unsigned short *)(void *)g_fb;
}

unsigned short *I_GetFrontBuffer(void)
{
    return (unsigned short *)(void *)g_fb;
}

void I_SetPallete_e32(const unsigned short *pallete)
{
    if (pallete != NULL) {
        memcpy(g_active_pal, pallete, 256u * sizeof(uint16_t));
    }
}

void I_FinishUpdate_e32(const byte *srcBuffer, const unsigned short *pallete,
                        const unsigned int width, const unsigned int height)
{
    (void)width;
    (void)height;
    phon_hal_wdt_kick();
    phon_doom_video_present(srcBuffer, pallete);
    phon_hal_os_yield();
}

/*
 * JL7083F6 (br50) Real Differential Capless JL_AUDDAC, Cue Channel and JL_ANC HAL
 *
 * Initializes audio_common_init (XOSC + eFuse VBG trim), differential capless
 * dac_data (vcm_cap_en=0, DAC_MODE_DIFF=1, DAC_OUTPUT_LR), factory CFG_DAC_TRIM_INFO,
 * a dedicated stereo PCM cue cfifo channel (16-bit -> 24-bit Q23), and ANC switching.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "s40/hal/types.h"
#include "s40/hal/adc.h"
#include "s40/hal/pm.h"
#include "s40/hal/audio_hw.h"
#include "s40/hal/usb.h"

#include "app_config.h"
#include "system/includes.h"
#include "syscfg_id.h"
#include "media/includes.h"
#include "media/audio_general.h"
#include "audio_dac.h"
#include "audio_adc.h"
#include "asm/audio_common.h"
#include "asm/lpower_mem.h"
#include "effects/audio_eq.h"

#define S40_JL_EQ_MAX_BANDS       64u
#define S40_A2DP_RENDER_RATE_HZ    48000u
#define S40_CUE_CHUNK_FRAMES      64u
#define S40_CUE_DRAIN_TIMEOUT_MS   150u

extern void s40_br50_media_cfg_anchor(void);
extern struct audio_dac_hdl dac_hdl;
extern struct audio_adc_hdl adc_hdl;
extern struct audio_adc_private_param adc_private_param;

static struct dac_platform_data g_s40_dac_pdata = {
    .vcm_cap_en      = 0u, /* Capless differential S40 speaker topology */
    .power_on_mode   = 0u,
    .performance_mode = DAC_MODE_HIGH_PERFORMANCE,
    .hpvdd_sel       = DAC_HPVDD_18V,
    .l_ana_gain      = 3u,
    .r_ana_gain      = 3u,
    .dcc_level       = 14u,
    .bit_width       = DATA_BIT_WIDE_24BIT,
    .fade_en         = 1u,
    .fade_points     = 4u,
    .fade_volume     = 1u,
    .pa_isel0        = 4u,
    .pa_isel1        = 6u,
    .mute_delay_time = 20u,
    .mute_delay_isel = 1u,
    .fast_close      = 0u,
    .dma_buf_time_ms = 80u,
    .max_sample_rate = 96000u,
};

static bool g_dac_ready = false;

struct s40_dac_trace {
    int rc, queued_before, queued_after;
    unsigned peak, frames, out_frames, src_rate, dac_rate, bytes, hrp_before, hrp_after;
    u32 con0, con1, vol, daa0, daa1, daa2;
};

static OS_MUTEX g_dac_lock;
static struct s40_dac_trace g_dac_trace;
static bool g_dac_trace_pending;
static bool g_dac_shutting_down;
#define S40_CUE_PREFILL_FRAMES 1024u
static struct {
    struct audio_dac_channel ch;
    struct s40_dac_trace trace;
    uint32_t phase;
    uint32_t pending_sr_hz;
    size_t prefill_frames;
    int16_t prefill[S40_CUE_PREFILL_FRAMES * 2u];
    int dac_rate;
    bool blocking;
    bool open;
} g_cue;

void s40_br50_audio_poll_diag(void (*log_line)(const char *, ...))
{
    if (!g_dac_ready || !s40_hal_usb_cdc_is_open() ||
        os_mutex_pend(&g_dac_lock, 1) != 0) { return; }
    const bool pending = g_dac_trace_pending;
    const struct s40_dac_trace trace = g_dac_trace;
    g_dac_trace_pending = false;
    os_mutex_post(&g_dac_lock);
    if (!pending) { return; }

    log_line("[S40:DAC rc=%d frames=%u out_frames=%u rate=%u/%u peak=%u bytes=%u fifo=%d/%d hrp=%u/%u "
             "con0=%08x con1=%08x vol=%08x daa0=%08x daa1=%08x daa2=%08x]\n",
             trace.rc, trace.frames, trace.out_frames, trace.src_rate, trace.dac_rate,
             trace.peak, trace.bytes, trace.queued_before, trace.queued_after,
             trace.hrp_before, trace.hrp_after, trace.con0, trace.con1, trace.vol,
             trace.daa0, trace.daa1, trace.daa2);
}

void dac_power_on_hook(void)  { dev_mem_exit_low_power(DEV_DAC, DEV_MODE_PSD); }
void dac_power_off_hook(void) { dev_mem_enter_low_power(DEV_DAC, DEV_MODE_PSD); }
void audio_dac_ch_mute_notify(u8 mute_state, u8 step) { (void)mute_state; (void)step; }

extern void s40_boot_diag_stage(uint8_t stage, const char *label);

int s40_hal_audio_init_diff_dac(void)
{
    if (g_dac_ready) { return S40_OK; }
    s40_boot_diag_stage(10u, "audio_dac_init");
    s40_br50_media_cfg_anchor();
    JL_WL_AUD->CON0 = 1u;
    audio_general_init();
    (void)audio_eq_lib_init();
    audio_adc_init(&adc_hdl, &adc_private_param);

    audio_common_param_t common_param;
    memset(&common_param, 0, sizeof(common_param));
    /* ANC enables the CIC path only for an active hardware session. */
    common_param.cic.en           = 0u;
    common_param.cic.shift        = 15u;
    common_param.drc.bypass       = 1u;
    common_param.drc.threshold    = 1023u;
    common_param.drc.ratio        = 64u;
    common_param.drc.kneewidth    = 16u;
    common_param.drc.attack_time  = 3u;
    common_param.drc.release_time = 10u;
    common_param.vbg_trim_value   = efuse_get_audio_vbg_trim();
    if (common_param.vbg_trim_value == 0x1Fu) {
        common_param.vbg_trim_value = 20u;
    }
    common_param.vbg_i_trim_value = (u8)((JL_ADDA->ADDA_CON0 >> 25u) & 0x0Fu);
    if (common_param.vbg_i_trim_value == 0u) {
        common_param.vbg_i_trim_value = 8u;
    }
    common_param.clock_mode = AUDIO_COMMON_CLK_DIF_XOSC;
    audio_common_init(&common_param);
    audio_common_clock_open();

    const uint16_t hpvdd_mv = s40_hal_adc_read_hpvdd_mv();
    g_s40_dac_pdata.hpvdd_sel = (hpvdd_mv > 1500u) ? DAC_HPVDD_18V : DAC_HPVDD_12V;
    SFR(JL_ADDA->ADDA_CON0, 0, 1, 0);
    SFR(JL_ADDA->ADDA_CON0, 3, 1, 0);
    SFR(JL_ADDA->ADDA_CON0, 4, 3, 0);

    if (audio_dac_init(&dac_hdl, &g_s40_dac_pdata) != 0) {
        return S40_ERR_IO;
    }
    if (os_mutex_create(&g_dac_lock) != 0) { return S40_ERR_IO; }
    struct audio_dac_trim dac_trim = {0, 0, 0};
    if (syscfg_read(CFG_DAC_TRIM_INFO, &dac_trim, sizeof(dac_trim)) != (int)sizeof(dac_trim)) {
        const s16 fallback = (JL_SYSTEM->CHIP_VER >= 0xA3u && JL_SYSTEM->CHIP_VER < 0xACu) ? -850 : 0;
        dac_trim.left  = fallback;
        dac_trim.right = fallback;
    }
    (void)audio_dac_set_trim_value(&dac_hdl, &dac_trim);
    (void)audio_dac_set_sample_rate(&dac_hdl, S40_A2DP_RENDER_RATE_HZ);
    (void)audio_dac_set_analog_vol(&dac_hdl, 3u);
    (void)audio_dac_set_digital_vol(&dac_hdl, 16384u);
    g_dac_ready = true;
    s40_boot_diag_stage(11u, "audio_dac_ok");
    return S40_OK;
}

int s40_hal_audio_begin_cue(bool blocking)
{
    if (!g_dac_ready || os_mutex_pend(&g_dac_lock, blocking ? 0 : 1) != 0) { return S40_ERR_STATE; }
    if (g_dac_shutting_down) {
        os_mutex_post(&g_dac_lock);
        return S40_ERR_STATE;
    }
    memset(&g_cue, 0, sizeof(g_cue));
    g_cue.blocking = blocking;
    return S40_OK;
}

static int cue_open_channel(uint32_t sr_hz)
{
    s40_boot_diag_stage(14u, "cue_pcm_write");
    if (audio_dac_is_working(&dac_hdl) == 0) {
        (void)audio_dac_set_sample_rate(&dac_hdl, (int)sr_hz);
        (void)audio_dac_set_analog_vol(&dac_hdl, 3u);
        (void)audio_dac_set_digital_vol(&dac_hdl, 16384u);
    }
    g_cue.dac_rate = audio_dac_get_sample_rate(&dac_hdl);
    if (g_cue.dac_rate < 8000 || g_cue.dac_rate > 96000) { return S40_ERR_STATE; }
    /* Follow SDK audio_cvp_demo.c: new_channel -> set_attr -> channel_start (no premature dac_start) */
    if (audio_dac_new_channel(&dac_hdl, &g_cue.ch) != 0) { return S40_ERR_IO; }
    struct audio_dac_channel_attr attr = { .write_mode = WRITE_MODE_BLOCK, .delay_time = 75u, .protect_time = 8u };
    audio_dac_channel_set_attr(&g_cue.ch, &attr);
    (void)audio_dac_set_volume(&dac_hdl, 1u);
    audio_dac_channel_start(&g_cue.ch);
    (void)audio_dac_channel_fill_slience_frames(&g_cue.ch, 256);
    g_cue.trace.src_rate = sr_hz;
    g_cue.trace.dac_rate = (unsigned)g_cue.dac_rate;
    g_cue.trace.hrp_before = JL_AUDDAC->DAC_HRP;
    g_cue.open = true;
    return S40_OK;
}

static int cue_write_hw_pcm(const int16_t *stereo_lr, size_t frames, uint32_t sr_hz)
{
    static union {
        int16_t pcm16[S40_CUE_CHUNK_FRAMES * 2u];
        int32_t q23[S40_CUE_CHUNK_FRAMES * 2u];
    } buf;
    const bool is_24b = (g_s40_dac_pdata.bit_width == DATA_BIT_WIDE_24BIT);
    const unsigned frame_bytes = 2u * (is_24b ? sizeof(int32_t) : sizeof(int16_t));
    const int live_rate = audio_dac_get_sample_rate(&dac_hdl);
    if (live_rate >= 8000 && live_rate <= 96000 && live_rate != g_cue.dac_rate) { g_cue.dac_rate = live_rate; g_cue.phase = 0u; }
    const uint32_t dac_rate = (uint32_t)g_cue.dac_rate;
    size_t input_frame = 0u;
    g_cue.trace.frames += (unsigned)frames;
    while (input_frame < frames) {
        s40_hal_wdt_kick();
        size_t n = 0u;
        while (n < S40_CUE_CHUNK_FRAMES && input_frame < frames) {
            const size_t next = (input_frame + 1u < frames) ? input_frame + 1u : input_frame;
            const uint32_t fraction = g_cue.phase == 0u ? 0u : (g_cue.phase * 32768u) / dac_rate;
            for (size_t ch = 0u; ch < 2u; ch++) {
                const int32_t a = stereo_lr[input_frame * 2u + ch];
                const int32_t b = stereo_lr[next * 2u + ch];
                const int32_t sample = a + ((b - a) * (int32_t)fraction) / 32768;
                const unsigned magnitude = (unsigned)(sample < 0 ? -sample : sample);
                if (magnitude > g_cue.trace.peak) { g_cue.trace.peak = magnitude; }
                if (is_24b) { buf.q23[n * 2u + ch] = sample * 256; }
                else { buf.pcm16[n * 2u + ch] = (int16_t)sample; }
            }
            n++;
            g_cue.phase += sr_hz;
            while (g_cue.phase >= dac_rate) {
                g_cue.phase -= dac_rate;
                input_frame++;
            }
        }
        const uint8_t *src = is_24b ? (const uint8_t *)buf.q23 : (const uint8_t *)buf.pcm16;
        int rem = (int)(n * frame_bytes);
        for (uint8_t tries = 0u; rem > 0 && tries < 40u; tries++) {
            const int w = audio_dac_channel_write(&g_cue.ch, (void *)(uintptr_t)src, rem);
            if (w > 0) { src += w; rem -= w; g_cue.trace.bytes += (unsigned)w; }
            if (rem > 0) { s40_hal_delay_ms(5u); }
        }
        if (rem > 0) {
            g_cue.trace.rc = S40_ERR_IO;
            break;
        }
    }
    return g_cue.trace.rc;
}

void s40_hal_audio_end_cue(void)
{
    if (!g_cue.open && g_cue.prefill_frames > 0u && g_cue.trace.rc == S40_OK) {
        if (cue_open_channel(g_cue.pending_sr_hz) == S40_OK) {
            (void)cue_write_hw_pcm(g_cue.prefill, g_cue.prefill_frames, g_cue.pending_sr_hz);
        }
        g_cue.prefill_frames = 0u;
    }
    if (g_cue.open) {
        const bool is_24b = (g_s40_dac_pdata.bit_width == DATA_BIT_WIDE_24BIT);
        const unsigned frame_bytes = 2u * (is_24b ? sizeof(int32_t) : sizeof(int16_t));
        g_cue.trace.out_frames = g_cue.trace.bytes / frame_bytes;
        g_cue.trace.queued_before = audio_dac_channel_data_len(&g_cue.ch);
        g_cue.trace.hrp_after = JL_AUDDAC->DAC_HRP;
        g_cue.trace.con0 = JL_AUDDAC->DAC_CON0;
        g_cue.trace.con1 = JL_AUDDAC->DAC_CON1;
        g_cue.trace.vol = JL_AUDDAC->DAC_VL0;
        g_cue.trace.daa0 = JL_ADDA->DAA_CON0;
        g_cue.trace.daa1 = JL_ADDA->DAA_CON1;
        g_cue.trace.daa2 = JL_ADDA->DAA_CON2;
        if (g_cue.trace.rc == S40_OK) {
            (void)audio_dac_channel_fill_slience_frames(&g_cue.ch, 64);
            if (g_cue.blocking) {
                const uint32_t start = s40_hal_uptime_ms();
                while (audio_dac_channel_data_len(&g_cue.ch) > 0 &&
                       (s40_hal_uptime_ms() - start) < S40_CUE_DRAIN_TIMEOUT_MS) {
                    s40_hal_delay_ms(10u);
                }
            } else {
                s40_hal_delay_ms(45u);
            }
        }
        g_cue.trace.queued_after = audio_dac_channel_data_len(&g_cue.ch);
        if (g_cue.blocking && g_cue.trace.queued_after > 0) { g_cue.trace.rc = S40_ERR_IO; }
        audio_dac_channel_close(&g_cue.ch);
        g_dac_trace = g_cue.trace;
        g_dac_trace_pending = true;
        g_cue.open = false;
    }
    os_mutex_post(&g_dac_lock);
}

int s40_hal_audio_cue_queued_frames(void)
{
    if (!g_cue.open) { return (int)g_cue.prefill_frames; }
    const int len = audio_dac_channel_data_len(&g_cue.ch);
    return (len >= 0 && g_cue.dac_rate > 0) ? (int)(((int64_t)len * 48000) / g_cue.dac_rate) : -1;
}
int s40_hal_audio_write_cue_pcm(const int16_t *stereo_lr, size_t frames,
                                uint32_t sr_hz, bool blocking)
{
    (void)blocking;
    if ((stereo_lr == NULL && frames > 0u) || frames > SIZE_MAX / 2u ||
        sr_hz < 8000u || sr_hz > 96000u) {
        return S40_ERR_ARG;
    }
    if (frames == 0u) { return S40_OK; }
    if (g_cue.trace.rc != S40_OK) { return g_cue.trace.rc; }
    if (!g_cue.open) {
        g_cue.pending_sr_hz = sr_hz;
        const size_t space = S40_CUE_PREFILL_FRAMES - g_cue.prefill_frames;
        const size_t copy = (frames < space) ? frames : space;
        memcpy(&g_cue.prefill[g_cue.prefill_frames * 2u], stereo_lr, copy * 2u * sizeof(int16_t));
        g_cue.prefill_frames += copy;
        if (g_cue.prefill_frames < S40_CUE_PREFILL_FRAMES) { return S40_OK; }
        const int rc = cue_open_channel(sr_hz);
        if (rc != S40_OK) { g_cue.trace.rc = rc; return rc; }
        (void)cue_write_hw_pcm(g_cue.prefill, g_cue.prefill_frames, sr_hz);
        g_cue.prefill_frames = 0u;
        if (g_cue.trace.rc != S40_OK || copy == frames) { return g_cue.trace.rc; }
        stereo_lr += copy * 2u;
        frames -= copy;
    }
    return cue_write_hw_pcm(stereo_lr, frames, sr_hz);
}

int s40_br50_audio_shutdown(void)
{
    if (!g_dac_ready) { return S40_OK; }
    if (os_mutex_pend(&g_dac_lock, 0) != 0) { return S40_ERR_IO; }
    g_dac_shutting_down = true;
    (void)audio_dac_stop(&dac_hdl);
    (void)audio_dac_close(&dac_hdl);
    const bool closed = dac_hdl.analog_inited == 0u && dac_hdl.digital_inited == 0u;
    os_mutex_post(&g_dac_lock);
    return closed ? S40_OK : S40_ERR_IO;
}

uint32_t s40_hal_eq_output_rate(void)
{
    s40_eq_diag_t diag;
    return (s40_hal_eq_diagnostics(&diag) && diag.sample_rate_hz != 0u) ? diag.sample_rate_hz : S40_A2DP_RENDER_RATE_HZ;
}

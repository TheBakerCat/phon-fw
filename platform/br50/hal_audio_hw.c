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

#include "phon/hal/types.h"
#include "phon/hal/adc.h"
#include "phon/hal/pm.h"
#include "phon/hal/audio_hw.h"
#include "phon/hal/usb.h"
#if !PHON_APP_DOOM
#include "phon/services/smart_sleep.h"
#endif

#include "app_config.h"
#if PHON_ENABLE_BT
#include "a2dp_player.h"
#include "hfp_audio.h"
#endif
#include "clock_manager.h"
#include "system/includes.h"
#include "asm/power_interface.h"
#include "power/power_manage.h"
#include "syscfg_id.h"
#include "media/includes.h"
#include "media/audio_general.h"
#include "audio_dac.h"
#if PHON_ENABLE_ANC || PHON_ENABLE_AUDIO_CODECS
#include "audio_adc.h"
#include "effects/audio_eq.h"
#endif
#include "asm/audio_common.h"
#include "asm/lpower_mem.h"

#define PHON_JL_EQ_MAX_BANDS       64u
#define PHON_A2DP_RENDER_RATE_HZ    48000u
#define PHON_CUE_CHUNK_FRAMES      256u
#define PHON_CUE_DRAIN_TIMEOUT_MS   320u
#define PHON_CUE_DRAIN_NB_MS        220u

extern int phon_cues_play_sync_now(uint8_t id, bool blocking);

extern void phon_br50_media_cfg_anchor(void);
extern bool phon_fit_calib_is_running(void);
extern u8 anc_core_en_get(void);
extern struct audio_dac_hdl dac_hdl;
extern struct audio_adc_hdl adc_hdl;
extern struct audio_adc_private_param adc_private_param;

static struct dac_platform_data g_phon_dac_pdata = {
    .vcm_cap_en      = 0u, /* Capless differential S40 speaker topology */
    .power_on_mode   = 0u,
    .performance_mode = DAC_MODE_LOW_POWER,
    .hpvdd_sel       = DAC_HPVDD_18V,
    .l_ana_gain      = 3u,
    .r_ana_gain      = 3u,
    .dcc_level       = 14u,
#if PHON_APP_DOOM
    .bit_width       = DATA_BIT_WIDE_16BIT,
#else
    .bit_width       = DATA_BIT_WIDE_24BIT,
#endif
    .fade_en         = 1u,
    .fade_points     = 4u,
    .fade_volume     = 1u,
    .pa_isel0        = 4u,
    .pa_isel1        = 1u,
    .mute_delay_time = 20u,
    .mute_delay_isel = 1u,
    .fast_close      = 0u,
#if PHON_APP_DOOM
    .dma_buf_time_ms = 60u,
    .max_sample_rate = 24000u,
#else
    .dma_buf_time_ms = 80u,
    .max_sample_rate = 96000u,
#endif
};

static bool g_dac_ready = false;

struct phon_dac_trace {
    int rc, queued_before, queued_after;
    unsigned peak, frames, out_frames, src_rate, dac_rate, bytes, hrp_before, hrp_after;
    u32 con0, con1, vol, daa0, daa1, daa2;
};

static OS_MUTEX g_dac_lock;
static OS_SEM   g_cue_worker_sem;
static DEFINE_SPINLOCK(g_cue_q_lock);
static volatile uint8_t g_cue_pending_id;
static bool     g_cue_worker_ready;
static struct phon_dac_trace g_dac_trace;
static bool g_dac_trace_pending;
static bool g_dac_shutting_down;
static bool g_boot_cue_muted;
static volatile bool g_cue_active;
static bool g_cue_clk_held;

bool phon_br50_cue_is_active(void)
{
    return g_cue_active;
}

void phon_br50_audio_set_boot_cue_muted(bool muted)
{
    g_boot_cue_muted = muted;
}
#define PHON_CUE_PREFILL_FRAMES 1024u
static struct {
    struct audio_dac_channel ch;
    struct phon_dac_trace trace;
    uint32_t phase;
    uint32_t skip_in;
    uint32_t pending_sr_hz;
    size_t prefill_frames;
    int16_t *prefill;
    int16_t prev_lr[2];
    int dac_rate;
    bool has_prev;
    bool blocking;
    bool open;
} g_cue;

#if !PHON_APP_DOOM
static void phon_cue_worker_task(void *priv)
{
    (void)priv;
    for (;;) {
        if (os_sem_pend(&g_cue_worker_sem, 0) != 0) { continue; }
        for (;;) {
            uint8_t id = 0u;
            spin_lock(&g_cue_q_lock);
            id = g_cue_pending_id;
            g_cue_pending_id = 0u;
            spin_unlock(&g_cue_q_lock);
            if (id == 0u || g_dac_shutting_down) { break; }
            (void)phon_cues_play_sync_now(id, true);
        }
    }
}
#endif

bool phon_hal_audio_dispatch_async_cue(uint8_t cue_id)
{
#if PHON_APP_DOOM
    (void)cue_id;
    return false;
#else
    if (g_boot_cue_muted || g_dac_shutting_down) { return true; }
    if (!g_cue_worker_ready || cue_id == 0u) { return false; }
    spin_lock(&g_cue_q_lock);
    g_cue_pending_id = cue_id;
    spin_unlock(&g_cue_q_lock);
    os_sem_post(&g_cue_worker_sem);
    return true;
#endif
}

void phon_br50_audio_poll_diag(void (*log_line)(const char *, ...))
{
    if (!g_dac_ready || !phon_hal_usb_cdc_is_open() ||
        os_mutex_pend(&g_dac_lock, 1) != 0) { return; }
    const bool pending = g_dac_trace_pending;
    const struct phon_dac_trace trace = g_dac_trace;
    g_dac_trace_pending = false;
    os_mutex_post(&g_dac_lock);
    if (!pending) { return; }

    log_line("[PHON:DAC rc=%d frames=%u out_frames=%u rate=%u/%u peak=%u bytes=%u fifo=%d/%d hrp=%u/%u "
             "con0=%08x con1=%08x vol=%08x daa0=%08x daa1=%08x daa2=%08x]\n",
             trace.rc, trace.frames, trace.out_frames, trace.src_rate, trace.dac_rate,
             trace.peak, trace.bytes, trace.queued_before, trace.queued_after,
             trace.hrp_before, trace.hrp_after, trace.con0, trace.con1, trace.vol,
             trace.daa0, trace.daa1, trace.daa2);
}

void dac_power_on_hook(void)  { dev_mem_exit_low_power(DEV_DAC, DEV_MODE_PSD); }
void dac_power_off_hook(void) { dev_mem_enter_low_power(DEV_DAC, DEV_MODE_PSD); }
void audio_dac_ch_mute_notify(u8 mute_state, u8 step) { (void)mute_state; (void)step; }

extern void phon_boot_diag_stage(uint8_t stage, const char *label);

int phon_hal_audio_init_diff_dac(void)
{
    if (g_dac_ready) { return PHON_OK; }
    phon_boot_diag_stage(10u, "audio_dac_init");
    phon_br50_media_cfg_anchor();
    JL_WL_AUD->CON0 = 1u;
    audio_general_init();
#if PHON_ENABLE_AUDIO_CODECS
    (void)audio_eq_lib_init();
#endif
#if PHON_ENABLE_ANC || PHON_ENABLE_AUDIO_CODECS
    audio_adc_init(&adc_hdl, &adc_private_param);
#endif

    audio_common_param_t common_param;
    memset(&common_param, 0, sizeof(common_param));
    /* Keep DAC CIC permanently enabled from boot with exact ANC_SR_375K dividers
     * matching audio_anc_run(): master fb_clk_div=7 (375 kHz), relative ff/sz_clk_div=0,
     * cic.shift=15 -> exact 0 dB unity gain before audio_anc_run() ever executes. */
    common_param.ff_clk_div       = 0u;
    common_param.fb_clk_div       = 7u;
    common_param.sz_clk_div       = 0u;
    common_param.cic.en           = 1u;
    common_param.cic.scale        = 0u;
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

    const uint16_t hpvdd_mv = phon_hal_adc_read_hpvdd_mv();
    g_phon_dac_pdata.hpvdd_sel = (hpvdd_mv > 1500u) ? DAC_HPVDD_18V : DAC_HPVDD_12V;
    SFR(JL_ADDA->ADDA_CON0, 0, 1, 0);
    SFR(JL_ADDA->ADDA_CON0, 3, 1, 0);
    SFR(JL_ADDA->ADDA_CON0, 4, 3, 0);

    if (audio_dac_init(&dac_hdl, &g_phon_dac_pdata) != 0) {
        return PHON_ERR_IO;
    }
    audio_common_anc_clock_open();
    audio_common_dac_cic_update();
    if (os_mutex_create(&g_dac_lock) != 0) { return PHON_ERR_IO; }
#if !PHON_APP_DOOM
    if (!g_cue_worker_ready && os_sem_create(&g_cue_worker_sem, 0) == 0) {
        if (task_create(phon_cue_worker_task, NULL, "phon_cue") == 0) {
            g_cue_worker_ready = true;
        }
    }
#else
    (void)g_cue_worker_sem;
    (void)g_cue_q_lock;
    (void)g_cue_pending_id;
    (void)g_cue_worker_ready;
#endif
    struct audio_dac_trim dac_trim = {0, 0, 0};
    if (syscfg_read(CFG_DAC_TRIM_INFO, &dac_trim, sizeof(dac_trim)) != (int)sizeof(dac_trim)) {
        const s16 fallback = (JL_SYSTEM->CHIP_VER >= 0xA3u && JL_SYSTEM->CHIP_VER < 0xACu) ? -850 : 0;
        dac_trim.left  = fallback;
        dac_trim.right = fallback;
    }
    (void)audio_dac_set_trim_value(&dac_hdl, &dac_trim);
#if PHON_APP_DOOM
    (void)audio_dac_set_sample_rate(&dac_hdl, 22050);
#else
    (void)audio_dac_set_sample_rate(&dac_hdl, PHON_A2DP_RENDER_RATE_HZ);
#endif
    (void)audio_dac_set_analog_vol(&dac_hdl, 3u);
    (void)audio_dac_set_digital_vol(&dac_hdl, 16384u);
    (void)audio_dac_set_volume(&dac_hdl, 1u);
    g_dac_ready = true;
    phon_boot_diag_stage(11u, "audio_dac_ok");
    return PHON_OK;
}

int phon_hal_audio_begin_cue(bool blocking)
{
    if (g_boot_cue_muted) { return PHON_ERR_STATE; }
    if (!g_dac_ready || os_mutex_pend(&g_dac_lock, blocking ? 0 : 1) != 0) { return PHON_ERR_STATE; }
    if (g_dac_shutting_down) {
        os_mutex_post(&g_dac_lock);
        return PHON_ERR_STATE;
    }
    if (g_cue.prefill != NULL) {
        free(g_cue.prefill);
    }
    memset(&g_cue, 0, sizeof(g_cue));
    g_cue.prefill = (int16_t *)zalloc(PHON_CUE_PREFILL_FRAMES * 2u * sizeof(int16_t));
    g_cue.blocking = blocking;
    g_cue_active = true;
    if (!g_cue_clk_held) {
        clock_alloc("phon_cue", 96000000u);
        /* clock_refurbish() posts to app_core taskq when called from phon_cue, which
         * polling app_core does not pump; boost sys clock directly if clamped low. */
        if (clk_get("sys") < 96000000u) {
            (void)clk_set_api("sys", 120000000u);
        }
        g_cue_clk_held = true;
    }
    return PHON_OK;
}

static int cue_open_channel(uint32_t sr_hz)
{
    phon_boot_diag_stage(14u, "cue_pcm_write");
    if (audio_dac_is_working(&dac_hdl) == 0) {
        (void)audio_dac_set_sample_rate(&dac_hdl, (int)sr_hz);
        (void)audio_dac_set_analog_vol(&dac_hdl, 3u);
        (void)audio_dac_set_digital_vol(&dac_hdl, 16384u);
        (void)audio_dac_set_volume(&dac_hdl, 1u);
    }
    g_cue.dac_rate = audio_dac_get_sample_rate(&dac_hdl);
    if (g_cue.dac_rate < 8000 || g_cue.dac_rate > 96000) { return PHON_ERR_STATE; }
    /* Follow SDK audio_cvp_demo.c: new_channel -> set_attr -> channel_start (no premature dac_start) */
    if (audio_dac_new_channel(&dac_hdl, &g_cue.ch) != 0) { return PHON_ERR_IO; }
#if PHON_APP_DOOM
    struct audio_dac_channel_attr attr = { .write_mode = WRITE_MODE_BLOCK, .delay_time = 40u, .protect_time = 8u };
    audio_dac_channel_set_attr(&g_cue.ch, &attr);
    audio_dac_channel_start(&g_cue.ch);
    (void)audio_dac_channel_fill_slience_frames(&g_cue.ch, 512);
#else
    struct audio_dac_channel_attr attr = { .write_mode = WRITE_MODE_BLOCK, .delay_time = 80u, .protect_time = 8u };
    audio_dac_channel_set_attr(&g_cue.ch, &attr);
    audio_dac_channel_start(&g_cue.ch);
    (void)audio_dac_channel_fill_slience_frames(&g_cue.ch, 1440);
#endif
    (void)audio_dac_set_protect_time(&dac_hdl, 8);
    g_cue.trace.src_rate = sr_hz;
    g_cue.trace.dac_rate = (unsigned)g_cue.dac_rate;
    g_cue.trace.hrp_before = JL_AUDDAC->DAC_HRP;
    g_cue.open = true;
    return PHON_OK;
}

static int cue_write_hw_pcm(const int16_t *stereo_lr, size_t frames, uint32_t sr_hz)
{
    static union {
        int16_t pcm16[PHON_CUE_CHUNK_FRAMES * 2u];
        int32_t q23[PHON_CUE_CHUNK_FRAMES * 2u];
    } buf;
    const bool is_24b = (g_phon_dac_pdata.bit_width == DATA_BIT_WIDE_24BIT);
    const unsigned frame_bytes = 2u * (is_24b ? sizeof(int32_t) : sizeof(int16_t));
    const int live_rate = audio_dac_get_sample_rate(&dac_hdl);
    if (live_rate >= 8000 && live_rate <= 96000 && live_rate != g_cue.dac_rate) {
        g_cue.dac_rate = live_rate;
        g_cue.phase    = 0u;
        g_cue.skip_in  = 0u;
        g_cue.has_prev = false;
    }
    const uint32_t dac_rate = (uint32_t)g_cue.dac_rate;
    const bool direct_rate = (sr_hz == dac_rate);
    const uint32_t step_q15 = direct_rate ? 32768u
                                          : (uint32_t)((((uint64_t)sr_hz << 15u) + (dac_rate >> 1u)) / dac_rate);
    size_t input_frame = 0u;
    g_cue.trace.frames += (unsigned)frames;
    if (!direct_rate && frames > 0u) {
        if (!g_cue.has_prev) {
            g_cue.prev_lr[0] = stereo_lr[0];
            g_cue.prev_lr[1] = stereo_lr[1];
            g_cue.has_prev   = true;
            g_cue.phase      = 0u;
            g_cue.skip_in    = 0u;
            input_frame      = 1u;
        } else if (g_cue.skip_in > 0u) {
            const size_t avail = frames - input_frame;
            const size_t s = (g_cue.skip_in < avail) ? (size_t)g_cue.skip_in : avail;
            g_cue.prev_lr[0] = stereo_lr[(input_frame + s - 1u) * 2u];
            g_cue.prev_lr[1] = stereo_lr[(input_frame + s - 1u) * 2u + 1u];
            input_frame     += s;
            g_cue.skip_in   -= (uint32_t)s;
        }
    }
    while (input_frame < frames) {
        phon_hal_wdt_kick();
        size_t n = 0u;
        if (direct_rate) {
            const size_t rem_in = frames - input_frame;
            n = (rem_in < PHON_CUE_CHUNK_FRAMES) ? rem_in : PHON_CUE_CHUNK_FRAMES;
            for (size_t i = 0u; i < n * 2u; i++) {
                const int32_t sample = stereo_lr[input_frame * 2u + i];
                const unsigned magnitude = (unsigned)(sample < 0 ? -sample : sample);
                if (magnitude > g_cue.trace.peak) { g_cue.trace.peak = magnitude; }
                if (is_24b) { buf.q23[i] = sample * 256; }
                else { buf.pcm16[i] = (int16_t)sample; }
            }
            input_frame += n;
        } else {
            while (n < PHON_CUE_CHUNK_FRAMES && input_frame < frames) {
                const int32_t frac = (int32_t)(g_cue.phase & 0x7FFFu);
                for (size_t ch = 0u; ch < 2u; ch++) {
                    const int32_t a = g_cue.prev_lr[ch];
                    const int32_t b = stereo_lr[input_frame * 2u + ch];
                    const int32_t sample = a + (((b - a) * frac) >> 15);
                    const unsigned magnitude = (unsigned)(sample < 0 ? -sample : sample);
                    if (magnitude > g_cue.trace.peak) { g_cue.trace.peak = magnitude; }
                    if (is_24b) { buf.q23[n * 2u + ch] = sample * 256; }
                    else { buf.pcm16[n * 2u + ch] = (int16_t)sample; }
                }
                n++;
                g_cue.phase += step_q15;
                const uint32_t adv = g_cue.phase >> 15u;
                g_cue.phase &= 0x7FFFu;
                if (adv > 0u) {
                    const size_t avail = frames - input_frame;
                    if (adv <= avail) {
                        g_cue.prev_lr[0] = stereo_lr[(input_frame + adv - 1u) * 2u];
                        g_cue.prev_lr[1] = stereo_lr[(input_frame + adv - 1u) * 2u + 1u];
                        input_frame     += (size_t)adv;
                    } else {
                        g_cue.prev_lr[0] = stereo_lr[(frames - 1u) * 2u];
                        g_cue.prev_lr[1] = stereo_lr[(frames - 1u) * 2u + 1u];
                        g_cue.skip_in    = adv - (uint32_t)avail;
                        input_frame      = frames;
                    }
                }
            }
        }
        if (n == 0u) { break; }
        const uint8_t *src = is_24b ? (const uint8_t *)buf.q23 : (const uint8_t *)buf.pcm16;
        int rem = (int)(n * frame_bytes);
        const uint8_t max_tries = g_cue.blocking ? 25u : 3u;
        for (uint8_t tries = 0u; rem > 0 && tries < max_tries; tries++) {
            const int w = audio_dac_channel_write(&g_cue.ch, (void *)(uintptr_t)src, rem);
            if (w > 0) { src += w; rem -= w; g_cue.trace.bytes += (unsigned)w; }
            if (rem > 0) {
                if (!cpu_in_irq() && !cpu_irq_disabled()) { (void)os_time_dly(1); }
                else { phon_hal_delay_ms(2u); }
            }
        }
        if (rem > 0) {
            g_cue.trace.rc = PHON_ERR_IO;
            break;
        }
    }
    if (direct_rate && frames > 0u) {
        g_cue.prev_lr[0] = stereo_lr[(frames - 1u) * 2u];
        g_cue.prev_lr[1] = stereo_lr[(frames - 1u) * 2u + 1u];
        g_cue.has_prev   = true;
    }
    return g_cue.trace.rc;
}

static __attribute__((noinline)) void cue_ramp_down_on_abort(bool is_24b, unsigned frame_bytes)
{
    /* Best-effort 32-frame linear ramp-down to zero on mid-cue I/O abort to prevent a pop. */
    union {
        int16_t pcm16[32u * 2u];
        int32_t q23[32u * 2u];
    } ramp;
    for (unsigned i = 0u; i < 32u; ++i) {
        const int32_t scale = (int32_t)(31u - i);
        const int16_t l = (int16_t)(((int32_t)g_cue.prev_lr[0] * scale) / 32);
        const int16_t r = (int16_t)(((int32_t)g_cue.prev_lr[1] * scale) / 32);
        if (is_24b) {
            ramp.q23[i * 2u]      = (int32_t)l << 8;
            ramp.q23[i * 2u + 1u] = (int32_t)r << 8;
        } else {
            ramp.pcm16[i * 2u]      = l;
            ramp.pcm16[i * 2u + 1u] = r;
        }
    }
    (void)audio_dac_channel_write(&g_cue.ch, &ramp, (int)(32u * frame_bytes));
    (void)audio_dac_channel_fill_slience_frames(&g_cue.ch, 128);
}

void phon_hal_audio_end_cue(void)
{
    if (!g_cue.open && g_cue.prefill != NULL && g_cue.prefill_frames > 0u && g_cue.trace.rc == PHON_OK) {
        if (cue_open_channel(g_cue.pending_sr_hz) == PHON_OK) {
            (void)cue_write_hw_pcm(g_cue.prefill, g_cue.prefill_frames, g_cue.pending_sr_hz);
        }
        g_cue.prefill_frames = 0u;
    }
    if (g_cue.prefill != NULL) {
        free(g_cue.prefill);
        g_cue.prefill = NULL;
    }
    if (g_cue.open) {
        const bool is_24b = (g_phon_dac_pdata.bit_width == DATA_BIT_WIDE_24BIT);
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
        if (g_cue.trace.rc == PHON_OK) {
            (void)audio_dac_channel_fill_slience_frames(&g_cue.ch, 384);
            const uint32_t limit = g_cue.blocking ? PHON_CUE_DRAIN_TIMEOUT_MS : PHON_CUE_DRAIN_NB_MS;
            const uint32_t start = phon_hal_uptime_ms();
            while (audio_dac_channel_data_len(&g_cue.ch) > 0 &&
                   (phon_hal_uptime_ms() - start) < limit) {
                if (!cpu_in_irq() && !cpu_irq_disabled()) { (void)os_time_dly(1); }
                else { phon_hal_delay_ms(5u); }
            }
        } else if (g_cue.has_prev && (g_cue.prev_lr[0] != 0 || g_cue.prev_lr[1] != 0)) {
            cue_ramp_down_on_abort(is_24b, frame_bytes);
        }
        g_cue.trace.queued_after = audio_dac_channel_data_len(&g_cue.ch);
        if (g_cue.blocking && g_cue.trace.queued_after > 0) { g_cue.trace.rc = PHON_ERR_IO; }
        audio_dac_channel_close(&g_cue.ch);
        g_dac_trace = g_cue.trace;
        g_dac_trace_pending = true;
        g_cue.open = false;
    }
    g_cue_active = false;
    if (g_cue_clk_held) {
        clock_free("phon_cue");
        g_cue_clk_held = false;
    }
    os_mutex_post(&g_dac_lock);
}

int phon_hal_audio_cue_queued_frames(void)
{
    if (!g_cue.open) { return (int)g_cue.prefill_frames; }
    const int len = audio_dac_channel_data_len(&g_cue.ch);
    return (len >= 0 && g_cue.dac_rate > 0) ? (int)(((int64_t)len * 48000) / g_cue.dac_rate) : -1;
}

int phon_hal_audio_write_cue_pcm(const int16_t *stereo_lr, size_t frames,
                                uint32_t sr_hz, bool blocking)
{
    (void)blocking;
    if ((stereo_lr == NULL && frames > 0u) || frames > SIZE_MAX / 2u ||
        sr_hz < 8000u || sr_hz > 96000u) {
        return PHON_ERR_ARG;
    }
    if (frames == 0u) { return PHON_OK; }
    if (g_cue.trace.rc != PHON_OK) { return g_cue.trace.rc; }
    if (!g_cue.open) {
        if (g_cue.prefill != NULL) {
            g_cue.pending_sr_hz = sr_hz;
            const size_t space = PHON_CUE_PREFILL_FRAMES - g_cue.prefill_frames;
            const size_t copy = (frames < space) ? frames : space;
            memcpy(&g_cue.prefill[g_cue.prefill_frames * 2u], stereo_lr, copy * 2u * sizeof(int16_t));
            g_cue.prefill_frames += copy;
            if (g_cue.prefill_frames < PHON_CUE_PREFILL_FRAMES) { return PHON_OK; }
            const int rc = cue_open_channel(sr_hz);
            if (rc != PHON_OK) { g_cue.trace.rc = rc; return rc; }
            (void)cue_write_hw_pcm(g_cue.prefill, g_cue.prefill_frames, sr_hz);
            g_cue.prefill_frames = 0u;
            free(g_cue.prefill);
            g_cue.prefill = NULL;
            if (g_cue.trace.rc != PHON_OK || copy == frames) { return g_cue.trace.rc; }
            stereo_lr += copy * 2u;
            frames -= copy;
        } else {
            const int rc = cue_open_channel(sr_hz);
            if (rc != PHON_OK) { g_cue.trace.rc = rc; return rc; }
        }
    }
    return cue_write_hw_pcm(stereo_lr, frames, sr_hz);
}

int phon_br50_audio_shutdown(void)
{
    if (!g_dac_ready) { return PHON_OK; }
    if (os_mutex_pend(&g_dac_lock, 0) != 0) { return PHON_ERR_IO; }
    g_dac_shutting_down = true;
    (void)audio_dac_stop(&dac_hdl);
    (void)audio_dac_close(&dac_hdl);
    const bool closed = dac_hdl.analog_inited == 0u && dac_hdl.digital_inited == 0u;
    os_mutex_post(&g_dac_lock);
    return closed ? PHON_OK : PHON_ERR_IO;
}

void phon_hal_audio_set_volume_pct(uint8_t pct)
{
    if (!g_dac_ready) { return; }
    if (pct > 100u) { pct = 100u; }
    const u16 dvol = (u16)(((u32)pct * 16384u) / 100u);
    (void)audio_dac_set_digital_vol(&dac_hdl, dvol);
}

#if PHON_ENABLE_AUDIO_CODECS
extern uint32_t phon_br50_peq_live_rate(void);
extern bool phon_br50_uac_is_active(void);
#endif
#if PHON_ENABLE_BT
extern bool phon_br50_lea_is_enabled(void);
extern bool phon_br50_lea_is_cis_streaming(void);
extern bool phon_br50_lea_is_bis_streaming(void);
#endif

uint32_t phon_hal_eq_output_rate(void)
{
#if PHON_ENABLE_AUDIO_CODECS
    return phon_br50_peq_live_rate();
#else
    return g_dac_ready ? (uint32_t)audio_dac_get_sample_rate(&dac_hdl) : 0u;
#endif
}

static u8 phon_audio_lp_idle_query(void)
{
#if PHON_APP_DOOM
    return (!g_dac_ready && !g_cue_active) ? 1u : 0u;
#else
    if (!g_dac_ready ||
        g_cue_active ||
        audio_dac_is_working(&dac_hdl) != 0u ||
        phon_br50_a2dp_is_active() ||
        phon_br50_hfp_is_active() ||
        phon_br50_uac_is_active() ||
        phon_br50_lea_is_enabled() ||
        phon_br50_lea_is_cis_streaming() ||
        phon_br50_lea_is_bis_streaming() ||
        phon_fit_calib_is_running() ||
        phon_smart_sleep_get_tier() < PHON_PWR_LAYFLAT_STANDBY ||
        phon_smart_sleep_get_wear_state() != PHON_WEAR_ON_DESK) {
        return 0u;
    }
    return 1u;
#endif
}

static enum LOW_POWER_LEVEL phon_audio_lp_level_query(void)
{
    /* Always stay in LIGHT_SLEEP (24 MHz XOSC kept warm, wake <1.5 ms vs 19.0 ms
     * P11_LPTMR0 window) — deep SLEEP XOSC recalibration overruns pdown.c:354. */
    return LOW_POWER_MODE_LIGHT_SLEEP;
}

REGISTER_LP_TARGET(phon_audio_lp_target) = {
    .name    = "phon_audio",
    .level   = phon_audio_lp_level_query,
    .is_idle = phon_audio_lp_idle_query,
};

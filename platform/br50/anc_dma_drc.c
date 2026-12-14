/* 4-ch 46.875 kHz ANC DMA SPSC ring, per-channel fade gains, and anti-shock DRC. */
#include "anc_backend.h"

#include <stdlib.h>
#include <string.h>

#include "system/includes.h"
#include "system/malloc.h"
#include "asm/audio_common.h"
#include "clock_manager.h"
#include "media/anc.h"
#include "phon/dsp/smart_anc_dsp.h"
#include "phon/hal/audio_hw.h"
#include "phon/hal/types.h"
#include "phon/services/anc_mgr.h"
#include "phon/services/smart_anc.h"

#define ANC_FULL_GAIN        16384u
#define ANC_TRANS_MAX_GAIN   24576u
#define ANC_FADE_ALL        (AUDIO_ANC_FADE_CH_LFF | AUDIO_ANC_FADE_CH_LFB | \
                             AUDIO_ANC_FADE_CH_RFF | AUDIO_ANC_FADE_CH_RFB)
#define ANC_DMA_IRQ_POINTS   512u
#define ANC_DMA_IRQ_WORDS    (ANC_DMA_IRQ_POINTS * 4u / 2u * 2u)
#define ANC_DMA_CIC8_FRAMES  (ANC_DMA_IRQ_POINTS / 8u)
#define ANC_DMA_RING_FRAMES  1024u
#define ANC_DMA_RING_MASK    (ANC_DMA_RING_FRAMES - 1u)

extern void icsd_common_ancdma_4ch_cic8(int *r_ptr, s16 *__wptr_dma1_h, s16 *__wptr_dma1_l,
                                         s16 *__wptr_dma2_h, s16 *__wptr_dma2_l, u16 inpoints);

/* CPU-only SPSC ring (~21.85 ms @ 46.875 kHz = 8 KiB heap, >2x 10 ms app_core tick);
 * DMA ping-pong buffer (8 KiB) is allocated separately in physical RAM0 via phy_malloc(). */
typedef struct {
    int16_t ring[4][ANC_DMA_RING_FRAMES];
} phon_anc_ring_mem_t;

static int *g_dma_irq_buf;
static phon_anc_ring_mem_t *g_ring_mem;
static int16_t g_isr_cic[4][ANC_DMA_CIC8_FRAMES];
/* C11 __atomic_* emits lockset on pi32v2 and faults inside anc_isr. */
static volatile uint32_t g_ring_w;
static volatile uint32_t g_ring_r;
static volatile bool g_dma_active;
static bool g_dma_handler_registered;
static bool g_anc_clk_held;
static bool g_fit_clk_held;

typedef struct {
    bool configured;
    bool enabled;
    uint16_t threshold;
    uint8_t ratio;
} anc_drc_cfg_t;

static anc_drc_cfg_t g_drc_req;
static anc_drc_cfg_t g_drc_applied;

static uint16_t g_ch_req[4], g_ch_applied[4], g_ch_start[4];
static uint32_t g_curve_ms;
static uint8_t g_curve_dir; /* 0=idle, 1=out, 2=in */
static bool g_ch_override;
static const uint16_t k_scurve_q14[9] = { 0u, 624u, 2400u, 5058u, 8192u, 11326u, 13984u, 15760u, 16384u };
static const u8 g_fade_ch[4] = {
    AUDIO_ANC_FADE_CH_LFF, AUDIO_ANC_FADE_CH_LFB,
    AUDIO_ANC_FADE_CH_RFF, AUDIO_ANC_FADE_CH_RFB,
};

static uint16_t scurve_q14(uint32_t dt, uint32_t dur)
{
    if (dt >= dur) { return 16384u; }
    uint32_t p = (dt * 8u << 8u) / dur, i = p >> 8u, f = p & 255u;
    if (i >= 8u) { return 16384u; }
    return (uint16_t)(k_scurve_q14[i] + ((((int32_t)k_scurve_q14[i + 1u] - (int32_t)k_scurve_q14[i]) * (int32_t)f) >> 8));
}

static void anc_dma_isr(void)
{
    int *irq_buf = g_dma_irq_buf;
    phon_anc_ring_mem_t *rmem = g_ring_mem;
    if (!g_dma_active || irq_buf == NULL || rmem == NULL) { return; }
    int *cur_ptr = irq_buf + ((1 - anc_dma_done_ppflag()) * 2 * (int)ANC_DMA_IRQ_POINTS);
    icsd_common_ancdma_4ch_cic8(cur_ptr, g_isr_cic[0], g_isr_cic[1],
                                g_isr_cic[2], g_isr_cic[3], ANC_DMA_IRQ_POINTS);
    const uint32_t w = g_ring_w;
    const uint32_t r = g_ring_r;
    if (ANC_DMA_RING_FRAMES - (w - r) < ANC_DMA_CIC8_FRAMES) { return; }
    for (uint32_t i = 0u; i < ANC_DMA_CIC8_FRAMES; ++i) {
        const uint32_t slot = (w + i) & ANC_DMA_RING_MASK;
        for (unsigned ch = 0u; ch < 4u; ++ch) {
            rmem->ring[ch][slot] = g_isr_cic[ch][i];
        }
    }
    __asm__ volatile("csync" ::: "memory");
    g_ring_w = w + ANC_DMA_CIC8_FRAMES;
}

bool phon_br50_anc_dma_is_active(void)
{
    return g_dma_active;
}

/*
 * E1 power gating: only run the 4-ch 46.875 kHz ANC DMA ISR + 128 MHz clock
 * floor when a real adaptive/analysis consumer needs live mic frames.
 * Plain fixed ANC and Transparency run purely in JL_ANC silicon hardware.
 */
static bool anc_dma_consumer_active(void)
{
    if (phon_fit_calib_is_running()) {
        return true;
    }
    const phon_anc_mode_t mode = phon_anc_get_mode();
    if (mode == PHON_ANC_OFF) {
        return false;
    }
    if (mode == PHON_ANC_ADAPTIVE) {
        return true;
    }
    phon_smart_anc_cfg_t cfg;
    phon_smart_anc_get_cfg(&cfg);
    if (mode == PHON_ANC_TRANSPARENCY) {
        return (cfg.speak_to_chat_en != 0u) ||
               (cfg.wind_mode == PHON_WIND_AUTO) ||
               (cfg.hood_mode == PHON_HOOD_AUTO);
    }
    return (cfg.wind_mode == PHON_WIND_AUTO) ||
           (cfg.hood_mode == PHON_HOOD_AUTO) ||
           (cfg.hum_en != 0u) ||
           (cfg.speak_to_chat_en != 0u);
}

void anc_dma_force_stop_hw(void)
{
    if (g_dma_active) {
        g_dma_active = false;
        __asm__ volatile("csync" ::: "memory");
        anc_dma_off();
    }
    /* Keep g_dma_irq_buf (8 KiB RAM0) and g_ring_mem (8 KiB) allocated for
     * instant reuse across ANC <-> Transparency Speak-to-Chat switches. */
    if (g_anc_clk_held) { clock_free("phon_anc"); g_anc_clk_held = false; }
}

int phon_hal_anc_dma_enable(bool enabled)
{
    if (!enabled || !anc_dma_consumer_active()) { anc_dma_force_stop_hw(); return PHON_OK; }
    if (g_dma_active) { return PHON_OK; }
    if (!phon_br50_anc_can_enable_dma()) { return PHON_ERR_STATE; }
    if (g_dma_irq_buf == NULL) {
        /* Ping-pong DMA buffer (8 KiB) must reside in physical RAM0 for JL_ANC AXI DMA */
        g_dma_irq_buf = (int *)phy_malloc(ANC_DMA_IRQ_WORDS * sizeof(int));
        if (g_dma_irq_buf == NULL) { return PHON_ERR_IO; }
    }
    if (g_ring_mem == NULL) {
        /* CPU-only 1024-frame SPSC ring (8 KiB) uses standard heap to conserve RAM0 */
        g_ring_mem = (phon_anc_ring_mem_t *)calloc(1u, sizeof(*g_ring_mem));
        if (g_ring_mem == NULL) {
            return PHON_ERR_IO;
        }
    }
    memset(g_dma_irq_buf, 0, ANC_DMA_IRQ_WORDS * sizeof(int));
    memset(g_ring_mem, 0, sizeof(*g_ring_mem));
    if (!g_anc_clk_held) { clock_alloc("phon_anc", 64000000u); g_anc_clk_held = true; }
    g_ring_w = 0u;
    g_ring_r = 0u;
    __asm__ volatile("csync" ::: "memory");
    if (!g_dma_handler_registered) {
        audio_anc_dma_add_output_handler("PHON_ANC", anc_dma_isr);
        g_dma_handler_registered = true;
    }
    g_dma_active = true;
    __asm__ volatile("csync" ::: "memory");
    anc_dma_on_double_4ch(ANC_DMA_LREF_LERR, ANC_DMA_RREF_RERR,
                          g_dma_irq_buf, (int)ANC_DMA_IRQ_POINTS);
    return PHON_OK;
}

size_t phon_hal_anc_dma_read_4ch(int16_t *lff, int16_t *lfb,
                                int16_t *rff, int16_t *rfb, size_t max_frames)
{
    phon_anc_ring_mem_t *rmem = g_ring_mem;
    if (max_frames == 0u || !g_dma_active || rmem == NULL) { return 0u; }
    const uint32_t w = g_ring_w;
    const uint32_t r = g_ring_r;
    __asm__ volatile("csync" ::: "memory");
    const uint32_t avail = w - r;
    const size_t take = avail < max_frames ? (size_t)avail : max_frames;
    if (take == 0u) { return 0u; }
    int16_t *const dst[4] = { lff, lfb, rff, rfb };
    for (size_t i = 0u; i < take; ++i) {
        const uint32_t slot = (r + (uint32_t)i) & ANC_DMA_RING_MASK;
        for (unsigned ch = 0u; ch < 4u; ++ch) {
            if (dst[ch] != NULL) { dst[ch][i] = rmem->ring[ch][slot]; }
        }
    }
    __asm__ volatile("csync" ::: "memory");
    g_ring_r = r + (uint32_t)take;
    return take;
}

int phon_hal_anc_set_channel_gains_q14(uint16_t lff_q14, uint16_t lfb_q14,
                                      uint16_t rff_q14, uint16_t rfb_q14)
{
    if (lff_q14 > ANC_TRANS_MAX_GAIN || lfb_q14 > ANC_TRANS_MAX_GAIN ||
        rff_q14 > ANC_TRANS_MAX_GAIN || rfb_q14 > ANC_TRANS_MAX_GAIN) {
        return PHON_ERR_ARG;
    }
    g_ch_req[0] = lff_q14;
    g_ch_req[1] = lfb_q14;
    g_ch_req[2] = rff_q14;
    g_ch_req[3] = rfb_q14;
    g_ch_override = true;
    return PHON_OK;
}

void phon_br50_anc_fade_reset_override(void) { g_ch_override = false; }

void phon_br50_anc_fade_zero(bool send_hw)
{
    if (send_hw) { audio_anc_fade(ANC_FADE_ALL, 0u); }
    memset(g_ch_applied, 0, sizeof(g_ch_applied)); g_curve_dir = 0u;
}
void phon_br50_anc_fade_begin(bool fade_in, uint32_t now_ms)
{
    audio_anc_fade_cfg_set(1u, 2u, 0u);
    memcpy(g_ch_start, g_ch_applied, sizeof(g_ch_start));
    g_curve_ms = now_ms; g_curve_dir = fade_in ? 2u : 1u;
}

bool phon_br50_anc_fade_step(uint8_t applied_mode, uint16_t default_gain, uint32_t now_ms)
{
    if (g_curve_dir == 0u) { return false; }
    const uint32_t dt = now_ms - g_curve_ms;
    const uint16_t cap = (applied_mode == ANC_TRANSPARENCY) ? ANC_TRANS_MAX_GAIN : ANC_FULL_GAIN;
    const uint32_t s = (g_curve_dir == 1u) ? ((dt >= 25u) ? 0u : (16384u - scurve_q14(dt, 25u)))
                                           : scurve_q14(dt, 55u);
    for (unsigned i = 0u; i < 4u; ++i) {
        uint16_t base = (g_curve_dir == 1u) ? g_ch_start[i] : (g_ch_override ? g_ch_req[i] : default_gain);
        if (g_curve_dir == 2u && base > cap) { base = cap; }
        uint16_t g = (uint16_t)(((uint32_t)base * s) >> 14u);
        if (g != g_ch_applied[i]) { audio_anc_fade(g_fade_ch[i], g); g_ch_applied[i] = g; }
    }
    if ((g_curve_dir == 1u && dt >= 30u) || (g_curve_dir == 2u && dt >= 55u)) {
        if (g_curve_dir == 2u) { audio_anc_fade_cfg_set(1u, 1u, 0u); }
        g_curve_dir = 0u;
        return false;
    }
    return true;
}

uint16_t phon_br50_anc_fade_max_gain(void)
{
    uint16_t max_g = 0u;
    for (unsigned i = 0u; i < 4u; ++i) { if (g_ch_applied[i] > max_g) { max_g = g_ch_applied[i]; } }
    return max_g;
}

void phon_br50_anc_fade_apply(uint8_t applied_mode, uint16_t default_gain)
{
    const uint16_t cap = (applied_mode == ANC_TRANSPARENCY) ? ANC_TRANS_MAX_GAIN : ANC_FULL_GAIN;
    for (unsigned i = 0u; i < 4u; ++i) {
        uint16_t want = g_ch_override ? g_ch_req[i] : default_gain;
        if (want > cap) { want = cap; }
        if (want > (uint16_t)(g_ch_applied[i] + 2732u)) { want = (uint16_t)(g_ch_applied[i] + 2732u); }
        else if ((uint16_t)(want + 2732u) < g_ch_applied[i]) { want = (uint16_t)(g_ch_applied[i] - 2732u); }
        if (want != g_ch_applied[i]) { audio_anc_fade(g_fade_ch[i], want); g_ch_applied[i] = want; }
    }
}

static void drc_fill(anc_core_drc_t *drc, const anc_drc_cfg_t *cfg)
{
    drc->bypass = cfg->enabled ? 0u : 1u; drc->threshold = cfg->threshold;
    drc->ratio = cfg->ratio; drc->mkg = 0u; drc->knee = 64u; drc->att_time = 2u; drc->rls_time = 14u;
}

int phon_hal_anc_set_anti_shock_drc(bool enabled, uint16_t threshold_10b, uint8_t ratio)
{
    if (threshold_10b < 660u) { threshold_10b = 660u; }
    if (threshold_10b > 1023u) { threshold_10b = 1023u; }
    if (ratio < 4u) { ratio = 4u; }
    g_drc_req = (anc_drc_cfg_t){ true, enabled, threshold_10b, ratio };
    return PHON_OK;
}

void phon_br50_anc_drc_apply(void *param_void)
{
    audio_anc_t *param = (audio_anc_t *)param_void;
    if (param == NULL || !g_drc_req.configured) { return; }
    param->drc_toggle = 1u;
    param->gains.drc_en = g_drc_req.enabled ? (ANC_DRC_FF_EN | ANC_DRC_TRANS_EN) : 0u;
    /* Apply opt-in Anti-Shock limiter strictly to front-end drc_top_ff / drc_top_trans;
     * keep post-IIR core DRCs bypassed so LF ANC cancellation is never crushed. */
    drc_fill(&param->gains.drc_top_ff, &g_drc_req);
    drc_fill(&param->gains.drc_top_trans, &g_drc_req);
    param->gains.drc_core_ff.bypass    = 1u;
    param->gains.drc_core_trans.bypass = 1u;
    param->gains.drc_top_fb.bypass     = 1u;
    param->gains.drc_core_fb.bypass    = 1u;
    param->gains.drc_dac_mux.bypass    = 1u;
    g_drc_applied = g_drc_req;
}

bool phon_br50_anc_drc_needs_reopen(void)
{
    if (!g_drc_req.configured) { return false; }
    return !g_drc_applied.configured ||
           g_drc_req.enabled != g_drc_applied.enabled ||
           g_drc_req.threshold != g_drc_applied.threshold ||
           g_drc_req.ratio != g_drc_applied.ratio;
}

void phon_hal_anc_set_dac_cmp_enabled(bool enabled)
{
    if (!enabled) {
        if (!g_fit_clk_held) { clock_alloc("phon_fit", 160000000u); g_fit_clk_held = true; }
    } else if (g_fit_clk_held) {
        clock_free("phon_fit");
        g_fit_clk_held = false;
    }
    audio_common_param_t *common = audio_common_get_param();
    if (common == NULL) { return; }
    audio_dac_cic_t cic = common->cic;
    cic.en = enabled ? 1u : 0u;
    audio_common_dac_cic_set(&cic);
    audio_common_dac_cic_update();
}

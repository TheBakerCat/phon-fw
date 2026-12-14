/* Factory stereo ANC via the SDK's hardware driver. Phon owns policy. */
#include "anc_backend.h"

#include <string.h>

#include "system/includes.h"
#include "asm/power_interface.h"
#include "audio_config.h"
#include "clock.h"
#include "media/anc.h"
#include "power/power_manage.h"
#include "phon/hal/audio_hw.h"
#include "phon/hal/pm.h"
#include "phon/hal/types.h"

#ifndef AT_VOLATILE_RAM_CODE_ANC
#define AT_VOLATILE_RAM_CODE_ANC AT(.anc_user.text.cache.L1)
#endif

#define ANC_FULL_GAIN       16384u
#define ANC_TRANS_MAX_GAIN  24576u
#define ANC_ADC_SETTLE_MS   320u
#define ANC_WARM_SETTLE_MS  25u

extern struct audio_adc_hdl adc_hdl;
extern const struct adc_platform_cfg adc_platform_cfg_table[AUDIO_ADC_MAX_NUM];
extern u8 anc_core_en_get(void);
extern void phon_log(const char *fmt, ...);
extern void icsd_biquad2ab_out_v2(float gain, float f, float fs, float q,
                                  double *a0, double *a1, double *a2,
                                  double *b0, double *b1, double *b2, u8 type);
static void anc_noop_cb(void) {}

/* Allow dynamic online yorder 1..10 across all paths (anc_core_init forces 10). */
const u8 CONST_ANC_FIX_IIR_NUM = 10u;
const u8 CONST_ANC_STEREO_TO_MONO_EN = 0u;
const u8 CONST_ANC_DUT_SZ_EN = 0u;
const u8 CONST_ANC_EAR_ADAPTIVE_EN = 0u;

static audio_anc_t g_param;
static volatile uint32_t g_requested = ANC_OFF;
static struct {
    int setup_result;
    int switch_result;
    uint32_t failed_request;
    uint32_t deadline_ms;
    uint8_t applied;
    bool hfp_reserved;
    bool shut_down;
    bool registered;
    bool settling;
    bool fading_out;
} g_anc = { .setup_result = PHON_ERR_NOSUP, .applied = ANC_OFF };

static const uint8_t g_mic_channel[] = { A_MIC0, A_MIC3, A_MIC1, A_MIC4 };

void *phon_br50_anc_param_ptr(void) { return &g_param; }

bool phon_br50_anc_can_enable_dma(void)
{
    return phon_hal_anc_backend_ready() && !g_anc.shut_down && !g_anc.hfp_reserved &&
           g_anc.applied != ANC_OFF && !g_anc.settling && !g_anc.fading_out &&
           anc_core_en_get() != 0u;
}

int phon_hal_anc_load_factory(const uint8_t *gains, size_t gains_size,
                             const phon_anc_coeff_layout_t *layout)
{
    _Static_assert(sizeof(anc_gain_t) == 236u, "Unexpected ANC gain ABI");
    _Static_assert(sizeof(anc_fr_t) == 13u, "Unexpected ANC filter ABI");
    _Static_assert(__builtin_offsetof(anc_gain_param_t, mic_cmp_gain_en) == 146u,
                   "Unexpected ANC mic compensation offset");
    if (g_anc.setup_result == PHON_OK) { return PHON_OK; }
    if (gains == NULL || layout == NULL || gains_size != sizeof(anc_gain_t) ||
        layout->scene != 1u) { return g_anc.setup_result = PHON_ERR_ARG; }

    anc_gain_t factory;
    memcpy(&factory, gains, sizeof(factory));
    const uint8_t sample_rate[4] = {
        factory.gains.ff_alogm, factory.gains.fb_alogm,
        factory.gains.cmp_alogm, factory.gains.trans_alogm
    };
    if (factory.gains.version != ANC_GAINS_VERSION ||
        factory.gains.dac_gain != 3u || factory.gains.mic_cmp_gain_en != 0u) {
        return g_anc.setup_result = PHON_ERR_NOSUP;
    }
    for (unsigned path = 0; path < 4u; ++path) {
        if (sample_rate[path] != ANC_SR_375K) { return g_anc.setup_result = PHON_ERR_NOSUP; }
    }
    memset(&g_param, 0, sizeof(g_param));
    audio_anc_param_init(&g_param);
    g_param.biquad2ab = icsd_biquad2ab_out_v2;
    g_param.post_msg_drc = g_param.post_msg_debug = anc_noop_cb;
    g_param.drc_toggle = g_param.dcc_adaptive_toggle = 1u;
    g_param.gains = factory.gains;
    g_param.mode = ANC_OFF;
    g_param.ch = ANC_L_CH | ANC_R_CH;
    g_param.enablebit = g_param.tool_enablebit = ANC_HYBRID_EN;
    g_param.lff_en = g_param.lfb_en = g_param.rff_en = g_param.rfb_en = 1u;
    g_param.trans_fb_en = 1u; /* Keep FB ADCs continuously biased across ANC <-> Transparency */
    g_param.dut_audio_enablebit = ANC_DUT_CLOSE;
    g_param.anc_fade_en = g_param.fade_time_lvl = 1u;
    g_param.anc_fade_gain = ANC_FULL_GAIN;
    g_param.ff_filter_fade_slow = g_param.fb_filter_fade_slow = 1u;
    const int rc = phon_br50_anc_overlay_load_factory(&g_param, sample_rate, layout);
    if (rc != PHON_OK) { return g_anc.setup_result = rc; }

    const u8 mic_gain[] = {
        factory.gains.l_ffmic_gain, factory.gains.l_fbmic_gain,
        factory.gains.r_ffmic_gain, factory.gains.r_fbmic_gain
    };
    for (unsigned type = 0; type < ARRAY_SIZE(g_mic_channel); ++type) {
        if (mic_gain[type] > 8u) { return g_anc.setup_result = PHON_ERR_ARG; }
        const u8 ch = g_mic_channel[type];
        const struct adc_platform_cfg *board = &adc_platform_cfg_table[ch];
        audio_adc_mic_mana_t *mic = &g_param.mic_param[ch];
        g_param.mic_type[type] = ch;
        mic->en = 1u;
        mic->type = type;
        mic->gain = mic_gain[type];
        mic->pre_gain = 0u;
        memset(&mic->mic_p, 0, sizeof(mic->mic_p));
        mic->mic_p.mic_mode = board->mic_mode;       mic->mic_p.mic_ain_sel = board->mic_ain_sel;
        mic->mic_p.mic_bias_sel = board->mic_bias_sel; mic->mic_p.mic_bias_rsel = board->mic_bias_rsel;
        mic->mic_p.mic_dcc = board->mic_dcc;         mic->mic_p.mic_dcc_en = board->mic_dcc_en;
    }
    (void)audio_anc_param_normalize(&g_param);
    audio_anc_max_yorder_verify(&g_param);
    g_anc.setup_result = PHON_OK;
    return PHON_OK;
}

bool phon_hal_anc_backend_ready(void) { return g_anc.setup_result == PHON_OK; }

void phon_hal_anc_hw_diag(phon_anc_hw_diag_t *diag)
{
    if (diag == NULL) { return; }
    memset(diag, 0, sizeof(*diag));
    diag->setup_result = g_anc.setup_result;
    diag->switch_result = g_anc.switch_result;
    diag->sdk_mode = g_anc.applied;
    diag->hfp_reserved = g_anc.hfp_reserved;
    diag->settling = g_anc.settling || g_anc.fading_out;
    diag->core_active = anc_core_en_get() != 0u;
    diag->dac_con1 = JL_AUDDAC->DAC_CON1;
}

int phon_hal_anc_apply(uint8_t sdk_mode, uint16_t fade_q14, uint16_t wind_q14, bool adaptive_en)
{
    (void)adaptive_en;
    const uint16_t max_fade = (sdk_mode == ANC_TRANSPARENCY) ? ANC_TRANS_MAX_GAIN : ANC_FULL_GAIN;
    if (sdk_mode < ANC_OFF || sdk_mode > ANC_TRANSPARENCY ||
        fade_q14 > max_fade || wind_q14 > ANC_FULL_GAIN) {
        return PHON_ERR_ARG;
    }
    if (sdk_mode != ANC_OFF && (!phon_hal_anc_backend_ready() || g_anc.shut_down)) {
        return PHON_ERR_STATE;
    }
    const uint32_t next = ((uint32_t)fade_q14 << 8u) | sdk_mode;
    if (next != g_requested) { phon_br50_anc_fade_reset_override(); }
    g_requested = next;
    return PHON_OK;
}

static bool adc_idle(void) { return !audio_adc_is_active() && adc_hdl.hw_buf == NULL; }

static void anc_fade_out(uint32_t now_ms)
{
    anc_dma_force_stop_hw(); phon_br50_anc_fade_begin(false, now_ms);
    g_anc.fading_out = true; g_anc.settling = false; g_anc.deadline_ms = now_ms + 30u;
}

static void anc_close(void)
{
    anc_dma_force_stop_hw();
    g_param.mode = ANC_OFF;
    g_anc.switch_result = audio_anc_run(&g_param);
    if (g_anc.switch_result == 0 && anc_core_en_get() == 0u) { g_anc.applied = ANC_OFF; }
    g_anc.settling = g_anc.fading_out = false;
    phon_log("[PHON:ANC off rc=%d core=%u]\n", g_anc.switch_result, anc_core_en_get());
}

static void anc_open(uint8_t mode, uint32_t now_ms, uint32_t request, bool warm)
{
    (void)now_ms;
    if (!warm || !g_anc.registered) {
        /* Always restore the 4 ANC mic channels {0,3,1,4} into adc_sel[0..3]
         * after cold boot or after HFP/LE-Audio talk mic reset adc_sel[0] = 2. */
        memset(adc_hdl.adc_sel, 0xff, sizeof(adc_hdl.adc_sel));
        adc_hdl.max_adc_num = 0;
        for (unsigned i = 0; i < ARRAY_SIZE(g_mic_channel); ++i) {
            audio_adc_add_ch(&adc_hdl, g_mic_channel[i]);
        }
        g_anc.registered = true;
    }
    if (warm) {
        anc_dma_force_stop_hw();
        phon_br50_anc_fade_zero(true);
        (void)os_time_dly(1); /* 10 ms hardware fade=0 settle without stuttering app_core */
    }
    /* Keep anc_fade_en=1 always so audio_anc_run() runs audio_anc_fade_cfg_set(1,1,0)
     * + audio_anc_fade(0xf,0) BEFORE audio_anc_en_set(1) (never forcing 0x4000!). */
    g_param.anc_fade_en   = 1u;
    g_param.anc_fade_gain = ANC_FULL_GAIN;
    phon_br50_anc_drc_apply(&g_param); phon_br50_anc_overlay_apply_all();
    g_param.mode = mode;
    g_anc.switch_result = audio_anc_run(&g_param);
    if (g_anc.switch_result == 0 && anc_core_en_get() != 0u) {
        g_anc.applied = mode;
        phon_br50_anc_fade_zero(true);
        g_anc.settling = true;
        g_anc.deadline_ms = phon_hal_uptime_ms() + (warm ? ANC_WARM_SETTLE_MS : ANC_ADC_SETTLE_MS);
    } else {
        const int rc = g_anc.switch_result == 0 ? PHON_ERR_IO : g_anc.switch_result;
        if (g_anc.switch_result == 0) { anc_close(); }
        g_anc.switch_result = rc; g_anc.failed_request = request;
    }
    phon_log("[PHON:ANC requested=%u applied=%u rc=%d core=%u]\n", mode, g_anc.applied, g_anc.switch_result, anc_core_en_get());
}

void phon_br50_anc_poll(uint32_t now_ms)
{
    if (!phon_hal_anc_backend_ready() || g_anc.shut_down) { return; }
    const uint32_t request = g_requested;
    if (request != g_anc.failed_request) { g_anc.failed_request = 0u; }
    const uint8_t target = g_anc.hfp_reserved ? ANC_OFF : (uint8_t)request;
    if (g_anc.applied == ANC_OFF) {
        if (target != ANC_OFF && request != g_anc.failed_request && adc_idle()) { anc_open(target, now_ms, request, false); }
        return;
    }
    if (g_anc.fading_out) {
        if (phon_br50_anc_fade_step(g_anc.applied, 0u, now_ms)) { return; }
        g_anc.fading_out = false;
        if (target == ANC_OFF) { anc_close(); }
        else if (target != g_anc.applied || phon_br50_anc_drc_needs_reopen()) { anc_open(target, now_ms, request, true); }
        else { phon_br50_anc_fade_begin(true, now_ms); }
        return;
    }
    if (target != g_anc.applied) { anc_fade_out(now_ms); return; }
    if (g_anc.settling) {
        if ((int32_t)(now_ms - g_anc.deadline_ms) < 0) { return; }
        g_anc.settling = false; phon_br50_anc_fade_begin(true, now_ms);
    }
    if (phon_br50_anc_drc_needs_reopen()) { anc_fade_out(now_ms); return; }
    if (!phon_br50_anc_fade_step(g_anc.applied, (uint16_t)(request >> 8u), now_ms)) {
        phon_br50_anc_fade_apply(g_anc.applied, (uint16_t)(request >> 8u));
    }
    phon_br50_anc_overlay_poll(g_anc.applied);
}

bool phon_br50_anc_hfp_reserve(uint32_t now_ms)
{
    anc_dma_force_stop_hw();
    g_anc.hfp_reserved = true;
    phon_br50_anc_poll(now_ms);
    return g_anc.applied == ANC_OFF && anc_core_en_get() == 0u && adc_idle();
}

void phon_br50_anc_hfp_release(void) { g_anc.hfp_reserved = false; }

void phon_br50_anc_shutdown(void)
{
    anc_dma_force_stop_hw();
    g_anc.shut_down = true;
    if (g_anc.applied == ANC_OFF) { return; }
    const uint32_t now_ms = phon_hal_uptime_ms();
    if (!g_anc.fading_out) { phon_br50_anc_fade_zero(true); g_anc.deadline_ms = now_ms + 50u; g_anc.fading_out = true; }
    const int32_t remaining_ms = (int32_t)(g_anc.deadline_ms - now_ms);
    if (remaining_ms > 0) { phon_hal_delay_ms((uint32_t)remaining_ms + 9u); }
    anc_close();
}

bool phon_br50_anc_is_transitioning(void);
bool phon_br50_anc_is_transitioning(void)
{
    if (g_anc.settling || g_anc.fading_out) { return true; }
    if (!phon_hal_anc_backend_ready() || g_anc.shut_down || g_anc.hfp_reserved) { return false; }
    const uint32_t req = g_requested;
    return ((uint8_t)req != g_anc.applied) && (req != g_anc.failed_request);
}

u8 is_lowpower_anc_active(void);
AT_VOLATILE_RAM_CODE_ANC
u8 is_lowpower_anc_active(void)
{
    if (g_anc.applied != ANC_OFF || g_anc.settling || g_anc.fading_out) {
        return ANC_CLOCK_USE_PLL;
    }
    return ANC_CLOCK_USE_CLOSE;
}

static u8 phon_anc_lp_idle_query(void)
{
    return (phon_br50_anc_is_transitioning() || phon_br50_anc_dma_is_active()) ? 0u : 1u;
}

static enum LOW_POWER_LEVEL phon_anc_lp_level_query(void)
{
    if (g_anc.applied != ANC_OFF || g_anc.settling || g_anc.fading_out) {
        return LOW_POWER_MODE_LIGHT_SLEEP;
    }
    return LOW_POWER_MODE_DEEP_SLEEP;
}

REGISTER_LP_TARGET(phon_anc_lp_target) = {
    .name    = "phon_anc",
    .level   = phon_anc_lp_level_query,
    .is_idle = phon_anc_lp_idle_query,
};

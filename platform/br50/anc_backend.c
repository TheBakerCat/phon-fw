/* Factory stereo ANC via the SDK's hardware driver. OpenFW owns policy. */
#include "anc_backend.h"

#include <string.h>

#include "system/includes.h"
#include "asm/audio_common.h"
#include "audio_config.h"
#include "media/anc.h"
#include "s40/hal/audio_hw.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"

#define ANC_FULL_GAIN       16384u
#define ANC_TRANS_MAX_GAIN  24576u
#define ANC_ADC_SETTLE_MS   400u
#define ANC_WARM_SETTLE_MS  20u

extern struct audio_adc_hdl adc_hdl;
extern const struct adc_platform_cfg adc_platform_cfg_table[AUDIO_ADC_MAX_NUM];
extern u8 anc_core_en_get(void);
extern void s40_log(const char *fmt, ...);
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
static audio_dac_cic_t g_previous_cic;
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
} g_anc = { .setup_result = S40_ERR_NOSUP, .applied = ANC_OFF };

static const uint8_t g_mic_channel[] = { A_MIC0, A_MIC3, A_MIC1, A_MIC4 };

void *s40_br50_anc_param_ptr(void) { return &g_param; }

bool s40_br50_anc_can_enable_dma(void)
{
    return s40_hal_anc_backend_ready() && !g_anc.shut_down && !g_anc.hfp_reserved &&
           g_anc.applied != ANC_OFF && !g_anc.settling && !g_anc.fading_out &&
           anc_core_en_get() != 0u;
}

int s40_hal_anc_load_factory(const uint8_t *gains, size_t gains_size,
                             const s40_anc_coeff_layout_t *layout)
{
    _Static_assert(sizeof(anc_gain_t) == 236u, "Unexpected ANC gain ABI");
    _Static_assert(sizeof(anc_fr_t) == 13u, "Unexpected ANC filter ABI");
    _Static_assert(__builtin_offsetof(anc_gain_param_t, mic_cmp_gain_en) == 146u,
                   "Unexpected ANC mic compensation offset");
    if (g_anc.setup_result == S40_OK) { return S40_OK; }
    if (gains == NULL || layout == NULL || gains_size != sizeof(anc_gain_t) ||
        layout->scene != 1u) { return g_anc.setup_result = S40_ERR_ARG; }

    anc_gain_t factory;
    memcpy(&factory, gains, sizeof(factory));
    const uint8_t sample_rate[4] = {
        factory.gains.ff_alogm, factory.gains.fb_alogm,
        factory.gains.cmp_alogm, factory.gains.trans_alogm
    };
    if (factory.gains.version != ANC_GAINS_VERSION ||
        factory.gains.dac_gain != 3u || factory.gains.mic_cmp_gain_en != 0u) {
        return g_anc.setup_result = S40_ERR_NOSUP;
    }
    for (unsigned path = 0; path < 4u; ++path) {
        if (sample_rate[path] != ANC_SR_375K) { return g_anc.setup_result = S40_ERR_NOSUP; }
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
    g_param.dut_audio_enablebit = ANC_DUT_CLOSE;
    g_param.anc_fade_en = g_param.fade_time_lvl = 1u;
    g_param.anc_fade_gain = ANC_FULL_GAIN;
    g_param.ff_filter_fade_slow = g_param.fb_filter_fade_slow = 1u;
    const int rc = s40_br50_anc_overlay_load_factory(&g_param, sample_rate, layout);
    if (rc != S40_OK) { return g_anc.setup_result = rc; }

    const u8 mic_gain[] = {
        factory.gains.l_ffmic_gain, factory.gains.l_fbmic_gain,
        factory.gains.r_ffmic_gain, factory.gains.r_fbmic_gain
    };
    for (unsigned type = 0; type < ARRAY_SIZE(g_mic_channel); ++type) {
        if (mic_gain[type] > 8u) { return g_anc.setup_result = S40_ERR_ARG; }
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
    g_anc.setup_result = S40_OK;
    return S40_OK;
}

bool s40_hal_anc_backend_ready(void) { return g_anc.setup_result == S40_OK; }

void s40_hal_anc_hw_diag(s40_anc_hw_diag_t *diag)
{
    memset(diag, 0, sizeof(*diag));
    diag->setup_result = g_anc.setup_result;
    diag->switch_result = g_anc.switch_result;
    diag->sdk_mode = g_anc.applied;
    diag->hfp_reserved = g_anc.hfp_reserved;
    diag->settling = g_anc.settling || g_anc.fading_out;
    diag->core_active = anc_core_en_get() != 0u;
    diag->dac_con1 = JL_AUDDAC->DAC_CON1;
}

int s40_hal_anc_apply(uint8_t sdk_mode, uint16_t fade_q14, uint16_t wind_q14, bool adaptive_en)
{
    (void)adaptive_en;
    const uint16_t max_fade = (sdk_mode == ANC_TRANSPARENCY) ? ANC_TRANS_MAX_GAIN : ANC_FULL_GAIN;
    if (sdk_mode < ANC_OFF || sdk_mode > ANC_TRANSPARENCY ||
        fade_q14 > max_fade || wind_q14 > ANC_FULL_GAIN) {
        return S40_ERR_ARG;
    }
    if (sdk_mode != ANC_OFF && (!s40_hal_anc_backend_ready() || g_anc.shut_down)) {
        return S40_ERR_STATE;
    }
    const uint32_t next = ((uint32_t)fade_q14 << 8u) | sdk_mode;
    if (next != g_requested) { s40_br50_anc_fade_reset_override(); }
    g_requested = next;
    return S40_OK;
}

static bool adc_idle(void) { return !audio_adc_is_active() && adc_hdl.hw_buf == NULL; }

static void anc_fade_out(uint32_t now_ms)
{
    anc_dma_force_stop_hw(); s40_br50_anc_fade_begin(false, now_ms);
    g_anc.fading_out = true; g_anc.settling = false; g_anc.deadline_ms = now_ms + 60u;
}

static void anc_close(void)
{
    anc_dma_force_stop_hw();
    g_param.mode = ANC_OFF;
    g_anc.switch_result = audio_anc_run(&g_param);
    audio_common_dac_cic_set(&g_previous_cic);
    audio_common_dac_cic_update();
    if (g_anc.switch_result == 0 && anc_core_en_get() == 0u) { g_anc.applied = ANC_OFF; }
    g_anc.settling = g_anc.fading_out = false;
    s40_log("[S40:ANC off rc=%d core=%u]\n", g_anc.switch_result, anc_core_en_get());
}

static void anc_open(uint8_t mode, uint32_t now_ms, uint32_t request, bool warm)
{
    if (!g_anc.registered) {
        for (unsigned i = 0; i < ARRAY_SIZE(g_mic_channel); ++i) { audio_adc_add_ch(&adc_hdl, g_mic_channel[i]); }
        g_anc.registered = true;
    }
    if (warm) { anc_dma_force_stop_hw(); }
    else {
        g_previous_cic = audio_common_get_param()->cic;
        audio_dac_cic_t cic = g_previous_cic; cic.en = 1u;
        audio_common_dac_cic_set(&cic);
    }
    s40_br50_anc_drc_apply(&g_param); s40_br50_anc_overlay_apply_all();
    g_param.mode = mode;
    g_anc.switch_result = audio_anc_run(&g_param);
    if (g_anc.switch_result == 0 && anc_core_en_get() != 0u) {
        g_anc.applied = mode;
        s40_br50_anc_fade_zero(false);
        g_anc.settling = true;
        g_anc.deadline_ms = now_ms + (warm ? ANC_WARM_SETTLE_MS : ANC_ADC_SETTLE_MS);
    } else {
        const int rc = g_anc.switch_result == 0 ? S40_ERR_IO : g_anc.switch_result;
        if (g_anc.switch_result == 0) { anc_close(); }
        else { audio_common_dac_cic_set(&g_previous_cic); audio_common_dac_cic_update(); }
        g_anc.switch_result = rc; g_anc.failed_request = request;
    }
    s40_log("[S40:ANC requested=%u applied=%u rc=%d core=%u]\n", mode, g_anc.applied, g_anc.switch_result, anc_core_en_get());
}

void s40_br50_anc_poll(uint32_t now_ms)
{
    if (!s40_hal_anc_backend_ready() || g_anc.shut_down) { return; }
    const uint32_t request = g_requested;
    if (request != g_anc.failed_request) { g_anc.failed_request = 0u; }
    const uint8_t target = g_anc.hfp_reserved ? ANC_OFF : (uint8_t)request;
    if (g_anc.applied == ANC_OFF) {
        if (target != ANC_OFF && request != g_anc.failed_request && adc_idle()) { anc_open(target, now_ms, request, false); }
        return;
    }
    if (g_anc.fading_out) {
        if (s40_br50_anc_fade_step(g_anc.applied, 0u, now_ms)) { return; }
        g_anc.fading_out = false;
        if (target == ANC_OFF) { anc_close(); }
        else if (target != g_anc.applied) { anc_open(target, now_ms, request, true); }
        else { s40_br50_anc_fade_begin(true, now_ms); }
        return;
    }
    if (target != g_anc.applied) { anc_fade_out(now_ms); return; }
    if (g_anc.settling) {
        if ((int32_t)(now_ms - g_anc.deadline_ms) < 0) { return; }
        g_anc.settling = false; s40_br50_anc_fade_begin(true, now_ms);
    }
    if (s40_br50_anc_drc_needs_reopen()) { anc_fade_out(now_ms); return; }
    if (!s40_br50_anc_fade_step(g_anc.applied, (uint16_t)(request >> 8u), now_ms)) {
        s40_br50_anc_fade_apply(g_anc.applied, (uint16_t)(request >> 8u));
    }
    s40_br50_anc_overlay_poll(g_anc.applied);
}

bool s40_br50_anc_hfp_reserve(uint32_t now_ms)
{
    anc_dma_force_stop_hw();
    g_anc.hfp_reserved = true;
    s40_br50_anc_poll(now_ms);
    return g_anc.applied == ANC_OFF && anc_core_en_get() == 0u && adc_idle();
}

void s40_br50_anc_hfp_release(void) { g_anc.hfp_reserved = false; }

void s40_br50_anc_shutdown(void)
{
    anc_dma_force_stop_hw();
    g_anc.shut_down = true;
    if (g_anc.applied == ANC_OFF) { return; }
    const uint32_t now_ms = s40_hal_uptime_ms();
    if (!g_anc.fading_out) { s40_br50_anc_fade_zero(true); g_anc.deadline_ms = now_ms + 50u; g_anc.fading_out = true; }
    const int32_t remaining_ms = (int32_t)(g_anc.deadline_ms - now_ms);
    if (remaining_ms > 0) { s40_hal_delay_ms((uint32_t)remaining_ms + 9u); }
    anc_close();
}

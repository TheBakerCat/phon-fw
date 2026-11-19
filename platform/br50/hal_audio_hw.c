/*
 * JL7083F6 (br50) Real Differential Capless JL_AUDDAC + Cue Channel + 64-Band JL_EQ + JL_ANC HAL
 *
 * Initializes audio_common_init (XOSC + eFuse VBG trim), differential capless
 * dac_data (vcm_cap_en=0, DAC_MODE_DIFF=1, DAC_OUTPUT_LR), factory CFG_DAC_TRIM_INFO,
 * a dedicated stereo PCM cue cfifo channel (16-bit -> 24-bit Q23), 2-tier JL_EQ
 * hardware biquad slots (0x002F0000 + FLT_ADR spill), and hybrid ANC switching.
 */

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "s40/hal/types.h"
#include "s40/hal/adc.h"
#include "s40/hal/pm.h"
#include "s40/hal/audio_hw.h"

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

#define S40_JL_EQ_TIER1_SRAM_BASE 0x002F0000u
#define S40_JL_EQ_TIER1_SLOTS     20u
#define S40_JL_EQ_MAX_BANDS       64u
#define S40_CUE_CHUNK_FRAMES      64u

extern void s40_br50_media_cfg_anchor(void);
extern struct audio_dac_hdl dac_hdl;
extern struct audio_adc_hdl adc_hdl;
extern struct audio_adc_private_param adc_private_param;

extern void audio_anc_common_param_init(void) __attribute__((weak));
extern void audio_anc_dac_mute_notify(u8 mute_state, u8 step) __attribute__((weak));
extern int anc_mode_switch(u8 mode, u8 tone_play) __attribute__((weak));
extern void audio_anc_fade_ctr_set(int mode, int ch, u16 gain) __attribute__((weak));
extern int audio_adt_env_ioctl(int cmd, int arg) __attribute__((weak));

typedef struct {
    float coeff[5]; /* JieLi factored SOS: {b0/a0, -a2/a0, b2/b0, -a1/a0, b1/b0} */
    float z1;
    float z2;
    float pad;
} s40_jleq_hw_slot_t;

_Static_assert(sizeof(s40_jleq_hw_slot_t) == 32u, "JL_EQ HW slot must be 32 bytes");

static s40_jleq_hw_slot_t g_jleq_tier2_spill[108] __attribute__((aligned(32)));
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
    .dma_buf_time_ms = 50u,
    .max_sample_rate = 96000u,
};

static bool g_dac_ready = false;

void dac_power_on_hook(void)  { dev_mem_exit_low_power(DEV_DAC, DEV_MODE_PSD); }
void dac_power_off_hook(void) { dev_mem_enter_low_power(DEV_DAC, DEV_MODE_PSD); }

void audio_dac_ch_mute_notify(u8 mute_state, u8 step)
{
    if (audio_anc_dac_mute_notify != NULL) { audio_anc_dac_mute_notify(mute_state, step); }
}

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
    common_param.cic.en           = 1u;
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
    if (audio_anc_common_param_init != NULL) {
        audio_anc_common_param_init();
    }

    struct audio_dac_trim dac_trim = {0, 0, 0};
    if (syscfg_read(CFG_DAC_TRIM_INFO, &dac_trim, sizeof(dac_trim)) != (int)sizeof(dac_trim)) {
        const s16 fallback = (JL_SYSTEM->CHIP_VER >= 0xA3u && JL_SYSTEM->CHIP_VER < 0xACu) ? -850 : 0;
        dac_trim.left  = fallback;
        dac_trim.right = fallback;
    }
    (void)audio_dac_set_trim_value(&dac_hdl, &dac_trim);
    (void)audio_dac_set_sample_rate(&dac_hdl, 48000);
    (void)audio_dac_set_analog_vol(&dac_hdl, 3u);
    (void)audio_dac_set_digital_vol(&dac_hdl, 16384u);
    g_dac_ready = true;
    s40_boot_diag_stage(11u, "audio_dac_ok");
    return S40_OK;
}

int s40_hal_audio_write_cue_pcm(const int16_t *stereo_lr, size_t frames,
                                uint32_t sr_hz, bool blocking)
{
    if ((stereo_lr == NULL && frames > 0u) || sr_hz < 8000u || sr_hz > 96000u) {
        return S40_ERR_ARG;
    }
    s40_boot_diag_stage(14u, "cue_pcm_write");
    if (!g_dac_ready) {
        int rc = s40_hal_audio_init_diff_dac();
        if (rc != S40_OK) { return rc; }
    }
    if (frames == 0u) { return S40_OK; }

    if (audio_dac_is_working(&dac_hdl) == 0) {
        (void)audio_dac_set_sample_rate(&dac_hdl, (int)sr_hz);
        (void)audio_dac_set_analog_vol(&dac_hdl, 3u);
        (void)audio_dac_set_digital_vol(&dac_hdl, 16384u);
    }

    /* Follow SDK audio_cvp_demo.c: new_channel -> set_attr -> channel_start (no premature dac_start) */
    struct audio_dac_channel cue_ch;
    memset(&cue_ch, 0, sizeof(cue_ch));
    if (audio_dac_new_channel(&dac_hdl, &cue_ch) != 0) { return S40_ERR_IO; }
    struct audio_dac_channel_attr attr = { .write_mode = WRITE_MODE_BLOCK, .delay_time = 50u, .protect_time = 8u };
    audio_dac_channel_set_attr(&cue_ch, &attr);
    audio_dac_channel_start(&cue_ch);
    (void)audio_dac_channel_fill_slience_frames(&cue_ch, 128);

    int32_t q23_buf[S40_CUE_CHUNK_FRAMES * 2u];
    for (size_t done = 0u; done < frames; ) {
        s40_hal_wdt_kick();
        size_t n = ((frames - done) > S40_CUE_CHUNK_FRAMES) ? S40_CUE_CHUNK_FRAMES : (frames - done);
        const bool is_24b = (g_s40_dac_pdata.bit_width == DATA_BIT_WIDE_24BIT);
        if (is_24b) {
            for (size_t i = 0u; i < (n * 2u); i++) { q23_buf[i] = ((int32_t)stereo_lr[done * 2u + i]) << 8; }
        }
        const uint8_t *src = is_24b ? (const uint8_t *)q23_buf : (const uint8_t *)&stereo_lr[done * 2u];
        int rem = (int)(n * 2u * (is_24b ? sizeof(int32_t) : sizeof(int16_t)));
        for (uint8_t tries = 0u; rem > 0 && tries < 40u; tries++) {
            const int w = audio_dac_channel_write(&cue_ch, (void *)(uintptr_t)src, rem);
            if (w > 0) { src += w; rem -= w; }
            if (rem > 0) { s40_hal_delay_ms(5u); }
        }
        done += n;
    }

    (void)audio_dac_channel_fill_slience_frames(&cue_ch, 64);
    s40_hal_delay_ms(blocking ? 60u : 45u);
    audio_dac_channel_close(&cue_ch);
    return S40_OK;
}

static s40_jleq_hw_slot_t *s40_jleq_slot_ptr(size_t slot_idx)
{
    if (slot_idx < S40_JL_EQ_TIER1_SLOTS) {
        return &((s40_jleq_hw_slot_t *)(uintptr_t)S40_JL_EQ_TIER1_SRAM_BASE)[slot_idx];
    }
    return &g_jleq_tier2_spill[slot_idx - S40_JL_EQ_TIER1_SLOTS];
}

int s40_hal_eq_push_slots(const float (*slots_l)[5], const float (*slots_r)[5],
                          size_t count, float preamp_l_db, float preamp_r_db)
{
    if (count > S40_JL_EQ_MAX_BANDS || (count > 0u && (slots_l == NULL || slots_r == NULL))) {
        return S40_ERR_ARG;
    }
    /* Wake DEV_EQ dedicated SRAM (0x002F0000..0x002F027F) before staging slots */
    dev_mem_exit_low_power(DEV_EQ, DEV_MODE_NAP);
    const float gl = powf(10.0f, preamp_l_db * 0.05f);
    const float gr = powf(10.0f, preamp_r_db * 0.05f);

    for (size_t b = 0u; b < count; b++) {
        s40_jleq_hw_slot_t *sl = s40_jleq_slot_ptr(b * 2u);
        s40_jleq_hw_slot_t *sr = s40_jleq_slot_ptr(b * 2u + 1u);
        for (size_t k = 0u; k < 5u; k++) {
            sl->coeff[k] = slots_l[b][k] * ((b == 0u && k == 0u) ? gl : 1.0f);
            sr->coeff[k] = slots_r[b][k] * ((b == 0u && k == 0u) ? gr : 1.0f);
        }
    }
    /* Stage Tier-2 spill base; NEVER assert JL_EQ->CON0 BIT(0) (EQ_START) without active DMA */
    JL_EQ->FLT_ADR = (u32)(uintptr_t)g_jleq_tier2_spill;
    return S40_OK;
}

int s40_hal_anc_apply(uint8_t sdk_mode, uint16_t fade_q14, uint16_t wind_q14, bool adaptive_en)
{
    if (fade_q14 > 16384u || wind_q14 > 16384u) {
        return S40_ERR_ARG;
    }
    if (audio_adt_env_ioctl != NULL) {
        (void)audio_adt_env_ioctl(1, adaptive_en ? 1 : 0);
    }
    if (anc_mode_switch != NULL) {
        (void)anc_mode_switch(sdk_mode, 0u);
    }
    if (audio_anc_fade_ctr_set != NULL) {
        const u16 net_q14 = (u16)(((uint32_t)fade_q14 * (uint32_t)wind_q14) >> 14u);
        audio_anc_fade_ctr_set(4 /* ANC_FADE_MODE_USER */, 0x0Fu /* ALL */, net_q14);
    }
    return S40_OK;
}

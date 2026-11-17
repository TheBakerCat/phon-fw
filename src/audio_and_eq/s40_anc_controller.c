/*
 * Haylou S40 Custom Firmware — Verbatim Factory Hybrid ANC & Transparency Controller
 *
 * Drives JL7083F6 (br50) dedicated 375 kHz Stereo Hybrid IIR silicon (JL_ANC @
 * 0x00F10500) reusing Haylou S40's factory-calibrated NOR flash partitions:
 *   - ANCIF  (0x1FE000, 256 B, ANCGAIN01): v0x7081 -> 0x7082 RAM-only +2 mic
 *     gain index migration (leaving flash untouched).
 *   - ANCIF1 (0x1FE100, 988 B, ANCCOEF01): v0x00A4 64-biquad stereo FF+FB+CMP+TRANS.
 *
 * Enforces ANC_DUT_MIC_CMP_GAIN_ENABLE == 0 (mic_cmp_en == 0) so custom firmware
 * never reads or clobbers VM ID 8 (used by stock S40 for its 10-byte EQ array).
 */

#include "s40/s40_audio_eq.h"

#include <errno.h>
#include <string.h>

/* --------------------------------------------------------------------------
 * Compile-Time Electrical & Non-Volatile Storage Safety Invariants
 * -------------------------------------------------------------------------- */

_Static_assert(ANC_DUT_MIC_CMP_GAIN_ENABLE == 0,
               "ANC_DUT_MIC_CMP_GAIN_ENABLE must be 0 on S40 to protect VM ID 8");

#define S40_ANC_DB_HEAD_LEN             20U
#define S40_ANCIF_GROUP_TYPE            0x9881U
#define S40_ANCIF1_GROUP_TYPE           0x98C1U
#define S40_ANC_GAINS_VER_S40_STOCK     0x7081U
#define S40_ANC_GAINS_VER_BR50_SDK      0x7082U
#define S40_ANC_COEFF_VER_BR50_SDK      0x00A4U

/* Byte offsets inside 256B ANCIF partition (20B anc_db_head_t + 236B anc_gain_t) */
#define S40_ANCIF_OFF_VERSION           20U
#define S40_ANCIF_OFF_DAC_GAIN          22U
#define S40_ANCIF_OFF_L_FFMIC_GAIN      23U
#define S40_ANCIF_OFF_L_FBMIC_GAIN      24U
#define S40_ANCIF_OFF_R_FFMIC_GAIN      25U
#define S40_ANCIF_OFF_R_FBMIC_GAIN      26U
#define S40_ANCIF_OFF_CMP_EN            27U
#define S40_ANCIF_OFF_MIC_CMP_EN        154U /* offset 20 + 134 inside anc_gain_param_t */

/* SDK ANC mode constants (SDK/interface/media/anc.h) */
#define JL_SDK_ANC_OFF                  1U
#define JL_SDK_ANC_ON                   2U
#define JL_SDK_ANC_TRANSPARENCY         3U

/* SDK ANC fade channel & mode constants (audio_anc_fade_ctr.h) */
#define JL_ANC_FADE_CH_ALL              0x0FU
#define JL_ANC_FADE_MODE_WIND_NOISE     4U
#define JL_ANC_FADE_MODE_ENV_ADAPTIVE   7U
#define JL_ANC_FADE_MODE_USER           11U

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
/* Weak declarations matching JieLi br50 media.a / audio_anc SDK symbols */
extern void anc_mode_switch(uint8_t mode, uint8_t tone_play) __attribute__((weak));
extern void audio_anc_fade_ctr_set(int mode, uint8_t ch, uint16_t gain) __attribute__((weak));
extern int  audio_adt_env_ioctl(int cmd, int arg) __attribute__((weak));
#endif

/* --------------------------------------------------------------------------
 * Controller State
 * -------------------------------------------------------------------------- */

typedef struct {
    bool            initialized;
    s40_anc_mode_t  mode;
    s40_anc_depth_t depth;
    bool            wind_noise_cancel;
    bool            env_adaptive_active;
    uint16_t        fade_gain_q14;
    uint8_t         mic_cmp_en;
} s40_anc_state_t;

static s40_anc_state_t g_anc = {
    .initialized         = false,
    .mode                = S40_ANC_OFF,
    .depth               = S40_ANC_DEPTH_DEEP,
    .wind_noise_cancel   = false,
    .env_adaptive_active = false,
    .fade_gain_q14       = S40_ANC_GAIN_Q14_OFF,
    .mic_cmp_en          = 0U
};

/* --------------------------------------------------------------------------
 * CRC16-XMODEM (poly 0x1021, init 0x0000) & Little-Endian Helpers
 * -------------------------------------------------------------------------- */

static uint16_t s40_crc16_xmodem(const uint8_t *data, size_t len)
{
    uint16_t crc = 0x0000U;
    for (size_t i = 0U; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (unsigned bit = 0U; bit < 8U; ++bit) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static inline uint16_t s40_read_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t s40_read_le32(const uint8_t *p)
{
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static inline void s40_write_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

/* --------------------------------------------------------------------------
 * Factory Partition Verification & 0x7081 -> 0x7082 RAM Migration
 * -------------------------------------------------------------------------- */

int s40_anc_verify_and_migrate_gains(uint8_t *ancif_256b)
{
    if (ancif_256b == NULL) {
        return -EINVAL;
    }

    const uint32_t total_len = s40_read_le32(&ancif_256b[0]);
    const uint16_t expected_crc = s40_read_le16(&ancif_256b[4]);
    const uint16_t group_type = s40_read_le16(&ancif_256b[6]);
    const uint16_t group_len = s40_read_le16(&ancif_256b[8]);

    if (total_len != (S40_ANCIF_FLASH_BYTES - 4U) ||
        group_type != S40_ANCIF_GROUP_TYPE ||
        group_len != (total_len - 6U)) {
        return -EBADMSG;
    }
    if (memcmp(&ancif_256b[10], "ANCGAIN01\0", 10U) != 0) {
        return -EBADMSG;
    }

    const uint16_t calc_crc = s40_crc16_xmodem(&ancif_256b[6], total_len - 2U);
    if (calc_crc != expected_crc) {
        return -EILSEQ;
    }

    const uint16_t ver = s40_read_le16(&ancif_256b[S40_ANCIF_OFF_VERSION]);
    if (ver != S40_ANC_GAINS_VER_S40_STOCK && ver != S40_ANC_GAINS_VER_BR50_SDK) {
        return -ENOTSUP;
    }

    /*
     * Exact RAM-only migration matching media.a(anc.c.o) audio_anc_gains_version_verify():
     * SDK v0x7082 prepended two negative dB steps (-6 dB, -3 dB) to audio_adc_gain_dB_table,
     * so shifting all 4 mic gain indices by +2 preserves S40's exact physical mic gain!
     */
    if (ver == S40_ANC_GAINS_VER_S40_STOCK) {
        ancif_256b[S40_ANCIF_OFF_L_FFMIC_GAIN] =
            (uint8_t)(ancif_256b[S40_ANCIF_OFF_L_FFMIC_GAIN] + 2U);
        ancif_256b[S40_ANCIF_OFF_L_FBMIC_GAIN] =
            (uint8_t)(ancif_256b[S40_ANCIF_OFF_L_FBMIC_GAIN] + 2U);
        ancif_256b[S40_ANCIF_OFF_R_FFMIC_GAIN] =
            (uint8_t)(ancif_256b[S40_ANCIF_OFF_R_FFMIC_GAIN] + 2U);
        ancif_256b[S40_ANCIF_OFF_R_FBMIC_GAIN] =
            (uint8_t)(ancif_256b[S40_ANCIF_OFF_R_FBMIC_GAIN] + 2U);
        s40_write_le16(&ancif_256b[S40_ANCIF_OFF_VERSION], S40_ANC_GAINS_VER_BR50_SDK);
    }

    /* Enforce S40 invariant: mic_cmp_en = 0 (never read VM ID 8 as 20B struct) */
    ancif_256b[S40_ANCIF_OFF_MIC_CMP_EN] = 0U;
    return 0;
}

int s40_anc_verify_coeff_partition(const uint8_t *ancif1_buf, size_t len)
{
    if (ancif1_buf == NULL || len < (S40_ANC_DB_HEAD_LEN + 4U)) {
        return -EINVAL;
    }

    const uint32_t total_len = s40_read_le32(&ancif1_buf[0]);
    if (total_len < 20U || (size_t)(total_len + 4U) > len ||
        (total_len + 4U) > S40_ANCIF1_FLASH_MAX_BYTES) {
        return -EBADMSG;
    }

    const uint16_t expected_crc = s40_read_le16(&ancif1_buf[4]);
    const uint16_t group_type = s40_read_le16(&ancif1_buf[6]);
    const uint16_t group_len = s40_read_le16(&ancif1_buf[8]);

    if (group_type != S40_ANCIF1_GROUP_TYPE || group_len != (total_len - 6U)) {
        return -EBADMSG;
    }
    if (memcmp(&ancif1_buf[10], "ANCCOEF01\0", 10U) != 0) {
        return -EBADMSG;
    }

    const uint16_t calc_crc = s40_crc16_xmodem(&ancif1_buf[6], total_len - 2U);
    if (calc_crc != expected_crc) {
        return -EILSEQ;
    }

    const uint16_t coeff_ver = s40_read_le16(&ancif1_buf[20]);
    const uint16_t scene_cnt = s40_read_le16(&ancif1_buf[22]);
    if (coeff_ver != S40_ANC_COEFF_VER_BR50_SDK || scene_cnt == 0U) {
        return -ENOTSUP;
    }
    return 0;
}

/* --------------------------------------------------------------------------
 * Hardware Mode, Manual Q14 Depth, Adaptive Gain & Wind-Noise Control
 * -------------------------------------------------------------------------- */

static uint16_t s40_depth_to_q14(s40_anc_depth_t depth)
{
    switch (depth) {
    case S40_ANC_DEPTH_MILD:
        return S40_ANC_GAIN_Q14_MILD;
    case S40_ANC_DEPTH_MODERATE:
        return S40_ANC_GAIN_Q14_MODERATE;
    case S40_ANC_DEPTH_DEEP:
        return S40_ANC_GAIN_Q14_DEEP;
    }
    return 0U;
}

int s40_anc_controller_init(void)
{
    g_anc.mode                = S40_ANC_OFF;
    g_anc.depth               = S40_ANC_DEPTH_DEEP;
    g_anc.wind_noise_cancel   = false;
    g_anc.env_adaptive_active = false;
    g_anc.fade_gain_q14       = S40_ANC_GAIN_Q14_OFF;
    g_anc.mic_cmp_en          = 0U;
    g_anc.initialized         = true;
    return 0;
}

int s40_anc_set_mode(s40_anc_mode_t mode, s40_anc_depth_t depth, bool wind_noise_cancel)
{
    if (!g_anc.initialized) {
        (void)s40_anc_controller_init();
    }
    if ((int)mode < (int)S40_ANC_OFF || (int)mode > (int)S40_ANC_ADAPTIVE) {
        return -EINVAL;
    }
    if ((int)depth < (int)S40_ANC_DEPTH_MILD || (int)depth > (int)S40_ANC_DEPTH_DEEP) {
        return -EINVAL;
    }

    uint16_t target_q14 = S40_ANC_GAIN_Q14_OFF;
    bool adaptive_en = false;
    uint8_t sdk_mode = JL_SDK_ANC_OFF;

    switch (mode) {
    case S40_ANC_OFF:
        sdk_mode = JL_SDK_ANC_OFF;
        target_q14 = S40_ANC_GAIN_Q14_OFF;
        break;

    case S40_ANC_ON:
        sdk_mode = JL_SDK_ANC_ON;
        target_q14 = s40_depth_to_q14(depth);
        break;

    case S40_ANC_TRANSPARENCY:
        sdk_mode = JL_SDK_ANC_TRANSPARENCY;
        target_q14 = S40_ANC_GAIN_Q14_DEEP;
        break;

    case S40_ANC_ADAPTIVE:
        sdk_mode = JL_SDK_ANC_ON;
        target_q14 = S40_ANC_GAIN_Q14_DEEP;
        adaptive_en = true;
        break;
    }

#if defined(CONFIG_CPU_BR50) && !defined(S40_HOST_TEST)
    if (audio_adt_env_ioctl != NULL) {
        (void)audio_adt_env_ioctl(adaptive_en ? 1 : 0, 0);
    }
    if (anc_mode_switch != NULL) {
        anc_mode_switch(sdk_mode, 1U);
    }
    if (audio_anc_fade_ctr_set != NULL && mode != S40_ANC_OFF) {
        audio_anc_fade_ctr_set(JL_ANC_FADE_MODE_USER, JL_ANC_FADE_CH_ALL, target_q14);
        /* Dual-mic FF/FB coherence wind-noise attenuation */
        const uint16_t wind_cap_q14 = wind_noise_cancel ? S40_ANC_GAIN_Q14_MODERATE
                                                        : S40_ANC_GAIN_Q14_DEEP;
        audio_anc_fade_ctr_set(JL_ANC_FADE_MODE_WIND_NOISE, JL_ANC_FADE_CH_ALL, wind_cap_q14);
    }
#else
    (void)sdk_mode;
#endif

    g_anc.mode                = mode;
    g_anc.depth               = depth;
    g_anc.wind_noise_cancel   = (mode != S40_ANC_OFF) ? wind_noise_cancel : false;
    g_anc.env_adaptive_active = adaptive_en;
    g_anc.fade_gain_q14       = target_q14;
    return 0;
}

s40_anc_mode_t s40_anc_get_mode(void)
{
    if (!g_anc.initialized) {
        (void)s40_anc_controller_init();
    }
    return g_anc.mode;
}

s40_anc_depth_t s40_anc_get_depth(void)
{
    if (!g_anc.initialized) {
        (void)s40_anc_controller_init();
    }
    return g_anc.depth;
}

bool s40_anc_get_wind_noise_cancel(void)
{
    if (!g_anc.initialized) {
        (void)s40_anc_controller_init();
    }
    return g_anc.wind_noise_cancel;
}

uint16_t s40_anc_get_fade_gain_q14(void)
{
    if (!g_anc.initialized) {
        (void)s40_anc_controller_init();
    }
    return g_anc.fade_gain_q14;
}

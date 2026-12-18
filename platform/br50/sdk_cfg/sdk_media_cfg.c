/*
 * JL7083F6 (br50) 24-Bit Media, Differential DAC_MODE_DIFF & 5-Mic ADC Config
 *
 * CRITICAL HARDWARE INVARIANT:
 *   config_audio_dac_output_mode MUST be DAC_MODE_DIFF (1) for S40's capless
 *   differential speaker drivers (vcm_cap_en == 0, DAC_OUTPUT_LR).
 */

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "app_config.h"
#include "system/includes.h"
#include "media/includes.h"
#include "media/audio_general.h"
#include "media/audio_def.h"
#include "audio_adc.h"
#include "audio_config.h"
#include "effects/audio_eq.h"
#include "effects/eq_func_define.h"
#include "overlay_code.h"
#include "effects/effects_adj.h"
#include "clock.h"
#include "clock_manager.h"
#include "jlstream.h"

_Static_assert(DAC_MODE_DIFF == 1, "S40 requires differential capless DAC");

const int config_audio_dac_output_mode                = DAC_MODE_DIFF;
const int config_audio_dac_output_channel             = DAC_OUTPUT_LR;
const int config_audio_dac_enable                     = 1;
const int config_audio_dac_mix_enable                 = 1;
const int config_audio_dac_delay_off_ms               = 300;
const int config_audio_dac_dma_buf_realloc_enable     = 0;
/* Direct cue PCM has no decoder to release the SDK noise-gate mute. */
const int config_audio_dac_noisefloor_optimize_enable = 0;
const int config_audio_dac_ng_debug                   = 0;
const int config_audio_dac_underrun_detect_enable     = 1;
const int config_peak_rms_32bit_enable                = 1;
const u8  const_adc_async_en                          = 0;
const int config_audio_cfg_debug_online               = 0;
const int config_audio_cfg_online_enable              = 0;
const int config_audio_cvp_ref_ch_recognize_enable    = 0;

/* 24-Bit Audiophile Pipeline & Codec Constants (16-bit in DOOM to match 16-bit DAC DMA) */
#if PHON_APP_DOOM
const int config_media_24bit_enable                   = 0;
#else
const int config_media_24bit_enable                   = 1;
#endif
/* The JL708N SDK restricts the MaskROM AAC decoder to 16-bit PCM output. */
#ifdef AAC_DEC_IN_MASK
const int AAC_DEC_LIB_SUPPORT_24BIT_OUTPUT            = 0;
#else
const int AAC_DEC_LIB_SUPPORT_24BIT_OUTPUT            = 1;
#endif
const int AAC_DEC_MP4A_LATM_ANALYSIS                  = 1;
const int AAC_DEC_STKBUF_RELEASE_ENABLE               = 1;
const int CONFIG_A2DP_AFATER_TONE_COEXIST_ENABLE      = 0;
const int CONFIG_DAC_CACHE_MSEC                       = 35;
const int CONFIG_DECODE_NODE_TASK_ENABLE              = 1;
const int CONFIG_DEC_SUPPORT_CHANNELS                 = 2;
const int CONFIG_DEC_SUPPORT_SAMPLERATE               = 96000;
const int CONFIG_FAST_ALIGNED_PCM_SILENCE             = 1;
const int CONFIG_JLSTREAM_ASYNC_NODE_ENABLE           = 0;
const int CONFIG_JLSTREAM_MULTI_THREAD_ENABLE        = 0;
const int CONFIG_MULTI_THREAD_SELF_ADAPTION_ENABLE   = 0;
const int config_bt_audio_enable                     = 1;
const int CONFIG_JLSTREAM_BIND_BT_NAME_ENABLE         = 1;
const int CONFIG_JLSTREAM_FADE_TIME_MSEC              = 100;
const int CONFIG_JLSTREAM_SCENE_DEBUG                 = 0;
const int CONFIG_MAX_ENC_DATA_CACHE_SIZE              = 4096;
const int CONFIG_MEDIA_MEM_DEBUG                      = 0;
const int CONFIG_MUSIC_FILE_BUF_SIZE                  = 0;
const int CONFIG_SEAMLESS_RECORDER_ENABLE             = 0;
const int CONFIG_SRC_V2_SELECT_MODE                   = 0;
const int CONFIG_SRC_V2_TAPLEN                        = 96;
const int CONFIG_STREAM_BIN_ENC_ENABLE                = 0;
const int CONFIG_STREAM_FRAME_DEBUG                   = 0;
const float CONFIG_SYCN_INTO_SILENC_THRESHOLD         = 0.08f;
const int CONST_SRC_COEF_16000_TO_8000_ENABLE         = 0;
const int CONST_SRC_COEF_46875_TO_16000_ENABLE        = 0;
const float FRAME_DURATION_THREAD                     = 1.5f;
const int LPC_JUST_FADE                               = 0;
const int lfaudio_plc_mode24bit_16bit_en              = 1;
const int lfaudio_plc_run_mode                       = EFx_BW_16t16 | EFx_BW_32t32;
const int ESCO_PLC_SUPPORT_24BIT_EN                   = 0;
const int ESCO_PLC_FADE_OUT_START_POINT              = 500;
const int ESCO_PLC_FADE_OUT_POINTS                   = 2048;
const int ESCO_PLC_FADE_IN_POINTS                    = 32;
const int ESCO_PLC_ADV_ENABLE                        = 1;

/* LC3 24-Bit Unicast (2-CIS) & Auracast (2-BIS) Constants */
const int LC3_CODEC_STKBUF_RELEASE_ENABLE             = 0; /* Keep ~5.3 KB stbuf across stream instead of 100 Hz zalloc/free */
const int LC3_DECODE_O24bit_ENABLE                    = 1;
const int LC3_ENCODE_I24bit_ENABLE                    = 1;
const int LC3_SUPPORT_CH                              = 2;
const int LC3_DMS_VAL                                 = 100;
const char LC3_FRAME_LEN_SUPPORT_25_DMS               = 0;
const char LC3_FRAME_LEN_SUPPORT_50_DMS               = 0;
const char LC3_FRAME_LEN_SUPPORT_75_DMS               = 1;
const char LC3_FRAME_LEN_SUPPORT_100_DMS              = 1;
const char LC3_SAMPLE_RATE_SUPPORT_8K                 = 1;
const char LC3_SAMPLE_RATE_SUPPORT_16K                = 1;
const char LC3_SAMPLE_RATE_SUPPORT_24K                = 1;
const char LC3_SAMPLE_RATE_SUPPORT_32K                = 1;
const char LC3_SAMPLE_RATE_SUPPORT_48K                = 1;
const int LC3_HW_FFT                                  = 1;
const int LC3_PLC_EN                                  = LC3_PLC_TD_MODE;
const int LC3_PLC_FADE_OUT_START_POINT                = 480;
const int LC3_PLC_FADE_OUT_POINTS                     = 1200;
const int LC3_PLC_FADE_IN_POINTS                      = 1200;
const int LE_AUDIO_TIME_ENABLE                        = 1;
const int TWS_TONE_PLAYER_REFERENCE_CLOCK             = 1;

/* Hardware JL_EQ (128 stereo biquad slots) & 32-bit Limiter Constants */
const int AUDIO_EQ_MAX_SECTION                        = 58;
const int AUDIO_EQ_CLEAR_MEM_BY_MUTE_TIME_MS          = 0;
const int AUDIO_EQ_CLEAR_MEM_BY_MUTE_LIMIT            = 0;
const int config_audio_eq_en                          = EQ_EN;
const int config_audio_eq_hp_enable                   = 1;
const int config_audio_eq_lp_enable                   = 1;
const int config_audio_eq_bp_enable                   = 1;
const int config_audio_eq_hs_enable                   = 1;
const int config_audio_eq_ls_enable                   = 1;
const int config_audio_eq_hp_adv_enable               = 1;
const int config_audio_eq_lp_adv_enable               = 1;
const int config_audio_eq_hs_q_enable                 = 1;
const int config_audio_eq_ls_q_enable                 = 1;
const int config_audio_eq_xfade_enable                = 1;
const float config_audio_eq_xfade_time                = 0.0f;
const int const_eq_debug                              = 0;

const int config_audio_gain_enable                    = 1;
const int config_audio_limiter_xfade_enable           = 1;
const char config_audio_mixer_ch_highlight_enable     = 0;
const int config_audio_split_gain_enable              = 0;
const int config_audio_split_gain_fade_enable         = 0;
const int config_audio_stereomix_enable               = 0;
const char config_bt_aac_dec_fifo_precision           = 24;
const int config_ch_adapter_32bit_enable              = 1;
const int config_dev_sync_enable                      = 0;
const int config_esco_media_stream_dump_enable        = 0;
const int config_jlstream_fade_32bit_enable           = 1;
const int config_jlstream_fade_in_silence_check_enable = 1;
const int config_jlstream_node_report_enable          = 0;
const int config_lc3_dec_use_malloc                   = 1;
const char config_lib_lc3_codec_debug_level           = 0;
const char config_lib_lc3_enc_ltpf_idx_enable         = 0;
const int config_mixer_32bit_enable                   = 1;
const int config_msbc_decode_input_frame_replace      = 0;
const int config_msbc_encode_used_software_enable     = 1;
const int config_out_dev_data_convert_enable          = 0;
const int config_out_dev_limiter_enable               = 0;
const int config_resample_pcm_frame_buffer            = 512;
const int limiter_run_mode                            = (int)(EFx_PRECISION_PRO | EFx_BW_32t32 | EFx_BW_16t16);
const int local_tws_source_play_use_enc_data          = 0;
const int mp3encode_input_mode                        = 1;

struct audio_dac_hdl dac_hdl;
struct audio_adc_hdl adc_hdl;

static struct audio_general_params g_phon_audio_general_param = {
    .sample_rate         = 48000,
    .bit_width_update    = DATA_BIT_WIDE_24BIT,
    .system_bit_width    = DATA_BIT_WIDE_24BIT,
    .media_bit_width     = DATA_BIT_WIDE_24BIT,
    .esco_bit_width      = DATA_BIT_WIDE_16BIT,
    .mic_bit_width       = DATA_BIT_WIDE_16BIT,
    .usb_audio_bit_width = DATA_BIT_WIDE_24BIT,
};

struct audio_general_params *audio_general_get_param(void)
{
    return &g_phon_audio_general_param;
}

int audio_general_init(void)
{
    return 0;
}

/* Exact Phon S40 5-Differential-Mic Platform Configuration (ADC0..ADC4) */
struct audio_adc_private_param adc_private_param = {
    .performance_mode = ADC_MODE_HIGH_PERFORMANCE, /* Full analog bias headroom for ADC2 talk mic & ANC */
    .mic_ldo_vsel     = 0,   /* 1.5 V base / factory trim on PD09 per S40 v1.0.3.0 */
    .adca_reserved0   = 0,
    .adcb_reserved0   = 0,
    .lowpower_lvl     = 0,
    .dvol_441k        = 25,
    .dvol_48k         = 21,
};

const struct adc_platform_cfg adc_platform_cfg_table[AUDIO_ADC_MAX_NUM] = {
    /* ADC0: Left FF ANC Mic (PA05/PA06, shared PD09 ANC LDO) */
    [0] = { .mic_mode = 1, .mic_ain_sel = 1, .mic_bias_sel = AUDIO_MIC_LDO_PWR,  .mic_bias_rsel = 3, .power_io = IO_PORTD_09, .mic_dcc_en = 1, .mic_dcc = 1 },
    /* ADC1: Right FF ANC Mic + ENC Ref (PA03/PA04, shared PD09 ANC LDO) */
    [1] = { .mic_mode = 1, .mic_ain_sel = 2, .mic_bias_sel = AUDIO_MIC_LDO_PWR,  .mic_bias_rsel = 3, .power_io = IO_PORTD_09, .mic_dcc_en = 1, .mic_dcc = 1 },
    /* ADC2: Dedicated Voice Talk Mic (PD07/PD08, dedicated PD02 CH3 bias) */
    [2] = { .mic_mode = 1, .mic_ain_sel = 1, .mic_bias_sel = AUDIO_MIC_BIAS_CH3, .mic_bias_rsel = 3, .power_io = IO_PORTD_02, .mic_dcc_en = 1, .mic_dcc = 1 },
    /* ADC3: Left FB In-Cup ANC Mic (PA01/PA02, shared PD09 ANC LDO) */
    [3] = { .mic_mode = 1, .mic_ain_sel = 2, .mic_bias_sel = AUDIO_MIC_LDO_PWR,  .mic_bias_rsel = 3, .power_io = IO_PORTD_09, .mic_dcc_en = 1, .mic_dcc = 1 },
    /* ADC4: Right FB In-Cup ANC Mic (PD03/PD04, shared PD09 ANC LDO) */
    [4] = { .mic_mode = 1, .mic_ain_sel = 1, .mic_bias_sel = AUDIO_MIC_LDO_PWR,  .mic_bias_rsel = 3, .power_io = IO_PORTD_09, .mic_dcc_en = 1, .mic_dcc = 1 },
};

struct adc_platform_cfg linein_platform_cfg_table[AUDIO_ADC_MAX_NUM];

/* Weak math shims for lib_eq_design_coeff.a auxiliary functions */
__attribute__((weak)) void eq_cos_sin(float half_turns, float *c, float *s)
{
    const float rad = 3.14159265358979323846f * half_turns;
    if (c != NULL) { *c = cosf(rad); }
    if (s != NULL) { *s = sinf(rad); }
}
__attribute__((weak)) void eq_sqrt(float x, float *o) { if (o != NULL) { *o = (x > 0.0f) ? sqrtf(x) : 0.0f; } }
__attribute__((weak)) void eq_exp(float x, float *o)  { if (o != NULL) { *o = expf(x); } }
__attribute__((weak)) float eq_ln(float x)            { return (x > 0.0f) ? logf(x) : -87.336544f; }

void phon_br50_media_cfg_anchor(void) {}

#if PHON_ENABLE_AUDIO_CODECS
int jlstream_event_notify(enum stream_event event, int arg)
{
    if (event == STREAM_EVENT_LOAD_DECODER) {
        struct stream_decoder_info *info = (struct stream_decoder_info *)(uintptr_t)arg;
        if (info->coding_type == AUDIO_CODING_AAC) {
            audio_overlay_load_code(AUDIO_CODING_AAC);
        }
        if (info->scene == STREAM_SCENE_A2DP && info->coding_type == AUDIO_CODING_LDAC) {
            info->task_name = "a2dp_dec";
        }
    } else if (event == STREAM_EVENT_GET_NODE_PARM) {
        struct eff_default_parm *param = (void *)(uintptr_t)arg;
        param->cfg_index = 0;
        param->mode_index = 0;
    } else if (event == STREAM_EVENT_INC_SYS_CLOCK) {
        clock_refurbish();
    }
    return 0;
}
#endif

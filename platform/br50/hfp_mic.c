/* Mono talk microphone source for the Classic HFP graph. */
#include "hfp_audio.h"

#include <errno.h>
#include <string.h>

#include "system/includes.h"
#include "audio_adc.h"
#include "audio_config.h"
#include "media/audio_base.h"
#include "source_node.h"

#define PHON_TALK_ADC          2u
#define PHON_TALK_GAIN         8  /* BR50 hw step 6 (+4 dB analog SNR before +18 dB EscoUlEq) */
#define PHON_MIC_FRAMES        256u
#define PHON_MIC_DMA_BUFFERS   2u

extern struct audio_adc_hdl adc_hdl;
extern const struct adc_platform_cfg adc_platform_cfg_table[AUDIO_ADC_MAX_NUM];

struct hfp_mic {
    void *source;
    struct adc_mic_ch mic;
    struct audio_adc_output_hdl output;
    u32 rate;
    bool open;
    bool attached;
};

static bool g_channel_added;
/* The ADC IRQ is the only writer during capture. The task samples each
 * aligned word independently. C atomics emit lockset on pi32v2 in this SDK.
 */
static volatile uint32_t g_mic_blocks;
static volatile uint32_t g_mic_peak_max;

static void hfp_mic_output(void *context, s16 *data, int bytes)
{
    struct hfp_mic *mic = context;
    if (bytes <= 0 || bytes > (int)(PHON_MIC_FRAMES * sizeof(*data))) { return; }

    unsigned peak = 0;
    for (int i = 0; i < bytes / (int)sizeof(*data); ++i) {
        const int sample = data[i];
        const unsigned magnitude = (unsigned)(sample < 0 ? -sample : sample);
        if (magnitude > peak) { peak = magnitude; }
    }
    if (peak > g_mic_peak_max) { g_mic_peak_max = peak; }
    ++g_mic_blocks;

    struct stream_frame *frame = source_plug_get_output_frame(mic->source, bytes);
    if (frame == NULL) { return; }
    memcpy(frame->data, data, (size_t)bytes);
    frame->len = bytes;
    frame->flags = FRAME_FLAG_TIMESTAMP_ENABLE | FRAME_FLAG_PERIOD_SAMPLE | FRAME_FLAG_UPDATE_TIMESTAMP;
    frame->timestamp = adc_hdl.timestamp * TIMESTAMP_US_DENOMINATOR;
    source_plug_put_output_frame(mic->source, frame);
}

static void hfp_mic_stop(struct hfp_mic *mic)
{
    if (mic->attached) {
        audio_adc_del_output_handler(&adc_hdl, &mic->output);
        mic->attached = false;
    }
    if (mic->open) {
        (void)audio_adc_mic_close(&mic->mic);
        mic->open = false;
    }
}

void phon_br50_talk_mic_ensure_ch_added(void)
{
    /* Reset adc_hdl.adc_sel[] / max_adc_num so Talk Mic (ADC2) always occupies
     * DMA slot 0 (JL_AUDADC->ADC_CON3[3:0]). Otherwise anc_open() leaves the 4
     * ANC mics {0,3,1,4} in slots 0..3 and ADC2 lands at slot 4 outside 1-ch DMA,
     * producing complete silence on both HFP and LE Audio microphone uplink! */
    memset(adc_hdl.adc_sel, 0xff, sizeof(adc_hdl.adc_sel));
    adc_hdl.max_adc_num = 0;
    audio_adc_add_ch(&adc_hdl, PHON_TALK_ADC);
    g_channel_added = true;
}

static int hfp_mic_start(struct hfp_mic *mic)
{
    if (mic->open) { return 0; }
    if (audio_adc_is_active() || adc_hdl.hw_buf != NULL) { return -EBUSY; }
    adc_hdl.bit_width = ADC_BIT_WIDTH_16;
    phon_br50_talk_mic_ensure_ch_added();

    const struct adc_platform_cfg *board = &adc_platform_cfg_table[PHON_TALK_ADC];
    struct mic_open_param param = {
        .mic_mode = board->mic_mode,
        .mic_ain_sel = board->mic_ain_sel,
        .mic_bias_sel = board->mic_bias_sel,
        .mic_bias_rsel = board->mic_bias_rsel,
        .mic_dcc = board->mic_dcc,
        .mic_dcc_en = board->mic_dcc_en,
    };
    const u32 channel = AUDIO_ADC_MIC(PHON_TALK_ADC);
    /* The BR50 analog clock rate is configured before opening the channel. */
    (void)audio_adc_mic_set_sample_rate(&mic->mic, (int)mic->rate);
    int rc = audio_adc_mic_open(&mic->mic, channel, &adc_hdl, &param);
    if (rc != 0) { return rc; }
    mic->open = true;

    (void)audio_adc_mic_set_gain(&mic->mic, channel, PHON_TALK_GAIN);
    audio_adc_mic_gain_boost(channel, 1u);
    s16 *samples = zalloc(PHON_MIC_FRAMES * PHON_MIC_DMA_BUFFERS * sizeof(*samples));
    if (samples == NULL) {
        hfp_mic_stop(mic);
        return -ENOMEM;
    }
    rc = audio_adc_mic_set_buffs(&mic->mic, samples,
                                  PHON_MIC_FRAMES * sizeof(s16), PHON_MIC_DMA_BUFFERS);
    /* The driver frees its DMA allocation when the last ADC channel closes. */
    if ((void *)adc_hdl.hw_buf != samples) {
        free(samples);
        if (rc == 0) { rc = -EBUSY; }
    }
    if (rc == 0) {
        g_mic_blocks = 0u;
        g_mic_peak_max = 0u;
        audio_adc_add_output_handler(&adc_hdl, &mic->output);
        mic->attached = true;
        rc = audio_adc_mic_start(&mic->mic);
    }
    if (rc != 0) { hfp_mic_stop(mic); }
    return rc;
}

static void *hfp_mic_init(void *source, struct stream_node *node)
{
    struct hfp_mic *mic = zalloc(sizeof(*mic));
    if (mic == NULL) { return NULL; }
    mic->source = source;
    mic->rate = 16000u;
    mic->output.priv = mic;
    mic->output.handler = hfp_mic_output;
    node->type |= NODE_TYPE_IRQ;
    return mic;
}

static int hfp_mic_ioctl(void *context, int cmd, int arg)
{
    struct hfp_mic *mic = context;
    switch (cmd) {
    case NODE_IOC_GET_FMT: {
        struct stream_fmt *fmt = (void *)(uintptr_t)arg;
        fmt->sample_rate = mic->rate;
        fmt->coding_type = AUDIO_CODING_PCM;
        fmt->channel_mode = AUDIO_CH_MIX;
        fmt->bit_wide = DATA_BIT_WIDE_16BIT;
        return 0;
    }
    case NODE_IOC_SET_FMT: {
        const struct stream_fmt *fmt = (const void *)(uintptr_t)arg;
        if (fmt->sample_rate != 8000u && fmt->sample_rate != 16000u) { return -EINVAL; }
        mic->rate = fmt->sample_rate;
        return 0;
    }
    case NODE_IOC_START:   return hfp_mic_start(mic);
    case NODE_IOC_SUSPEND:
    case NODE_IOC_STOP:    hfp_mic_stop(mic); break;
    }
    return 0;
}

static void hfp_mic_release(void *context)
{
    hfp_mic_stop(context);
    free(context);
}

REGISTER_SOURCE_NODE_PLUG(phon_hfp_adc_plug) = {
    .uuid = NODE_UUID_ADC,
    .init = hfp_mic_init,
    .ioctl = hfp_mic_ioctl,
    .release = hfp_mic_release,
};

void phon_br50_hfp_mic_stats(unsigned *blocks, unsigned *peak_max)
{
    *blocks = g_mic_blocks;
    *peak_max = g_mic_peak_max;
}

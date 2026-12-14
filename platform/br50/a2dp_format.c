#include "a2dp_player.h"

#include <stddef.h>

#include "system/includes.h"
#include "audio_dac.h"
#include "btstack/a2dp_media_codec.h"
#include "btstack/avctp_user.h"
#include "clock.h"
#include "jlstream.h"
#include "media/audio_base.h"

#define PHON_DAC_RATE_SEL_MASK 0x1fu

extern void phon_log(const char *fmt, ...);
extern struct audio_dac_hdl dac_hdl;

static unsigned a2dp_port_bits(const struct stream_oport *port)
{
    if (port == NULL) { return 0u; }
    if (port->fmt.bit_wide == DATA_BIT_WIDE_16BIT) { return 16u; }
    return port->fmt.bit_wide == DATA_BIT_WIDE_24BIT ? 24u : 0u;
}

static phon_a2dp_pcm_format_t a2dp_pcm_format(const struct stream_oport *port)
{
    return (phon_a2dp_pcm_format_t){
        .rate_hz = port == NULL ? 0u : port->fmt.sample_rate,
        .bits = a2dp_port_bits(port),
    };
}

static void a2dp_read_formats(const struct stream_oport *source, phon_a2dp_snapshot_t *out)
{
    out->source_rate_hz = source == NULL ? 0u : source->fmt.sample_rate;
    for (const struct stream_oport *port = source; port != NULL && port->next != NULL; ) {
        const struct stream_node *next = port->next->node;
        if (next == NULL) { return; }
        switch (next->uuid) {
        case NODE_UUID_DECODER:
            out->node_presence |= 1u;
            out->decoder_node_state = (unsigned)next->state;
            out->decoder_input_state = (unsigned)port->next->state;
            out->decoder_out = a2dp_pcm_format(next->oport);
            break;
        case NODE_UUID_BT_AUDIO_SYNC:
            out->sync_in = a2dp_pcm_format(port);
            out->sync_out = a2dp_pcm_format(next->oport);
            break;
        case NODE_UUID_CONVERT:
            out->convert_in = a2dp_pcm_format(port);
            out->convert_out = a2dp_pcm_format(next->oport);
            break;
        case NODE_UUID_MIXER:
            out->mixer_out = a2dp_pcm_format(next->oport);
            break;
        case NODE_UUID_DAC:
            out->node_presence |= 2u;
            out->dac_node_state = (unsigned)next->state;
            out->dac_input_state = (unsigned)port->next->state;
            out->dac_in = a2dp_pcm_format(port);
            return;
        }
        port = next->oport;
    }
}

void phon_br50_a2dp_read_snapshot(const struct jlstream *stream, uint8_t peer[6], phon_a2dp_snapshot_t *out)
{
    void *device = btstack_get_conn_device(peer);
    const struct stream_node *source_node = stream->snode == NULL ? NULL : &stream->snode->node;
    const struct stream_oport *source = source_node == NULL ? NULL : source_node->oport;
    struct stream_iport *decoder = source == NULL ? NULL : source->next;
    *out = (phon_a2dp_snapshot_t){
        .stack_state = device == NULL ? -1 : btstack_get_device_a2dp_state(device),
        .graph_state = stream->state,
        .thread_state = (unsigned)stream->thread_state,
        .source_node_state = source_node == NULL ? 0u : (unsigned)source_node->state,
        .source_muted = a2dp_media_is_mute(peer),
        .decoder_queue_frames = decoder != NULL && decoder->node != NULL &&
                                decoder->node->uuid == NODE_UUID_DECODER ?
                                jlstream_get_iport_frame_num(decoder) : -1,
        .dac_running = audio_dac_is_working(&dac_hdl) != 0,
        .dac_rate_hz = audio_dac_get_sample_rate(&dac_hdl),
        .dac_frames = audio_dac_buffered_frames(&dac_hdl),
        .dac_read_ptr = JL_AUDDAC->DAC_HRP,
        .dac_write_ptr = JL_AUDDAC->DAC_SWP,
        .dac_rate_sel = JL_AUDDAC->DAC_CON0 & PHON_DAC_RATE_SEL_MASK,
        .sys_clock_hz = clk_get("sys"),
    };
    a2dp_read_formats(source, out);
    phon_br50_a2dp_read_flow(&out->flow);
}

void phon_br50_a2dp_report_format(const struct jlstream *stream)
{
    if (stream->snode == NULL) { return; }
    const struct stream_oport *source = stream->snode->node.oport;
    if (source == NULL) { return; }
    phon_bt_a2dp_codec_t codec = PHON_BT_A2DP_CODEC_UNKNOWN;
    const char *name = "unknown";
    switch (source->fmt.coding_type) {
    case AUDIO_CODING_SBC:  codec = PHON_BT_A2DP_CODEC_SBC;  name = "SBC"; break;
    case AUDIO_CODING_AAC:  codec = PHON_BT_A2DP_CODEC_AAC;  name = "AAC"; break;
    case AUDIO_CODING_LDAC: codec = PHON_BT_A2DP_CODEC_LDAC; name = "LDAC"; break;
    }
    phon_a2dp_snapshot_t formats = { .source_rate_hz = 0u };
    a2dp_read_formats(source, &formats);
    phon_log("[PHON:A2DP codec=%s rate=%u channel=0x%02x dec_bits=%u convert=%u/%u dac_bits=%u dac_rate=%u]\n",
            name, (unsigned)source->fmt.sample_rate, (unsigned)source->fmt.channel_mode,
            formats.decoder_out.bits, formats.convert_in.bits, formats.convert_out.bits,
            formats.dac_in.bits, formats.dac_in.rate_hz);
    phon_br50_bt_emit_event(PHON_BT_EVT_A2DP_FORMAT, ((uint32_t)codec << 24u) | source->fmt.sample_rate);
}

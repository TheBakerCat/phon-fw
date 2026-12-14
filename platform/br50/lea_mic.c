/*
 * JL7083F6 (br50) LE Audio Unicast Source (Microphone Uplink CIS -> LC3 Enc -> HCI ISO TX)
 *
 * Captures 16-bit mono PCM from Phon S40's dedicated talk microphone (ADC2,
 * PD07/PD08, PD02 CH3 bias), encodes LC3 frames via lib_lc3_codec.a's
 * get_lc3_enc_ops(), and transmits complete HCI ISO Data Packets (H4 type 0x05)
 * over Peripheral->Central CIS links via hci_send_iso_packet().
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "lea_audio.h"
#include "hfp_audio.h"
#include "anc_backend.h"
#include "s40/hal/pm.h"
#include "s40/hal/types.h"
#include "s40/hal/usb.h"

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "app_config.h"
#include "system/includes.h"
#include "audio_adc.h"
#include "audio_config.h"
#include "codec/lc3_codec_api.h"

#define S40_LEA_MIC_ADC_CH         2u /* Dedicated S40 Talk Mic (PD07/PD08, PD02 CH3 bias) */
#define S40_LEA_MIC_GAIN           9  /* BR50 hw step 7 (max clean analog PGA, +6 dB over 6) */
#define S40_LEA_MIC_GAIN_Q8        1408 /* +14.8 dB (5.5x) digital voice gain -> +20.8 dB total */
#define S40_LEA_MIC_DMA_BUFFERS    2u
#define S40_LEA_MIC_RING_SAMPLES   2048u /* 4+ frames @ 48 kHz mono (4 KB heap while active) */
#define S40_LEA_MIC_RING_MASK      (S40_LEA_MIC_RING_SAMPLES - 1u)
#define S40_LEA_MIC_MAX_FRAME_SMP  480u  /* 48 kHz * 10 ms */
#define S40_LEA_MIC_MAX_OCTETS     155u  /* BAP 48_6 mono max */
#define S40_LEA_MIC_ISO_HDR_BYTES  8u    /* 4 B HCI ISO hdr + 4 B SDU hdr (TS=0) */
#define S40_LEA_MIC_ANC_WAIT_MS    500u  /* Smooth ANC fade-out handoff budget before ADC2 open */

extern struct audio_adc_hdl adc_hdl;
extern const struct adc_platform_cfg adc_platform_cfg_table[AUDIO_ADC_MAX_NUM];
extern int hci_send_iso_packet(uint8_t *packet, uint16_t size);
extern u8 ll_cis_exist_established(void);
extern int get_source_ase_id_by_cis_handle(u16 cis_handle, u16 *acl_handle, u8 *ase_id);
extern void *ascs_server_get_codec_configuration(u16 con_handle, u8 ase_id);
extern void s40_log(const char *fmt, ...);

typedef struct {
    struct adc_mic_ch        mic;
    struct audio_adc_output_hdl output;
    bool                     adc_open;
    bool                     adc_attached;
    uint16_t                 cis_hdl;
    uint16_t                 max_pdu;
    uint8_t                  bn;
    uint32_t                 sample_rate_hz;
    uint8_t                  frame_dms;
    uint16_t                 octets_per_frame;
    uint16_t                 frame_samples;
    uint16_t                 tx_seq;
    LC3_CODEC_OPS           *enc_ops;
    LC3_CODEC_IO             enc_io;
    LC3_CODEC_INFO           enc_info;
    void                    *work_buf;
    void                    *scratch_buf;
    uint16_t                 enc_out_len;
    volatile uint32_t        ring_wr;
    volatile uint32_t        ring_rd;
    int32_t                  hpf_x1;
    int32_t                  hpf_y1;
    uint32_t                 last_log_ms;
    int16_t                  pcm_ring[S40_LEA_MIC_RING_SAMPLES];
    int16_t                  cur_pcm[S40_LEA_MIC_MAX_FRAME_SMP];
    uint8_t                  iso_pkt[S40_LEA_MIC_ISO_HDR_BYTES + S40_LEA_MIC_MAX_OCTETS];
} s40_lea_mic_ctx_t;

static DEFINE_SPINLOCK(g_mic_req_lock);
static OS_MUTEX           g_mic_ctx_mutex;
static OS_SEM             g_mic_tx_sem;
static bool               g_mic_sync_init;
static bool               g_mic_worker_started;
static s40_lea_mic_ctx_t *g_mic_ctx;
static volatile bool      g_mic_open_req;
static volatile bool      g_mic_close_req;
static volatile bool      g_mic_tx_halted = true;
static volatile bool      g_mic_muted;
static volatile uint16_t  g_mic_req_cis_hdl;
static volatile uint16_t  g_mic_req_max_pdu;
static volatile uint8_t   g_mic_req_bn;
static volatile uint16_t  g_mic_req_acl_hdl;
static bool               g_mic_anc_reserved;
static bool               g_mic_waiting_anc;
static uint32_t           g_mic_anc_deadline_ms;
static uint16_t           g_mic_pend_cis_hdl;
static uint16_t           g_mic_pend_acl_hdl;
static uint16_t           g_mic_pend_max_pdu;
static uint8_t            g_mic_pend_bn;

static struct {
    uint32_t open_n, close_n, adc_blocks, enc_ok, enc_err, iso_tx_n, ring_drop_n;
    uint32_t raw_peak_max;
    uint32_t peak_max;
    uint16_t last_cis, last_sr, last_oct;
    uint8_t  last_dms;
    int32_t  last_open_rc;
} g_mic_diag;

static void s40_lea_mic_drain_locked(void);

static void s40_lea_mic_worker_task(void *priv)
{
    (void)priv;
    for (;;) {
        (void)os_sem_pend(&g_mic_tx_sem, 0);
        if (os_mutex_pend(&g_mic_ctx_mutex, 0) == 0) {
            s40_lea_mic_drain_locked();
            (void)os_mutex_post(&g_mic_ctx_mutex);
        }
    }
}

static void s40_lea_mic_ensure_worker(void)
{
    if (!g_mic_sync_init) {
        (void)os_mutex_create(&g_mic_ctx_mutex);
        (void)os_sem_create(&g_mic_tx_sem, 0);
        g_mic_sync_init = true;
    }
    if (!g_mic_worker_started) {
        if (task_create(s40_lea_mic_worker_task, NULL, "s40_mic") == 0) {
            g_mic_worker_started = true;
        }
    }
}

static uint32_t s40_lea_freq_idx_to_hz(uint32_t idx)
{
    static const uint32_t k_tbl[] = {
        0u, 8000u, 11025u, 16000u, 22050u, 24000u, 32000u, 44100u, 48000u
    };
    return (idx < (sizeof(k_tbl) / sizeof(k_tbl[0]))) ? k_tbl[idx] : 0u;
}

static bool s40_lea_mic_read_ascs_cfg(uint16_t cis_hdl, uint16_t acl_hint,
                                      uint32_t *out_sr, uint8_t *out_dms, uint16_t *out_oct)
{
    u16 acl_hdl = acl_hint;
    u8 ase_id = 0u;
    if (get_source_ase_id_by_cis_handle(cis_hdl, &acl_hdl, &ase_id) > 0 &&
        acl_hdl != 0u && ase_id != 0u) {
        const uint8_t *cfg = (const uint8_t *)ascs_server_get_codec_configuration(acl_hdl, ase_id);
        if (cfg != NULL) {
            uint32_t sr_idx = 0u, fd_idx = 0u;
            uint16_t oct = 0u;
            memcpy(&sr_idx, cfg + 0x24u, sizeof(sr_idx));
            memcpy(&fd_idx, cfg + 0x28u, sizeof(fd_idx));
            memcpy(&oct,    cfg + 0x30u, sizeof(oct));
            const uint32_t sr = s40_lea_freq_idx_to_hz(sr_idx);
            const uint8_t dms = (fd_idx == 0u) ? 75u : 100u;
            if ((sr == 16000u || sr == 24000u || sr == 32000u || sr == 48000u || sr == 8000u) &&
                oct >= 20u && oct <= S40_LEA_MIC_MAX_OCTETS) {
                *out_sr  = sr;
                *out_dms = dms;
                *out_oct = oct;
                return true;
            }
        }
    }
    return false;
}

static void s40_lea_mic_adc_output(void *priv, s16 *data, int bytes)
{
    s40_lea_mic_ctx_t *ctx = (s40_lea_mic_ctx_t *)priv;
    if (g_mic_tx_halted || ctx == NULL || ctx != g_mic_ctx || data == NULL || bytes <= 0) { return; }
    const uint32_t nsmp = (uint32_t)bytes / sizeof(int16_t);
    if (nsmp == 0u || nsmp > S40_LEA_MIC_MAX_FRAME_SMP) { return; }

    uint32_t raw_peak = 0u;
    uint32_t out_peak = 0u;
    const uint32_t wr = ctx->ring_wr;
    const uint32_t rd = ctx->ring_rd;
    const uint32_t used = wr - rd;
    const bool drop = (used + nsmp > S40_LEA_MIC_RING_SAMPLES);
    int32_t x1 = ctx->hpf_x1;
    int32_t y1 = ctx->hpf_y1;
    for (uint32_t i = 0u; i < nsmp; ++i) {
        const int32_t x = (int32_t)data[i];
        const uint32_t rmag = (uint32_t)(x < 0 ? -x : x);
        if (rmag > raw_peak) { raw_peak = rmag; }

        /* 1st-order DC-blocking HPF (R = 254/256 ~= 0.9922, ~20 Hz @ 16 kHz)
         * + +14.8 dB (5.5x) digital voice makeup gain with hard-clip protection. */
        const int32_t y = x - x1 + ((y1 * 254) >> 8);
        x1 = x;
        y1 = y;
        int32_t boosted = (y * (int32_t)S40_LEA_MIC_GAIN_Q8) >> 8;
        if (boosted > 32767)       { boosted = 32767; }
        else if (boosted < -32768) { boosted = -32768; }
        const uint32_t omag = (uint32_t)(boosted < 0 ? -boosted : boosted);
        if (omag > out_peak) { out_peak = omag; }
        if (!drop) {
            ctx->pcm_ring[(wr + i) & S40_LEA_MIC_RING_MASK] = (int16_t)boosted;
        }
    }
    ctx->hpf_x1 = x1;
    ctx->hpf_y1 = y1;
    if (raw_peak > g_mic_diag.raw_peak_max) { g_mic_diag.raw_peak_max = raw_peak; }
    if (out_peak > g_mic_diag.peak_max)     { g_mic_diag.peak_max = out_peak; }
    g_mic_diag.adc_blocks++;

    if (drop) {
        g_mic_diag.ring_drop_n++;
        return;
    }
    asm volatile("" ::: "memory");
    ctx->ring_wr = wr + nsmp;
    if (g_mic_worker_started) {
        (void)os_sem_post(&g_mic_tx_sem);
    }
}

static u16 s40_lea_mic_enc_input(void *priv, u8 *buf, u16 len)
{
    s40_lea_mic_ctx_t *ctx = (s40_lea_mic_ctx_t *)priv;
    if (ctx == NULL || buf == NULL) { return 0u; }
    const u16 need = (u16)(ctx->frame_samples * sizeof(int16_t));
    const u16 copy = (len < need) ? len : need;
    if (g_mic_muted) {
        memset(buf, 0, copy);
    } else {
        memcpy(buf, ctx->cur_pcm, copy);
    }
    return copy;
}

static u16 s40_lea_mic_enc_output(void *priv, u8 *buf, u16 len)
{
    s40_lea_mic_ctx_t *ctx = (s40_lea_mic_ctx_t *)priv;
    if (ctx == NULL || buf == NULL || len == 0u || len > S40_LEA_MIC_MAX_OCTETS) {
        return 0u;
    }
    memcpy(ctx->iso_pkt + S40_LEA_MIC_ISO_HDR_BYTES, buf, len);
    ctx->enc_out_len = len;
    return len;
}

static void s40_lea_mic_close_now(void)
{
    g_mic_tx_halted = true;
    g_mic_waiting_anc = false;
    if (g_mic_sync_init) { (void)os_mutex_pend(&g_mic_ctx_mutex, 0); }
    s40_lea_mic_ctx_t *ctx = g_mic_ctx;
    if (ctx != NULL) {
        g_mic_ctx = NULL;
        /* Match BR50 SDK adc_file.c:1065: stop ADC DMA hardware BEFORE unlinking the output
         * handler, then wait 20 ms outside the mutex before freeing ctx so any in-flight
         * CPU1 ADC ISR has guaranteed returned before memory is reclaimed. */
        if (ctx->adc_open) {
            (void)audio_adc_mic_close(&ctx->mic);
            ctx->adc_open = false;
        }
        if (ctx->adc_attached) {
            audio_adc_del_output_handler(&adc_hdl, &ctx->output);
            ctx->adc_attached = false;
        }
    }
    if (g_mic_sync_init) { (void)os_mutex_post(&g_mic_ctx_mutex); }
    if (ctx != NULL) {
        (void)os_time_dly(2);
        if (ctx->scratch_buf != NULL) { free(ctx->scratch_buf); ctx->scratch_buf = NULL; }
        if (ctx->work_buf != NULL)    { free(ctx->work_buf); ctx->work_buf = NULL; }
        free(ctx);
        g_mic_diag.close_n++;
        s40_br50_lea_release_clock_if_idle();
    }
    if (g_mic_anc_reserved) {
        g_mic_anc_reserved = false;
        s40_br50_anc_hfp_release();
    }
}

static int s40_lea_mic_open_now(uint16_t cis_hdl, uint16_t acl_hdl, uint16_t max_pdu, uint8_t bn)
{
    if (g_mic_ctx != NULL) {
        /* Close previous context while keeping ANC reservation intact for re-open. */
        const bool keep_anc = g_mic_anc_reserved;
        g_mic_anc_reserved = false;
        s40_lea_mic_close_now();
        g_mic_anc_reserved = keep_anc;
    }
    if (cis_hdl == 0u || max_pdu < 20u) { return -22; }
    if (audio_adc_is_active() || adc_hdl.hw_buf != NULL) { return -16; }

    /* Resolve negotiated ASCS Source ASE LC3 parameters; fall back safely from Max_PDU_P_To_C. */
    uint32_t sr  = 16000u;
    uint8_t  dms = 100u;
    uint16_t oct = (max_pdu <= S40_LEA_MIC_MAX_OCTETS) ? max_pdu : S40_LEA_MIC_MAX_OCTETS;
    if (!s40_lea_mic_read_ascs_cfg(cis_hdl, acl_hdl, &sr, &dms, &oct)) {
        if (max_pdu <= 30u)      { sr = 16000u; dms = 100u; oct = 30u; }
        else if (max_pdu <= 40u) { sr = 16000u; dms = 100u; oct = 40u; }
        else if (max_pdu <= 60u) { sr = 32000u; dms = 100u; oct = 60u; }
        else if (max_pdu <= 80u) { sr = 32000u; dms = 100u; oct = 80u; }
        else                     { sr = 48000u; dms = 100u; oct = (max_pdu <= 100u) ? max_pdu : 100u; }
    }
    if (oct > max_pdu) { oct = max_pdu; }
    if (oct > S40_LEA_MIC_MAX_OCTETS) { oct = S40_LEA_MIC_MAX_OCTETS; }

    const uint16_t frame_smp = (uint16_t)((sr * (uint32_t)dms) / 10000u);
    if (frame_smp == 0u || frame_smp > S40_LEA_MIC_MAX_FRAME_SMP) { return -22; }

#if defined(S40_OPEN_LC3_DEC) && S40_OPEN_LC3_DEC
    /* Experimental open LC3 decoder omits closed lib_lc3_codec.a (no open encoder yet). */
    LC3_CODEC_OPS *ops = NULL;
#else
    LC3_CODEC_OPS *ops = get_lc3_enc_ops();
#endif
    if (ops == NULL) { return -38; }

    s40_lea_mic_ctx_t *ctx = (s40_lea_mic_ctx_t *)zalloc(sizeof(*ctx));
    if (ctx == NULL) { return -12; }

    ctx->cis_hdl          = cis_hdl;
    ctx->max_pdu          = max_pdu;
    ctx->bn               = (bn != 0u) ? bn : 1u;
    ctx->sample_rate_hz   = sr;
    ctx->frame_dms        = dms;
    ctx->octets_per_frame = oct;
    ctx->frame_samples    = frame_smp;
    ctx->enc_ops          = ops;
    ctx->enc_info.sr      = sr;
    ctx->enc_info.br      = (uint32_t)oct * 80000u / (uint32_t)dms;
    ctx->enc_info.fr_dms  = dms;
    ctx->enc_info.ep_mode = 0u;
    ctx->enc_info.nch     = 1u;
    ctx->enc_info.if_s24  = 0u;

    const u32 work_sz = ops->need_dcbuf_size(&ctx->enc_info);
    const u32 st_sz   = ops->need_stbuf_size(&ctx->enc_info);
    ctx->work_buf     = (work_sz != 0u) ? zalloc(work_sz) : NULL;
    ctx->scratch_buf  = (st_sz != 0u) ? zalloc(st_sz) : NULL;
    if (ctx->work_buf == NULL || ctx->scratch_buf == NULL) {
        g_mic_ctx = ctx;
        s40_lea_mic_close_now();
        return -12;
    }
    ctx->enc_io.priv        = ctx;
    ctx->enc_io.input_data  = s40_lea_mic_enc_input;
    ctx->enc_io.output_data = s40_lea_mic_enc_output;
    ops->open(ctx->work_buf, &ctx->enc_io, &ctx->enc_info);

    s40_br50_lea_hold_clock();
    adc_hdl.bit_width = ADC_BIT_WIDTH_16;
    s40_br50_talk_mic_ensure_ch_added();

    const struct adc_platform_cfg *board = &adc_platform_cfg_table[S40_LEA_MIC_ADC_CH];
    struct mic_open_param param = {
        .mic_mode      = board->mic_mode,
        .mic_ain_sel   = board->mic_ain_sel,
        .mic_bias_sel  = board->mic_bias_sel,
        .mic_bias_rsel = board->mic_bias_rsel,
        .mic_dcc       = board->mic_dcc,
        .mic_dcc_en    = board->mic_dcc_en,
    };
    const u32 channel = AUDIO_ADC_MIC(S40_LEA_MIC_ADC_CH);
    (void)audio_adc_mic_set_sample_rate(&ctx->mic, (int)sr);
    int rc = audio_adc_mic_open(&ctx->mic, channel, &adc_hdl, &param);
    if (rc != 0) {
        g_mic_ctx = ctx;
        s40_lea_mic_close_now();
        return rc;
    }
    ctx->adc_open = true;
    (void)audio_adc_mic_set_gain(&ctx->mic, channel, S40_LEA_MIC_GAIN);
    audio_adc_mic_gain_boost(channel, 1u);

    s16 *dma_buf = (s16 *)zalloc((size_t)frame_smp * S40_LEA_MIC_DMA_BUFFERS * sizeof(s16));
    if (dma_buf == NULL) {
        g_mic_ctx = ctx;
        s40_lea_mic_close_now();
        return -12;
    }
    rc = audio_adc_mic_set_buffs(&ctx->mic, dma_buf,
                                 (int)(frame_smp * sizeof(s16)), S40_LEA_MIC_DMA_BUFFERS);
    if ((void *)adc_hdl.hw_buf != (void *)dma_buf) {
        free(dma_buf);
        if (rc == 0) { rc = -16; }
    }
    s40_lea_mic_ensure_worker();
    if (rc == 0) {
        ctx->output.priv    = ctx;
        ctx->output.handler = s40_lea_mic_adc_output;
        ctx->last_log_ms    = s40_hal_uptime_ms();
        g_mic_ctx = ctx;
        g_mic_tx_halted = false;
        audio_adc_add_output_handler(&adc_hdl, &ctx->output);
        ctx->adc_attached = true;
        rc = audio_adc_mic_start(&ctx->mic);
    }
    if (rc != 0) {
        g_mic_ctx = ctx;
        s40_lea_mic_close_now();
        return rc;
    }

    g_mic_diag.open_n++;
    g_mic_diag.last_cis     = cis_hdl;
    g_mic_diag.last_sr      = (uint16_t)sr;
    g_mic_diag.last_dms     = dms;
    g_mic_diag.last_oct     = oct;
    g_mic_diag.last_open_rc = 0;
    g_mic_diag.raw_peak_max = 0u;
    g_mic_diag.peak_max     = 0u;
    s40_log("[S40:LEA MIC OPEN cis=0x%04x sr=%u dms=%u oct=%u br=%u w=%u]\n",
            (unsigned)cis_hdl, (unsigned)sr, (unsigned)dms,
            (unsigned)oct, (unsigned)ctx->enc_info.br,
            (unsigned)g_mic_worker_started);
    return 0;
}

void s40_br50_lea_mic_request_start(uint16_t cis_hdl, uint16_t acl_hdl,
                                    uint16_t max_pdu, uint8_t bn)
{
    spin_lock(&g_mic_req_lock);
    g_mic_req_cis_hdl = cis_hdl;
    g_mic_req_acl_hdl = acl_hdl;
    g_mic_req_max_pdu = max_pdu;
    g_mic_req_bn      = bn;
    g_mic_close_req   = false;
    g_mic_open_req    = true;
    spin_unlock(&g_mic_req_lock);
}

void s40_br50_lea_mic_request_stop(uint16_t cis_hdl)
{
    spin_lock(&g_mic_req_lock);
    if (cis_hdl == 0u || cis_hdl == g_mic_req_cis_hdl ||
        (g_mic_ctx != NULL && cis_hdl == g_mic_ctx->cis_hdl)) {
        g_mic_tx_halted   = true;
        g_mic_open_req    = false;
        g_mic_close_req   = true;
        g_mic_req_cis_hdl = 0u;
    }
    spin_unlock(&g_mic_req_lock);
}

void s40_br50_lea_mic_set_muted(bool muted)
{
    g_mic_muted = muted;
}

bool s40_br50_lea_mic_is_active(void)
{
    return (g_mic_ctx != NULL) || g_mic_open_req || g_mic_waiting_anc;
}

static void s40_lea_mic_drain_locked(void)
{
    s40_lea_mic_ctx_t *ctx = g_mic_ctx;
    if (g_mic_tx_halted || g_mic_close_req || ctx == NULL ||
        ctx->enc_ops == NULL || ctx->frame_samples == 0u) {
        return;
    }

    /* Cap queued backlog to <= 3 frames so voice latency stays low (<30 ms). */
    const uint32_t max_backlog = (uint32_t)ctx->frame_samples * 3u;
    uint32_t wr = ctx->ring_wr;
    asm volatile("" ::: "memory");
    uint32_t rd = ctx->ring_rd;
    if ((wr - rd) > max_backlog) {
        rd = wr - max_backlog;
        ctx->ring_rd = rd;
    }

    unsigned sent_this_tick = 0u;
    while ((wr - rd) >= ctx->frame_samples && sent_this_tick < 3u) {
        for (uint32_t i = 0u; i < ctx->frame_samples; ++i) {
            ctx->cur_pcm[i] = ctx->pcm_ring[(rd + i) & S40_LEA_MIC_RING_MASK];
        }
        rd += ctx->frame_samples;
        ctx->ring_rd = rd;

        ctx->enc_out_len = 0u;
        (void)ctx->enc_ops->run(ctx->work_buf, ctx->scratch_buf);
        const uint16_t enc_len = ctx->enc_out_len;
        if (enc_len == 0u || enc_len > S40_LEA_MIC_MAX_OCTETS) {
            g_mic_diag.enc_err++;
            continue;
        }
        g_mic_diag.enc_ok++;

        /* Standard HCI ISO Data Packet: PB_Flag=0b10 (complete SDU), TS_Flag=0. */
        const uint16_t hdr0     = (uint16_t)((ctx->cis_hdl & 0x0FFFu) | (0x2u << 12u));
        const uint16_t load_len = (uint16_t)(enc_len + 4u);
        const uint16_t seq      = ctx->tx_seq++;
        ctx->iso_pkt[0] = (uint8_t)(hdr0 & 0xFFu);
        ctx->iso_pkt[1] = (uint8_t)(hdr0 >> 8u);
        ctx->iso_pkt[2] = (uint8_t)(load_len & 0xFFu);
        ctx->iso_pkt[3] = (uint8_t)(load_len >> 8u);
        ctx->iso_pkt[4] = (uint8_t)(seq & 0xFFu);
        ctx->iso_pkt[5] = (uint8_t)(seq >> 8u);
        ctx->iso_pkt[6] = (uint8_t)(enc_len & 0xFFu);
        ctx->iso_pkt[7] = (uint8_t)((enc_len >> 8u) & 0x0Fu);
        if (g_mic_tx_halted || g_mic_close_req || ll_cis_exist_established() == 0u) {
            break;
        }
        (void)hci_send_iso_packet(ctx->iso_pkt, (uint16_t)(S40_LEA_MIC_ISO_HDR_BYTES + enc_len));
        g_mic_diag.iso_tx_n++;
        sent_this_tick++;
    }
}

void s40_br50_lea_mic_poll(void)
{
    bool do_close = false, do_open = false;
    uint16_t cis_hdl = 0u, acl_hdl = 0u, max_pdu = 0u;
    uint8_t bn = 0u;
    spin_lock(&g_mic_req_lock);
    if (g_mic_close_req) {
        g_mic_close_req = false;
        do_close = true;
    }
    if (g_mic_open_req) {
        g_mic_open_req = false;
        do_open = true;
        cis_hdl = g_mic_req_cis_hdl;
        acl_hdl = g_mic_req_acl_hdl;
        max_pdu = g_mic_req_max_pdu;
        bn      = g_mic_req_bn;
    }
    spin_unlock(&g_mic_req_lock);

    if (do_close) {
        s40_lea_mic_close_now();
    }
    const uint32_t now_ms = s40_hal_uptime_ms();
    if (do_open) {
        g_mic_pend_cis_hdl    = cis_hdl;
        g_mic_pend_acl_hdl    = acl_hdl;
        g_mic_pend_max_pdu    = max_pdu;
        g_mic_pend_bn         = bn;
        g_mic_waiting_anc     = true;
        g_mic_anc_deadline_ms = now_ms + S40_LEA_MIC_ANC_WAIT_MS;
    }
    if (g_mic_waiting_anc) {
        /* Reserve analog ADC subsystem cleanly (smooth ~60 ms ANC fade-out, matching HFP)
         * so ADC2 capture succeeds even when ANC / Transparency is active. */
        g_mic_anc_reserved = true;
        if (s40_br50_anc_hfp_reserve(now_ms)) {
            g_mic_waiting_anc = false;
            const int rc = s40_lea_mic_open_now(g_mic_pend_cis_hdl, g_mic_pend_acl_hdl,
                                                g_mic_pend_max_pdu, g_mic_pend_bn);
            g_mic_diag.last_open_rc = rc;
            if (rc != 0) {
                if (g_mic_anc_reserved) {
                    g_mic_anc_reserved = false;
                    s40_br50_anc_hfp_release();
                }
                s40_log("[S40:LEA MIC OPEN FAIL cis=0x%04x rc=%d]\n",
                        (unsigned)g_mic_pend_cis_hdl, rc);
            }
        } else if ((int32_t)(now_ms - g_mic_anc_deadline_ms) >= 0) {
            g_mic_waiting_anc = false;
            g_mic_diag.last_open_rc = -16;
            if (g_mic_anc_reserved) {
                g_mic_anc_reserved = false;
                s40_br50_anc_hfp_release();
            }
            s40_log("[S40:LEA MIC ANC_TIMEOUT cis=0x%04x]\n", (unsigned)g_mic_pend_cis_hdl);
        }
    }

    if (!g_mic_worker_started && g_mic_ctx != NULL) {
        if (g_mic_sync_init) { (void)os_mutex_pend(&g_mic_ctx_mutex, 0); }
        s40_lea_mic_drain_locked();
        if (g_mic_sync_init) { (void)os_mutex_post(&g_mic_ctx_mutex); }
    }
    if (g_mic_ctx != NULL && s40_hal_usb_cdc_is_open() &&
        (now_ms - g_mic_ctx->last_log_ms) >= 1000u) {
        g_mic_ctx->last_log_ms = now_ms;
        s40_log("[S40:LEA MIC blk=%u raw=%u peak=%u enc=%u/%u tx=%u drop=%u]\n",
                (unsigned)g_mic_diag.adc_blocks, (unsigned)g_mic_diag.raw_peak_max,
                (unsigned)g_mic_diag.peak_max, (unsigned)g_mic_diag.enc_ok,
                (unsigned)g_mic_diag.enc_err, (unsigned)g_mic_diag.iso_tx_n,
                (unsigned)g_mic_diag.ring_drop_n);
    }
}

void s40_br50_lea_mic_diag(char *out, size_t max)
{
    if (out == NULL || max == 0u) { return; }
    (void)snprintf(out, max,
        "LEA mic active=%u cis=%04x sr=%u dms=%u oct=%u open=%u(rc=%d) blk=%u raw=%u peak=%u enc=%u/%u tx=%u drop=%u\n",
        (unsigned)(g_mic_ctx != NULL), (unsigned)g_mic_diag.last_cis,
        (unsigned)g_mic_diag.last_sr, (unsigned)g_mic_diag.last_dms,
        (unsigned)g_mic_diag.last_oct, (unsigned)g_mic_diag.open_n,
        (int)g_mic_diag.last_open_rc, (unsigned)g_mic_diag.adc_blocks,
        (unsigned)g_mic_diag.raw_peak_max, (unsigned)g_mic_diag.peak_max,
        (unsigned)g_mic_diag.enc_ok, (unsigned)g_mic_diag.enc_err,
        (unsigned)g_mic_diag.iso_tx_n, (unsigned)g_mic_diag.ring_drop_n);
}

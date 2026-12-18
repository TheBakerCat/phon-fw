/*
 * Phon S40 DOOM Audio Engine (Core 1 Real-Time 22050 Hz Stereo Synthesizer + Mixer)
 *
 * Combines:
 *   1. Authentic 9-voice 2-Operator OPL2/FM synthesizer parsing DOOM GENMIDI
 *      instrument patches + raw MUS (140 Hz) sequences directly from XIP Flash.
 *   2. 8-channel stereo-panned 4-bit IMA-ADPCM SFX mixer streaming nibbles
 *      directly from XIP Flash with zero RAM decompression cache.
 *   3. Direct stereo PCM output into Phon S40 differential capless JL_AUDDAC
 *      through phon_hal_audio_write_cue_pcm() (pure C11, zero SDK includes).
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "phon/hal/audio_hw.h"
#include "phon/hal/os.h"

#include "doomdef.h"
#include "doomtype.h"
#include "i_sound.h"
#include "sounds.h"
#include "w_wad.h"
#include "phon_doom_platform.h"

#define PHON_AUDIO_RATE_HZ      22050u
#define PHON_AUDIO_CHUNK_FRAMES 256u
#define PHON_MUS_TICK_HZ        140u
#define PHON_MUS_SAMPLES_TICK   (PHON_AUDIO_RATE_HZ / PHON_MUS_TICK_HZ) /* 157 */
#define PHON_FM_VOICES          9u
#define PHON_SFX_CHANNELS       MAX_CHANNELS

const int snd_samplerate = (int)PHON_AUDIO_RATE_HZ;

/* -------------------------------------------------------------------------
 * 1. Compact Quarter-Wave Sine Table (256 entries, Q15) for OPL2 Waveforms
 * ------------------------------------------------------------------------- */
static const int16_t k_qsin256[256] = {
        0,   201,   402,   603,   804,  1005,  1206,  1407,
     1608,  1809,  2010,  2211,  2411,  2612,  2812,  3013,
     3212,  3412,  3612,  3811,  4011,  4210,  4409,  4608,
     4807,  5005,  5203,  5401,  5599,  5797,  5994,  6191,
     6388,  6584,  6780,  6976,  7172,  7367,  7562,  7757,
     7951,  8145,  8339,  8532,  8725,  8918,  9110,  9302,
     9493,  9684,  9875, 10065, 10255, 10444, 10633, 10821,
    11009, 11197, 11384, 11570, 11756, 11942, 12127, 12312,
    12496, 12680, 12863, 13045, 13227, 13408, 13589, 13769,
    13949, 14128, 14306, 14484, 14661, 14837, 15013, 15188,
    15363, 15537, 15710, 15883, 16055, 16226, 16397, 16567,
    16736, 16904, 17072, 17239, 17405, 17571, 17735, 17899,
    18063, 18225, 18387, 18548, 18708, 18867, 19026, 19184,
    19341, 19497, 19652, 19807, 19960, 20113, 20265, 20416,
    20566, 20716, 20864, 21012, 21159, 21305, 21450, 21594,
    21737, 21879, 22020, 22161, 22300, 22439, 22576, 22713,
    22848, 22983, 23117, 23249, 23381, 23512, 23641, 23770,
    23897, 24024, 24149, 24274, 24397, 24519, 24641, 24761,
    24880, 24998, 25115, 25230, 25345, 25458, 25571, 25682,
    25792, 25901, 26008, 26115, 26220, 26324, 26427, 26529,
    26629, 26729, 26827, 26924, 27020, 27114, 27208, 27300,
    27391, 27481, 27569, 27656, 27742, 27827, 27910, 27992,
    28073, 28153, 28231, 28308, 28384, 28459, 28532, 28604,
    28675, 28744, 28812, 28879, 28945, 29009, 29072, 29134,
    29194, 29253, 29311, 29368, 29423, 29477, 29529, 29581,
    29631, 29680, 29727, 29773, 29818, 29861, 29904, 29945,
    29984, 30023, 30060, 30095, 30130, 30163, 30195, 30225,
    30255, 30283, 30309, 30335, 30359, 30381, 30403, 30423,
    30442, 30460, 30476, 30491, 30505, 30517, 30529, 30539,
    30547, 30555, 30561, 30566, 30570, 30572, 30573, 30573,
    30572, 30570, 30566, 30561, 30555, 30547, 30539, 30529,
    30517, 30505, 30491, 30476, 30460, 30442, 30423, 30403,
};

static inline int32_t opl2_wave(uint32_t phase_10b, uint8_t wf)
{
    const uint32_t p = phase_10b & 1023u;
    const uint32_t quad = p >> 8;
    const uint32_t idx = p & 255u;
    int32_t v;
    if ((quad & 1u) == 0u) {
        v = k_qsin256[idx];
    } else {
        v = k_qsin256[255u - idx];
    }
    switch (wf & 3u) {
    case 0u: return (quad >= 2u) ? -v : v;                 /* full sine */
    case 1u: return (quad >= 2u) ? 0 : v;                  /* half-sine */
    case 2u: return v;                                     /* abs-sine */
    default: return ((quad & 1u) != 0u) ? 0 : v;           /* quarter-sine */
    }
}

/* MIDI note 0..127 frequency in Hz * 16 (fixed-point Q4, A4=69 -> 440.0 Hz) */
static const uint32_t k_note_freq_q4[12] = {
    /* C0..B0 * 16: 8.1758..15.4339 Hz * 16 */
    131u, 139u, 147u, 156u, 165u, 175u, 185u, 196u, 208u, 220u, 233u, 247u
};

/* OPL2 frequency multiplier table (x2 so 0.5x = 1) */
static const uint8_t k_opl_mult2[16] = {
    1u, 2u, 4u, 6u, 8u, 10u, 12u, 14u, 16u, 18u, 20u, 20u, 24u, 24u, 30u, 30u
};

/* -------------------------------------------------------------------------
 * 2. GENMIDI Instrument Format & 9-Voice 2-Operator OPL2/FM Synth + MUS Player
 * ------------------------------------------------------------------------- */
typedef struct __attribute__((packed)) {
    uint8_t tremolo;
    uint8_t attack_decay;
    uint8_t sustain_release;
    uint8_t waveform;
    uint8_t scale;
    uint8_t level;
} genmidi_op_t;

typedef struct __attribute__((packed)) {
    genmidi_op_t mod;
    uint8_t      feedback;
    genmidi_op_t car;
    uint8_t      unused;
    int16_t      base_note_offset;
} genmidi_voice_t;

typedef struct __attribute__((packed)) {
    uint16_t        flags;
    uint8_t         fine_tuning;
    uint8_t         fixed_note;
    genmidi_voice_t voices[2];
} genmidi_instr_t;

typedef struct {
    bool     active;
    bool     gate;
    bool     is_perc;
    uint8_t  channel;
    uint8_t  note;
    uint8_t  vol;
    uint8_t  pan;
    uint8_t  wf_mod;
    uint8_t  wf_car;
    uint8_t  fb_shift;
    uint8_t  additive;
    uint32_t age;
    uint32_t phase_mod;
    uint32_t inc_mod;
    uint32_t phase_car;
    uint32_t inc_car;
    int32_t  env_car;      /* Q15: 0..32767 */
    int32_t  env_mod;      /* Q15: 0..32767 */
    int32_t  sustain_car;
    int32_t  sustain_mod;
    int32_t  att_car;
    int32_t  dec_car;
    int32_t  rel_car;
    int32_t  att_mod;
    int32_t  dec_mod;
    int32_t  rel_mod;
    int32_t  mod_depth_q15;
    int32_t  car_gain_q15;
    int32_t  prev_mod;
    uint8_t  env_stage;    /* 0=off, 1=attack, 2=decay, 3=sustain, 4=release */
} phon_fm_voice_t;

typedef struct {
    uint8_t instrument;
    uint8_t volume;
    uint8_t pan;
    int8_t  pitch_bend; /* -64..+63 semitone fraction */
    uint8_t last_vel;
} phon_mus_ch_t;

static const genmidi_instr_t *g_genmidi = NULL;
static const uint8_t *g_mus_data = NULL;
static uint32_t       g_mus_len = 0u;
static uint32_t       g_mus_score_start = 0u;
static uint32_t       g_mus_pos = 0u;
static uint32_t       g_mus_delay_ticks = 0u;
static uint32_t       g_mus_tick_acc = 0u;
static volatile bool  g_mus_playing = false;
static volatile bool  g_mus_paused = false;
static volatile bool  g_mus_loop = true;
static volatile int   g_mus_volume = 12; /* 0..15 */
static uint32_t       g_voice_age = 1u;
static uint32_t       g_noise_lfsr = 0x12345678u;

static phon_fm_voice_t g_fm_voices[PHON_FM_VOICES];
static phon_mus_ch_t   g_mus_ch[16];

static uint32_t note_to_phase_inc(int note, int8_t bend, uint8_t mult2)
{
    if (note < 12)  { note = 12; }
    if (note > 115) { note = 115; }
    const int oct = note / 12;
    const int semi = note % 12;
    uint32_t hz_q4 = k_note_freq_q4[semi] << (unsigned)oct;
    if (bend != 0) {
        /* +/- 2 semitones (~12%) across bend -64..+63 */
        const int32_t delta = ((int32_t)hz_q4 * (int32_t)bend) / 512;
        hz_q4 = (uint32_t)((int32_t)hz_q4 + delta);
    }
    /* Phase is 24-bit fixed (top 10 bits = 1024-step waveform index):
     * inc = hz * (mult2 / 2) * 2^24 / 22050 = hz_q4 * mult2 * 2^19 / 22050 */
    const uint64_t num = (uint64_t)hz_q4 * (uint64_t)mult2 * (1ULL << 19);
    return (uint32_t)(num / PHON_AUDIO_RATE_HZ);
}

static int32_t opl_rate_step(uint8_t nibble, bool is_attack)
{
    if (nibble == 0u) { return is_attack ? 32767 : 1; }
    if (nibble >= 15u) { return 32767; }
    /* Exponential envelope speed calibrated for 22050 Hz */
    const int32_t base = is_attack ? 4 : 1;
    return base << (nibble > 11u ? 11u : nibble);
}

static int32_t opl_tl_to_q15(uint8_t tl63)
{
    /* OPL2 total level attenuation: 0 = full (32767), 63 = -47.25 dB (~142) */
    const uint32_t tl = tl63 & 63u;
    int32_t g = 32767;
    /* ~0.75 dB per step -> multiply by 0.917^(tl) using shift per 8 steps */
    const uint32_t shifts = tl >> 3;
    if (shifts < 15u) { g >>= shifts; } else { return 0; }
    const uint32_t rem = tl & 7u;
    /* Linear interpolate within 6 dB octave */
    g -= (g * (int32_t)rem) >> 4;
    return g;
}

static void fm_note_on(uint8_t ch, uint8_t note, uint8_t vel)
{
    const bool is_perc = (ch == 15u);
    const genmidi_instr_t *ins = NULL;
    if (g_genmidi != NULL) {
        if (is_perc) {
            if (note >= 35u && note <= 81u) {
                ins = &g_genmidi[128u + (note - 35u)];
            } else {
                ins = &g_genmidi[128u];
            }
        } else {
            ins = &g_genmidi[g_mus_ch[ch].instrument % 128u];
        }
    }

    /* Find free or oldest voice */
    unsigned slot = 0u;
    uint32_t best_age = 0xFFFFFFFFu;
    for (unsigned i = 0u; i < PHON_FM_VOICES; ++i) {
        if (!g_fm_voices[i].active) { slot = i; break; }
        if (g_fm_voices[i].age < best_age) {
            best_age = g_fm_voices[i].age;
            slot = i;
        }
    }

    phon_fm_voice_t *v = &g_fm_voices[slot];
    memset(v, 0, sizeof(*v));
    v->active = true;
    v->gate = true;
    v->is_perc = is_perc;
    v->channel = ch;
    v->note = note;
    v->vol = (uint8_t)(((uint32_t)vel * (uint32_t)g_mus_ch[ch].volume) >> 7);
    v->pan = g_mus_ch[ch].pan;
    v->age = ++g_voice_age;
    v->env_stage = 1u;

    int play_note = (int)note;
    if (ins != NULL) {
        const genmidi_voice_t *gv = &ins->voices[0];
        if ((ins->flags & 1u) != 0u && ins->fixed_note > 0u) {
            play_note = (int)ins->fixed_note;
        } else {
            play_note += (int)gv->base_note_offset;
        }
        const uint8_t mult_m = k_opl_mult2[gv->mod.tremolo & 0x0Fu];
        const uint8_t mult_c = k_opl_mult2[gv->car.tremolo & 0x0Fu];
        v->inc_mod = note_to_phase_inc(play_note, g_mus_ch[ch].pitch_bend, mult_m);
        v->inc_car = note_to_phase_inc(play_note, g_mus_ch[ch].pitch_bend, mult_c);
        v->wf_mod = gv->mod.waveform & 3u;
        v->wf_car = gv->car.waveform & 3u;
        v->fb_shift = (gv->feedback >> 1) & 7u;
        v->additive = gv->feedback & 1u;
        v->mod_depth_q15 = opl_tl_to_q15(gv->mod.level);
        v->car_gain_q15  = opl_tl_to_q15(gv->car.level);
        v->att_mod = opl_rate_step(gv->mod.attack_decay >> 4, true);
        v->dec_mod = opl_rate_step(gv->mod.attack_decay & 0x0Fu, false);
        v->sustain_mod = ((int32_t)(15u - (gv->mod.sustain_release >> 4))) << 11;
        v->rel_mod = opl_rate_step(gv->mod.sustain_release & 0x0Fu, false);
        v->att_car = opl_rate_step(gv->car.attack_decay >> 4, true);
        v->dec_car = opl_rate_step(gv->car.attack_decay & 0x0Fu, false);
        v->sustain_car = ((int32_t)(15u - (gv->car.sustain_release >> 4))) << 11;
        v->rel_car = opl_rate_step(gv->car.sustain_release & 0x0Fu, false);
        if (is_perc) {
            v->sustain_car = 0;
            if (v->dec_car < 48) { v->dec_car = 48; }
        }
    } else {
        v->inc_mod = note_to_phase_inc(play_note, 0, 2u);
        v->inc_car = note_to_phase_inc(play_note, 0, 2u);
        v->mod_depth_q15 = 12000;
        v->car_gain_q15 = 24000;
        v->att_car = 2048; v->dec_car = 16; v->sustain_car = 16384; v->rel_car = 64;
        v->att_mod = 2048; v->dec_mod = 32; v->sustain_mod = 8192;  v->rel_mod = 64;
    }
}

static void fm_note_off(uint8_t ch, uint8_t note)
{
    for (unsigned i = 0u; i < PHON_FM_VOICES; ++i) {
        if (g_fm_voices[i].active && g_fm_voices[i].channel == ch &&
            g_fm_voices[i].note == note && g_fm_voices[i].gate) {
            g_fm_voices[i].gate = false;
            g_fm_voices[i].env_stage = 4u;
        }
    }
}

static void mus_reset_channels(void)
{
    for (unsigned c = 0u; c < 16u; ++c) {
        g_mus_ch[c].instrument = 0u;
        g_mus_ch[c].volume = 100u;
        g_mus_ch[c].pan = 64u;
        g_mus_ch[c].pitch_bend = 0;
        g_mus_ch[c].last_vel = 100u;
    }
    memset(g_fm_voices, 0, sizeof(g_fm_voices));
}

static void mus_step_tick(void)
{
    if (!g_mus_playing || g_mus_paused || g_mus_data == NULL || g_mus_len == 0u) {
        return;
    }
    if (g_mus_delay_ticks > 0u) {
        g_mus_delay_ticks--;
        return;
    }

    unsigned guard = 0u;
    while (g_mus_pos < g_mus_len && guard++ < 64u) {
        const uint8_t ev = g_mus_data[g_mus_pos++];
        const bool last = (ev & 0x80u) != 0u;
        const uint8_t type = (ev >> 4) & 0x07u;
        const uint8_t ch = ev & 0x0Fu;

        if (type == 0u) { /* Release note */
            if (g_mus_pos >= g_mus_len) { break; }
            const uint8_t note = g_mus_data[g_mus_pos++] & 0x7Fu;
            fm_note_off(ch, note);
        } else if (type == 1u) { /* Play note */
            if (g_mus_pos >= g_mus_len) { break; }
            const uint8_t d = g_mus_data[g_mus_pos++];
            const uint8_t note = d & 0x7Fu;
            uint8_t vel = g_mus_ch[ch].last_vel;
            if ((d & 0x80u) != 0u) {
                if (g_mus_pos >= g_mus_len) { break; }
                vel = g_mus_data[g_mus_pos++] & 0x7Fu;
                g_mus_ch[ch].last_vel = vel;
            }
            fm_note_on(ch, note, vel);
        } else if (type == 2u) { /* Pitch bend */
            if (g_mus_pos >= g_mus_len) { break; }
            const uint8_t b = g_mus_data[g_mus_pos++];
            g_mus_ch[ch].pitch_bend = (int8_t)((int)b - 128) / 2;
        } else if (type == 3u) { /* System event */
            if (g_mus_pos >= g_mus_len) { break; }
            const uint8_t sys = g_mus_data[g_mus_pos++] & 0x7Fu;
            if (sys == 10u || sys == 11u || sys == 14u) {
                for (unsigned i = 0u; i < PHON_FM_VOICES; ++i) {
                    if (g_fm_voices[i].channel == ch) {
                        g_fm_voices[i].gate = false;
                        g_fm_voices[i].env_stage = 4u;
                    }
                }
            }
        } else if (type == 4u) { /* Controller */
            if (g_mus_pos + 1u >= g_mus_len) { break; }
            const uint8_t ctrl = g_mus_data[g_mus_pos++] & 0x7Fu;
            const uint8_t val  = g_mus_data[g_mus_pos++] & 0x7Fu;
            if (ctrl == 0u)      { g_mus_ch[ch].instrument = val; }
            else if (ctrl == 3u) { g_mus_ch[ch].volume = val; }
            else if (ctrl == 4u) { g_mus_ch[ch].pan = val; }
        } else if (type == 6u) { /* Score end */
            if (g_mus_loop) {
                g_mus_pos = g_mus_score_start;
                g_mus_delay_ticks = 0u;
            } else {
                g_mus_playing = false;
            }
            return;
        }

        if (last) {
            uint32_t delay = 0u;
            while (g_mus_pos < g_mus_len) {
                const uint8_t b = g_mus_data[g_mus_pos++];
                delay = (delay << 7) | (b & 0x7Fu);
                if ((b & 0x80u) == 0u) { break; }
            }
            g_mus_delay_ticks = delay;
            return;
        }
    }
}

static void fm_synth_sample(int32_t *out_l, int32_t *out_r)
{
    int32_t acc_l = 0;
    int32_t acc_r = 0;
    const int32_t mvol = g_mus_volume;
    if (mvol <= 0 || g_mus_paused) {
        *out_l = 0;
        *out_r = 0;
        return;
    }

    for (unsigned i = 0u; i < PHON_FM_VOICES; ++i) {
        phon_fm_voice_t *v = &g_fm_voices[i];
        if (!v->active) { continue; }

        /* Advance carrier & modulator ADSR envelopes */
        if (v->env_stage == 1u) {
            v->env_car += v->att_car;
            v->env_mod += v->att_mod;
            if (v->env_mod > 32767) { v->env_mod = 32767; }
            if (v->env_car >= 32767) {
                v->env_car = 32767;
                v->env_stage = 2u;
            }
        } else if (v->env_stage == 2u) {
            v->env_car -= v->dec_car;
            v->env_mod -= v->dec_mod;
            if (v->env_mod < v->sustain_mod) { v->env_mod = v->sustain_mod; }
            if (v->env_car <= v->sustain_car) {
                v->env_car = v->sustain_car;
                v->env_stage = (v->sustain_car == 0) ? 4u : 3u;
            }
        } else if (v->env_stage == 4u) {
            v->env_car -= v->rel_car;
            v->env_mod -= v->rel_mod;
            if (v->env_mod < 0) { v->env_mod = 0; }
            if (v->env_car <= 0) {
                v->env_car = 0;
                v->active = false;
                continue;
            }
        }

        v->phase_mod += v->inc_mod;
        v->phase_car += v->inc_car;

        int32_t sample;
        if (v->is_perc && (v->note == 38u || v->note == 40u || v->note == 42u ||
                           v->note == 44u || v->note == 46u || v->note == 49u)) {
            /* Crisp LFSR noise burst for snare/hi-hat/crash */
            const uint32_t bit = ((g_noise_lfsr >> 0) ^ (g_noise_lfsr >> 2) ^
                                  (g_noise_lfsr >> 3) ^ (g_noise_lfsr >> 5)) & 1u;
            g_noise_lfsr = (g_noise_lfsr >> 1) | (bit << 15);
            const int32_t noise = ((int32_t)(g_noise_lfsr & 0x7FFFu) - 16384);
            sample = (noise * v->env_car) >> 16;
        } else {
            const int32_t fb = (v->fb_shift > 0u) ? (v->prev_mod >> (9u - v->fb_shift)) : 0;
            const int32_t mod_raw = opl2_wave((v->phase_mod >> 14) + (uint32_t)fb, v->wf_mod);
            v->prev_mod = mod_raw;
            const int32_t mod_scaled = ((mod_raw * v->env_mod) >> 15);
            const int32_t mod_out = (mod_scaled * v->mod_depth_q15) >> 15;

            if (v->additive != 0u) {
                const int32_t car_raw = opl2_wave(v->phase_car >> 14, v->wf_car);
                const int32_t car_out = (((car_raw * v->env_car) >> 15) * v->car_gain_q15) >> 15;
                sample = (car_out + mod_out) >> 1;
            } else {
                const uint32_t car_ph = (v->phase_car >> 14) + (uint32_t)(mod_out >> 6);
                const int32_t car_raw = opl2_wave(car_ph, v->wf_car);
                sample = (((car_raw * v->env_car) >> 15) * v->car_gain_q15) >> 15;
            }
        }

        const int32_t scaled = (sample * (int32_t)v->vol) >> 8;
        const int32_t pan_r = (int32_t)v->pan;
        const int32_t pan_l = 127 - pan_r;
        acc_l += (scaled * pan_l) >> 7;
        acc_r += (scaled * pan_r) >> 7;
    }

    *out_l = (acc_l * mvol) >> 5;
    *out_r = (acc_r * mvol) >> 5;
}

/* -------------------------------------------------------------------------
 * 3. 8-Channel Stereo 4-bit IMA-ADPCM SFX Mixer (Streamed Directly from XIP)
 * ------------------------------------------------------------------------- */
static const int8_t k_ima_index_table[16] = {
    -1, -1, -1, -1, 2, 4, 6, 8,
    -1, -1, -1, -1, 2, 4, 6, 8
};

static const int16_t k_ima_step_table[89] = {
        7,     8,     9,    10,    11,    12,    13,    14,    16,    17,
       19,    21,    23,    25,    28,    31,    34,    37,    41,    45,
       50,    55,    60,    66,    73,    80,    88,    97,   107,   118,
      130,   143,   157,   173,   190,   209,   230,   253,   279,   307,
      337,   371,   408,   449,   494,   544,   598,   658,   724,   796,
      876,   963,  1060,  1166,  1282,  1411,  1552,  1707,  1878,  2066,
     2272,  2499,  2749,  3024,  3327,  3660,  4026,  4428,  4871,  5358,
     5894,  6484,  7132,  7845,  8630,  9493, 10442, 11487, 12635, 13899,
    15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767
};

typedef struct __attribute__((packed)) {
    uint16_t format;       /* 0x0011 = IMA-ADPCM */
    uint16_t rate;         /* 8000 or 11025 */
    uint32_t sample_count;
    int16_t  init_pred;
    uint8_t  init_index;
    uint8_t  pad;
} phon_adpcm_hdr_t;

typedef struct {
    volatile bool active;
    bool          is_adpcm;
    const uint8_t *data;
    uint32_t      sample_count;
    uint32_t      sample_pos;
    uint32_t      phase_q16;
    uint32_t      step_q16;
    int32_t       predictor;
    int8_t        step_index;
    int16_t       cur_sample;
    int16_t       prev_sample;
    int32_t       gain_l;
    int32_t       gain_r;
} phon_sfx_voice_t;

static phon_sfx_voice_t g_sfx[PHON_SFX_CHANNELS];
static bool     g_dac_stream_open = false;
static volatile uint8_t g_master_vol_pct = 45u;
static uint32_t g_frames_mixed = 0u;
static int16_t  g_pcm_chunk[PHON_AUDIO_CHUNK_FRAMES * 2u];

static int16_t adpcm_next_sample(phon_sfx_voice_t *v)
{
    if (v->sample_pos >= v->sample_count) {
        return 0;
    }
    const uint8_t byte_val = v->data[v->sample_pos >> 1];
    const uint8_t code = ((v->sample_pos & 1u) == 0u) ? (byte_val & 0x0Fu) : (byte_val >> 4);
    v->sample_pos++;

    int32_t step = k_ima_step_table[v->step_index];
    int32_t vpdiff = step >> 3;
    if ((code & 4u) != 0u) { vpdiff += step; }
    if ((code & 2u) != 0u) { vpdiff += step >> 1; }
    if ((code & 1u) != 0u) { vpdiff += step >> 2; }
    if ((code & 8u) != 0u) { v->predictor -= vpdiff; }
    else                   { v->predictor += vpdiff; }

    if (v->predictor > 32767)  { v->predictor = 32767; }
    if (v->predictor < -32768) { v->predictor = -32768; }

    int32_t idx = (int32_t)v->step_index + (int32_t)k_ima_index_table[code];
    if (idx < 0)  { idx = 0; }
    if (idx > 88) { idx = 88; }
    v->step_index = (int8_t)idx;
    return (int16_t)v->predictor;
}

static void sfx_mix_sample(int32_t *out_l, int32_t *out_r)
{
    int32_t acc_l = 0;
    int32_t acc_r = 0;
    for (unsigned i = 0u; i < PHON_SFX_CHANNELS; ++i) {
        phon_sfx_voice_t *v = &g_sfx[i];
        if (!v->active) { continue; }

        v->phase_q16 += v->step_q16;
        while (v->phase_q16 >= 65536u) {
            v->phase_q16 -= 65536u;
            v->prev_sample = v->cur_sample;
            if (v->sample_pos >= v->sample_count) {
                v->active = false;
                break;
            }
            if (v->is_adpcm) {
                v->cur_sample = adpcm_next_sample(v);
            } else {
                v->cur_sample = (int16_t)((int32_t)(int8_t)v->data[v->sample_pos++] << 8);
            }
        }
        if (!v->active) { continue; }

        /* Linear interpolation between prev_sample and cur_sample */
        const int32_t frac = (int32_t)(v->phase_q16 >> 8);
        const int32_t s = v->prev_sample + (((v->cur_sample - v->prev_sample) * frac) >> 8);
        acc_l += (s * v->gain_l) >> 10;
        acc_r += (s * v->gain_r) >> 10;
    }
    *out_l = acc_l;
    *out_r = acc_r;
}

static inline int16_t clamp_s16(int32_t v)
{
    if (v > 32767)  { return 32767; }
    if (v < -32768) { return -32768; }
    return (int16_t)v;
}

void phon_doom_audio_init(void)
{
    memset(g_sfx, 0, sizeof(g_sfx));
    mus_reset_channels();
    g_mus_playing = false;
    g_mus_paused = false;
    g_frames_mixed = 0u;
    g_dac_stream_open = false;
    phon_hal_audio_set_volume_pct(g_master_vol_pct);
}

void phon_doom_audio_set_volume(uint8_t pct)
{
    if (pct > 100u) { pct = 100u; }
    g_master_vol_pct = pct;
    phon_hal_audio_set_volume_pct(pct);
}

uint8_t phon_doom_audio_get_volume(void) { return g_master_vol_pct; }
uint32_t phon_doom_audio_get_frames_mixed(void) { return g_frames_mixed; }

void phon_doom_audio_core1_step(void)
{
    if (!g_dac_stream_open) {
        if (phon_hal_audio_begin_cue(true) == 0) {
            g_dac_stream_open = true;
            phon_hal_audio_set_volume_pct(g_master_vol_pct);
        } else {
            phon_hal_os_sleep_ms(20u);
            return;
        }
    }

    /* Perceptual quadratic volume curve (0% = silence .. 100% = full Q8 256) */
    const uint32_t vp = (uint32_t)g_master_vol_pct;
    const int32_t gain_q8 = (int32_t)((vp * vp * 256u + 5000u) / 10000u);

    for (unsigned i = 0u; i < PHON_AUDIO_CHUNK_FRAMES; ++i) {
        if (++g_mus_tick_acc >= PHON_MUS_SAMPLES_TICK) {
            g_mus_tick_acc = 0u;
            mus_step_tick();
        }
        int32_t ml = 0, mr = 0, sl = 0, sr = 0;
        fm_synth_sample(&ml, &mr);
        sfx_mix_sample(&sl, &sr);
        const int32_t l = ((ml + sl) * gain_q8) >> 8;
        const int32_t r = ((mr + sr) * gain_q8) >> 8;
        g_pcm_chunk[i * 2u]      = clamp_s16(l);
        g_pcm_chunk[i * 2u + 1u] = clamp_s16(r);
    }

    const int wrc = phon_hal_audio_write_cue_pcm(g_pcm_chunk, PHON_AUDIO_CHUNK_FRAMES,
                                                 PHON_AUDIO_RATE_HZ, true);
    if (wrc != 0) {
        phon_hal_audio_end_cue();
        g_dac_stream_open = false;
        phon_hal_os_sleep_ms(20u);
        return;
    }
    g_frames_mixed += PHON_AUDIO_CHUNK_FRAMES;
}

/* -------------------------------------------------------------------------
 * id Tech 1 Sound Hooks (i_sound.h)
 * ------------------------------------------------------------------------- */
void I_InitSound(void)
{
    const int gm_lump = W_CheckNumForName("GENMIDI");
    if (gm_lump >= 0) {
        uint32_t comp_sz = 0u, raw_sz = 0u;
        uint8_t codec = 0u;
        const uint8_t *p = phon_doom_wad_get_raw(gm_lump, &comp_sz, &raw_sz, &codec);
        if (p != NULL && raw_sz >= 8u + 175u * sizeof(genmidi_instr_t) &&
            memcmp(p, "#OPL_II#", 8u) == 0) {
            g_genmidi = (const genmidi_instr_t *)(const void *)(p + 8u);
        }
    }
}

int I_StartSound(int id, int channel, int vol, int sep)
{
    if (channel < 0 || channel >= PHON_SFX_CHANNELS || id <= 0 || id >= NUMSFX) {
        return -1;
    }
    const char *sfx_name = S_sfx[id].name;
    if (sfx_name == NULL || sfx_name[0] == '\0') {
        return -1;
    }

    char lump_name[12];
    (void)snprintf(lump_name, sizeof(lump_name), "DS%.6s", sfx_name);
    for (size_t i = 0u; lump_name[i] != '\0'; ++i) {
        if (lump_name[i] >= 'a' && lump_name[i] <= 'z') {
            lump_name[i] = (char)(lump_name[i] - 'a' + 'A');
        }
    }

    const int lump = W_CheckNumForName(lump_name);
    if (lump < 0) {
        return -1;
    }

    uint32_t comp_sz = 0u, raw_sz = 0u;
    uint8_t codec = 0u;
    const uint8_t *p = phon_doom_wad_get_raw(lump, &comp_sz, &raw_sz, &codec);
    if (p == NULL || comp_sz < 12u) {
        return -1;
    }

    phon_sfx_voice_t *v = &g_sfx[channel];
    v->active = false; /* quiesce before updating fields */

    if (codec == PHON_WAD_CODEC_IMA_ADPCM) {
        phon_adpcm_hdr_t hdr;
        memcpy(&hdr, p, sizeof(hdr));
        if (hdr.format != 0x0011u || hdr.rate == 0u || hdr.sample_count == 0u) {
            return -1;
        }
        v->is_adpcm = true;
        v->data = p + sizeof(hdr);
        v->sample_count = hdr.sample_count;
        v->sample_pos = 0u;
        v->predictor = hdr.init_pred;
        v->step_index = (int8_t)(hdr.init_index <= 88u ? hdr.init_index : 0u);
        v->step_q16 = (uint32_t)(((uint64_t)hdr.rate << 16) / PHON_AUDIO_RATE_HZ);
    } else {
        uint16_t rate = 11025u;
        uint32_t count = raw_sz - 8u;
        memcpy(&rate, p + 2u, 2u);
        memcpy(&count, p + 4u, 4u);
        if (rate == 0u) { rate = 11025u; }
        v->is_adpcm = false;
        v->data = p + 8u;
        v->sample_count = count;
        v->sample_pos = 0u;
        v->step_q16 = (uint32_t)(((uint64_t)rate << 16) / PHON_AUDIO_RATE_HZ);
    }

    if (vol < 0)   { vol = 0; }
    if (vol > 127) { vol = 127; }
    if (sep < 0)   { sep = 0; }
    if (sep > 255) { sep = 255; }
    /* Scale vol (0..15 typical in s_sound.c) and stereo pan sep (0=L .. 255=R) */
    const int32_t vscale = (vol <= 15) ? (vol * 48) : (vol * 6);
    v->gain_l = (vscale * (255 - sep)) >> 8;
    v->gain_r = (vscale * sep) >> 8;
    v->phase_q16 = 0u;
    v->cur_sample = 0;
    v->prev_sample = 0;
    v->active = true;
    return channel;
}

int I_SoundIsPlaying(int channel)
{
    if (channel < 0 || channel >= PHON_SFX_CHANNELS) {
        return 0;
    }
    return g_sfx[channel].active ? 1 : 0;
}

void I_SetMusicVolume(int volume)
{
    if (volume < 0)  { volume = 0; }
    if (volume > 15) { volume = 15; }
    g_mus_volume = volume;
}

void I_PauseSong(int handle)
{
    (void)handle;
    g_mus_paused = true;
}

void I_ResumeSong(int handle)
{
    (void)handle;
    g_mus_paused = false;
}

void I_PlaySong(int handle, int looping)
{
    g_mus_playing = false;
    if (handle <= mus_None || handle >= NUMMUSIC) {
        return;
    }

    const char *lump_name = "D_E1M1";
    switch (handle) {
    case mus_intro:
    case mus_introa:
        lump_name = "D_INTRO";
        break;
    case mus_inter:
        lump_name = "D_INTER";
        break;
    case mus_e1m1:
    default:
        lump_name = "D_E1M1";
        break;
    }

    int lump = W_CheckNumForName(lump_name);
    if (lump < 0) {
        lump = W_CheckNumForName("D_E1M1");
    }
    if (lump < 0) {
        return;
    }

    uint32_t comp_sz = 0u, raw_sz = 0u;
    uint8_t codec = 0u;
    const uint8_t *p = phon_doom_wad_get_raw(lump, &comp_sz, &raw_sz, &codec);
    if (p == NULL || raw_sz < 16u || memcmp(p, "MUS\x1a", 4u) != 0) {
        return;
    }

    uint16_t score_len = 0u, score_start = 0u;
    memcpy(&score_len, p + 4u, 2u);
    memcpy(&score_start, p + 6u, 2u);
    if (score_start >= raw_sz) {
        return;
    }

    mus_reset_channels();
    g_mus_data = p;
    g_mus_score_start = score_start;
    g_mus_len = (uint32_t)score_start + (uint32_t)score_len;
    if (g_mus_len > raw_sz) { g_mus_len = raw_sz; }
    g_mus_pos = score_start;
    g_mus_delay_ticks = 0u;
    g_mus_tick_acc = 0u;
    g_mus_loop = (looping != 0);
    g_mus_paused = false;
    g_mus_playing = true;
}

void I_StopSong(int handle)
{
    (void)handle;
    g_mus_playing = false;
    mus_reset_channels();
}

void I_UpdateSound(void)
{
    /* On BR50 dual-core silicon, Core 1's doom_audio task owns DAC audio exclusively.
     * On single-threaded host tests, stepping here keeps audio active too. */
#if !defined(PHON_TARGET_PI32V2)
    phon_doom_audio_core1_step();
#endif
}

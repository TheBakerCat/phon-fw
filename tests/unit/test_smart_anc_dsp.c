/*
 * Unit Test Suite: Smart ANC v2 DSP (Quiet Room, Wind, Hood, Hum FFT,
 * Speak-to-Chat, Transparency Profiles, Fit/Seal Goertzel, Stage-1 Per-Ear PEQ).
 */

#include "s40/dsp/smart_anc_dsp.h"
#include "s40/dsp/peq_engine.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI_D 3.14159265358979323846

static int g_failures = 0;

#define CHECK_TRUE(cond, label)                                                 \
    do {                                                                        \
        if (!(cond)) {                                                          \
            fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, (label)); \
            g_failures++;                                                       \
        }                                                                       \
    } while (0)

static int16_t f2s16(double x)
{
    double v = x * 32767.0;
    if (v >  32767.0) v =  32767.0;
    if (v < -32767.0) v = -32767.0;
    return (int16_t)v;
}

static void feed_tone_4ch(s40_smart_anc_dsp_t *st, double freq_hz,
                          double a_lff, double a_lfb, double a_rff, double a_rfb,
                          size_t total_frames, bool anc_on, bool trans_on,
                          s40_smart_anc_out_t *out)
{
    int16_t lff[256], lfb[256], rff[256], rfb[256];
    size_t done = 0u;
    while (done < total_frames) {
        size_t chunk = total_frames - done;
        if (chunk > 256u) chunk = 256u;
        for (size_t i = 0u; i < chunk; i++) {
            double s = sin(2.0 * PI_D * freq_hz * (double)(done + i) / (double)S40_SMART_ANC_FS_HZ);
            lff[i] = f2s16(a_lff * s);
            lfb[i] = f2s16(a_lfb * s);
            rff[i] = f2s16(a_rff * s);
            rfb[i] = f2s16(a_rfb * s);
        }
        s40_smart_anc_dsp_process_4ch(st, lff, lfb, rff, rfb, chunk, anc_on, trans_on, out);
        done += chunk;
    }
}

static void test_footprint_and_quiet_room(void)
{
    CHECK_TRUE(sizeof(s40_smart_anc_dsp_t) <= 3072u, "state footprint <= 3 KB");
    s40_smart_anc_cfg_t cfg;
    s40_smart_anc_dsp_t st;
    s40_smart_anc_out_t out;
    s40_smart_anc_dsp_cfg_defaults(&cfg);

    cfg.quiet_room_mode = S40_QR_BALANCED;
    s40_smart_anc_dsp_init(&st, &cfg);
    s40_smart_anc_dsp_process_4ch(&st, NULL, NULL, NULL, NULL, 64u, true, false, &out);
    CHECK_TRUE(out.eff_lff_q14 == 12288u && out.eff_lfb_q14 == 12288u, "Balanced preset");

    cfg.quiet_room_mode = S40_QR_MANUAL_GEEK;
    cfg.manual_ff_q14 = 14000u; cfg.manual_fb_q14 = 9000u;
    s40_smart_anc_dsp_set_cfg(&st, &cfg);
    s40_smart_anc_dsp_process_4ch(&st, NULL, NULL, NULL, NULL, 64u, true, false, &out);
    CHECK_TRUE(out.eff_lff_q14 == 14000u && out.eff_lfb_q14 == 9000u, "Manual Geek gains");

    cfg.quiet_room_mode = S40_QR_AUTO;
    cfg.quiet_min_fb_pct = 30u;
    s40_smart_anc_dsp_init(&st, &cfg);
    feed_tone_4ch(&st, 2000.0, 0.05, 0.05, 0.05, 0.05, 46875u * 2u, true, false, &out);
    CHECK_TRUE(out.quiet_room_active && out.eff_lfb_q14 < 6500u, "Quiet/HF-only scales FB down");
    feed_tone_4ch(&st, 70.0, 0.25, 0.25, 0.25, 0.25, 46875u / 4u, true, false, &out);
    CHECK_TRUE(!out.quiet_room_active && out.eff_lfb_q14 > 14500u, "LF surge recovers FB fast");
}

static void test_wind_and_hood_and_trans(void)
{
    s40_smart_anc_cfg_t cfg;
    s40_smart_anc_dsp_t st;
    s40_smart_anc_out_t out;
    s40_smart_anc_dsp_cfg_defaults(&cfg);
    cfg.quiet_room_mode = S40_QR_DEEP;
    s40_smart_anc_dsp_init(&st, &cfg);

    /* Coherent 80 Hz plane wave must NOT trigger wind */
    feed_tone_4ch(&st, 80.0, 0.20, 0.05, 0.20, 0.05, 20000u, true, false, &out);
    CHECK_TRUE(!out.wind_mitigating, "Coherent LF does not trigger wind");

    /* Anti-phase turbulent wind on FF only triggers wind mitigation */
    feed_tone_4ch(&st, 80.0, 0.25, 0.0, -0.25, 0.0, 12000u, true, false, &out);
    CHECK_TRUE(out.wind_mitigating && out.wind_level_pct > 50u && out.eff_lff_q14 < 8000u,
               "Anti-phase FF excess triggers wind cut");

    /* Release over ~650 ms silence */
    feed_tone_4ch(&st, 80.0, 0.0, 0.0, 0.0, 0.0, 35000u, true, false, &out);
    CHECK_TRUE(!out.wind_mitigating, "Wind releases after hysteresis");

    /* Hood impulse bursts (300..4000 Hz) on FF with quiet FB */
    int16_t lff[256], lfb[256], rff[256], rfb[256];
    memset(lfb, 0, sizeof(lfb)); memset(rfb, 0, sizeof(rfb));
    for (int blk = 0; blk < 60; blk++) {
        for (size_t i = 0u; i < 256u; i++) {
            double env = ((i % 64u) < 8u) ? 0.50 : 0.02;
            double s = env * sin(2.0 * PI_D * 2200.0 * (double)i / (double)S40_SMART_ANC_FS_HZ);
            lff[i] = rff[i] = f2s16(s);
        }
        s40_smart_anc_dsp_process_4ch(&st, lff, lfb, rff, rfb, 256u, true, false, &out);
    }
    CHECK_TRUE(out.hood_mitigating && out.hood_cut_db < -2.0f && out.eff_lff_q14 < 14000u,
               "Hood friction triggers attenuation & HF cut");

    /* Transparency profiles & off */
    cfg.trans_profile = S40_TRANS_VOICE_BOOST; s40_smart_anc_dsp_set_cfg(&st, &cfg);
    s40_smart_anc_dsp_process_4ch(&st, NULL, NULL, NULL, NULL, 64u, false, true, &out);
    CHECK_TRUE(out.eff_lff_q14 == 19661u && out.eff_lfb_q14 == 0u, "Voice Boost trans gain");
    cfg.trans_profile = S40_TRANS_CUSTOM_GAIN; cfg.trans_gain_q14 = 22000u; s40_smart_anc_dsp_set_cfg(&st, &cfg);
    s40_smart_anc_dsp_process_4ch(&st, NULL, NULL, NULL, NULL, 64u, false, true, &out);
    CHECK_TRUE(out.eff_lff_q14 == 22000u, "Custom trans gain");
    s40_smart_anc_dsp_process_4ch(&st, NULL, NULL, NULL, NULL, 64u, false, false, &out);
    CHECK_TRUE(out.eff_lff_q14 == 0u && out.eff_lfb_q14 == 0u, "ANC off zeros gains");
}

static void test_hum_tracker_and_speak_to_chat(void)
{
    s40_smart_anc_cfg_t cfg; s40_smart_anc_dsp_t st; s40_smart_anc_out_t out;
    s40_smart_anc_dsp_cfg_defaults(&cfg);
    cfg.hum_interval_ms = 80u; cfg.hum_max_boost_db_x10 = 45u; cfg.hum_q_x10 = 70u;
    cfg.speak_to_chat_en = 1u; cfg.speak_hold_s = 2u;
    s40_smart_anc_dsp_init(&st, &cfg);

    /* 127 Hz off-bin tonal hum on FF -> parabolic FFT lock < 2 Hz error */
    feed_tone_4ch(&st, 127.0, 0.10, 0.10, 0.10, 0.10, 46875u, true, false, &out);
    CHECK_TRUE(out.hum_active && abs((int)out.hum_freq_hz - 127) <= 2,
               "Hum locks 127 Hz within +-2 Hz");
    CHECK_TRUE(out.hum_boost_db >= 1.0f && out.hum_boost_db <= 4.5f && fabs(out.hum_q - 7.0f) < 0.05f,
               "Hum boost and Q bounded");

    /* Slew-limited drift to 145 Hz */
    uint16_t prev_f = out.hum_freq_hz;
    feed_tone_4ch(&st, 145.0, 0.10, 0.10, 0.10, 0.10, 4000u, true, false, &out);
    CHECK_TRUE(abs((int)out.hum_freq_hz - (int)prev_f) <= 9, "Hum freq slew-limited");
    feed_tone_4ch(&st, 145.0, 0.10, 0.10, 0.10, 0.10, 35000u, true, false, &out);
    CHECK_TRUE(out.hum_active && abs((int)out.hum_freq_hz - 145) <= 2, "Hum tracks to 145 Hz");

    /* External speech FF >> FB must not trigger speak-to-chat */
    feed_tone_4ch(&st, 220.0, 0.15, 0.02, 0.15, 0.02, 20000u, true, false, &out);
    CHECK_TRUE(!out.speak_active, "External speech does not trigger speak-to-chat");

    /* Short 25 ms tap on FB must not trigger */
    feed_tone_4ch(&st, 220.0, 0.0, 0.25, 0.0, 0.25, 1172u, true, false, &out);
    CHECK_TRUE(!out.speak_active, "Short FB tap does not trigger speak-to-chat");

    /* Sustained voiced occlusion FB >> FF (300 ms) triggers, FF speech slides hold, silence releases */
    feed_tone_4ch(&st, 220.0, 0.01, 0.20, 0.01, 0.20, 14000u, true, false, &out); CHECK_TRUE(out.speak_active, "Sustained FB occlusion triggers speak-to-chat");
    feed_tone_4ch(&st, 220.0, 0.06, 0.0, 0.06, 0.0, 46875u * 2u + 8000u, false, true, &out); CHECK_TRUE(out.speak_active, "Ongoing FF speech slides Transparency hold");
    feed_tone_4ch(&st, 220.0, 0.0, 0.0, 0.0, 0.0, 46875u * 2u + 5000u, false, true, &out); CHECK_TRUE(!out.speak_active, "Speak-to-chat releases after hold");
    s40_smart_anc_dsp_set_media_level(&st, 28000u);
    feed_tone_4ch(&st, 220.0, 0.025, 0.14, 0.025, 0.14, 14000u, true, false, &out); CHECK_TRUE(!out.speak_active, "Loud media +12dB EQ leakage does not self-trigger");
    feed_tone_4ch(&st, 220.0, 0.09, 0.26, 0.09, 0.26, 14000u, true, false, &out); CHECK_TRUE(out.speak_active, "Real speech over loud media triggers speak-to-chat");
    feed_tone_4ch(&st, 220.0, 0.0, 0.0, 0.0, 0.0, 46875u * 2u + 5000u, false, true, &out);
    s40_smart_anc_dsp_set_media_level(&st, 0u); cfg.speak_sens = 85u; s40_smart_anc_dsp_set_cfg(&st, &cfg);
    int16_t zff[256] = {0}, m_lfb[256], m_rfb[256]; uint32_t sl = 1u, sr = 987654321u;
    for (uint32_t s = 0u; s < 18750u; ) {
        for (size_t i = 0u; i < 256u; i++, s++) {
            sl = sl * 1664525u + 1013904223u; sr = sr * 1664525u + 1013904223u;
            double m = 0.04 * sin(2.0 * PI_D * 35.0 * (double)s / (double)S40_SMART_ANC_FS_HZ);
            m_lfb[i] = f2s16(m + 0.015 * ((double)(int32_t)sl / 2147483648.0));
            m_rfb[i] = f2s16(-m + 0.015 * ((double)(int32_t)sr / 2147483648.0));
        }
        s40_smart_anc_dsp_process_4ch(&st, zff, m_lfb, zff, m_rfb, 256u, true, false, &out);
    }
    CHECK_TRUE(!out.speak_active, "85% sens head-shake + earpad friction does not trigger");
    feed_tone_4ch(&st, 220.0, 0.01, 0.10, 0.01, 0.10, 14000u, true, false, &out); CHECK_TRUE(out.speak_active, "85% sens coherent speech still triggers speak-to-chat"); }

static void test_fit_calib_and_stage1_peq(void)
{
    int16_t probe[2u * 42188u];
    s40_fit_dsp_synth_probe_stereo(0u, S40_SMART_ANC_FS_HZ, probe, 42188u);
    int16_t max_pk = 0;
    double mean = 0.0;
    for (size_t i = 0u; i < 42188u; i++) {
        int16_t v = probe[2u * i];
        if (abs((int)v) > (int)max_pk) max_pk = (int16_t)abs((int)v);
        mean += (double)v;
    }
    mean /= 42188.0;
    CHECK_TRUE(max_pk > 4000 && max_pk < 8000 && fabs(mean) < 10.0 &&
               abs((int)probe[0]) < 10 && abs((int)probe[2u * 42187u]) < 100,
               "Fit probe ~-14 dBFS, zero DC, faded ends");

    int16_t mono[42188], quiet[42188], noisy[42188], leaky_r[42188];
    for (size_t i = 0u; i < 42188u; i++) {
        mono[i]    = probe[2u * i];
        leaky_r[i] = (int16_t)((double)mono[i] * 0.40);
        quiet[i]   = 0;
        noisy[i]   = f2s16(0.20 * sin(2.0 * PI_D * 400.0 * (double)i / (double)S40_SMART_ANC_FS_HZ));
    }
    s40_fit_dsp_t fit;
    s40_fit_ref_t ref;
    bool is_noisy = true;
    s40_fit_dsp_init(&fit);
    s40_fit_dsp_feed_4ch(&fit, noisy, mono, noisy, mono, 42188u);
    CHECK_TRUE(s40_fit_dsp_finish_ref(&fit, &ref, &is_noisy) == 0 && is_noisy && !ref.valid,
               "Noisy ref rejected");

    s40_fit_dsp_init(&fit);
    s40_fit_dsp_feed_4ch(&fit, quiet, mono, quiet, mono, 42188u);
    CHECK_TRUE(s40_fit_dsp_finish_ref(&fit, &ref, &is_noisy) == 0 && !is_noisy && ref.valid,
               "Quiet ref accepted");

    s40_fit_eval_t ev;
    s40_fit_dsp_init(&fit);
    s40_fit_dsp_feed_4ch(&fit, quiet, mono, quiet, leaky_r, 42188u);
    CHECK_TRUE(s40_fit_dsp_evaluate(&fit, &ref, 60u, true, &ev) == 0, "Fit evaluate");
    CHECK_TRUE(ev.seal_score_l_pct >= 95u && ev.seal_score_r_pct < 65u, "L sealed, R leaky score");
    CHECK_TRUE(ev.leak_r_db_x10 < -65 && ev.leak_r_db_x10 > -95, "R leak ~ -8.0 dB");
    CHECK_TRUE(ev.comp_l_db_x10 == 0u && ev.comp_r_db_x10 > 0u && ev.comp_r_db_x10 <= 60u,
               "Bounded per-ear Fit comp");

    /* Stage-1 per-ear Fit EQ slots 10..11 */
    s40_peq_init();
    s40_peq_set_fit_comp(0.0f, 5.0f, true);
    const float (*dl)[5] = s40_peq_get_driver_slots();
    const float (*dr)[5] = s40_peq_get_driver_slots_r();
    CHECK_TRUE(dl[10][0] == 1.0f && dr[10][0] != 1.0f && memcmp(dl[7], dr[7], 20u) == 0,
               "Right slot 10 active, Left unity, TargetEq 0..9 intact");

    enum { N_PEQ = 4096 };
    float pl[N_PEQ], pr[N_PEQ];
    for (int i = 0; i < N_PEQ; i++) {
        float x = 0.25f * (float)sin(2.0 * PI_D * 50.0 * (double)i / 48000.0);
        pl[i] = x; pr[i] = x;
    }
    CHECK_TRUE(s40_peq_process_reference_f32(pl, pr, N_PEQ) == 0, "Process PEQ L/R");
    double el = 0.0, er = 0.0;
    for (int i = 2048; i < N_PEQ; i++) { el += (double)pl[i] * (double)pl[i]; er += (double)pr[i] * (double)pr[i]; }
    double diff_db = 10.0 * log10(er / el);
    CHECK_TRUE(diff_db > 4.0 && diff_db < 5.6, "Right ear gets ~+5 dB Fit bass shelf");
}

int main(void)
{
    test_footprint_and_quiet_room(); test_wind_and_hood_and_trans();
    test_hum_tracker_and_speak_to_chat(); test_fit_calib_and_stage1_peq();
    if (g_failures != 0) { fprintf(stderr, "[FAILED] test_smart_anc_dsp: %d failure(s)\n", g_failures); return 1; }
    printf("[PASS] test_smart_anc_dsp\n"); return 0;
}

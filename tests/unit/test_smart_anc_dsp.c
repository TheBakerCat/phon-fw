/*
 * Unit Test Suite: Smart ANC v2 DSP (Quiet Room, Wind, Hood, Hum FFT,
 * Speak-to-Chat, Transparency Profiles, Fit/Seal Goertzel, Stage-1 Per-Ear PEQ).
 */

#include "phon/dsp/smart_anc_dsp.h"
#include "phon/dsp/peq_engine.h"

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

static void feed_tone_4ch(phon_smart_anc_dsp_t *st, double freq_hz,
                          double a_lff, double a_lfb, double a_rff, double a_rfb,
                          size_t total_frames, bool anc_on, bool trans_on,
                          phon_smart_anc_out_t *out)
{
    int16_t lff[256], lfb[256], rff[256], rfb[256];
    size_t done = 0u;
    while (done < total_frames) {
        size_t chunk = total_frames - done;
        if (chunk > 256u) chunk = 256u;
        for (size_t i = 0u; i < chunk; i++) {
            double s = sin(2.0 * PI_D * freq_hz * (double)(done + i) / (double)PHON_SMART_ANC_FS_HZ);
            lff[i] = f2s16(a_lff * s);
            lfb[i] = f2s16(a_lfb * s);
            rff[i] = f2s16(a_rff * s);
            rfb[i] = f2s16(a_rfb * s);
        }
        phon_smart_anc_dsp_process_4ch(st, lff, lfb, rff, rfb, chunk, anc_on, trans_on, out);
        done += chunk;
    }
}

static void test_footprint_and_quiet_room(void)
{
    CHECK_TRUE(sizeof(phon_smart_anc_dsp_t) <= 3072u, "state footprint <= 3 KB");
    phon_smart_anc_cfg_t cfg;
    phon_smart_anc_dsp_t st;
    phon_smart_anc_out_t out;
    phon_smart_anc_dsp_cfg_defaults(&cfg);
    CHECK_TRUE(cfg.anti_shock_en == 0u && cfg.hum_en == 0u && cfg.quiet_min_fb_pct == 55u &&
               cfg.quiet_room_mode == PHON_QR_AUTO && cfg.wind_mode == PHON_WIND_AUTO &&
               cfg.hood_mode == PHON_HOOD_AUTO,
               "Sprint #292 defaults: anti_shock=0, hum=0, quiet_min_fb=55%, AUTO wind/hood/qr");

    cfg.quiet_room_mode = PHON_QR_BALANCED;
    phon_smart_anc_dsp_init(&st, &cfg);
    phon_smart_anc_dsp_process_4ch(&st, NULL, NULL, NULL, NULL, 64u, true, false, &out);
    CHECK_TRUE(out.eff_lff_q14 == 12288u && out.eff_lfb_q14 == 12288u, "Balanced preset");

    cfg.quiet_room_mode = PHON_QR_MANUAL_GEEK;
    cfg.manual_ff_q14 = 14000u; cfg.manual_fb_q14 = 9000u;
    phon_smart_anc_dsp_set_cfg(&st, &cfg);
    phon_smart_anc_dsp_process_4ch(&st, NULL, NULL, NULL, NULL, 64u, true, false, &out);
    CHECK_TRUE(out.eff_lff_q14 == 14000u && out.eff_lfb_q14 == 9000u, "Manual Geek gains");

    /* Fixed ANC_ON (adaptive_mode=false) with PHON_QR_AUTO MUST deliver FULL 16384/16384
     * even in a -56 dB quiet room (never throttles FB in fixed Noise Control). */
    phon_smart_anc_dsp_cfg_defaults(&cfg);
    phon_smart_anc_dsp_init(&st, &cfg);
    phon_smart_anc_dsp_set_adaptive_mode(&st, false);
    feed_tone_4ch(&st, 80.0, 0.0022, 0.001, 0.0022, 0.001, 46875u * 2u, true, false, &out);
    CHECK_TRUE(!out.quiet_room_active && out.eff_lff_q14 == 16384u && out.eff_lfb_q14 == 16384u,
               "Fixed ANC_ON delivers full 16384/16384 in -56 dB quiet room");

    /* ANC_ADAPTIVE (adaptive_mode=true) scales FB & FF smoothly: -56 dB room -> ~80% FB,
     * <= -68 dB silence -> ~55% FB, >= -46 dB transit surge -> 100% fast recovery. */
    phon_smart_anc_dsp_set_adaptive_mode(&st, true);
    feed_tone_4ch(&st, 80.0, 0.0022, 0.001, 0.0022, 0.001, 46875u * 2u, true, false, &out);
    CHECK_TRUE(out.quiet_room_active && out.eff_lfb_q14 > 11500u && out.eff_lfb_q14 < 14500u &&
               out.eff_lff_q14 > 15200u && out.eff_lff_q14 < 16384u,
               "ANC_ADAPTIVE scales FB (~80%) & FF cleanly in -56 dB room");
    feed_tone_4ch(&st, 2000.0, 0.05, 0.05, 0.05, 0.05, 46875u * 2u, true, false, &out);
    CHECK_TRUE(out.quiet_room_active && out.eff_lfb_q14 >= 8800u && out.eff_lfb_q14 < 10500u,
               "ANC_ADAPTIVE settles near quiet_min_fb_pct (55%) when LF <= -68 dB");
    feed_tone_4ch(&st, 70.0, 0.02, 0.02, 0.02, 0.02, 46875u / 4u, true, false, &out);
    CHECK_TRUE(!out.quiet_room_active && out.eff_lfb_q14 > 15200u && out.eff_lff_q14 > 16000u,
               "ANC_ADAPTIVE LF transit surge (>= -46 dB) recovers FB & FF fast");
}

static void test_wind_and_hood_and_trans(void)
{
    phon_smart_anc_cfg_t cfg;
    phon_smart_anc_dsp_t st;
    phon_smart_anc_out_t out;
    phon_smart_anc_dsp_cfg_defaults(&cfg);
    cfg.quiet_room_mode = PHON_QR_DEEP;
    phon_smart_anc_dsp_init(&st, &cfg);

    /* Coherent 80 Hz plane wave must NOT trigger wind */
    feed_tone_4ch(&st, 80.0, 0.20, 0.05, 0.20, 0.05, 20000u, true, false, &out);
    CHECK_TRUE(!out.wind_mitigating, "Coherent LF does not trigger wind");

    /* Realistic active-ANC wind with earcup bleed (fb_lf ~= 0.75 * ff_lf) triggers
     * BOTH FF (-85%) and FB (-35%) mitigation in ANC and FF (-65%) in Transparency */
    feed_tone_4ch(&st, 80.0, 0.04, 0.03, -0.04, 0.03, 12000u, true, false, &out);
    CHECK_TRUE(out.wind_mitigating && out.wind_level_pct > 50u &&
               out.eff_lff_q14 < 8000u && out.eff_lfb_q14 < 13500u,
               "Realistic active-ANC wind (fb=0.75*ff) attenuates both FF and FB");
    phon_smart_anc_dsp_process_4ch(&st, NULL, NULL, NULL, NULL, 64u, false, true, &out);
    CHECK_TRUE(out.eff_lff_q14 < 10000u && out.eff_lfb_q14 == 0u,
               "Active wind attenuates Transparency FF gain cleanly");

    /* Release over ~750 ms silence */
    feed_tone_4ch(&st, 80.0, 0.0, 0.0, 0.0, 0.0, 35000u, true, false, &out);
    CHECK_TRUE(!out.wind_mitigating, "Wind releases after hysteresis");

    /* Realistic active-ANC hood impulse bursts (fb_hood ~= 0.70 * ff_hood) trigger
     * FF attenuation (-70%) with hood_cut_db == 0 (no FF biquad overwrite) & Trans cut */
    int16_t lff[256], lfb[256], rff[256], rfb[256];
    for (int blk = 0; blk < 60; blk++) {
        for (size_t i = 0u; i < 256u; i++) {
            double env = ((i % 64u) < 8u) ? 0.12 : 0.005;
            double s = env * sin(2.0 * PI_D * 2200.0 * (double)i / (double)PHON_SMART_ANC_FS_HZ);
            lff[i] = rff[i] = f2s16(s);
            lfb[i] = rfb[i] = f2s16(0.70 * s);
        }
        phon_smart_anc_dsp_process_4ch(&st, lff, lfb, rff, rfb, 256u, true, false, &out);
    }
    CHECK_TRUE(out.hood_mitigating && out.hood_cut_db == 0.0f && out.eff_lff_q14 < 11000u,
               "Realistic hood friction (fb=0.70*ff) attenuates FF without FF biquad overwrite");
    phon_smart_anc_dsp_process_4ch(&st, NULL, NULL, NULL, NULL, 64u, false, true, &out);
    CHECK_TRUE(out.eff_lff_q14 < 12000u && out.eff_lfb_q14 == 0u,
               "Active hood friction attenuates Transparency FF gain");

    /* Release hood over silence before checking clean unattenuated Transparency profiles */
    feed_tone_4ch(&st, 2200.0, 0.0, 0.0, 0.0, 0.0, 46875u, true, false, &out);
    CHECK_TRUE(!out.hood_mitigating, "Hood releases after hysteresis");

    /* Transparency profiles & off */
    cfg.trans_profile = PHON_TRANS_VOICE_BOOST; phon_smart_anc_dsp_set_cfg(&st, &cfg);
    phon_smart_anc_dsp_process_4ch(&st, NULL, NULL, NULL, NULL, 64u, false, true, &out);
    CHECK_TRUE(out.eff_lff_q14 == 19661u && out.eff_lfb_q14 == 0u, "Voice Boost trans gain");
    cfg.trans_profile = PHON_TRANS_CUSTOM_GAIN; cfg.trans_gain_q14 = 22000u; phon_smart_anc_dsp_set_cfg(&st, &cfg);
    phon_smart_anc_dsp_process_4ch(&st, NULL, NULL, NULL, NULL, 64u, false, true, &out);
    CHECK_TRUE(out.eff_lff_q14 == 22000u, "Custom trans gain");
    phon_smart_anc_dsp_process_4ch(&st, NULL, NULL, NULL, NULL, 64u, false, false, &out);
    CHECK_TRUE(out.eff_lff_q14 == 0u && out.eff_lfb_q14 == 0u, "ANC off zeros gains");
}

static void test_hum_tracker_and_speak_to_chat(void)
{
    phon_smart_anc_cfg_t cfg; phon_smart_anc_dsp_t st; phon_smart_anc_out_t out;
    phon_smart_anc_dsp_cfg_defaults(&cfg);
    cfg.hum_en = 1u; cfg.hum_interval_ms = 80u; cfg.hum_max_boost_db_x10 = 45u; cfg.hum_q_x10 = 70u;
    cfg.speak_to_chat_en = 1u; cfg.speak_hold_s = 2u;
    phon_smart_anc_dsp_init(&st, &cfg);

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

    /* Sustained voiced occlusion FB >> FF (300 ms) triggers, own voice in Transparency slides hold, silence releases */
    feed_tone_4ch(&st, 220.0, 0.01, 0.20, 0.01, 0.20, 14000u, true, false, &out); CHECK_TRUE(out.speak_active, "Sustained FB occlusion triggers speak-to-chat");
    feed_tone_4ch(&st, 220.0, 0.10, 0.25, 0.10, 0.25, 46875u * 2u + 8000u, false, true, &out); CHECK_TRUE(out.speak_active, "Ongoing own speech (FB > 1.45*ratio*FF) slides Transparency hold");
    feed_tone_4ch(&st, 220.0, 0.0, 0.0, 0.0, 0.0, 46875u * 2u + 5000u, false, true, &out); CHECK_TRUE(!out.speak_active, "Speak-to-chat releases after hold");
    phon_smart_anc_dsp_set_media_level(&st, 28000u);
    feed_tone_4ch(&st, 220.0, 0.025, 0.14, 0.025, 0.14, 14000u, true, false, &out); CHECK_TRUE(!out.speak_active, "Loud media +12dB EQ leakage does not self-trigger");
    feed_tone_4ch(&st, 220.0, 0.09, 0.26, 0.09, 0.26, 14000u, true, false, &out); CHECK_TRUE(out.speak_active, "Real speech over loud media triggers speak-to-chat");
    feed_tone_4ch(&st, 220.0, 0.0, 0.0, 0.0, 0.0, 46875u * 2u + 5000u, false, true, &out);
    phon_smart_anc_dsp_set_media_level(&st, 0u); cfg.speak_sens = 85u; phon_smart_anc_dsp_set_cfg(&st, &cfg);
    int16_t zff[256] = {0}, m_lfb[256], m_rfb[256]; uint32_t sl = 1u, sr = 987654321u;
    for (uint32_t s = 0u; s < 18750u; ) {
        for (size_t i = 0u; i < 256u; i++, s++) {
            sl = sl * 1664525u + 1013904223u; sr = sr * 1664525u + 1013904223u;
            double m = 0.04 * sin(2.0 * PI_D * 35.0 * (double)s / (double)PHON_SMART_ANC_FS_HZ);
            m_lfb[i] = f2s16(m + 0.015 * ((double)(int32_t)sl / 2147483648.0));
            m_rfb[i] = f2s16(-m + 0.015 * ((double)(int32_t)sr / 2147483648.0));
        }
        phon_smart_anc_dsp_process_4ch(&st, zff, m_lfb, zff, m_rfb, 256u, true, false, &out);
    }
    CHECK_TRUE(!out.speak_active, "85% sens head-shake + earpad friction does not trigger");
    feed_tone_4ch(&st, 220.0, 0.01, 0.10, 0.01, 0.10, 14000u, true, false, &out); CHECK_TRUE(out.speak_active, "85% sens coherent speech still triggers speak-to-chat");

    /* Reset to default 50% sensitivity and verify 1-earcup rub rejection + 80-deg phase-asymmetric speech trigger */
    feed_tone_4ch(&st, 220.0, 0.0, 0.0, 0.0, 0.0, 46875u * 2u + 5000u, false, true, &out);
    cfg.speak_sens = 50u;
    phon_smart_anc_dsp_set_cfg(&st, &cfg);
    feed_tone_4ch(&st, 215.0, 0.005, 0.15, 0.005, 0.01, 16000u, true, false, &out);
    CHECK_TRUE(!out.speak_active, "Single-earcup rub/scratch rejected by binaural envelope balance");

    int16_t p_ff[256], p_lfb[256], p_rfb[256];
    const double phase_80deg = (80.0 * PI_D) / 180.0;
    for (uint32_t s = 0u; s < 16000u; ) {
        for (size_t i = 0u; i < 256u; i++, s++) {
            const double w = 2.0 * PI_D * 215.0 * (double)s / (double)PHON_SMART_ANC_FS_HZ;
            p_ff[i]  = f2s16(0.008 * sin(w));
            p_lfb[i] = f2s16(0.055 * sin(w));
            p_rfb[i] = f2s16(0.050 * sin(w + phase_80deg));
        }
        phon_smart_anc_dsp_process_4ch(&st, p_ff, p_lfb, p_ff, p_rfb, 256u, true, false, &out);
    }
    CHECK_TRUE(out.speak_active, "50% sens 80-deg phase-asymmetric normal speech triggers speak-to-chat");

    /* Steady ambient room/HVAC noise (-38 dBFS) must NOT hold Transparency open past hold_s */
    feed_tone_4ch(&st, 220.0, 0.0, 0.0, 0.0, 0.0, 46875u * 2u + 5000u, false, true, &out);
    CHECK_TRUE(!out.speak_active, "Reset speak_active before ambient HVAC linger test");
    /* Establish steady ambient room noise (~0.012 RMS on FF, low FB) while in ANC */
    feed_tone_4ch(&st, 220.0, 0.012, 0.002, 0.012, 0.002, 46875u, true, false, &out);
    CHECK_TRUE(!out.speak_active, "Steady ambient HVAC noise does not trigger speak-to-chat");
    /* User speaks briefly -> triggers Transparency */
    feed_tone_4ch(&st, 220.0, 0.015, 0.12, 0.015, 0.12, 16000u, true, false, &out);
    CHECK_TRUE(out.speak_active, "Speech over ambient HVAC triggers speak-to-chat");
    /* User stops speaking, same ambient HVAC continues in Transparency -> must release after 2s */
    feed_tone_4ch(&st, 220.0, 0.012, 0.002, 0.012, 0.002, 46875u * 2u + 8000u, false, true, &out);
    CHECK_TRUE(!out.speak_active, "Ambient HVAC noise does not linger Speak-to-Chat past hold_s");

    /* #272 regression: speak_sens=100% with Transparency speaker->FB coupling (ff~-37 dBFS, fb=0.95*ff)
     * must cleanly exit Transparency after speak_hold_s + 0.5 s and must NOT re-trigger in Transparency. */
    cfg.speak_sens = 100u;
    cfg.speak_hold_s = 2u;
    phon_smart_anc_dsp_set_cfg(&st, &cfg);
    feed_tone_4ch(&st, 220.0, 0.010, 0.120, 0.010, 0.120, 14000u, true, false, &out);
    CHECK_TRUE(out.speak_active, "100% sens own speech triggers speak-to-chat in ANC");
    feed_tone_4ch(&st, 220.0, 0.014, 0.0133, 0.014, 0.0133, 46875u * 2u + 23438u, false, true, &out);
    CHECK_TRUE(!out.speak_active, "100% sens Transparency speaker->FB coupling exits after hold_s + 0.5s");
    feed_tone_4ch(&st, 220.0, 0.040, 0.038, 0.040, 0.038, 46875u, false, true, &out);
    CHECK_TRUE(!out.speak_active, "100% sens loud ambient/coupling in Transparency cannot re-trigger onset");

    /* #289 (1): S40 +5 dB Transparency coupling (fb_talk = 1.6 * ff_talk) exits cleanly at speak_hold_s */
    feed_tone_4ch(&st, 220.0, 0.0, 0.0, 0.0, 0.0, 46875u, true, false, &out);
    feed_tone_4ch(&st, 220.0, 0.010, 0.120, 0.010, 0.120, 14000u, true, false, &out);
    CHECK_TRUE(out.speak_active, "#289(1): trigger Speak-to-Chat before S40 +5 dB coupling test");
    feed_tone_4ch(&st, 620.0, 0.030, 0.048, 0.030, 0.048, 46875u * 2u + 6000u, false, true, &out);
    CHECK_TRUE(!out.speak_active, "#289(1): S40 +5 dB Transparency coupling (fb=1.6*ff) exits at hold_s");

    /* #289 (2): Single-subblock transients do NOT reset Transparency hold countdown */
    feed_tone_4ch(&st, 220.0, 0.0, 0.0, 0.0, 0.0, 46875u, true, false, &out);
    feed_tone_4ch(&st, 220.0, 0.010, 0.120, 0.010, 0.120, 14000u, true, false, &out);
    CHECK_TRUE(out.speak_active, "#289(2): trigger Speak-to-Chat before transient burst test");
    for (int rep = 0; rep < 12; rep++) {
        feed_tone_4ch(&st, 220.0, 0.080, 0.300, 0.080, 0.300, 128u, false, true, &out);
        feed_tone_4ch(&st, 220.0, 0.005, 0.007, 0.005, 0.007, 9247u, false, true, &out);
    }
    CHECK_TRUE(!out.speak_active, "#289(2): periodic single-subblock transients do NOT reset hold timer");

    /* #289 (3): Active media playback + bleed in Transparency still exits cleanly */
    phon_smart_anc_dsp_set_media_level(&st, 20000u);
    feed_tone_4ch(&st, 220.0, 0.0, 0.0, 0.0, 0.0, 46875u, true, false, &out);
    feed_tone_4ch(&st, 220.0, 0.080, 0.250, 0.080, 0.250, 14000u, true, false, &out);
    CHECK_TRUE(out.speak_active, "#289(3): trigger Speak-to-Chat over active media");
    feed_tone_4ch(&st, 220.0, 0.025, 0.075, 0.025, 0.075, 46875u * 2u + 8000u, false, true, &out);
    CHECK_TRUE(!out.speak_active, "#289(3): active media bleed in Transparency exits cleanly at hold_s");
    phon_smart_anc_dsp_set_media_level(&st, 0u);

    /* #289 (4): phon_smart_anc_dsp_advance_idle exits cleanly when DMA yields 0 frames */
    feed_tone_4ch(&st, 220.0, 0.0, 0.0, 0.0, 0.0, 46875u, true, false, &out);
    feed_tone_4ch(&st, 220.0, 0.010, 0.120, 0.010, 0.120, 14000u, true, false, &out);
    CHECK_TRUE(out.speak_active, "#289(4): trigger Speak-to-Chat before 0-frame DMA idle test");
    for (int step = 0; step < 25; step++) {
        phon_smart_anc_dsp_advance_idle(&st, 0.10f, true, &out);
    }
    CHECK_TRUE(!out.speak_active, "#289(4): advance_idle exits cleanly when DMA produces 0 frames");
}

static void test_fit_calib_and_stage1_peq(void)
{
    int16_t probe[2u * 42188u];
    phon_fit_dsp_synth_probe_stereo(0u, PHON_SMART_ANC_FS_HZ, probe, 42188u);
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
        noisy[i]   = f2s16(0.20 * sin(2.0 * PI_D * 400.0 * (double)i / (double)PHON_SMART_ANC_FS_HZ));
    }
    phon_fit_dsp_t fit;
    phon_fit_ref_t ref;
    bool is_noisy = true;
    phon_fit_dsp_init(&fit);
    phon_fit_dsp_feed_4ch(&fit, noisy, mono, noisy, mono, 42188u);
    CHECK_TRUE(phon_fit_dsp_finish_ref(&fit, &ref, &is_noisy) == 0 && is_noisy && !ref.valid,
               "Noisy ref rejected");

    phon_fit_dsp_init(&fit);
    phon_fit_dsp_feed_4ch(&fit, quiet, mono, quiet, mono, 42188u);
    CHECK_TRUE(phon_fit_dsp_finish_ref(&fit, &ref, &is_noisy) == 0 && !is_noisy && ref.valid,
               "Quiet ref accepted");

    phon_fit_eval_t ev;
    phon_fit_dsp_init(&fit);
    phon_fit_dsp_feed_4ch(&fit, quiet, mono, quiet, leaky_r, 42188u);
    CHECK_TRUE(phon_fit_dsp_evaluate(&fit, &ref, 60u, true, &ev) == 0, "Fit evaluate");
    CHECK_TRUE(ev.seal_score_l_pct >= 95u && ev.seal_score_r_pct < 65u, "L sealed, R leaky score");
    CHECK_TRUE(ev.leak_r_db_x10 < -65 && ev.leak_r_db_x10 > -95, "R leak ~ -8.0 dB");
    CHECK_TRUE(ev.comp_l_db_x10 == 0u && ev.comp_r_db_x10 > 0u && ev.comp_r_db_x10 <= 60u,
               "Bounded per-ear Fit comp");

    /* Stage-1 per-ear Fit EQ slots 10..11 */
    phon_peq_init();
    phon_peq_set_fit_comp(0.0f, 5.0f, true);
    const float (*dl)[5] = phon_peq_get_driver_slots();
    const float (*dr)[5] = phon_peq_get_driver_slots_r();
    CHECK_TRUE(dl[10][0] == 1.0f && dr[10][0] != 1.0f && memcmp(dl[7], dr[7], 20u) == 0,
               "Right slot 10 active, Left unity, TargetEq 0..9 intact");

    enum { N_PEQ = 4096 };
    float pl[N_PEQ], pr[N_PEQ];
    for (int i = 0; i < N_PEQ; i++) {
        float x = 0.25f * (float)sin(2.0 * PI_D * 50.0 * (double)i / 48000.0);
        pl[i] = x; pr[i] = x;
    }
    CHECK_TRUE(phon_peq_process_reference_f32(pl, pr, N_PEQ) == 0, "Process PEQ L/R");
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

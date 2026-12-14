/*
 * Unit Test Suite: Shared 64-Band Multi-Layer PEQ Studio (B1 + B3)
 */

#include "phon/dsp/peq_studio.h"
#include "phon/dsp/peq_engine.h"
#include "phon/dsp/biquad_sos.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define TEST_PI_D 3.14159265358979323846

static int g_failures = 0;

#define CHECK_TRUE(cond, label)                                                 \
    do {                                                                        \
        if (!(cond)) {                                                          \
            fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, (label)); \
            g_failures++;                                                       \
        }                                                                       \
    } while (0)

#define CHECK_NEAR(actual, expected, tol, label)                                \
    do {                                                                        \
        double _a = (double)(actual);                                           \
        double _e = (double)(expected);                                         \
        double _d = fabs(_a - _e);                                              \
        if (!isfinite(_a) || _d > (double)(tol)) {                              \
            fprintf(stderr, "[FAIL] %s:%d: %s (got %.6f, exp %.6f)\n",          \
                    __FILE__, __LINE__, (label), _a, _e);                       \
            g_failures++;                                                       \
        }                                                                       \
    } while (0)

static double eval_sos_db(const float sos[5], double freq_hz, double fs_hz)
{
    const double w  = (2.0 * TEST_PI_D * freq_hz) / fs_hz;
    const double c1 = cos(w), s1 = sin(w);
    const double c2 = cos(2.0 * w), s2 = sin(2.0 * w);
    const double nr = (double)sos[0] * (1.0 + (double)sos[4] * c1 + (double)sos[2] * c2);
    const double ni = (double)sos[0] * (-(double)sos[4] * s1 - (double)sos[2] * s2);
    const double dr = 1.0 - (double)sos[3] * c1 - (double)sos[1] * c2;
    const double di = (double)sos[3] * s1 + (double)sos[1] * s2;
    const double nm = hypot(nr, ni), dm = hypot(dr, di);
    return (nm <= 1.0e-30) ? -300.0 : (20.0 * log10(nm / dm));
}

static double measure_engine_gain_db(double freq_hz, uint32_t fs_hz, bool right_ch)
{
    enum { WARMUP = 2048, MEAS = 4096, TOTAL = 6144 };
    float buf_l[TOTAL], buf_r[TOTAL];
    for (uint32_t n = 0u; n < TOTAL; n++) {
        float x = 0.4f * (float)sin((2.0 * TEST_PI_D * freq_hz * (double)n) / (double)fs_hz);
        buf_l[n] = x;
        buf_r[n] = x;
    }
    CHECK_TRUE(phon_peq_process_reference_f32(buf_l, buf_r, TOTAL) == 0, "engine DF2T");
    const float *out = right_ch ? buf_r : buf_l;
    double sq_in = 0.0, sq_out = 0.0;
    for (uint32_t n = WARMUP; n < TOTAL; n++) {
        double xi = 0.4 * sin((2.0 * TEST_PI_D * freq_hz * (double)n) / (double)fs_hz);
        sq_in  += xi * xi;
        sq_out += (double)out[n] * (double)out[n];
    }
    return (sq_out <= 1.0e-30) ? -300.0 : (10.0 * log10(sq_out / sq_in));
}

static void test_stock_layer0_match_and_replace(void)
{
    phon_peq_studio_t st;
    phon_peq_studio_init(&st);

    const uint8_t stock_cnt = (uint8_t)phon_driver_curve_get_bands(NULL, PHON_DRIVER_COMP_BANDS);
    uint8_t total = 0u, per[PHON_PEQ_LAYER_COUNT] = {0};
    phon_peq_studio_count_used(&st, &total, per);
    CHECK_TRUE(total == stock_cnt, "init matches board stock band count");
    CHECK_TRUE(per[PHON_PEQ_LAYER_BASE] == stock_cnt, "Layer 0 matches board stock band count");
    CHECK_TRUE(per[PHON_PEQ_LAYER_USER] == 0u, "Layer 1 empty");
    CHECK_TRUE(per[PHON_PEQ_LAYER_AUTOEQ] == 0u, "Layer 2 empty");
    CHECK_TRUE(!phon_peq_studio_is_dirty(&st), "clean right after init");

    /* Verify exact FR match against verbatim phon_driver_curve_compile */
    float stock_sos[PHON_DRIVER_COMP_BANDS][5];
    phon_driver_curve_compile(48000u, true, stock_sos);
    const double test_freqs[5] = { 60.0, 130.0, 265.0, 1100.0, 6200.0 };
    for (int k = 0; k < 5; k++) {
        double ref_db = 0.0;
        for (uint32_t i = 0u; i < PHON_DRIVER_COMP_BANDS; i++) {
            ref_db += eval_sos_db(stock_sos[i], test_freqs[k], 48000.0);
        }
        float got_db = phon_peq_studio_eval_response_db(&st, 48000u, (float)test_freqs[k], false, true);
        CHECK_NEAR(got_db, ref_db, 0.02, "Layer 0 matches board phon_driver_curve");
    }

    /* Disable Layer 0 non-destructively -> flat 0 dB, bands preserved */
    CHECK_TRUE(phon_peq_studio_set_layer_enabled(&st, PHON_PEQ_LAYER_BASE, false) == 0, "disable L0");
    CHECK_TRUE(phon_peq_studio_is_dirty(&st), "dirty after disabling L0");
    CHECK_NEAR(phon_peq_studio_eval_response_db(&st, 48000u, 6200.0f, false, true), 0.0, 0.01, "L0 disabled -> flat");
    phon_peq_studio_count_used(&st, &total, per);
    CHECK_TRUE(per[PHON_PEQ_LAYER_BASE] == stock_cnt, "L0 bands preserved when disabled");

    /* Replace Layer 0 with custom 1-band base, then restore stock */
    const phon_peq_band_t custom_base = { 1u, PHON_BIQUAD_LOW_SHELF, 100.0f, 0.70710678f, -4.0f };
    CHECK_TRUE(phon_peq_studio_import_layer(&st, PHON_PEQ_LAYER_BASE, PHON_PEQ_CH_BOTH, 0.0f, &custom_base, 1u) == 0, "replace L0");
    phon_peq_studio_count_used(&st, &total, per);
    CHECK_TRUE(per[PHON_PEQ_LAYER_BASE] == 1u, "L0 replaced with 1 band");
    CHECK_NEAR(phon_peq_studio_eval_response_db(&st, 48000u, 20.0f, false, true), -4.0, 0.15, "custom L0 active");

    CHECK_TRUE(phon_peq_studio_restore_stock_base(&st) == 0, "restore stock L0");
    phon_peq_studio_count_used(&st, &total, per);
    CHECK_TRUE(per[PHON_PEQ_LAYER_BASE] == stock_cnt, "restored board stock bands");
}

static void test_shared_64_pool_and_autoeq_import(void)
{
    phon_peq_studio_t st;
    phon_peq_studio_init(&st);

    uint8_t total = 0u, per[PHON_PEQ_LAYER_COUNT] = {0};
    phon_peq_studio_count_used(&st, &total, per);
    const uint8_t stock_cnt = per[PHON_PEQ_LAYER_BASE];
    const uint8_t rem_slots = (uint8_t)(64u - stock_cnt - 40u);

    /* stock_cnt bands in L0 + 40 User -> rem_slots free slots remain for AutoEQ */
    phon_peq_band_t b = { 1u, PHON_BIQUAD_PEAKING, 1000.0f, 2.0f, 1.5f };
    for (uint32_t i = 0u; i < 40u; i++) {
        b.freq_hz = 100.0f + ((float)i * 200.0f);
        uint8_t slot = 0u;
        CHECK_TRUE(phon_peq_studio_add_node(&st, PHON_PEQ_LAYER_USER, PHON_PEQ_CH_BOTH, &b, &slot) == 0, "add user band");
    }

    /* rem_slots free -> importing rem_slots+1 AutoEQ bands must fail atomically with NOSPC */
    phon_peq_band_t aeq[25];
    for (uint8_t i = 0u; i < (uint8_t)(rem_slots + 1u); i++) {
        aeq[i] = (phon_peq_band_t){ 1u, PHON_BIQUAD_PEAKING, 200.0f + (float)(i * 300), 1.4f, -1.0f };
    }
    CHECK_TRUE(phon_peq_studio_import_layer(&st, PHON_PEQ_LAYER_AUTOEQ, PHON_PEQ_CH_BOTH, -1.0f, aeq, (uint8_t)(rem_slots + 1u)) == PHON_PEQ_STUDIO_ERR_NOSPC, "reject >64 total");

    /* Importing rem_slots AutoEQ bands fills pool to exact 64/64 */
    CHECK_TRUE(phon_peq_studio_import_layer(&st, PHON_PEQ_LAYER_AUTOEQ, PHON_PEQ_CH_BOTH, -1.0f, aeq, rem_slots) == 0, "import AutoEQ");
    phon_peq_studio_count_used(&st, &total, per);
    CHECK_TRUE(total == 64u && per[0] == stock_cnt && per[1] == 40u && per[2] == rem_slots, "exact stock+40+rem = 64 pool");
    CHECK_TRUE(phon_peq_studio_add_node(&st, PHON_PEQ_LAYER_USER, PHON_PEQ_CH_BOTH, &b, NULL) == PHON_PEQ_STUDIO_ERR_NOSPC, "pool full");

    /* Replacing AutoEQ with another rem_slots profile succeeds because old L2 slots are reclaimed */
    CHECK_TRUE(phon_peq_studio_import_layer(&st, PHON_PEQ_LAYER_AUTOEQ, PHON_PEQ_CH_BOTH, 0.0f, aeq, rem_slots) == 0, "re-import AutoEQ");

    /* Clear L0 -> frees stock_cnt slots so user/AutoEQ count drops accordingly */
    CHECK_TRUE(phon_peq_studio_clear_layer(&st, PHON_PEQ_LAYER_BASE) == 0, "clear L0");
    phon_peq_studio_count_used(&st, &total, per);
    CHECK_TRUE(total == (uint8_t)(40u + rem_slots) && per[0] == 0u, "user+autoeq remain after clearing L0");
}

static void test_auto_preamp_and_all_8_types(void)
{
    phon_peq_studio_t st;
    phon_peq_studio_init(&st);
    CHECK_TRUE(phon_peq_studio_clear_layer(&st, PHON_PEQ_LAYER_BASE) == 0, "clear L0");
    CHECK_TRUE(phon_peq_studio_set_auto_preamp(&st, true, 0.5f) == 0, "enable auto-preamp 0.5 dB headroom");

    /* Narrow high-Q peak at 3711 Hz (+9 dB) sitting between log grid points */
    const phon_peq_band_t narrow = { 1u, PHON_BIQUAD_PEAKING, 3711.0f, 10.0f, 9.0f };
    CHECK_TRUE(phon_peq_studio_add_node(&st, PHON_PEQ_LAYER_USER, PHON_PEQ_CH_LEFT, &narrow, NULL) == 0, "add narrow L");

    /* Overlapping AutoEQ boost at 3711 Hz (+3 dB) on BOTH -> Left peaks at +12 dB */
    const phon_peq_band_t stack = { 1u, PHON_BIQUAD_PEAKING, 3711.0f, 2.0f, 3.0f };
    CHECK_TRUE(phon_peq_studio_add_node(&st, PHON_PEQ_LAYER_AUTOEQ, PHON_PEQ_CH_BOTH, &stack, NULL) == 0, "add stack BOTH");

    float pk_l = 0.0f, pk_r = 0.0f;
    float auto_db = phon_peq_studio_compute_auto_preamp(&st, 48000u, &pk_l, &pk_r);
    CHECK_NEAR(pk_l, 12.0, 0.05, "left peak caught at +12 dB");
    CHECK_NEAR(pk_r,  3.0, 0.05, "right peak caught at +3 dB");
    CHECK_NEAR(auto_db, -12.5, 0.05, "auto-preamp = -(12 + 0.5)");

    /* With include_preamp=true, effective peak never exceeds -0.5 dB */
    CHECK_NEAR(phon_peq_studio_eval_response_db(&st, 48000u, 3711.0f, false, true), -0.5, 0.05, "L peak capped at -0.5 dB");

    /* Verify all 8 filter types compile cleanly and stream through peq_engine */
    CHECK_TRUE(phon_peq_studio_clear_layer(&st, PHON_PEQ_LAYER_USER) == 0, "clear user");
    CHECK_TRUE(phon_peq_studio_clear_layer(&st, PHON_PEQ_LAYER_AUTOEQ) == 0, "clear autoeq");
    CHECK_TRUE(phon_peq_studio_set_auto_preamp(&st, false, 0.0f) == 0, "disable auto-preamp");

    const phon_peq_band_t all8[8] = {
        { 1u, PHON_BIQUAD_PEAKING,     1000.0f, 1.4f,  4.0f },
        { 1u, PHON_BIQUAD_LOW_SHELF,    120.0f, 0.7f,  2.0f },
        { 1u, PHON_BIQUAD_HIGH_SHELF,  8000.0f, 0.7f, -2.0f },
        { 1u, PHON_BIQUAD_LPF,        16000.0f, 0.707f, 0.0f },
        { 1u, PHON_BIQUAD_HPF,           30.0f, 0.707f, 0.0f },
        { 1u, PHON_BIQUAD_NOTCH,       4000.0f, 4.0f,  0.0f },
        { 1u, PHON_BIQUAD_BANDPASS,    1000.0f, 0.5f,  0.0f },
        { 1u, PHON_BIQUAD_ALLPASS,     2000.0f, 1.0f,  0.0f }
    };
    for (int i = 0; i < 8; i++) {
        CHECK_TRUE(phon_peq_studio_add_node(&st, PHON_PEQ_LAYER_USER, PHON_PEQ_CH_BOTH, &all8[i], NULL) == 0, "add 8-type");
    }
    uint8_t cl = 0u, cr = 0u;
    CHECK_TRUE(phon_peq_studio_compile(&st, 48000u, NULL, NULL, &cl, &cr, NULL, NULL) == 0, "compile all 8");
    CHECK_TRUE(cl == 8u && cr == 8u, "all 8 compiled active");

    phon_peq_init();
    CHECK_TRUE(phon_peq_studio_apply_to_engine(&st, 48000u) == 0, "apply all 8 to engine");
    CHECK_TRUE(measure_engine_gain_db(4000.0, 48000u, false) < -40.0, "Notch active in engine");
}

static void test_bypass_solo_and_ram_revert(void)
{
    phon_peq_studio_t st;
    phon_peq_studio_init(&st);
    CHECK_TRUE(phon_peq_studio_clear_layer(&st, PHON_PEQ_LAYER_BASE) == 0, "clear L0");
    CHECK_TRUE(phon_peq_studio_set_auto_preamp(&st, false, 0.0f) == 0, "manual preamp");

    const phon_peq_band_t b0 = { 1u, PHON_BIQUAD_PEAKING, 1000.0f, 2.0f,  6.0f };
    const phon_peq_band_t b1 = { 1u, PHON_BIQUAD_PEAKING,  250.0f, 1.5f, -8.0f };
    uint8_t s0 = 0u, s1 = 0u;
    CHECK_TRUE(phon_peq_studio_add_node(&st, PHON_PEQ_LAYER_USER, PHON_PEQ_CH_BOTH, &b0, &s0) == 0, "add b0");
    CHECK_TRUE(phon_peq_studio_add_node(&st, PHON_PEQ_LAYER_USER, PHON_PEQ_CH_BOTH, &b1, &s1) == 0, "add b1");
    phon_peq_studio_commit_save(&st);
    CHECK_TRUE(!phon_peq_studio_is_dirty(&st), "clean after save");

    /* Apply to engine and verify live gain matches combined analytical curve */
    const double exp_1k  = phon_peq_studio_eval_response_db(&st, 48000u, 1000.0f, false, true);
    const double exp_250 = phon_peq_studio_eval_response_db(&st, 48000u,  250.0f, false, true);
    CHECK_NEAR(exp_1k,   5.72, 0.05, "combined analytical 1k includes 250 Hz skirt");
    CHECK_NEAR(exp_250, -7.89, 0.05, "combined analytical 250 includes 1 kHz skirt");

    phon_peq_init();
    CHECK_TRUE(phon_peq_studio_apply_to_engine(&st, 48000u) == 0, "apply baseline");
    CHECK_NEAR(measure_engine_gain_db(1000.0, 48000u, false), exp_1k,  0.03, "baseline 1k DF2T matches");
    CHECK_NEAR(measure_engine_gain_db( 250.0, 48000u, false), exp_250, 0.03, "baseline 250 DF2T matches");

    /* Global Bypass: 0 dB flat, click-free crossfade, points preserved */
    {
        float xbuf[256];
        for (uint32_t n = 0u; n < 256u; n++) {
            xbuf[n] = 0.4f * (float)sin((2.0 * TEST_PI_D * 1000.0 * (double)n) / 48000.0);
        }
        CHECK_TRUE(phon_peq_process_reference_f32(xbuf, NULL, 128u) == 0, "prime stream before bypass");
        float prev = xbuf[127];
        phon_peq_studio_set_bypass(&st, true);
        CHECK_TRUE(phon_peq_studio_apply_to_engine(&st, 48000u) == 0, "apply bypass mid-stream");
        CHECK_TRUE(phon_peq_process_reference_f32(&xbuf[128], NULL, 128u) == 0, "run bypass xfade");
        float max_step = fabsf(xbuf[128] - prev);
        for (uint32_t n = 129u; n < 256u; n++) {
            float d = fabsf(xbuf[n] - xbuf[n - 1u]);
            if (d > max_step) max_step = d;
        }
        CHECK_TRUE(max_step < 0.14f, "studio bypass 64-frame xfade is click-free");
    }
    CHECK_NEAR(measure_engine_gain_db(1000.0, 48000u, false), 0.0, 0.02, "bypass 1k = 0 dB");
    CHECK_NEAR(measure_engine_gain_db( 250.0, 48000u, false), 0.0, 0.02, "bypass 250 = 0 dB");

    phon_peq_studio_set_bypass(&st, false);
    CHECK_TRUE(phon_peq_studio_apply_to_engine(&st, 48000u) == 0, "unbypass");
    CHECK_NEAR(measure_engine_gain_db(1000.0, 48000u, false), exp_1k, 0.03, "unbypass restores 1k");

    /* Solo Bandpass on s0 (1 kHz): 0 dB at 1 kHz, strongly attenuated at 250 Hz */
    CHECK_TRUE(phon_peq_studio_set_solo(&st, s0, PHON_PEQ_SOLO_BANDPASS) == 0, "solo BPF s0");
    CHECK_TRUE(phon_peq_studio_apply_to_engine(&st, 48000u) == 0, "apply solo BPF");
    CHECK_NEAR(measure_engine_gain_db(1000.0, 48000u, false), 0.0, 0.05, "solo BPF 0 dB at f0");
    CHECK_TRUE(measure_engine_gain_db( 250.0, 48000u, false) < -15.0, "solo BPF rejects 250 Hz");

    /* Solo Isolate on s0 (1 kHz): +6 dB at 1 kHz, ~0 dB at 250 Hz (b1 ignored) */
    CHECK_TRUE(phon_peq_studio_set_solo(&st, s0, PHON_PEQ_SOLO_ISOLATE) == 0, "solo ISO s0");
    CHECK_TRUE(phon_peq_studio_apply_to_engine(&st, 48000u) == 0, "apply solo ISO");
    CHECK_NEAR(measure_engine_gain_db(1000.0, 48000u, false), 6.0, 0.05, "solo ISO +6 dB at 1k");
    CHECK_NEAR(measure_engine_gain_db( 250.0, 48000u, false), 0.0, 0.25, "solo ISO ignores b1 at 250");

    /* Clear solo -> both bands back */
    phon_peq_studio_clear_solo(&st);
    CHECK_TRUE(phon_peq_studio_apply_to_engine(&st, 48000u) == 0, "clear solo");
    CHECK_NEAR(measure_engine_gain_db(250.0, 48000u, false), exp_250, 0.03, "b1 restored after solo");

    /* Live RAM edit -> Cancel / Revert without touching flash */
    const phon_peq_band_t edited = { 1u, PHON_BIQUAD_PEAKING, 1000.0f, 2.0f, -12.0f };
    CHECK_TRUE(phon_peq_studio_set_node(&st, s0, PHON_PEQ_LAYER_USER, PHON_PEQ_CH_BOTH, 0u, &edited) == 0, "live edit s0");
    CHECK_TRUE(phon_peq_studio_is_dirty(&st), "dirty after live edit");
    CHECK_NEAR(phon_peq_studio_eval_response_db(&st, 48000u, 1000.0f, false, true), -12.28, 0.05, "working reflects edit");

    phon_peq_studio_revert(&st);
    CHECK_TRUE(!phon_peq_studio_is_dirty(&st), "clean after revert");
    CHECK_NEAR(phon_peq_studio_eval_response_db(&st, 48000u, 1000.0f, false, true), exp_1k, 0.03, "revert restored 1k");

    /* Snapshot export / load round-trip */
    phon_peq_studio_snapshot_t snap;
    CHECK_TRUE(phon_peq_studio_export_saved(&st, &snap) == 0, "export saved");
    phon_peq_studio_t st2;
    phon_peq_studio_init(&st2);
    CHECK_TRUE(phon_peq_studio_load_saved(&st2, &snap) == 0, "load saved into fresh instance");
    CHECK_NEAR(phon_peq_studio_eval_response_db(&st2, 48000u, 250.0f, false, true), exp_250, 0.03, "loaded snapshot matches");
}

static void test_fit_comp_and_rate_switch_preserve_studio(void)
{
    phon_peq_init();
    phon_peq_studio_t st;
    phon_peq_studio_init(&st);
    CHECK_TRUE(phon_peq_studio_set_layer_enabled(&st, PHON_PEQ_LAYER_BASE, false) == 0, "disable base");
    CHECK_TRUE(phon_peq_studio_set_auto_preamp(&st, false, 0.0f) == 0, "manual preamp mode");
    CHECK_TRUE(phon_peq_studio_set_manual_preamp(&st, -2.5f, -2.5f) == 0, "set -2.5 dB preamp");

    const phon_peq_band_t u1k = { 1u, PHON_BIQUAD_PEAKING, 1000.0f, 1.4f, 5.0f };
    const phon_peq_band_t u4k = { 1u, PHON_BIQUAD_PEAKING, 4000.0f, 1.8f, -4.0f };
    uint8_t s0 = 0xFFu, s1 = 0xFFu;
    CHECK_TRUE(phon_peq_studio_add_node(&st, PHON_PEQ_LAYER_USER, PHON_PEQ_CH_BOTH, &u1k, &s0) == 0, "add 1k");
    CHECK_TRUE(phon_peq_studio_add_node(&st, PHON_PEQ_LAYER_USER, PHON_PEQ_CH_BOTH, &u4k, &s1) == 0, "add 4k");
    CHECK_TRUE(phon_peq_studio_apply_to_engine(&st, 48000u) == 0, "apply studio 48k");
    CHECK_TRUE(phon_peq_is_studio_mode_active(), "studio mode active after apply");

    const double exp_1k = (double)phon_peq_studio_eval_response_db(&st, 48000u, 1000.0f, false, true);
    const double g1k_before = measure_engine_gain_db(1000.0, 48000u, false);
    const double g60_before = measure_engine_gain_db(  60.0, 48000u, false);
    CHECK_NEAR(g1k_before, exp_1k, 0.03, "studio +5 dB 1k + -4 dB 4k - 2.5 dB preamp matches analytic");

    /* Fit acoustic compensation + phon_peq_commit must compose on top of Studio without wiping it */
    phon_peq_set_fit_comp(4.0f, 0.0f, true);
    CHECK_TRUE(phon_peq_commit(48000u) == 0, "phon_peq_commit with studio + fit comp");
    CHECK_TRUE(phon_peq_is_studio_mode_active(), "studio mode remains active after commit");

    float pl = 0.0f, pr = 0.0f;
    (void)phon_peq_get_preamp(&pl, &pr);
    CHECK_NEAR(pl, -2.5, 1e-5, "studio preamp L preserved after fit comp commit");
    CHECK_NEAR(pr, -2.5, 1e-5, "studio preamp R preserved after fit comp commit");

    const double g1k_after_l = measure_engine_gain_db(1000.0, 48000u, false);
    const double g60_after_l = measure_engine_gain_db(  60.0, 48000u, false);
    const double g60_after_r = measure_engine_gain_db(  60.0, 48000u, true);
    CHECK_NEAR(g1k_after_l, g1k_before, 0.12, "1 kHz studio band preserved with fit comp");
    CHECK_TRUE(g60_after_l > g60_before + 2.5, "60 Hz L boosted by fit comp");
    CHECK_NEAR(g60_after_r, g60_before, 0.05, "60 Hz R unaffected when boost_r=0");

    /* Rate switch (LDAC 96 kHz) via phon_peq_commit(96000) recompiles Studio + Fit Comp */
    CHECK_TRUE(phon_peq_commit(96000u) == 0, "phon_peq_commit rate switch 96k");
    CHECK_NEAR(measure_engine_gain_db(1000.0, 96000u, false), g1k_after_l, 0.15,
               "96 kHz rate switch preserves Studio 1 kHz response");
    CHECK_TRUE(measure_engine_gain_db(60.0, 96000u, false) > g60_before + 2.5,
               "96 kHz rate switch preserves 60 Hz Fit Comp boost");

    /* Full 64 Studio nodes + 2 Fit Comp sections clamp cleanly to 64 hardware slots */
    (void)phon_peq_studio_clear_layer(&st, PHON_PEQ_LAYER_BASE);
    (void)phon_peq_studio_clear_layer(&st, PHON_PEQ_LAYER_USER);
    const phon_peq_band_t tiny = { 1u, PHON_BIQUAD_PEAKING, 1200.0f, 2.0f, 0.25f };
    for (uint8_t i = 0u; i < PHON_PEQ_MAX_BANDS; i++) {
        CHECK_TRUE(phon_peq_studio_set_node(&st, i, PHON_PEQ_LAYER_USER,
                                           PHON_PEQ_CH_BOTH, 0u, &tiny) == 0, "fill 64 studio slots");
    }
    CHECK_TRUE(phon_peq_studio_apply_to_engine(&st, 48000u) == 0, "apply 64 studio slots");
    phon_peq_set_fit_comp(3.5f, 3.5f, true);
    CHECK_TRUE(phon_peq_commit(48000u) == 0, "commit 64 studio + 2 fit slots");

    float packed[PHON_PEQ_MAX_BANDS][5];
    const size_t n_packed = phon_peq_pack_slots(packed,
                                               phon_peq_get_driver_slots(),
                                               PHON_DRIVER_COMP_BANDS,
                                               phon_peq_get_slots_l(),
                                               PHON_PEQ_MAX_BANDS);
    CHECK_TRUE(n_packed == PHON_PEQ_MAX_BANDS, "64 studio + 2 fit clamps cleanly to 64 slots");
    CHECK_TRUE(memcmp(packed[0], phon_peq_get_driver_slots()[10], sizeof(float) * 5u) == 0,
               "Fit Comp slot precedes Studio user slots when packed");

    phon_peq_set_fit_comp(0.0f, 0.0f, false);
}

static void test_ram_footprint_and_invalid_args(void)
{
    /* RAM budget guard: studio struct must remain compact (< 4 KiB) */
    CHECK_TRUE(sizeof(phon_peq_studio_t) < 4096u, "studio struct < 4 KiB");
    CHECK_TRUE(phon_peq_studio_set_solo(NULL, 0u, PHON_PEQ_SOLO_BANDPASS) == PHON_PEQ_STUDIO_ERR_ARG, "null guard");

    phon_peq_studio_t st;
    phon_peq_studio_init(&st);
    CHECK_TRUE(phon_peq_studio_set_solo(&st, 50u, PHON_PEQ_SOLO_BANDPASS) == PHON_PEQ_STUDIO_ERR_STATE, "solo empty slot fails");
}

static void test_auto_preamp_excludes_base_layer(void)
{
    phon_peq_studio_t st;
    phon_peq_studio_init(&st);
    CHECK_TRUE(phon_peq_studio_get_layer_enabled(&st, PHON_PEQ_LAYER_BASE), "BASE enabled by default");
    CHECK_TRUE(phon_peq_studio_set_auto_preamp(&st, true, 0.0f) == 0, "enable auto-preamp 0 dB headroom");

    /* Flat Studio layers with board BASE -> auto_db == 0.0 dB, HW preamp == base_gain */
    const float base_gain = phon_driver_curve_global_gain_db();
    float pk_l = 0.0f, pk_r = 0.0f;
    float auto_db = phon_peq_studio_compute_auto_preamp(&st, 48000u, &pk_l, &pk_r);
    CHECK_NEAR(auto_db, 0.0, 1e-4, "flat Studio with BASE enabled has auto_db == 0.0 dB");
    float pre_l = 0.0f, pre_r = 0.0f;
    CHECK_TRUE(phon_peq_studio_compile(&st, 48000u, NULL, NULL, NULL, NULL, &pre_l, &pre_r) == 0, "compile flat+BASE");
    CHECK_NEAR(pre_l, base_gain, 1e-4, "HW preamp matches board BASE global gain");

    /* Add +4.2 dB AutoEQ boost @ 1 kHz:
     * auto_db MUST still be -4.2 dB (excluding BASE cuts), and HW preamp MUST be base_gain - 4.2 dB! */
    const phon_peq_band_t boost = { 1u, PHON_BIQUAD_PEAKING, 1000.0f, 1.4f, 4.2f };
    CHECK_TRUE(phon_peq_studio_add_node(&st, PHON_PEQ_LAYER_AUTOEQ, PHON_PEQ_CH_BOTH, &boost, NULL) == 0,
               "add +4.2 dB AutoEQ boost");
    auto_db = phon_peq_studio_compute_auto_preamp(&st, 48000u, &pk_l, &pk_r);
    CHECK_NEAR(pk_l, 4.2, 0.05, "Studio peak L ignores BASE cuts (+4.2 dB)");
    CHECK_NEAR(pk_r, 4.2, 0.05, "Studio peak R ignores BASE cuts (+4.2 dB)");
    CHECK_NEAR(auto_db, -4.2, 0.05, "auto_db compensates +4.2 dB boost -> -4.2 dB even with BASE on");
    CHECK_TRUE(phon_peq_studio_compile(&st, 48000u, NULL, NULL, NULL, NULL, &pre_l, &pre_r) == 0,
               "compile AutoEQ+BASE");
    CHECK_NEAR(pre_l, base_gain - 4.2, 0.05, "HW preamp = BASE + (-4.2)");
    CHECK_NEAR(pre_r, base_gain - 4.2, 0.05, "HW preamp R = BASE + (-4.2)");

    /* Even if a custom BASE layer carries -6.0 dB gain, auto_db still excludes BASE (-4.2 dB) while HW gets -10.2 dB */
    CHECK_TRUE(phon_peq_studio_set_layer_gain(&st, PHON_PEQ_LAYER_BASE, -6.0f) == 0, "set custom BASE -6 dB");
    auto_db = phon_peq_studio_compute_auto_preamp(&st, 48000u, NULL, NULL);
    CHECK_NEAR(auto_db, -4.2, 0.05, "auto_db excludes custom BASE -6 dB gain");
    CHECK_TRUE(phon_peq_studio_compile(&st, 48000u, NULL, NULL, NULL, NULL, &pre_l, &pre_r) == 0,
               "compile AutoEQ+custom BASE -6 dB");
    CHECK_NEAR(pre_l, -10.2, 0.05, "HW preamp = custom BASE(-6.0) + (-4.2) = -10.2 dB");

    /* Disabling BASE leaves auto_db unchanged (-4.2 dB) and sets HW preamp to -4.2 dB */
    CHECK_TRUE(phon_peq_studio_set_layer_enabled(&st, PHON_PEQ_LAYER_BASE, false) == 0, "disable BASE");
    auto_db = phon_peq_studio_compute_auto_preamp(&st, 48000u, NULL, NULL);
    CHECK_NEAR(auto_db, -4.2, 0.05, "auto_db unchanged (-4.2 dB) with BASE off");
    CHECK_TRUE(phon_peq_studio_compile(&st, 48000u, NULL, NULL, NULL, NULL, &pre_l, &pre_r) == 0,
               "compile AutoEQ without BASE");
    CHECK_NEAR(pre_l, -4.2, 0.05, "HW preamp = -4.2 dB without BASE");
}

int main(void)
{
    test_stock_layer0_match_and_replace();
    test_shared_64_pool_and_autoeq_import();
    test_auto_preamp_and_all_8_types();
    test_auto_preamp_excludes_base_layer();
    test_bypass_solo_and_ram_revert();
    test_fit_comp_and_rate_switch_preserve_studio();
    test_ram_footprint_and_invalid_args();

    if (g_failures == 0) {
        printf("[PASS] test_peq_studio: all checks passed (sizeof=%zu B)\n",
               sizeof(phon_peq_studio_t));
        return 0;
    }
    fprintf(stderr, "[FAIL] test_peq_studio: %d failure(s)\n", g_failures);
    return 1;
}

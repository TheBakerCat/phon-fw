/* Silent JL_EQ tests on private SRAM, using the same scheduler as playback. */
#include "peq_internal.h"
#include "phon/hal/pm.h"
#include "generic/jiffies.h"
#include "system/malloc.h"
#include "audio_profile.h"

#include <stdlib.h>
#include <string.h>

#define PHON_EQ_TEST_FRAMES 64u
#define PHON_EQ_NATIVE_TEST_FRAMES PHON_PEQ_BLOCK_FRAMES
#define PHON_EQ_TEST_TOLERANCE 64u
#define PHON_EQ_TEST_IMPULSE 1048576

typedef struct {
    float   coeff[2][PHON_PEQ_TOTAL_SECTIONS][5];
    int32_t pcm[3][PHON_EQ_NATIVE_TEST_FRAMES * 2u];
} phon_eq_test_bufs_t;

static void *g_test_raw;
static phon_eq_test_bufs_t *g_test_bufs;
static float g_test_unity[5] __attribute__((aligned(32))) = { 1.0f };
static struct audio_eq *g_test_eq[2];
static bool g_test_native;
static unsigned g_test_native_sections;

static bool phon_eq_test_alloc(void)
{
    if (g_test_bufs != NULL) { return true; }
    /* Allocate 32-byte aligned physical RAM0 for JL_EQ AXI DMA (0 B static .bss). */
    const size_t raw_bytes = sizeof(phon_eq_test_bufs_t) + 32u;
    g_test_raw = phy_malloc(raw_bytes);
    if (g_test_raw == NULL) { return false; }
    memset(g_test_raw, 0, raw_bytes);
    const uintptr_t aligned = ((uintptr_t)g_test_raw + 31u) & ~(uintptr_t)31u;
    g_test_bufs = (phon_eq_test_bufs_t *)aligned;
    return true;
}

static void phon_eq_test_free(void)
{
    if (g_test_raw != NULL) {
        phy_free(g_test_raw);
        g_test_raw = NULL;
        g_test_bufs = NULL;
    }
}

struct phon_eq_expected {
    unsigned first;
    unsigned count;
    bool decay_after_three;
    int32_t samples[3][2];
};

static int phon_eq_test_coeff(unsigned pass, struct audio_eq_filter_info *info)
{
    if (info == NULL || g_test_bufs == NULL) { return -1; }
    memset(info, 0, sizeof(*info));
    if (g_test_native && pass == 1u) {
        info->nsection = 1u;
        info->L_coeff = g_test_unity;
        info->R_coeff = g_test_unity;
    } else {
        const unsigned offset = pass * PHON_PEQ_SECTIONS;
        info->nsection = g_test_native ? g_test_native_sections : PHON_PEQ_SECTIONS;
        info->L_coeff = &g_test_bufs->coeff[0][offset][0];
        info->R_coeff = &g_test_bufs->coeff[1][offset][0];
    }
    return 0;
}

static int phon_eq_test_first_coeff(void *eq, int rate, struct audio_eq_filter_info *info)
{
    (void)eq;
    (void)rate;
    return phon_eq_test_coeff(0u, info);
}

static int phon_eq_test_second_coeff(void *eq, int rate, struct audio_eq_filter_info *info)
{
    (void)eq;
    (void)rate;
    return phon_eq_test_coeff(1u, info);
}

static bool phon_eq_test_release(void)
{
    for (unsigned pass = 0u; pass < 2u; ++pass) {
        if (g_test_eq[pass] == NULL) { continue; }
        const struct hw_eq_ch *ch = g_test_eq[pass]->eq_ch;
        if (ch != NULL && ch->active) { return false; }
    }
    for (unsigned pass = 0u; pass < 2u; ++pass) {
        if (g_test_eq[pass] != NULL) {
            audio_dec_eq_close(g_test_eq[pass]);
            g_test_eq[pass] = NULL;
        }
    }
    return true;
}

static void phon_eq_test_impulse(unsigned frame)
{
    memset(g_test_bufs->pcm[0], 0, sizeof(g_test_bufs->pcm[0]));
    g_test_bufs->pcm[0][2u * frame] = PHON_EQ_TEST_IMPULSE;
    g_test_bufs->pcm[0][2u * frame + 1u] = PHON_EQ_TEST_IMPULSE;
}

static void phon_eq_test_prepare(bool native)
{
    g_test_native = native;
    g_test_native_sections = PHON_PEQ_TOTAL_SECTIONS;
    memset(g_test_bufs->coeff, 0, sizeof(g_test_bufs->coeff));
    for (unsigned channel = 0u; channel < 2u; ++channel) {
        float (*coeff)[5] = g_test_bufs->coeff[channel];
        const float gain = channel == 0u ? 0.5f : 0.25f;
        for (unsigned section = 0u; section < PHON_PEQ_TOTAL_SECTIONS; ++section) {
            coeff[section][0] = 1.0f;
        }
        /* Factored order is b0, -a2, b2/b0, -a1, b1/b0. */
        coeff[0][0] = gain;
        coeff[0][2] = 0.25f;
        coeff[0][4] = channel == 0u ? 0.5f : -0.5f;
        coeff[PHON_PEQ_SECTIONS - 1u][0] = native ? 0.5f : gain;
        coeff[PHON_PEQ_TOTAL_SECTIONS - 1u][0] = gain;
        if (native) { coeff[PHON_PEQ_TOTAL_SECTIONS - 1u][3] = 0.5f; }
    }
    phon_eq_test_impulse(native ? PHON_EQ_NATIVE_TEST_FRAMES - 1u : 0u);
    for (unsigned buffer = 1u; buffer < 3u; ++buffer) {
        for (unsigned sample = 0u; sample < PHON_EQ_NATIVE_TEST_FRAMES * 2u; ++sample) {
            g_test_bufs->pcm[buffer][sample] = 0x55555555;
        }
    }
}

static bool phon_eq_test_open(bool native)
{
    struct eq_parm format = {
        .in_mode = 1u, .out_mode = 1u,
        .data_in_mode = SEQUENCE_DAT_IN, .data_out_mode = SEQUENCE_DAT_OUT,
    };
    struct audio_eq_param param = {
        .max_nsection = native ? PHON_PEQ_TOTAL_SECTIONS : PHON_PEQ_SECTIONS,
        .nsection = native ? PHON_PEQ_TOTAL_SECTIONS : PHON_PEQ_SECTIONS,
        .channels = 2u, .sr = 48000u, .parm = &format, .cb = phon_eq_test_first_coeff,
    };
    g_test_eq[0] = audio_dec_eq_open(&param);
    if (g_test_eq[0] == NULL) { return false; }
    param.nsection = param.max_nsection = native ? 1u : PHON_PEQ_SECTIONS;
    param.cb = phon_eq_test_second_coeff;
    g_test_eq[1] = audio_dec_eq_open(&param);
    return g_test_eq[1] != NULL;
}

static bool phon_eq_test_run(unsigned pass, unsigned input, unsigned output,
                            int *run_rc, uint32_t *elapsed)
{
    struct audio_eq *eq = g_test_eq[pass];
    const uint32_t start = (uint32_t)audio_jiffies_usec();
    const unsigned frames = g_test_native ? PHON_EQ_NATIVE_TEST_FRAMES : PHON_EQ_TEST_FRAMES;
    const u16 bytes = (u16)(frames * 2u * sizeof(int32_t));
    *run_rc = audio_dec_eq_run(eq, (int16_t *)g_test_bufs->pcm[input],
                               (int16_t *)g_test_bufs->pcm[output],
                               bytes);
    const uint32_t span = (uint32_t)audio_jiffies_usec() - start;
    *elapsed = span <= INT32_MAX ? span : 0u;
    const struct hw_eq_ch *ch = eq->eq_ch;
    for (unsigned i = 0u; ch != NULL && ch->active && i < 10u; ++i) {
        phon_hal_delay_ms(10u);
    }
    return *run_rc == (int)bytes && ch != NULL && !ch->active;
}

static uint32_t phon_eq_test_compare(unsigned output, const struct phon_eq_expected *expected,
                                   int32_t *left, int32_t *right)
{
    uint32_t max_error = 0u;
    const int32_t *pcm = g_test_bufs->pcm[output];
    const unsigned frames = g_test_native ? PHON_EQ_NATIVE_TEST_FRAMES : PHON_EQ_TEST_FRAMES;
    for (unsigned frame = 0u; frame < frames; ++frame) {
        const unsigned end = expected->first + expected->count;
        const bool has_signal = frame >= expected->first && frame < end;
        const unsigned index = has_signal ? frame - expected->first : 0u;
        if (has_signal && index < 3u && left != NULL) {
            left[index] = pcm[2u * frame];
            right[index] = pcm[2u * frame + 1u];
        }
        for (unsigned channel = 0u; channel < 2u; ++channel) {
            int32_t wanted = 0;
            if (has_signal && index < 3u) {
                wanted = expected->samples[index][channel];
            } else if (has_signal && expected->decay_after_three && index < 33u) {
                /* Exact response of the 0.5 pole, until below one Q23 unit. */
                wanted = expected->samples[2][channel] >> (index - 2u);
            }
            const int64_t diff = (int64_t)pcm[2u * frame + channel] - wanted;
            const uint32_t error = (uint32_t)(diff < 0 ? -diff : diff);
            if (error > max_error) { max_error = error; }
        }
    }
    return max_error;
}

static bool phon_eq_test_check(unsigned pass, unsigned input, unsigned output,
                              unsigned sample, const struct phon_eq_expected *expected,
                              phon_eq_selftest_t *result)
{
    if (!phon_eq_test_run(pass, input, output, &result->run_rc[sample],
                         &result->pass_us[sample])) { return false; }
    result->max_error[sample] = phon_eq_test_compare(output, expected, result->left[sample],
                                                    result->right[sample]);
    return result->max_error[sample] <= PHON_EQ_TEST_TOLERANCE;
}

static bool phon_eq_test_cascade(phon_eq_selftest_t *result)
{
    static const struct phon_eq_expected first = {
        .count = 3, .samples = { {262144, 65536}, {131072, -32768}, {65536, 16384} },
    };
    static const struct phon_eq_expected second = {
        .count = 3, .samples = { {131072, 16384}, {65536, -8192}, {32768, 4096} },
    };
    return phon_eq_test_check(0u, 0u, 1u, 0u, &first, result) &&
           phon_eq_test_check(1u, 1u, 2u, 1u, &second, result);
}

static bool phon_eq_test_native(phon_eq_selftest_t *result)
{
    static const struct phon_eq_expected impulse = {
        .first = PHON_EQ_NATIVE_TEST_FRAMES - 1u, .count = 1, .samples = { {131072, 32768} },
    };
    static const struct phon_eq_expected tail = {
        .count = PHON_EQ_NATIVE_TEST_FRAMES, .decay_after_three = true,
        .samples = { {131072, 0}, {98304, 8192}, {49152, 4096} },
    };
    static const struct phon_eq_expected neutral = {
        .count = 1, .samples = { {PHON_EQ_TEST_IMPULSE, PHON_EQ_TEST_IMPULSE} },
    };
    if (!phon_eq_test_check(0u, 0u, 1u, 0u, &impulse, result)) { return false; }

    /* Run another context, then verify FIR and IIR history survived. */
    phon_eq_test_impulse(0u);
    int run_rc;
    uint32_t elapsed;
    if (!phon_eq_test_run(1u, 0u, 2u, &run_rc, &elapsed) ||
        phon_eq_test_compare(2u, &neutral, NULL, NULL) > PHON_EQ_TEST_TOLERANCE) { return false; }
    memset(g_test_bufs->pcm[0], 0, sizeof(g_test_bufs->pcm[0]));
    return phon_eq_test_check(0u, 0u, 1u, 1u, &tail, result);
}

static int phon_eq_selftest(phon_eq_selftest_t *result, bool native)
{
    if (result == NULL) { return PHON_ERR_ARG; }
    memset(result, 0, sizeof(*result));
    result->frames = native ? PHON_EQ_NATIVE_TEST_FRAMES : PHON_EQ_TEST_FRAMES;
    result->run_rc[0] = -1;
    result->run_rc[1] = -1;
    if (!phon_eq_test_release()) { return PHON_ERR_BUSY; }
    if (!phon_eq_test_alloc()) { return PHON_ERR_IO; }

    phon_eq_test_prepare(native);
    const bool pass = phon_eq_test_open(native) &&
                      (native ? phon_eq_test_native(result) : phon_eq_test_cascade(result));
    const bool released = phon_eq_test_release();
    if (released) { phon_eq_test_free(); }
    if (!released) { return PHON_ERR_BUSY; }
    return pass ? PHON_OK : PHON_ERR_IO;
}

int phon_hal_eq_selftest(phon_eq_selftest_t *result)
{
    return phon_eq_selftest(result, false);
}

int phon_hal_eq_selftest64(phon_eq_selftest_t *result)
{
    const int rc = phon_eq_selftest(result, true);
    return rc == PHON_OK ? phon_peq_enable_native64() : rc;
}

/* Silent SDK scheduler benchmark; no PCM is connected to an output node. */
#ifdef PHON_AUDIO_TRACE
int phon_hal_eq_bench(unsigned bands, phon_eq_profile_t *out)
{
    if (out == NULL || (bands != 16u && bands != 20u && bands != 24u &&
                        bands != 32u && bands != 64u)) { return PHON_ERR_ARG; }
    if (!phon_audio_profile_ready() || !g_peq.initialized) { return PHON_ERR_STATE; }
    if (os_mutex_pend(&g_peq.mutex, 1) != 0) { return PHON_ERR_BUSY; }
    int rc = PHON_ERR_STATE;
    if (g_peq.graph_started || g_peq.fault || g_peq.prepared || g_peq.fade != 0u) { goto done; }
    rc = PHON_ERR_BUSY;
    if (!phon_eq_test_release()) { goto done; }
    if (!phon_eq_test_alloc()) { rc = PHON_ERR_IO; goto done; }

    phon_eq_test_prepare(true);
    g_test_native_sections = bands;
    for (unsigned channel = 0u; channel < 2u; ++channel) {
        for (unsigned section = 0u; section < bands; ++section) {
            memset(g_test_bufs->coeff[channel][section], 0, sizeof(g_test_bufs->coeff[channel][section]));
            g_test_bufs->coeff[channel][section][0] = 0.999f;
        }
    }
    struct eq_parm format = {
        .in_mode = 1u, .out_mode = 1u,
        .data_in_mode = SEQUENCE_DAT_IN, .data_out_mode = SEQUENCE_DAT_OUT,
    };
    struct audio_eq_param param = {
        .max_nsection = bands, .nsection = bands,
        .channels = 2u, .sr = 48000u, .parm = &format, .cb = phon_eq_test_first_coeff,
    };
    rc = PHON_ERR_IO;
    g_test_eq[0] = audio_dec_eq_open(&param);
    if (g_test_eq[0] == NULL) { goto release; }
    struct hw_eq_ch *ch = g_test_eq[0]->eq_ch;
    phon_eq_profile_clear_bench(bands);
    /* Two warmups and 32 samples keep each command bounded. */
    for (unsigned i = 0u; i < 34u; ++i) {
        const bool profiled = i >= 2u && phon_eq_profile_begin(ch, bands, PHON_PEQ_BLOCK_FRAMES, true);
        const int bytes = audio_dec_eq_run(g_test_eq[0], (int16_t *)g_test_bufs->pcm[0],
                                           (int16_t *)g_test_bufs->pcm[1],
                                           sizeof(g_test_bufs->pcm[0]));
        const bool succeeded = bytes == (int)sizeof(g_test_bufs->pcm[0]) && ch != NULL && !ch->active;
        if (profiled) { phon_eq_profile_end(ch, succeeded); }
        if (!succeeded || (i >= 2u && !profiled)) { goto release; }
    }
    if (phon_eq_profile_read_bench(bands, out)) { rc = PHON_OK; }
release:
    if (!phon_eq_test_release()) { rc = PHON_ERR_BUSY; } else { phon_eq_test_free(); }
done:
    os_mutex_post(&g_peq.mutex);
    return rc;
}
#endif

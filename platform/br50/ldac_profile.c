/* LDAC decode profiling. The SDK object supplies timed call boundaries. */
#include "audio_profile.h"

#include <limits.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "asm/cpu.h"

#define S40_LDAC_FRAME_OFFSET 8956u
#define S40_LDAC_RATE_OFFSET 1060u
#define S40_LDAC_CHANNELS_OFFSET 1068u
#define S40_LDAC_OUTPUT_LEFT_OFFSET 8984u
#define S40_LDAC_PROFILE_RATE 96000u
#define S40_LDAC_PROFILE_FRAMES 256u

struct ldac_profile_slot {
    s40_audio_timing_t decode;
    s40_audio_timing_t header;
    s40_audio_timing_t output;
    uint32_t output_partial;
};

static volatile struct ldac_profile_slot g_profile[2];

extern int ldac_output_data(void *handle);
extern int s40_ldac_unpack_para_timed(void *handle, int *output_us) __attribute__((weak));

static uint32_t ldac_field(const void *handle, unsigned offset)
{
    uint32_t value;
    memcpy(&value, (const uint8_t *)handle + offset, sizeof(value));
    return value;
}

static bool ldac_profile_matches(const void *handle)
{
    return ldac_field(handle, S40_LDAC_RATE_OFFSET) == S40_LDAC_PROFILE_RATE &&
           ldac_field(handle, S40_LDAC_CHANNELS_OFFSET) == 2u &&
           ldac_field(handle, S40_LDAC_FRAME_OFFSET) == S40_LDAC_PROFILE_FRAMES;
}

uint32_t s40_ldac_profile_begin(void)
{
    return s40_audio_profile_ready() ? s40_audio_profile_ticks() : 0u;
}

/* Called both for immediate output and when a previous output is retried. */
int s40_ldac_profile_output(void *handle, int *output_us)
{
    const bool enabled = s40_audio_profile_ready();
    const uint32_t before = enabled ? ldac_field(handle, S40_LDAC_OUTPUT_LEFT_OFFSET) : 0u;
    const uint32_t begin = enabled ? s40_audio_profile_ticks() : 0u;
    const int result = ldac_output_data(handle);
    if (!enabled || !s40_audio_profile_ready()) { return result; }

    const int elapsed = s40_audio_profile_us(begin, s40_audio_profile_ticks());
    if (output_us != NULL) { *output_us = elapsed; }
    if (before == 0u || !ldac_profile_matches(handle)) { return result; }

    volatile struct ldac_profile_slot *slot = &g_profile[core_num() & 1u];
    s40_audio_timing_add(&slot->output, elapsed);
    if (ldac_field(handle, S40_LDAC_OUTPUT_LEFT_OFFSET) > 0u) { ++slot->output_partial; }
    return result;
}

/* Measures header + PCM decode while excluding the output callback duration. */
int s40_ldac_profile_decode(void *handle, uint32_t begin, uint32_t header_end)
{
    if (s40_ldac_unpack_para_timed == NULL) { return -1; }
    int output_us = INT_MIN;
    const int result = s40_ldac_unpack_para_timed(handle, &output_us);
    if (!s40_audio_profile_ready() || result != 0 || output_us == INT_MIN ||
        !ldac_profile_matches(handle)) {
        return result;
    }

    const int elapsed = s40_audio_profile_us(begin, s40_audio_profile_ticks());
    const int header = s40_audio_profile_us(begin, header_end);
    const int work = elapsed >= 0 && output_us >= 0 && elapsed >= output_us ?
                     elapsed - output_us : -1;
    volatile struct ldac_profile_slot *slot = &g_profile[core_num() & 1u];
    s40_audio_timing_add(&slot->decode, work);
    s40_audio_timing_add(&slot->header, header);
    return result;
}

static bool ldac_read_timing(const volatile s40_audio_timing_t *cpu0,
                             const volatile s40_audio_timing_t *cpu1,
                             s40_timing_summary_t *out, uint32_t *core_mask)
{
    s40_audio_timing_t sum = { .count = 0u };
    if (!s40_audio_timing_merge(cpu0, &sum)) { return false; }
    const uint32_t first = sum.count + sum.invalid;
    if (!s40_audio_timing_merge(cpu1, &sum)) { return false; }
    if (core_mask != NULL) {
        *core_mask = (first > 0u ? 1u : 0u) | (sum.count + sum.invalid > first ? 2u : 0u);
    }
    s40_audio_timing_summarize(&sum, out);
    return true;
}

bool s40_hal_ldac_profile(s40_ldac_profile_t *out)
{
    if (out == NULL) { return false; }
    memset(out, 0, sizeof(*out));

    if (!ldac_read_timing(&g_profile[0].decode, &g_profile[1].decode, &out->decode, &out->core_mask) ||
        !ldac_read_timing(&g_profile[0].header, &g_profile[1].header, &out->header, NULL) ||
        !ldac_read_timing(&g_profile[0].output, &g_profile[1].output, &out->output, NULL)) {
        return false;
    }
    out->output_partial = g_profile[0].output_partial + g_profile[1].output_partial;
    out->pcm_frames = (out->decode.count + out->decode.invalid) * S40_LDAC_PROFILE_FRAMES;
    out->output_calls = out->output.count + out->output.invalid;
    if (out->pcm_frames != 0u) { out->sample_rate_hz = S40_LDAC_PROFILE_RATE; }
    return true;
}

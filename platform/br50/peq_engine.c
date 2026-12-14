/* PEQ configuration, hardware scheduler channels, and DMA buffer ownership. */
#include "peq_internal.h"
#include "phon/dsp/peq_engine.h"
#include "asm/lpower_mem.h"
#include "clock_manager.h"
#include <string.h>

struct phon_peq_state g_peq __attribute__((aligned(32)));
static bool g_peq2_clk_held;
static uint32_t g_peq2_clk_hz;
static volatile uint32_t g_peq_pending_resync_rate;

uint32_t phon_br50_peq_live_rate(void)
{
    return g_peq.graph_started ? g_peq.rate : 0u;
}

uint32_t phon_br50_peq_take_pending_resync_rate(void)
{
    const uint32_t r = g_peq_pending_resync_rate;
    if (r != 0u) {
        g_peq_pending_resync_rate = 0u;
    }
    return r;
}

void phon_br50_peq_rearm_resync_rate(uint32_t rate)
{
    if (rate != 0u && g_peq_pending_resync_rate == 0u) {
        g_peq_pending_resync_rate = rate;
    }
}

static void peq2_sync_clock(void)
{
    const bool need_pass2 = g_peq.graph_started &&
                            ((g_peq.bank[0].eq[1] != NULL) ||
                             (g_peq.bank[1].eq[1] != NULL));
    const uint32_t target_hz = (g_peq.rate > 48000u) ? 192000000u : 128000000u;
    if (need_pass2) {
        if (!g_peq2_clk_held || g_peq2_clk_hz != target_hz) {
            if (g_peq2_clk_held) {
                clock_free("phon_peq2");
            }
            clock_alloc("phon_peq2", target_hz);
            g_peq2_clk_held = true;
            g_peq2_clk_hz = target_hz;
        }
    } else if (g_peq2_clk_held) {
        clock_free("phon_peq2");
        g_peq2_clk_held = false;
        g_peq2_clk_hz = 0u;
    }
}

void phon_br50_peq_sync_clock(void)
{
    peq2_sync_clock();
}

static int peq_coeff(void *eq, int sample_rate, struct audio_eq_filter_info *info)
{
    (void)sample_rate;
    unsigned bank = 0u;
    unsigned pass = 0u;
    bool found = false;
    if (info == NULL) { return -1; }
    for (bank = 0u; bank < PHON_PEQ_BANKS && !found; ++bank) {
        for (pass = 0u; pass < 2u; ++pass) {
            if (g_peq.bank[bank].eq[pass] == eq) { found = true; break; }
        }
    }
    if (found) {
        --bank;
    } else if (g_peq.opening) {
        bank = g_peq.opening_bank;
        pass = g_peq.opening_pass;
    } else {
        return -1;
    }
    const struct phon_peq_config *cfg = &g_peq.bank[bank].config;
    memset(info, 0, sizeof(*info));
    info->nsection = cfg->sections[pass];
    const unsigned first = pass * PHON_PEQ_SECTIONS;
    info->L_coeff = (float *)&cfg->coeff[0][first][0];
    info->R_coeff = (float *)&cfg->coeff[1][first][0];
    info->L_gain = pass == 0u ? cfg->gain[0] : 0.0f;
    info->R_gain = pass == 0u ? cfg->gain[1] : 0.0f;
    return 0;
}

static bool peq_bank_idle(const struct phon_peq_bank *bank)
{
    for (unsigned pass = 0; pass < 2u; ++pass) {
        if (bank->eq[pass] == NULL) { continue; }
        const struct hw_eq_ch *ch = bank->eq[pass]->eq_ch;
        if (ch == NULL || ch->active) { return false; }
    }
    return true;
}

bool phon_peq_close_bank(struct phon_peq_bank *bank)
{
    if (!peq_bank_idle(bank)) {
        if (!g_peq.graph_started) {
            peq2_sync_clock();
        }
        return false;
    }
    for (unsigned pass = 0; pass < 2u; ++pass) {
        if (bank->eq[pass] != NULL) {
            audio_dec_eq_close(bank->eq[pass]);
            bank->eq[pass] = NULL;
        }
    }
    peq2_sync_clock();
    return true;
}

bool phon_peq_open_bank(unsigned index, const struct phon_peq_config *cfg)
{
    struct phon_peq_bank *bank = &g_peq.bank[index];
    if (!phon_peq_close_bank(bank)) { return false; }
    bank->config = *cfg;
    struct phon_peq_config *run = &bank->config;
    if (g_peq.native64) {
        run->sections[0] += run->sections[1];
        run->sections[1] = 0u;
    }
    if (run->sections[0] == 0u) { return true; }
    struct eq_parm format = {
        .in_mode = 1u, .out_mode = 1u,
        .data_in_mode = SEQUENCE_DAT_IN, .data_out_mode = SEQUENCE_DAT_OUT,
    };
    struct audio_eq_param param = {
        .channels = 2u, .sr = run->rate, .parm = &format, .cb = peq_coeff,
    };
    for (unsigned pass = 0; pass < 2u && run->sections[pass] != 0u; ++pass) {
        param.max_nsection = run->sections[pass];
        param.nsection = run->sections[pass];
        g_peq.opening = true;
        g_peq.opening_bank = index;
        g_peq.opening_pass = pass;
        bank->eq[pass] = audio_dec_eq_open(&param);
        g_peq.opening = false;
        if (bank->eq[pass] == NULL) {
            (void)phon_peq_close_bank(bank);
            return false;
        }
    }
    peq2_sync_clock();
    return true;
}

bool phon_peq_run_bank(unsigned index, unsigned bytes)
{
    struct phon_peq_bank *bank = &g_peq.bank[index];
    if (bank->eq[0] == NULL) {
        memcpy(g_peq.output[index], g_peq.input, bytes);
        return true;
    }
    int16_t *in = (int16_t *)g_peq.input;
    for (unsigned pass = 0; pass < 2u && bank->eq[pass] != NULL; ++pass) {
        int16_t *out = (int16_t *)(pass == 0u && bank->eq[1] != NULL ?
                                  g_peq.scratch : g_peq.output[index]);
        struct hw_eq_ch *ch = bank->eq[pass]->eq_ch;
#ifdef PHON_AUDIO_TRACE
        const bool profiled = phon_eq_profile_begin(ch, bank->config.sections[pass],
                                                   bytes / (2u * sizeof(int32_t)), false);
#endif
        const int n = audio_dec_eq_run(bank->eq[pass], in, out, (u16)bytes);
        ++g_peq.hardware_jobs;
        const bool succeeded = n == (int)bytes && ch != NULL && !ch->active;
#ifdef PHON_AUDIO_TRACE
        if (profiled) { phon_eq_profile_end(ch, succeeded); }
#endif
        if (!succeeded) { return false; }
        in = out;
    }
    return true;
}

bool phon_peq_open_for_rate(uint32_t rate)
{
    if (g_peq.requested.rate == rate) {
        g_peq_pending_resync_rate = 0u;
        return phon_peq_open_bank(0u, &g_peq.requested);
    }

    /* Arm app_core resync so Studio PEQ + Fit Comp + Preamp recompile for `rate`. */
    g_peq_pending_resync_rate = rate;

    /* Rebuild the stock curve and gain on the render rate until the full user
     * profile is committed for that rate. */
    struct phon_peq_bank *bank = &g_peq.bank[0];
    if (!phon_peq_close_bank(bank)) { return false; }
    struct phon_peq_config *cfg = &bank->config;
    float factory[PHON_DRIVER_COMP_BANDS][5];
    phon_driver_curve_compile(rate, g_peq.requested.factory, factory);
    cfg->sections[0] = (uint8_t)phon_peq_pack_slots(cfg->coeff[0], factory, PHON_DRIVER_COMP_BANDS,
                                                   NULL, PHON_PEQ_TOTAL_SECTIONS);
    memcpy(cfg->coeff[1], cfg->coeff[0], sizeof(cfg->coeff[1]));
    cfg->sections[1] = 0u;
    cfg->gain[0] = cfg->gain[1] = 0.0f;
    cfg->generation = 0u;
    cfg->rate = rate;
    cfg->factory = g_peq.requested.factory;
    return phon_peq_open_bank(0u, cfg);
}

int phon_peq_enable_native64(void)
{
    if (!g_peq.initialized) { return PHON_ERR_STATE; }
    if (os_mutex_pend(&g_peq.mutex, 1) != 0) { return PHON_ERR_BUSY; }
    const int rc = (g_peq.graph_started || g_peq.fault) ? PHON_ERR_STATE : PHON_OK;
    if (rc == PHON_OK) { g_peq.native64 = true; }
    os_mutex_post(&g_peq.mutex);
    return rc;
}

bool phon_hal_eq_diagnostics(phon_eq_diag_t *out)
{
    if (out == NULL || !g_peq.initialized || os_mutex_pend(&g_peq.mutex, 1) != 0) {
        return false;
    }
    *out = (phon_eq_diag_t){
        .active = g_peq.graph_started &&
                  g_peq.bank[g_peq.active].config.rate == g_peq.rate && !g_peq.fault,
        .pending = g_peq.prepared || g_peq.has_staged || g_peq.fade != 0u,
        .fault = g_peq.fault,
        .native64 = g_peq.native64,
        .sample_rate_hz = g_peq.graph_started ? g_peq.rate : 0u,
        .requested_generation = g_peq.requested.generation,
        .active_generation = g_peq.bank[g_peq.active].config.generation,
        .frames_processed = g_peq.frames_processed,
        .crossfades_completed = g_peq.crossfades_completed,
        .hardware_jobs = g_peq.hardware_jobs,
        .hardware_failures = g_peq.hardware_failures,
        .sections = { g_peq.bank[g_peq.active].config.sections[0],
                      g_peq.bank[g_peq.active].config.sections[1] },
        .max_input_frames = g_peq.max_input_frames,
#ifdef PHON_AUDIO_TRACE
        .peak_us = g_peq.peak_us,
        .frame_peak_us = g_peq.frame_peak_us,
        .late_blocks = g_peq.late_blocks,
        .clock_errors = g_peq.clock_errors,
        .measured_blocks = g_peq.measured_blocks,
        .pcm_in = g_peq.pcm_in,
        .pcm_out = g_peq.pcm_out,
#endif
        .dac_before = g_peq.dac_before,
        .dac_after = g_peq.dac_after,
    };
    os_mutex_post(&g_peq.mutex);
    return true;
}

int phon_hal_eq_push_slots_lr(const float (*slots_l)[5], const float (*slots_r)[5], size_t count,
                             uint32_t sample_rate_hz, float preamp_l_db, float preamp_r_db,
                             const float (*driver_slots_l)[5], const float (*driver_slots_r)[5],
                             size_t driver_count)
{
    if (count != PHON_PEQ_TOTAL_SECTIONS || slots_l == NULL || slots_r == NULL ||
        driver_count > count ||
        (driver_count != 0u && (driver_slots_l == NULL || driver_slots_r == NULL)) ||
        sample_rate_hz < 8000u || sample_rate_hz > 192000u) { return PHON_ERR_ARG; }
    if (!g_peq.initialized) {
        if (os_mutex_create(&g_peq.mutex) != 0) { return PHON_ERR_IO; }
        dev_mem_exit_low_power(DEV_EQ, DEV_MODE_NAP);
        g_peq.initialized = true;
    }
    if (os_mutex_pend(&g_peq.mutex, 5) != 0) { return PHON_ERR_BUSY; }
    if (g_peq.graph_started && sample_rate_hz != g_peq.rate) {
        os_mutex_post(&g_peq.mutex);
        return PHON_ERR_STATE;
    }
    const size_t left = phon_peq_pack_slots(NULL, driver_slots_l, driver_count, slots_l, count);
    const size_t right = phon_peq_pack_slots(NULL, driver_slots_r, driver_count, slots_r, count);
    size_t sections = left > right ? left : right;
    if (sections > PHON_PEQ_TOTAL_SECTIONS) {
        sections = PHON_PEQ_TOTAL_SECTIONS;
    }
    struct phon_peq_config *cfg = g_peq.graph_started ? &g_peq.staged : &g_peq.requested;
    (void)phon_peq_pack_slots(cfg->coeff[0], driver_slots_l, driver_count, slots_l, count);
    (void)phon_peq_pack_slots(cfg->coeff[1], driver_slots_r, driver_count, slots_r, count);
    if (sections == 0u && (preamp_l_db != 0.0f || preamp_r_db != 0.0f)) { sections = 1u; }
    const unsigned first_pass = sections < PHON_PEQ_SECTIONS ? sections : PHON_PEQ_SECTIONS;
    cfg->sections[0] = (uint8_t)first_pass;
    cfg->sections[1] = (uint8_t)(sections - first_pass);
    cfg->rate = sample_rate_hz;
    cfg->factory = driver_count != 0u;
    cfg->gain[0] = preamp_l_db;
    cfg->gain[1] = preamp_r_db;
    cfg->generation = g_peq.requested.generation + 1u;
    if (cfg->generation == 0u) { ++cfg->generation; }

    if (!g_peq.graph_started) {
        g_peq.fault = false;
        g_peq.has_staged = false;
        peq2_sync_clock();
        os_mutex_post(&g_peq.mutex);
        return PHON_OK;
    }

    if (g_peq.fade != 0u) {
        /* 64-frame blend actively running: stage latest config for immediate handoff */
        g_peq.requested = *cfg;
        g_peq.has_staged = true;
        os_mutex_post(&g_peq.mutex);
        return PHON_OK;
    }

    if (g_peq.fault || g_peq.bank[g_peq.active].config.rate != g_peq.rate) {
        if (!phon_peq_open_bank(g_peq.active, cfg)) {
            ++g_peq.hardware_failures;
            os_mutex_post(&g_peq.mutex);
            return PHON_ERR_IO;
        }
        g_peq.fault = false;
        g_peq.prepared = false;
        g_peq.has_staged = false;
        g_peq.requested = *cfg;
        os_mutex_post(&g_peq.mutex);
        return PHON_OK;
    }

    /* Replace bank[next] in place even if g_peq.prepared is already true (e.g. paused A2DP
     * or rapid slider drag / multi-chunk >30 bands) so EQ never fails with PHON_ERR_BUSY. */
    const unsigned next = g_peq.active ^ 1u;
    if (!phon_peq_open_bank(next, cfg)) {
        ++g_peq.hardware_failures;
        os_mutex_post(&g_peq.mutex);
        return PHON_ERR_IO;
    }
    g_peq.requested = *cfg;
    g_peq.prepared = true;
    g_peq.has_staged = false;
    os_mutex_post(&g_peq.mutex);
    return PHON_OK;
}

int phon_hal_eq_push_slots(const float (*slots_l)[5], const float (*slots_r)[5], size_t count,
                          uint32_t sample_rate_hz, float preamp_l_db, float preamp_r_db,
                          const float (*driver_slots)[5], size_t driver_count)
{
    return phon_hal_eq_push_slots_lr(slots_l, slots_r, count, sample_rate_hz, preamp_l_db,
                                    preamp_r_db, driver_slots, driver_slots, driver_count);
}


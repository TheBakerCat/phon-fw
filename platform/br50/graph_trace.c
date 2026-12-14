/* TIMER2 ticks. Only the A2DP worker writes samples. IRQ and scheduler hooks
 * publish separately on their own core and never write the sample ring. */
#include "graph_trace.h"
#include "audio_profile.h"
#include "asm/cpu.h"
#include "jlstream.h"
#include "peq_internal.h"
#include "system/task.h"
#include "phon/hal/graph_trace.h"

#define TRACE_POINTS 96u
#define TRACE_INTERVAL 50000u
#define TRACE_AFTER_ZERO 1500000u
#define TRACE_PREFILL_FRAMES 240u
#define TRACE_NO_FRAMES UINT16_MAX
#define TRACE_INACTIVE UINT32_MAX
/* Validated against BR50 uCOS DWARF by prepare_br50_graph_trace.py. */
#define TCB_DELAY_OFFSET 6u
#define TCB_PRIORITY_OFFSET 48u
#define TCB_STATE_OFFSET 49u

static struct jlstream *volatile g_stream;
static const struct stream_node *g_source;
static struct stream_thread *volatile g_thread;
static TaskHandle_t volatile g_worker;
static volatile bool g_sealed;
static volatile bool g_triggered;
static volatile uint32_t g_zero_ticks;
static volatile uint32_t g_run;
static volatile uint32_t g_written;
static volatile uint32_t g_epoch;
static bool g_prefilled;
static phon_graph_trace_point_t g_bucket;
static phon_graph_trace_point_t g_ring[TRACE_POINTS];

static volatile struct {
    uint32_t epoch;
    uint32_t stamp;
    uint32_t total;
    uint32_t errors;
} g_notify[2];

static volatile struct {
    uint32_t epoch;
    uint32_t since;
    uint32_t total;
    phon_graph_switch_t switches;
    bool running;
} g_dispatch[2];

static phon_graph_switch_t g_last_switch[2];
static uint32_t g_ready_out_tick;
static unsigned g_ready_out_core;
static bool g_ready_out;

static const char *const g_task_names[] = {
    "btctrler", "btstack", "app_core", "jlstream", "systimer", "usb_stack", "IDLE0", "IDLE1",
};
static uint32_t g_task_handles[sizeof(g_task_names) / sizeof(g_task_names[0])];

/* The selected graph worker owns the job. The matching hardware IRQ and
 * uCOS critical sections publish individual phases on the same timer. */
static volatile bool g_eq_scope;
static const void *volatile g_eq_channel;
static volatile struct {
    uint32_t go, irq;
    bool has_go, has_irq;
} g_eq;

static const void *volatile g_wait_event;
static volatile struct {
    uint32_t pend, blocked, ready, dispatched;
    bool has_blocked, parked, has_ready, has_dispatched;
} g_wait;
static volatile bool g_src_scope;
static bool g_src_had_pend;

static uint32_t g_last_notify[2];
static uint32_t g_last_errors[2];
static uint32_t g_last_dispatch[2];
static uint32_t g_pend_tick;
static volatile uint32_t g_rx_bytes;
static uint32_t g_pulled_packets;
static uint32_t g_pulled_bytes;
static uint32_t g_rtp;
static uint32_t g_dac_accepted;

static inline void trace_sync(void)
{
    __asm__ volatile("csync" ::: "memory");
}

__attribute__((always_inline))
static inline bool active(void)
{
    return g_stream != NULL && !g_sealed;
}

static inline bool own_note(const struct stream_note *note)
{
    return active() && note->stream == g_stream && note->thread == g_thread;
}

static void clear_bucket(uint32_t now)
{
    g_bucket = (phon_graph_trace_point_t){ .begin_ticks = now, .dac_min = TRACE_NO_FRAMES,
        .dac_last = TRACE_NO_FRAMES, .core_first = UINT8_MAX, .core_last = UINT8_MAX };
}

static void snapshot_dispatch(unsigned cpu, uint32_t now)
{
    const uint32_t epoch = g_dispatch[cpu].epoch;
    const uint32_t total = g_dispatch[cpu].total;
    const uint32_t since = g_dispatch[cpu].since;
    const bool running = g_dispatch[cpu].running;
    const phon_graph_switch_t switches = g_dispatch[cpu].switches;
    trace_sync();
    if ((epoch & 1u) == 0u && epoch == g_dispatch[cpu].epoch) {
        const uint32_t ticks = total + (running ? now - since : 0u);
        g_bucket.dispatched_ticks[cpu] = ticks - g_last_dispatch[cpu];
        g_last_dispatch[cpu] = ticks;
        g_bucket.switches[cpu] = switches;
        g_bucket.switches[cpu].ready_us =
            (switches.ready_us - g_last_switch[cpu].ready_us) / 3u;
        g_bucket.switches[cpu].ready_out -= g_last_switch[cpu].ready_out;
        g_bucket.switches[cpu].blocked_out -= g_last_switch[cpu].blocked_out;
        g_last_switch[cpu] = switches;
        return;
    }
    g_bucket.flags |= 1u;
}

static void save_bucket(uint32_t now)
{
    g_bucket.end_ticks = now;
    g_bucket.rx_bytes = g_rx_bytes;
    g_bucket.pulled_packets = g_pulled_packets;
    g_bucket.pulled_bytes = g_pulled_bytes;
    g_bucket.rtp = g_rtp;
    g_bucket.dac_accepted = g_dac_accepted;
    for (unsigned cpu = 0u; cpu < 2u; ++cpu) {
        snapshot_dispatch(cpu, now);
    }
    ++g_epoch;
    trace_sync();
    g_ring[g_written % TRACE_POINTS] = g_bucket;
    ++g_written;
    if (g_triggered && now - g_zero_ticks >= TRACE_AFTER_ZERO) { g_sealed = true; }
    trace_sync();
    ++g_epoch;
    clear_bucket(now);
}

void phon_graph_trace_begin(struct jlstream *stream)
{
    g_stream = NULL;
    if (!phon_audio_profile_ready()) { return; }
    ++g_epoch;
    trace_sync();
    g_worker = NULL;
    g_thread = NULL;
    g_eq_scope = false;
    g_eq_channel = NULL;
    g_wait_event = NULL;
    g_src_scope = false;
    g_ready_out = false;
    g_source = stream->snode != NULL ? &stream->snode->node : NULL;
    g_triggered = false;
    g_sealed = false;
    g_prefilled = false;
    g_zero_ticks = 0u;
    g_written = 0u;
    g_rx_bytes = 0u;
    g_pulled_packets = 0u;
    g_pulled_bytes = 0u;
    g_rtp = 0u;
    g_dac_accepted = 0u;
    for (unsigned i = 0u; i < sizeof(g_task_handles) / sizeof(g_task_handles[0]); ++i) {
        g_task_handles[i] = (uint32_t)(uintptr_t)os_task_get_handle(g_task_names[i]);
    }
    for (unsigned cpu = 0u; cpu < 2u; ++cpu) {
        g_dispatch[cpu].total = 0u;
        g_dispatch[cpu].running = false;
        g_dispatch[cpu].switches = (phon_graph_switch_t){ .peer = 0u };
        g_last_switch[cpu] = (phon_graph_switch_t){ .peer = 0u };
        g_last_dispatch[cpu] = 0u;
        g_last_notify[cpu] = g_notify[cpu].total;
        g_last_errors[cpu] = g_notify[cpu].errors;
    }
    clear_bucket(phon_audio_profile_ticks());
    ++g_run;
    trace_sync();
    ++g_epoch;
    g_stream = stream;
}

void phon_graph_trace_end(void)
{
    /* Called after the graph's worker has stopped. Keep completed samples. */
    g_stream = NULL;
    trace_sync();
    g_worker = NULL;
    g_sealed = true;
}

void phon_graph_trace_disarm(void)
{
    g_sealed = true;
    trace_sync();
}

void phon_graph_trace_pend(struct jlstream *stream, struct stream_thread *thread)
{
    if (!active() || stream != g_stream || !phon_audio_profile_ready()) { return; }
    if (g_thread == NULL) {
        const unsigned cpu = (unsigned)current_cpu_id();
        g_thread = thread;
        g_dispatch[cpu].since = phon_audio_profile_ticks();
        g_dispatch[cpu].running = true;
        trace_sync();
        g_worker = task_get_current_handle(cpu);
    }
    if (thread == g_thread) { g_pend_tick = phon_audio_profile_ticks(); }
}

void phon_graph_trace_resume(struct jlstream *stream, struct stream_thread *thread, int result)
{
    if (!active() || stream != g_stream || thread != g_thread || !phon_audio_profile_ready()) { return; }
    const uint32_t now = phon_audio_profile_ticks();
    const uint32_t elapsed = now - g_pend_tick;
    g_bucket.wait_ticks += elapsed;
    if (result != 0) { g_bucket.flags |= 2u; }
    for (unsigned cpu = 0u; cpu < 2u; ++cpu) {
        const uint32_t epoch = g_notify[cpu].epoch;
        const uint32_t stamp = g_notify[cpu].stamp;
        const uint32_t total = g_notify[cpu].total;
        const uint32_t errors = g_notify[cpu].errors;
        trace_sync();
        if ((epoch & 1u) != 0u || epoch != g_notify[cpu].epoch) { g_bucket.flags |= 4u; continue; }
        const uint32_t posts = total - g_last_notify[cpu];
        g_bucket.notification_count += (uint16_t)posts;
        g_bucket.notification_errors += (uint16_t)(errors - g_last_errors[cpu]);
        g_last_notify[cpu] = total;
        g_last_errors[cpu] = errors;
        if (posts != 0u) {
            g_bucket.notification_core_mask |= (uint8_t)(1u << cpu);
            if (posts == 1u && now - stamp <= elapsed) {
                g_bucket.submit_to_resume_ticks += now - stamp;
            } else {
                g_bucket.flags |= 8u;
            }
        }
    }
    if (now - g_bucket.begin_ticks >= TRACE_INTERVAL) { save_bucket(now); }
}

/* Called inside the existing IRQ-masked jlstream_wakeup_thread path. */
__attribute__((section(".volatile_ram_code"), noinline))
uint32_t phon_graph_trace_notify_begin(struct jlstream *stream, struct stream_thread *thread)
{
    if (!active() || stream != g_stream || thread != g_thread || !phon_audio_profile_ready()) {
        return TRACE_INACTIVE;
    }
    const unsigned cpu = (unsigned)current_cpu_id();
    const uint32_t stamp = phon_audio_profile_ticks();
    ++g_notify[cpu].epoch;
    g_notify[cpu].stamp = stamp;
    ++g_notify[cpu].total;
    trace_sync();
    ++g_notify[cpu].epoch;
    return stamp;
}

__attribute__((section(".volatile_ram_code"), noinline))
void phon_graph_trace_notify_end(uint32_t stamp, int result)
{
    if (stamp == TRACE_INACTIVE || result == 0 || !active()) { return; }
    const unsigned cpu = (unsigned)current_cpu_id();
    ++g_notify[cpu].epoch;
    ++g_notify[cpu].errors;
    trace_sync();
    ++g_notify[cpu].epoch;
}

uint32_t phon_graph_trace_run_begin(const struct stream_note *note)
{
    if (!own_note(note) || !phon_audio_profile_ready()) { return TRACE_INACTIVE; }
    const unsigned cpu = (unsigned)current_cpu_id();
    if (g_bucket.iterations == 0u) { g_bucket.core_first = (uint8_t)cpu; }
    return phon_audio_profile_ticks();
}

void phon_graph_trace_run_end(uint32_t started)
{
    if (started == TRACE_INACTIVE || !active()) { return; }
    const uint32_t now = phon_audio_profile_ticks();
    g_bucket.core_last = (uint8_t)current_cpu_id();
    g_bucket.run_ticks += now - started;
    ++g_bucket.iterations;
    if (now - g_bucket.begin_ticks >= TRACE_INTERVAL) { save_bucket(now); }
}

uint32_t phon_graph_trace_node_begin(const struct stream_note *note, const struct stream_node *node)
{
    if (!own_note(note)) { return TRACE_INACTIVE; }
    g_eq_scope = node->uuid == PHON_PEQ_NODE_UUID;
    return phon_audio_profile_ticks();
}

void phon_graph_trace_node_end(uint32_t started, const struct stream_node *node,
                              const struct stream_note *note)
{
    if (started == TRACE_INACTIVE || !active()) { return; }
    const uint32_t ticks = phon_audio_profile_ticks() - started;
    g_eq_scope = false;
    g_eq_channel = NULL;
    unsigned stage = PHON_GRAPH_OTHER;
    /* The stream identity was filtered in node_begin. The UUID distinguishes
     * nodes that reuse a subid in the generated media graph. */
    switch (node->uuid) {
    case NODE_UUID_SOURCE:
    case NODE_UUID_A2DP_RX:
        stage = PHON_GRAPH_SOURCE;
        if ((node->state & NODE_STA_SOURCE_NO_DATA) != 0u) { ++g_bucket.source_empty; }
        if (note->sleep > 0) { ++g_bucket.source_gate; }
        break;
    case NODE_UUID_DECODER: stage = PHON_GRAPH_DECODER; break;
    case NODE_UUID_PLC: stage = PHON_GRAPH_PLC; break;
    case NODE_UUID_BT_AUDIO_SYNC: stage = PHON_GRAPH_SYNC; break;
    case NODE_UUID_VOLUME_CTRLER: stage = PHON_GRAPH_VOLUME; break;
    case NODE_UUID_CONVERT:
    case NODE_UUID_BIT_WIDTH_CONVERT: stage = PHON_GRAPH_CONVERT; break;
    case NODE_UUID_MIXER: stage = PHON_GRAPH_MIXER; break;
    case PHON_PEQ_NODE_UUID: stage = PHON_GRAPH_PEQ; break;
    case NODE_UUID_LIMITER: stage = PHON_GRAPH_LIMITER; break;
    case NODE_UUID_DAC: stage = PHON_GRAPH_DAC; break;
    }
    g_bucket.stage_ticks[stage] += ticks;
}

void phon_graph_trace_source_result(const struct stream_node *node, unsigned result)
{
    if (active() && node == g_source &&
        result < sizeof(g_bucket.source_results) / sizeof(g_bucket.source_results[0])) {
        ++g_bucket.source_results[result];
    }
}

uint32_t phon_graph_trace_src_begin(const struct stream_note *note)
{
    if (!own_note(note)) { return TRACE_INACTIVE; }
    g_src_scope = true;
    return phon_audio_profile_ticks();
}

void phon_graph_trace_src_end(uint32_t started)
{
    if (started != TRACE_INACTIVE) {
        g_src_scope = false;
        if (!active()) { return; }
        g_bucket.stage_ticks[PHON_GRAPH_SRC] += phon_audio_profile_ticks() - started;
    }
}

void phon_graph_trace_dac(int frames)
{
    if (!active() || frames < 0 || frames >= TRACE_NO_FRAMES || !phon_audio_profile_ready()) { return; }
    g_bucket.dac_last = (uint16_t)frames;
    if ((unsigned)frames < g_bucket.dac_min) { g_bucket.dac_min = (uint16_t)frames; }
    if ((unsigned)frames >= TRACE_PREFILL_FRAMES) { g_prefilled = true; }
    if (frames == 0 && g_prefilled && !g_triggered) {
        g_zero_ticks = phon_audio_profile_ticks();
        trace_sync();
        g_triggered = true;
    }
}

void phon_graph_trace_eq(unsigned jobs, uint32_t dma_irq_us, uint32_t post_irq_us)
{
    if (!active()) { return; }
    g_bucket.eq_jobs += (uint16_t)jobs;
    g_bucket.eq_dma_irq_ticks += dma_irq_us * 3u;
    g_bucket.eq_post_irq_ticks += post_irq_us * 3u;
}

static void add_wait_us(uint16_t *total, uint32_t begin, uint32_t end)
{
    const uint32_t us = *total + (end - begin) / 3u;
    if (us > UINT16_MAX) { g_bucket.flags |= 16u; }
    *total = us > UINT16_MAX ? UINT16_MAX : (uint16_t)us;
}

uint32_t phon_graph_trace_eq_begin(const void *channel)
{
    if (!g_eq_scope || !active() ||
        task_get_current_handle((unsigned)current_cpu_id()) != g_worker) {
        return TRACE_INACTIVE;
    }
    g_eq_channel = NULL;
    g_eq.has_go = false;
    g_eq.has_irq = false;
    trace_sync();
    g_eq_channel = channel;
    return phon_audio_profile_ticks();
}

void phon_graph_trace_eq_mutex(uint32_t start)
{
    if (start != TRACE_INACTIVE && active()) {
        add_wait_us(&g_bucket.eq_wait.mutex_us, start, phon_audio_profile_ticks());
    }
}

static void wait_begin(const void *event)
{
    g_wait.has_blocked = false;
    g_wait.parked = false;
    g_wait.has_ready = false;
    g_wait.has_dispatched = false;
    g_wait.pend = phon_audio_profile_ticks();
    trace_sync();
    g_wait_event = event;
}

void phon_graph_trace_eq_pend(uint32_t start, const void *event)
{
    if (start != TRACE_INACTIVE && active()) { wait_begin(event); }
}

__attribute__((section(".volatile_ram_code"), noinline))
void phon_graph_trace_eq_go(const void *channel)
{
    if (g_eq_channel == channel && !g_sealed) {
        g_eq.go = phon_audio_profile_ticks();
        trace_sync();
        g_eq.has_go = true;
    }
}

__attribute__((section(".volatile_ram_code"), noinline))
void phon_graph_trace_eq_irq(const void *channel)
{
    if (g_eq_channel == channel && !g_sealed) {
        g_eq.irq = phon_audio_profile_ticks();
        trace_sync();
        g_eq.has_irq = true;
    }
}

/* Called under the existing uCOS lock after moving the task to its list. */
__attribute__((section(".volatile_ram_code"), noinline))
void phon_graph_trace_wait_event(TaskHandle_t task, const void *event, uint32_t ready)
{
    if (event != g_wait_event || task != g_worker || g_sealed) { return; }
    const uint32_t now = phon_audio_profile_ticks();
    if (ready != 0u) {
        g_wait.ready = now;
        trace_sync();
        g_wait.has_ready = true;
    } else {
        g_wait.blocked = now;
        trace_sync();
        g_wait.has_blocked = true;
    }
}

static bool wait_finish(phon_graph_event_wait_t *wait, uint32_t now, int result)
{
    g_wait_event = NULL;
    trace_sync();
    ++wait->calls;
    add_wait_us(&wait->pend_us, g_wait.pend, now);
    if (result != 0) { ++wait->errors; }
    if (!g_wait.has_blocked) {
        if (result == 0) { ++wait->fast; }
        return false;
    }
    ++wait->queued;
    if (g_wait.parked) { ++wait->parked; }
    if (!g_wait.has_ready || g_wait.ready - g_wait.blocked > now - g_wait.pend) { return false; }
    ++wait->readied;
    add_wait_us(&wait->blocked_us, g_wait.blocked, g_wait.ready);
    if (g_wait.has_dispatched && g_wait.dispatched - g_wait.ready <= now - g_wait.pend) {
        ++wait->dispatched;
        add_wait_us(&wait->ready_to_dispatch_us, g_wait.ready, g_wait.dispatched);
    }
    return true;
}

void phon_graph_trace_eq_resume(uint32_t start, int result)
{
    if (start == TRACE_INACTIVE || !active()) { return; }
    const uint32_t now = phon_audio_profile_ticks();
    g_eq_channel = NULL;
    phon_graph_eq_wait_t *eq = &g_bucket.eq_wait;
    const bool readied = wait_finish(&eq->wait, now, result);
    if (g_eq.has_go && g_eq.has_irq && g_eq.irq - g_eq.go <= now - start) {
        add_wait_us(&eq->go_irq_us, g_eq.go, g_eq.irq);
    }
    if (readied && g_eq.has_irq && g_wait.ready - g_eq.irq <= now - start) {
        add_wait_us(&eq->irq_to_ready_us, g_eq.irq, g_wait.ready);
    }
}

uint32_t phon_graph_trace_src_irq_begin(void)
{
    if (!g_src_scope || !active() ||
        task_get_current_handle((unsigned)current_cpu_id()) != g_worker) {
        return TRACE_INACTIVE;
    }
    g_src_had_pend = false;
    return phon_audio_profile_ticks();
}

void phon_graph_trace_src_irq_pend(uint32_t start, const void *event)
{
    if (start != TRACE_INACTIVE && active()) {
        g_src_had_pend = true;
        wait_begin(event);
    }
}

void phon_graph_trace_src_irq_resume(uint32_t start, int result)
{
    if (start != TRACE_INACTIVE && active()) {
        (void)wait_finish(&g_bucket.src_wait.wait, phon_audio_profile_ticks(), result);
    }
}

void phon_graph_trace_src_irq_end(uint32_t start)
{
    if (start != TRACE_INACTIVE && active()) {
        ++g_bucket.src_wait.entries;
        if (!g_src_had_pend) { ++g_bucket.src_wait.without_pend; }
        add_wait_us(&g_bucket.src_wait.function_us, start, phon_audio_profile_ticks());
    }
}

void phon_graph_trace_pull(unsigned bytes, unsigned rtp)
{
    if (!active()) { return; }
    ++g_pulled_packets;
    g_pulled_bytes += bytes;
    g_rtp = rtp;
}

__attribute__((section(".volatile_ram_code")))
void phon_graph_trace_rx(uint32_t queued)
{
    if (g_stream != NULL) { g_rx_bytes = queued; }
}

void phon_graph_trace_write(unsigned accepted, int requested, int written)
{
    if (!active()) { return; }
    g_dac_accepted += accepted;
    if (written == 0) { ++g_bucket.zero_writes; }
    if (written > 0 && written < requested) { ++g_bucket.partial_writes; }
}

/* Same RAM path as the SDK scheduler. Durations include ISR time while the
 * worker is the task selected on the core. They are not retired CPU cycles. */
__attribute__((section(".volatile_ram_code"), noinline))
void phon_graph_trace_switch(TaskHandle_t old_task, TaskHandle_t new_task)
{
    const TaskHandle_t worker = g_worker;
    if (worker != NULL && !g_sealed && old_task != new_task &&
        (worker == old_task || worker == new_task)) {
        const unsigned cpu = (unsigned)current_cpu_id();
        const uint32_t now = phon_audio_profile_ticks();
        ++g_dispatch[cpu].epoch;
        if (old_task == worker) {
            if (g_dispatch[cpu].running) { g_dispatch[cpu].total += now - g_dispatch[cpu].since; }
            const uint8_t *old = (const uint8_t *)old_task;
            const uint8_t state = old[TCB_STATE_OFFSET];
            const unsigned delay = old[TCB_DELAY_OFFSET] | old[TCB_DELAY_OFFSET + 1u];
            g_ready_out = state == 0u && delay == 0u;
            if (g_ready_out) {
                g_ready_out_tick = now;
                g_ready_out_core = cpu;
                ++g_dispatch[cpu].switches.ready_out;
                g_dispatch[cpu].switches.peer = (uint32_t)(uintptr_t)new_task;
                g_dispatch[cpu].switches.priority = ((const uint8_t *)new_task)[TCB_PRIORITY_OFFSET];
            } else {
                ++g_dispatch[cpu].switches.blocked_out;
                g_dispatch[cpu].switches.last_blocked_state = state;
                if (g_wait_event != NULL && g_wait.has_blocked && !g_wait.has_ready) {
                    g_wait.parked = true;
                }
            }
        } else {
            if (g_ready_out) {
                const unsigned origin = g_ready_out_core;
                if (origin != cpu) { ++g_dispatch[origin].epoch; }
                g_dispatch[origin].switches.ready_us += now - g_ready_out_tick;
                if (origin != cpu) {
                    trace_sync();
                    ++g_dispatch[origin].epoch;
                }
                g_ready_out = false;
            }
            if (g_wait_event != NULL && g_wait.has_ready && !g_wait.has_dispatched) {
                g_wait.dispatched = now;
                trace_sync();
                g_wait.has_dispatched = true;
            }
        }
        g_dispatch[cpu].since = now;
        g_dispatch[cpu].running = new_task == worker;
        trace_sync();
        ++g_dispatch[cpu].epoch;
    }
}

const char *phon_hal_graph_task_name(uint32_t peer)
{
    if (peer == 0u) { return "-"; }
    for (unsigned i = 0u; i < sizeof(g_task_handles) / sizeof(g_task_handles[0]); ++i) {
        if (peer == g_task_handles[i]) { return g_task_names[i]; }
    }
    return "?";
}

bool phon_hal_graph_trace_status(phon_graph_trace_status_t *out)
{
    const uint32_t epoch = g_epoch;
    const uint32_t written = g_written;
    *out = (phon_graph_trace_status_t){ .run = g_run, .first_zero_ticks = g_zero_ticks,
        .count = written < TRACE_POINTS ? written : TRACE_POINTS,
        .triggered = g_triggered, .sealed = g_sealed };
    trace_sync();
    return (epoch & 1u) == 0u && epoch == g_epoch && out->run != 0u;
}

bool phon_hal_graph_trace_read(unsigned index, phon_graph_trace_point_t *out)
{
    const uint32_t epoch = g_epoch;
    const uint32_t written = g_written;
    const unsigned count = written < TRACE_POINTS ? written : TRACE_POINTS;
    if ((epoch & 1u) != 0u || !g_sealed || index >= count) { return false; }
    *out = g_ring[(written - count + index) % TRACE_POINTS];
    trace_sync();
    return epoch == g_epoch;
}

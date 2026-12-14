#include "peq_internal.h"
#include "a2dp_balance.h"
#include "audio_diagnostics.h"
#include "audio_profile.h"
#include "graph_trace.h"
#include "cpu.h"

enum peq_slot_state { PEQ_EMPTY, PEQ_QUEUED, PEQ_RUNNING, PEQ_READY };

/* Own one SDK frame at a time. All slot transitions use the SDK's stream lock
 * convention. Only the graph publishes, preserving single-writer downstream
 * nodes and the timestamp and offset on the frame. */
static struct {
    OS_SEM work;
    OS_SEM idle;
    struct jlstream *stream;
    struct stream_thread *thread;
    struct stream_iport *port;
    struct stream_frame *frame;
#ifdef PHON_AUDIO_TRACE
    struct phon_peq_job_timing timing;
#endif
    int delay;
    enum peq_slot_state state;
    bool created;
    bool stopping;
    bool wake_closed;
    phon_eq_worker_diag_t diag;
} g_worker;

extern int jlstream_get_frame_time(const struct stream_fmt *fmt, const struct stream_frame *frame);

#ifdef PHON_AUDIO_TRACE
static void observe_dac(void)
{
    if (!phon_audio_profile_ready() || !audio_dac_is_working(&dac_hdl)) { return; }
    const int frames = audio_dac_buffered_frames(&dac_hdl);
    phon_br50_balance_point(frames);
    phon_graph_trace_dac(frames);
}
#endif

static void peq_task(void *argument)
{
    (void)argument;
    for (;;) {
        if (os_sem_pend(&g_worker.work, 0) != 0) { continue; }
        local_irq_disable();
        if (g_worker.state != PEQ_QUEUED || g_worker.stopping) {
            local_irq_enable();
            continue;
        }
        struct stream_frame *frame = g_worker.frame;
        g_worker.state = PEQ_RUNNING;
        g_worker.diag.cores |= 1u << current_cpu_id();
        local_irq_enable();

        struct phon_peq_job_timing timing = { .jobs = 0u };
        phon_peq_process_frame(frame, false, &timing);

        local_irq_disable();
#ifdef PHON_AUDIO_TRACE
        g_worker.timing = timing;
#endif
        g_worker.state = PEQ_READY;
        if (g_worker.stopping) {
            os_sem_post(&g_worker.idle);
        } else if (!g_worker.wake_closed && g_worker.thread->start) {
            jlstream_wakeup_thread(NULL, NULL, g_worker.thread);
        }
        local_irq_enable();
    }
}

int phon_hal_eq_worker_set(bool enabled)
{
    if (g_worker.stream != NULL) { return PHON_ERR_BUSY; }
    if (enabled && !g_worker.created) {
        if (os_sem_create(&g_worker.work, 0) != 0) { return PHON_ERR_IO; }
        if (os_sem_create(&g_worker.idle, 0) != 0) {
            os_sem_del(&g_worker.work, 0);
            return PHON_ERR_IO;
        }
        if (task_create(peq_task, NULL, "phon_peq") != 0) {
            os_sem_del(&g_worker.idle, 0);
            os_sem_del(&g_worker.work, 0);
            return PHON_ERR_IO;
        }
        g_worker.created = true;
    }
    g_worker.diag.enabled = enabled;
    return PHON_OK;
}

void phon_hal_eq_worker_diag(phon_eq_worker_diag_t *out)
{
    local_irq_disable();
    *out = g_worker.diag;
    out->attached = g_worker.port != NULL;
    out->occupied = g_worker.state != PEQ_EMPTY;
    local_irq_enable();
}

void phon_peq_worker_bind(struct jlstream *stream)
{
    local_irq_disable();
    g_worker.stream = stream;
    g_worker.wake_closed = true;
    local_irq_enable();
}

void phon_peq_worker_graph_state(const struct jlstream *stream, int started)
{
    local_irq_disable();
    if (g_worker.stream == stream) { g_worker.wake_closed = started == 0; }
    local_irq_enable();
}

void phon_peq_worker_stop(struct stream_iport *port)
{
    local_irq_disable();
    if (g_worker.port != port || port == NULL) {
        local_irq_enable();
        return;
    }
    g_worker.stopping = true;
    const bool running = g_worker.state == PEQ_RUNNING;
    local_irq_enable();
    if (running) { os_sem_pend(&g_worker.idle, 0); }

    local_irq_disable();
    struct stream_frame *frame = g_worker.frame;
    g_worker.frame = NULL;
    g_worker.state = PEQ_EMPTY;
    g_worker.delay = 0;
    g_worker.port = NULL;
    g_worker.thread = NULL;
    g_worker.stopping = false;
    g_worker.diag.discarded += frame != NULL;
    local_irq_enable();
    if (frame != NULL) { jlstream_free_frame(frame); }
}

void phon_peq_worker_unbind(struct jlstream *stream)
{
    local_irq_disable();
    if (g_worker.stream != stream) {
        local_irq_enable();
        return;
    }
    g_worker.wake_closed = true;
    struct stream_iport *port = g_worker.port;
    local_irq_enable();
    phon_peq_worker_stop(port);
    local_irq_disable();
    g_worker.stream = NULL;
    local_irq_enable();
}

bool phon_peq_worker_offer(struct stream_iport *iport, struct stream_note *note)
{
    local_irq_disable();
    if (g_worker.port == iport && note->stream != g_worker.stream) {
        local_irq_enable();
        return true;
    }
    if (!g_worker.diag.enabled || note->thread == NULL || iport->prev == NULL ||
        iport->prev->fmt.sample_rate == 0u ||
        note->stream != g_worker.stream || g_worker.stream == NULL ||
        (g_worker.port != NULL && g_worker.port != iport)) {
        local_irq_enable();
        return false;
    }
    if (!g_worker.stopping && !g_worker.wake_closed && g_worker.state == PEQ_EMPTY) {
        struct stream_frame *frame = jlstream_pull_frame(iport, note);
        if (frame != NULL) {
#ifdef PHON_AUDIO_TRACE
            phon_br50_balance_pcm(PHON_BALANCE_PEQ_IN, frame, &iport->prev->fmt);
#endif
            g_worker.port = iport;
            g_worker.thread = note->thread;
            g_worker.frame = frame;
            g_worker.delay = jlstream_get_frame_time(&iport->prev->fmt, frame);
            g_worker.state = PEQ_QUEUED;
            ++g_worker.diag.submitted;
            os_sem_post(&g_worker.work);
        }
    }
    local_irq_enable();
#ifdef PHON_AUDIO_TRACE
    observe_dac();
#endif
    return true;
}

/* The graph adapter holds the SDK node lock while publishing. */
void phon_peq_worker_publish(struct stream_iport *port, struct stream_note *note)
{
#ifdef PHON_AUDIO_TRACE
    bool published = false;
    struct phon_peq_job_timing timing;
#endif
    local_irq_disable();
    if (g_worker.port == port && note->stream == g_worker.stream &&
        !g_worker.stopping && !g_worker.wake_closed && g_worker.state == PEQ_READY) {
        struct stream_frame *frame = g_worker.frame;
        struct stream_oport *out = port->node->oport;
#ifdef PHON_AUDIO_TRACE
        phon_br50_balance_pcm(PHON_BALANCE_PEQ_OUT, frame, &out->fmt);
#endif
        g_worker.frame = NULL;
        g_worker.state = PEQ_EMPTY;
        g_worker.delay = 0;
        ++g_worker.diag.published;
        jlstream_push_frame(out, frame);
#ifdef PHON_AUDIO_TRACE
        timing = g_worker.timing;
        published = true;
#endif
    }
    local_irq_enable();
#ifdef PHON_AUDIO_TRACE
    if (published) {
        phon_graph_trace_eq(timing.jobs, timing.dma_us, timing.completion_us);
        observe_dac();
    }
#endif
}

/* A ready output still needs a normal adapter call on an empty input. */
int phon_peq_worker_has_ready(const struct stream_iport *port, const struct stream_note *note)
{
    if (port->node->uuid != PHON_PEQ_NODE_UUID) { return 0; }
    local_irq_disable();
    const int ready = g_worker.port == port && note->stream == g_worker.stream &&
                      !g_worker.stopping && !g_worker.wake_closed && g_worker.state == PEQ_READY;
    local_irq_enable();
    return ready;
}

/* jlstream_get_iport_delay() calls this with the stream lock held. */
int phon_peq_worker_delay(const struct stream_iport *port)
{
    return g_worker.port == port ? g_worker.delay : 0;
}

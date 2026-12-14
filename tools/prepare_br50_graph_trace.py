#!/usr/bin/env python3
"""Install the PEQ worker hooks and optional SDK audio profiling probes."""

from pathlib import Path
import re
import subprocess
import sys


def declare(ir, *signatures):
    marker = "\nattributes #0 = "
    if ir.count(marker) != 1:
        raise ValueError("Unexpected SDK attribute table")
    return ir.replace(marker, "\n".join(["", *("declare " + s for s in signatures), ""]) + marker)


def patch_function(ir, name, edit):
    pattern = re.compile(r"(?m)^define [^\n]*@" + name + r"\([^\n]*\{\n")
    matches = list(pattern.finditer(ir))
    if len(matches) != 1:
        raise ValueError(f"Unexpected SDK function: {name}")
    start = matches[0].end()
    end = ir.index("\n}", start)
    return ir[:start] + edit(ir[start:end]) + ir[end:]


def around(body, call, before, after):
    pattern = re.compile(r"(?m)^  " + call + r"[^\n]*$")
    hits = list(pattern.finditer(body))
    if len(hits) != 1:
        raise ValueError(f"Expected one SDK call: {call}")
    match = hits[0]
    original = match[0].replace("tail call ", "call ", 1)
    # The SDK was compiled with debug info. Attach the same call-site location
    # to keep LLVM's LTO verifier happy when the probes are inlined.
    location = re.search(r"!dbg !\d+", original)[0]
    lines = [entry + ", " + location for entry in before]
    lines.append(original)
    lines.extend(entry + ", " + location for entry in after)
    return body[:match.start()] + "\n".join(lines) + body[match.end():]


def patch_worker(ir, trace=True):
    def edit(body):
        body = around(body, r"%call13 = call i32 @os_sem_pend\(",
                      ["  %phon_thread = bitcast i8* %p to %struct.stream_thread*",
                       "  call void @phon_graph_trace_pend(%struct.jlstream* %1, %struct.stream_thread* %phon_thread)"],
                      ["  call void @phon_graph_trace_resume(%struct.jlstream* %1,"
                       " %struct.stream_thread* %phon_thread, i32 %call13)"])
        return around(body, r"call void @jlstream_run\(",
                      ["  %phon_run_tick = call i32 @phon_graph_trace_run_begin(%struct.stream_note* %note)"],
                      ["  call void @phon_graph_trace_run_end(i32 %phon_run_tick)"])

    if trace:
        ir = patch_function(ir, "stream_multi_thread_handler", edit)
    for name, started in (("jlstream_start_thread", 1), ("jlstream_stop_thread", 0)):
        ir = patch_function(ir, name, lambda body:
                            around(body, r"%thread1? = getelementptr inbounds %struct.jlstream,",
                                   [f"  call void @phon_peq_worker_graph_state(%struct.jlstream* %stream, i32 {started})"],
                                   []))
    hooks = ("void @phon_peq_worker_graph_state(%struct.jlstream*, i32)",)
    if trace:
        hooks += (
                   "void @phon_graph_trace_pend(%struct.jlstream*, %struct.stream_thread*)",
                   "void @phon_graph_trace_resume(%struct.jlstream*, %struct.stream_thread*, i32)",
                   "i32 @phon_graph_trace_run_begin(%struct.stream_note*)",
                   "void @phon_graph_trace_run_end(i32)")
    return declare(ir, *hooks)


def patch_graph(ir, trace=True):
    def node(body, call, node_arg):
        return around(body, call,
                      [f"  %phon_node_tick = call i32 @phon_graph_trace_node_begin(%struct.stream_note* %note,"
                       f" %struct.stream_node* {node_arg})"],
                      [f"  call void @phon_graph_trace_node_end(i32 %phon_node_tick, %struct.stream_node* {node_arg},"
                       " %struct.stream_note* %note)"])

    def wake(body):
        for result, stream, thread in (("call", "%1", "%thread"),
                                       ("call47", "%4", "%thread.addr.278")):
            body = around(body, rf"%{result} = tail call i32 @os_sem_post\(",
                          [f"  %phon_{result} = call i32 @phon_graph_trace_notify_begin("
                           f"%struct.jlstream* {stream}, %struct.stream_thread* {thread})"],
                          [f"  call void @phon_graph_trace_notify_end(i32 %phon_{result}, i32 %{result})"])
        return body

    def handle_frame(body):
        branch = r"(?m)^  br i1 %cmp\.i, label %if\.then28, label %if\.end60, (!dbg !\d+)"
        matches = list(re.finditer(branch, body))
        if len(matches) != 1:
            raise ValueError("Unexpected SDK input-empty check")
        match = matches[0]
        body = body[:match.start()] + (
            f"  %phon_ready = call i32 @phon_peq_worker_has_ready(%struct.stream_iport* %iport,"
            f" %struct.stream_note* %note), {match[1]}\n"
            f"  %phon_pending = icmp eq i32 %phon_ready, 0, {match[1]}\n"
            f"  %phon_empty = and i1 %cmp.i, %phon_pending, {match[1]}\n"
            + match[0].replace("%cmp.i", "%phon_empty")) + body[match.end():]
        return node(body, r"tail call void %31\(", "%0") if trace else body

    def add_held_delay(body):
        unlock = r"(?m)^(  tail call void bitcast .*@local_irq_enable[^\n]*), (!dbg !\d+)\n"
        tail = r"  ret i32 %delay\.1, (!dbg !\d+)$"
        matches = list(re.finditer(unlock + tail, body))
        if len(matches) != 1:
            raise ValueError("Unexpected SDK input-delay return path")
        match = matches[0]
        return body[:match.start()] + (
            f"  %phon_held = call i32 @phon_peq_worker_delay(%struct.stream_iport* %iport), {match[2]}\n"
            f"  %phon_delay = add i32 %delay.1, %phon_held, {match[2]}\n"
            f"{match[1]}, {match[2]}\n  ret i32 %phon_delay, {match[3]}") + body[match.end():]

    ir = patch_function(ir, "jlstream_handle_frame", handle_frame)
    ir = patch_function(ir, "jlstream_get_iport_delay", add_held_delay)
    hooks = ("i32 @phon_peq_worker_has_ready(%struct.stream_iport*, %struct.stream_note*)",
             "i32 @phon_peq_worker_delay(%struct.stream_iport*)")
    if trace:
        ir = patch_function(ir, "jlstream_run",
                            lambda body: node(body, r"tail call void @source_node_push_data\(", "%node2"))
        ir = patch_function(ir, "jlstream_wakeup_thread", wake)
        hooks += (
                   "i32 @phon_graph_trace_node_begin(%struct.stream_note*, %struct.stream_node*)",
                   "void @phon_graph_trace_node_end(i32, %struct.stream_node*, %struct.stream_note*)",
                   "i32 @phon_graph_trace_notify_begin(%struct.jlstream*, %struct.stream_thread*)",
                   "void @phon_graph_trace_notify_end(i32, i32)")
    return declare(ir, *hooks)


def patch_src(ir):
    def edit(body):
        for index in (20, 92):
            body = around(body, rf"%call{index} = call i32 @audio_syncts_frame_resample\(",
                          [f"  %phon_src{index} = call i32 @phon_graph_trace_src_begin(%struct.stream_note* %note)"],
                          [f"  call void @phon_graph_trace_src_end(i32 %phon_src{index})"])
        return body

    ir = patch_function(ir, "audio_syncts_handle_frame", edit)
    return declare(ir, "i32 @phon_graph_trace_src_begin(%struct.stream_note*)",
                   "void @phon_graph_trace_src_end(i32)")


def patch_scheduler(ir):
    for name, offset in (("OSTCBDly", 48), ("OSTCBPrio", 384), ("OSTCBStat", 392)):
        if not re.search(r'name: "' + name + r'"[^\n]*offset: ' + str(offset) + r'\)', ir):
            raise ValueError(f"Unexpected RTOS field layout: {name}")

    def edit(body):
        pattern = r"(?:tail )?call void @task_info_update_runtime\((i8\* [^\n]*?)\) #"
        calls = re.findall(pattern, body)
        if len(calls) != 1 or calls[0].count("i8* ") != 2:
            raise ValueError("Unexpected SDK runtime accounting call")
        return around(body, pattern,
                      [f"  call void @phon_graph_trace_switch({calls[0]})"], [])

    return declare(patch_function(ir, "OS_StackSwitch", edit),
                   "void @phon_graph_trace_switch(i8*, i8*)")


def patch_event(ir):
    def edit(body, call, task, ready):
        return around(body, rf"tail call void @{call}\(", [],
                      [f"  %phon_event_task = bitcast %struct.os_tcb* {task} to i8*",
                       "  %phon_event = bitcast %struct.os_event* %pevent to i8*",
                       f"  call void @phon_graph_trace_wait_event(i8* %phon_event_task, i8* %phon_event, i32 {ready})"])

    ir = patch_function(ir, "OS_EventTaskWait",
                        lambda body: edit(body, "OS_InsertIdleList", "%OSTCB", 0))
    ir = patch_function(ir, "OS_EventTaskRdy",
                        lambda body: edit(body, "OS_InsertRdyListTail", "%ptcb", 1))
    return declare(ir, "void @phon_graph_trace_wait_event(i8*, i8*, i32)")


def patch_src_irq_wait(ir):
    def edit(body):
        if (body.count("ret void") != 1 or
                "%sem = getelementptr inbounds %struct.audio_src_base_context, "
                "%struct.audio_src_base_context* %ctx, i32 0, i32 17" not in body):
            raise ValueError("Unexpected SRC wait event or return layout")
        body = around(body, r"%call = tail call i32 @os_sem_pend\(%struct.OS_SEM\* %sem, i32 5\)",
                      ["  %phon_src_event = bitcast %struct.OS_SEM* %sem to i8*",
                       "  call void @phon_graph_trace_src_irq_pend(i32 %phon_src_irq, i8* %phon_src_event)"],
                      ["  call void @phon_graph_trace_src_irq_resume(i32 %phon_src_irq, i32 %call)"])
        loc = re.search(r"%ops = .*?(!dbg !\d+)", body)[1]
        return body.replace("entry:\n",
                            f"entry:\n  %phon_src_irq = call i32 @phon_graph_trace_src_irq_begin(), {loc}\n", 1
                            ).replace("  ret void", f"  call void @phon_graph_trace_src_irq_end(i32 %phon_src_irq), {loc}\n"
                                                    "  ret void", 1)

    return declare(patch_function(ir, "audio_src_base_pend_irq", edit),
                   "i32 @phon_graph_trace_src_irq_begin()",
                   "void @phon_graph_trace_src_irq_pend(i32, i8*)",
                   "void @phon_graph_trace_src_irq_resume(i32, i32)",
                   "void @phon_graph_trace_src_irq_end(i32)")


def patch_eq_wait(ir):
    def edit(body):
        if not re.search(r'%sem.i = getelementptr inbounds %struct.hw_eq_ch, '
                         r'%struct.hw_eq_ch\* %13, i32 0, i32 26,', body):
            raise ValueError("Unexpected SDK EQ completion semaphore")
        body = around(body, r"%call.i69 = tail call i32 @os_mutex_pend\(",
                      ["  %phon_eq_channel = bitcast %struct.hw_eq_ch* %13 to i8*",
                       "  %phon_eq_begin = call i32 @phon_graph_trace_eq_begin(i8* %phon_eq_channel)"],
                      ["  call void @phon_graph_trace_eq_mutex(i32 %phon_eq_begin)"])
        return around(body, r"%call11.i = tail call i32 @os_sem_pend\(",
                      ["  %phon_eq_sem = bitcast %struct.OS_SEM* %sem.i to i8*",
                       "  call void @phon_graph_trace_eq_pend(i32 %phon_eq_begin, i8* %phon_eq_sem)"],
                      ["  call void @phon_graph_trace_eq_resume(i32 %phon_eq_begin, i32 %call11.i)"])

    return declare(patch_function(ir, "audio_eq_run", edit),
                   "i32 @phon_graph_trace_eq_begin(i8*)",
                   "void @phon_graph_trace_eq_mutex(i32)",
                   "void @phon_graph_trace_eq_pend(i32, i8*)",
                   "void @phon_graph_trace_eq_resume(i32, i32)")


def patch_source(source):
    start = source.index("static enum stream_node_state a2dp_get_frame(")
    end = source.index("\n}\n", start)
    part = source[start:end]
    reasons = re.compile(r"(?m)^( +)return NODE_STA_RUN( \| NODE_STA_SOURCE_NO_DATA)?;$")
    sites = list(reasons.finditer(part))
    if [bool(site[2]) for site in sites] != [True, True, True, True, False, False]:
        raise ValueError("Unexpected SDK A2DP source return paths")
    labels = iter(range(6))
    part = reasons.sub(lambda m: f"{m[1]}phon_graph_trace_source_result(hdl->node, {next(labels)});\n"
                       + m[0], part)
    return (source[:start] +
            "extern void phon_graph_trace_source_result(const struct stream_node *node, unsigned result);\n\n"
            + part + source[end:])


def main():
    if sys.argv[1] == "source":
        _, source, output = sys.argv[1:]
        Path(output).write_text(patch_source(Path(source).read_text()))
        return
    _, ar, clang, archive, member, output, mode = sys.argv
    if mode not in ("lean", "trace"):
        raise ValueError(f"Unknown SDK patch mode: {mode}")
    trace = mode == "trace"
    variants = {"jlstream": lambda ir: patch_graph(ir, trace),
                "jlstream_multi_thread": lambda ir: patch_worker(ir, trace)}
    if trace:
        variants.update(os_cpu_c=patch_scheduler, os_core=patch_event,
                        audio_eq=patch_eq_wait, audio_src_base=patch_src_irq_wait)
    if member not in variants:
        raise ValueError(f"Unknown trace SDK object: {member}")
    compiler = [clang, "--target=pi32v2", "-x", "ir"]
    original = subprocess.check_output([ar, "p", archive, member + ".c.o"])
    ir = subprocess.check_output(compiler + ["-S", "-emit-llvm", "-", "-o", "-"],
                                 input=original).decode()
    if 'target triple = "pi32v2"' not in ir or f"/{member}.c" not in ir:
        raise ValueError(f"Unexpected SDK member: {member}")
    subprocess.run(compiler + ["-c", "-emit-llvm", "-", "-o", output],
                   input=variants[member](ir).encode(), check=True)


if __name__ == "__main__":
    main()

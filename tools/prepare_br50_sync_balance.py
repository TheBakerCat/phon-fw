#!/usr/bin/env python3
"""Observe the bytes consumed and produced by the SDK BT sync node."""

from pathlib import Path
import re
import subprocess
import sys
from prepare_br50_graph_trace import patch_src


def patch_ir(ir: str) -> str:
    if ('target triple = "pi32v2"' not in ir or
            'lib/media/framework/nodes/audio_sync_node.c' not in ir or
            '%struct.resample_frame = type { i8, i32, i32, i32, i8* }' not in ir):
        raise ValueError("Unexpected SDK sync object")
    if '@phon_sync_balance_seen' in ir:
        raise ValueError("SDK sync object is already instrumented")

    start = ir.index('\ndefine internal void @audio_syncts_handle_frame(')
    end = ir.index('\n}', start)
    node = ir[start:end]

    # The bypass route forwards this input frame directly to the next node.
    bypass = re.compile(
        r'(?m)^(  %call20 = call i32 @audio_syncts_frame_resample\('
        r'i8\* %17, %struct\.resample_frame\* nonnull %in_frame, '
        r'%struct\.resample_frame\* null\) #\d+, (!dbg !\d+))$'
    )

    def observe_bypass(match: re.Match[str]) -> str:
        loc = match[2]
        return (f'{match[1]}\n'
                f'  %phon_bypass_bytes = sub i32 %conv13, %conv11, {loc}\n'
                f'  call void @phon_sync_balance_seen(%struct.stream_iport* %iport, '
                f'i32 %phon_bypass_bytes, i32 %phon_bypass_bytes, i32 1), {loc}')

    node, bypass_count = bypass.subn(observe_bypass, node)

    # The SDK copies the updated input offset back into its retained input frame.
    # Read that updated offset and the output byte count after resampling, before
    # any frame is freed or forwarded. A partial input is then counted only once.
    resample_call = (
        r'(?m)^  %call92 = call i32 @audio_syncts_frame_resample\('
        r'i8\* %37, %struct\.resample_frame\* nonnull %in_frame, '
        r'%struct\.resample_frame\* nonnull %out_frame\) #\d+, !dbg !\d+$'
    )
    if len(re.findall(resample_call, node)) != 1:
        raise ValueError("Unexpected SDK resample call")
    produced = re.compile(
        r'(?m)^(  %39 = load i32, i32\* %len84, align 4, (!dbg !\d+), !tbaa !\d+)$'
    )

    def observe_resample(match: re.Match[str]) -> str:
        loc = match[2]
        return (f'{match[1]}\n'
                f'  %phon_consumed_bytes = sub i32 %38, %conv11, {loc}\n'
                f'  call void @phon_sync_balance_seen(%struct.stream_iport* %iport, '
                f'i32 %phon_consumed_bytes, i32 %39, i32 0), {loc}')

    node, produced_count = produced.subn(observe_resample, node)
    if (bypass_count != 1 or produced_count != 1 or
            node.count('@audio_syncts_frame_resample(') != 2 or
            node.index('@audio_syncts_frame_resample(i8* %37') >
            node.index('@phon_sync_balance_seen(%struct.stream_iport* %iport, i32 %phon_consumed_bytes')):
        raise ValueError("Unexpected SDK sync control flow")
    ir = ir[:start] + node + ir[end:]
    marker = '\nattributes #0 = '
    if ir.count(marker) != 1:
        raise ValueError("Unexpected SDK sync attribute table")
    return ir.replace(marker, '\ndeclare void @phon_sync_balance_seen('
                              '%struct.stream_iport*, i32, i32, i32)\n' + marker)


def main() -> None:
    ar, clang, archive, output = sys.argv[1:]
    obj = subprocess.check_output([ar, 'p', archive, 'audio_sync_node.c.o'])
    compiler = [clang, '--target=pi32v2', '-x', 'ir']
    ir = subprocess.check_output([*compiler, '-S', '-emit-llvm', '-o', '-', '-'], input=obj).decode()
    result = subprocess.check_output([*compiler, '-c', '-emit-llvm', '-o', '-', '-'],
                                     input=patch_src(patch_ir(ir)).encode())
    Path(output).write_bytes(result)


if __name__ == '__main__':
    main()

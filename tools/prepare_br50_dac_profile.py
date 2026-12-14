#!/usr/bin/env python3
"""Add read-only DAC startup observations to the BR50 SDK DAC node."""

from pathlib import Path
import re
import subprocess
import sys


def patch_ir(ir: str) -> str:
    required_types = (
        'target triple = "pi32v2"',
        'lib/media/framework/nodes/dac_node.c',
        '%struct.audio_dac_channel_attr = type { i8, i16, i16 }',
        '%struct.dac_node_hdl = type { [16 x i8], i8, i8, i8,',
    )
    if any(value not in ir for value in required_types):
        raise ValueError("Unexpected SDK DAC object or attribute layout")
    hooks = ('@phon_dac_profile_attr', '@phon_dac_profile_start',
             '@phon_dac_balance_write', '@phon_dac_balance_silence')
    if any(hook in ir for hook in hooks):
        raise ValueError("SDK DAC object is already instrumented")
    if not re.search(r'!DIDerivedType\([^\n]*name: "scene"[^\n]*size: 8, offset: 136\)', ir):
        raise ValueError("Unexpected SDK DAC scene offset")

    start = ir.index('\ndefine internal void @dac_handle_frame(')
    end = ir.index('\n}', start)
    frame = ir[start:end]
    set_attr = re.compile(
        r'(?m)^(  %call = call i32 @audio_dac_channel_set_attr\('
        r'%struct\.audio_dac_channel\* %4, '
        r'%struct\.audio_dac_channel_attr\* nonnull %attr\) #\d+, (!dbg !\d+))$'
    )

    def observe_attr(match: re.Match[str]) -> str:
        loc = match[2]
        return (
            f'  %phon_scene_ptr = getelementptr inbounds %struct.dac_node_hdl, '
            f'%struct.dac_node_hdl* %1, i32 0, i32 2, {loc}\n'
            f'  %phon_scene = load i8, i8* %phon_scene_ptr, align 1, {loc}\n'
            f'  %phon_delay_ptr = getelementptr inbounds %struct.audio_dac_channel_attr, '
            f'%struct.audio_dac_channel_attr* %attr, i32 0, i32 1, {loc}\n'
            f'  %phon_delay = load i16, i16* %phon_delay_ptr, align 2, {loc}\n'
            f'  %phon_protect_ptr = getelementptr inbounds %struct.audio_dac_channel_attr, '
            f'%struct.audio_dac_channel_attr* %attr, i32 0, i32 2, {loc}\n'
            f'  %phon_protect = load i16, i16* %phon_protect_ptr, align 2, {loc}\n'
            f'  %phon_mode = load i8, i8* %3, align 2, {loc}\n'
            f'  call void @phon_dac_profile_attr(i8 zeroext %phon_scene, '
            f'i16 zeroext %phon_delay, i16 zeroext %phon_protect, '
            f'i8 zeroext %phon_mode), {loc}\n{match[1]}'
        )

    frame, count = set_attr.subn(observe_attr, frame)
    if count != 1:
        raise ValueError("Unexpected SDK DAC attribute call")

    entry_branch = '  br i1 %tobool, label %if.then, label %if.end,'
    init_guard = (
        r'(?m)^  %dac_parm_init = getelementptr inbounds %struct\.dac_node_hdl, '
        r'%struct\.dac_node_hdl\* %1, i32 0, i32 6,[^\n]*\n'
        r'  %2 = load i8, i8\* %dac_parm_init,[^\n]*\n'
        r'  %tobool = icmp eq i8 %2, 0,'
    )
    end_label = 'if.end:                                           ; preds = %if.then, %entry\n'
    channel_start = re.compile(
        r'(?m)^(  call void @audio_dac_channel_start\('
        r'%struct\.audio_dac_channel\* %5\) #\d+, (!dbg !\d+))$'
    )
    if frame.count(entry_branch) != 1 or frame.count(end_label) != 1 or not re.search(init_guard, frame):
        raise ValueError("Unexpected SDK DAC initialization branch")
    frame = frame.replace(end_label, end_label +
                          '  %phon_first_frame = phi i1 [ true, %if.then ], [ false, %entry ]\n', 1)

    def observe_start(match: re.Match[str]) -> str:
        loc = match[2]
        return (
            f'{match[1]}\n'
            f'  br i1 %phon_first_frame, label %phon_start, label %phon_after_start, {loc}\n'
            'phon_start:\n'
            f'  %phon_start_scene_ptr = getelementptr inbounds %struct.dac_node_hdl, '
            f'%struct.dac_node_hdl* %1, i32 0, i32 2, {loc}\n'
            f'  %phon_start_scene = load i8, i8* %phon_start_scene_ptr, align 1, {loc}\n'
            f'  call void @phon_dac_profile_start(i8 zeroext %phon_start_scene), {loc}\n'
            f'  br label %phon_after_start, {loc}\n'
            'phon_after_start:'
        )

    frame, count = channel_start.subn(observe_start, frame)
    if (count != 1 or frame.count('call fastcc void @dac_write_data(') != 1 or
            frame.index('@phon_dac_profile_start(') > frame.index('call fastcc void @dac_write_data(')):
        raise ValueError("Unexpected SDK DAC startup path")
    ir = ir[:start] + frame + ir[end:]

    start = ir.index('\ndefine internal fastcc void @dac_write_data(')
    end = ir.index('\n}', start)
    write = ir[start:end]
    direct_write = re.compile(
        r'(?m)^  %call158 = tail call i32 @audio_dac_channel_write\('
        r'%struct\.audio_dac_channel\* %12, i8\* %45, i32 %sub101\) '
        r'#\d+, (!dbg !\d+)$'
    )

    def observe_direct(match: re.Match[str]) -> str:
        loc = match[1]
        return (match[0].replace('tail call', 'call', 1) + '\n'
                f'  call void @phon_dac_balance_write(i8 zeroext %43, '
                f'i32 %sub101, i32 %call158), {loc}')

    write, count = direct_write.subn(observe_direct, write)
    if count != 1 or write.count('%43 = load i8, i8* %scene,') != 1:
        raise ValueError("Unexpected SDK DAC direct write path")
    ir = ir[:start] + write + ir[end:]

    start = ir.index('\ndefine internal i32 @dev_sync_output_handler(')
    end = ir.index('\n}', start)
    write = ir[start:end]
    sync_write = re.compile(
        r'(?m)^  %call = tail call i32 @audio_dac_channel_write\('
        r'%struct\.audio_dac_channel\* %0, i8\* %data, i32 %len\) '
        r'#\d+, (!dbg !\d+)$'
    )

    def observe_sync(match: re.Match[str]) -> str:
        loc = match[1]
        return (match[0].replace('tail call', 'call', 1) + '\n'
                f'  %phon_sync_hdl = bitcast i8* %_hdl to %struct.dac_node_hdl*, {loc}\n'
                f'  %phon_sync_scene_ptr = getelementptr inbounds %struct.dac_node_hdl, '
                f'%struct.dac_node_hdl* %phon_sync_hdl, i32 0, i32 2, {loc}\n'
                f'  %phon_sync_scene = load i8, i8* %phon_sync_scene_ptr, align 1, {loc}\n'
                f'  call void @phon_dac_balance_write(i8 zeroext %phon_sync_scene, '
                f'i32 %len, i32 %call), {loc}')

    write, count = sync_write.subn(observe_sync, write)
    if count != 1 or '%dac_ch = getelementptr inbounds i8, i8* %_hdl, i32 36,' not in write:
        raise ValueError("Unexpected SDK DAC synced write path")
    ir = ir[:start] + write + ir[end:]

    start = ir.index('\ndefine internal fastcc i32 @dac_adpater_detect_timestamp(')
    end = ir.index('\n}', start)
    timestamp = ir[start:end]
    for index, requested, result, channel in (
        (0, '%conv19', '%call', '%dac_ch'),
        (1, '%conv110', '%call112', '%dac_ch111'),
    ):
        pattern = re.compile(
            rf'(?m)^  {re.escape(result)} = (?:tail )?call i32 '
            rf'@audio_dac_channel_fill_slience_frames\('
            rf'%struct\.audio_dac_channel\* {re.escape(channel)}, '
            rf'i32 {re.escape(requested)}\) #\d+, (!dbg !\d+)$'
        )

        def observe_silence(match: re.Match[str]) -> str:
            loc = match[1]
            return (match[0].replace('tail call', 'call', 1) + '\n'
                    f'  %phon_silence_scene_ptr{index} = getelementptr inbounds '
                    f'%struct.dac_node_hdl, %struct.dac_node_hdl* %hdl, i32 0, i32 2, {loc}\n'
                    f'  %phon_silence_scene{index} = load i8, '
                    f'i8* %phon_silence_scene_ptr{index}, align 1, {loc}\n'
                    f'  call void @phon_dac_balance_silence(i8 zeroext %phon_silence_scene{index}, '
                    f'i32 {requested}, i32 {result}), {loc}')

        timestamp, count = pattern.subn(observe_silence, timestamp)
        if count != 1:
            raise ValueError("Unexpected SDK DAC timestamp silence path")
    ir = ir[:start] + timestamp + ir[end:]
    marker = '\nattributes #0 = '
    if ir.count(marker) != 1:
        raise ValueError("Unexpected SDK DAC attribute table")
    return ir.replace(marker, '\ndeclare void @phon_dac_profile_attr(i8 zeroext, i16 zeroext, '
                              'i16 zeroext, i8 zeroext)\n'
                              'declare void @phon_dac_profile_start(i8 zeroext)\n'
                              'declare void @phon_dac_balance_write(i8 zeroext, i32, i32)\n'
                              'declare void @phon_dac_balance_silence(i8 zeroext, i32, i32)\n' + marker)


def main() -> None:
    ar, clang, archive, output = sys.argv[1:]
    obj = subprocess.check_output([ar, 'p', archive, 'dac_node.c.o'])
    compiler = [clang, '--target=pi32v2', '-x', 'ir']
    ir = subprocess.check_output([*compiler, '-S', '-emit-llvm', '-o', '-', '-'], input=obj).decode()
    result = subprocess.check_output([*compiler, '-c', '-emit-llvm', '-o', '-', '-'],
                                     input=patch_ir(ir).encode())
    Path(output).write_bytes(result)


if __name__ == '__main__':
    main()

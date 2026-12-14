#!/usr/bin/env python3
"""Observe controller-side A2DP RTP arrival and RX capacity decisions."""

from pathlib import Path
import re
import subprocess
import sys


def patch_ir(ir: str) -> str:
    if ('target triple = "pi32v2"' not in ir or 'lmp_rxtx_v2.c' not in ir or
            'name: "sbc_channel"' not in ir or 'name: "a2dp_rx_notify"' not in ir):
        raise ValueError("Unexpected SDK controller object")
    if '@phon_a2dp_rx_packet_seen' in ir or '@phon_a2dp_rx_capacity_seen' in ir:
        raise ValueError("SDK controller object is already instrumented")

    start = ir.index('\ndefine i32 @lmp_conn_rx_handler(')
    end = ir.index('\n}', start)
    node = ir[start:end]
    arrival = re.compile(r'(?m)^(  %or528 = or i16 %shl527, %conv523, (!dbg !\d+))$')

    def observe_arrival(match: re.Match[str]) -> str:
        loc = match[2]
        return (f'{match[1]}\n'
                f'  %phon_rx_sequence = zext i16 %or528 to i32, {loc}\n'
                f'  call void @phon_a2dp_rx_packet_seen(i32 %phon_rx_sequence), {loc}')

    node, arrival_count = arrival.subn(observe_arrival, node)
    discards = (
        (r'(?m)^(  %call565 = tail call i32 @bredr_rx_bulk_free\('
         r'%struct\.bredr_rx_bulk\* nonnull %bulk\.0\) #\d+, (!dbg !\d+))$', 1),
        (r'(?m)^(  %call573 = tail call i32 @bredr_rx_bulk_free\('
         r'%struct\.bredr_rx_bulk\* %bulk\.0\) #\d+, (!dbg !\d+))$', 2),
    )
    for pattern, reason in discards:
        node, count = re.subn(pattern,
            lambda match: f'  call void @phon_a2dp_rx_discard_seen(i32 {reason}), {match[2]}\n{match[1]}',
            node)
        if count != 1:
            raise ValueError("Unexpected SDK A2DP clear/suspend branch")
    if (arrival_count != 1 or 'sbc_channel' not in node or
            'label %if.then520' not in node or
            '%cmp518 = icmp eq i32 %conv497, %or517' not in node):
        raise ValueError("Unexpected SDK RTP arrival branch")
    ir = ir[:start] + node + ir[end:]

    start = ir.index('\ndefine internal fastcc i32 @lmp_a2dp_flow_ctrl_enable(')
    end = ir.index('\n}', start)
    node = ir[start:end]
    compare = re.compile(
        r'(?m)^(  %cmp23 = icmp slt i32 %add, %max_len\.0, (!dbg !\d+))$'
    )

    def observe_capacity(match: re.Match[str]) -> str:
        loc = match[2]
        return (f'  %phon_rx_started = zext i8 %5 to i32, {loc}\n'
                f'  call void @phon_a2dp_rx_capacity_seen(i32 %call, i32 %or22, '
                f'i32 %max_len.0, i32 %phon_rx_started), {loc}\n{match[1]}')

    node, capacity_count = compare.subn(observe_capacity, node)
    abandon = re.compile(
        r'(?m)^(  %call41 = tail call i32 @lmp_private_abandon_sbc_data\('
        r'%struct\.lmp_connection\* nonnull %conn, %struct\.list_head\* %rx_acl_u, '
        r'i16 zeroext %conv40\) #\d+, (!dbg !\d+))$'
    )
    node, abandon_count = abandon.subn(
        lambda match: f'  call void @phon_a2dp_rx_discard_seen(i32 3), {match[2]}\n{match[1]}', node)
    if (capacity_count != 1 or '%call = tail call i32 @lmp_private_get_sbc_data_len' not in node or
            '%add = add nsw i32 %or22, %call' not in node or
            '%5 = load i8, i8* %a2dp_start' not in node or abandon_count != 1):
        raise ValueError("Unexpected SDK A2DP capacity branch")
    ir = ir[:start] + node + ir[end:]

    marker = '\nattributes #0 = '
    if ir.count(marker) != 1:
        raise ValueError("Unexpected SDK controller attribute table")
    declarations = ('\ndeclare void @phon_a2dp_rx_packet_seen(i32)\n'
                    'declare void @phon_a2dp_rx_capacity_seen(i32, i32, i32, i32)\n'
                    'declare void @phon_a2dp_rx_discard_seen(i32)\n')
    return ir.replace(marker, declarations + marker)


def main() -> None:
    ar, clang, archive, output = sys.argv[1:]
    obj = subprocess.check_output([ar, 'p', archive, 'lmp_rxtx_v2.c.o'])
    compiler = [clang, '--target=pi32v2', '-x', 'ir']
    ir = subprocess.check_output([*compiler, '-S', '-emit-llvm', '-o', '-', '-'], input=obj).decode()
    result = subprocess.check_output([*compiler, '-c', '-emit-llvm', '-o', '-', '-'],
                                     input=patch_ir(ir).encode())
    Path(output).write_bytes(result)


if __name__ == '__main__':
    main()

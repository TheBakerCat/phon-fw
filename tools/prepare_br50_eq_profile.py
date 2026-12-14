#!/usr/bin/env python3
"""Instrument the BR50 SDK EQ start and completion points for bounded profiling."""

from pathlib import Path
import re
import subprocess
import sys


def patch_ir(ir: str) -> str:
    if 'target triple = "pi32v2"' not in ir or 'lib/media/cpu/br50/hw_eq.c' not in ir:
        raise ValueError("Unexpected SDK EQ object")
    irq = r'(?m)^(  %active = getelementptr inbounds %struct\.hw_eq_ch, %struct\.hw_eq_ch\* %0, i32 0, i32 6, (!dbg !\d+).*)$'
    launch = r'(?m)^(  store volatile i32 %or85\.i, i32\* %CON084\.i, align 4, (!dbg !\d+).*)$'
    irq_start = ir.index('\ndefine void @audio_hw_eq_irq_handler(')
    irq_end = ir.index('\n}', irq_start)
    part, n_irq = re.subn(irq, '  %phon_profile_ch = bitcast %struct.hw_eq_ch* %0 to i8*\n'
                              '  call void @phon_eq_profile_irq(i8* %phon_profile_ch), \\2\n\\1',
                         ir[irq_start:irq_end])
    if n_irq != 1:
        raise ValueError("Unexpected SDK EQ interrupt layout")
    ir = ir[:irq_start] + part + ir[irq_end:]
    start = ir.index('\ndefine internal i32 @audio_hw_eq_process(')
    end = ir.index('\n}', start)
    part, n_start = re.subn(launch, '  call void @phon_eq_profile_start(i8* %priv), \\2\n\\1',
                           ir[start:end])
    if n_start != 1 or '%or85.i = or i32 %166, 3' not in part:
        raise ValueError("Unexpected SDK EQ hardware start layout")
    ir = ir[:start] + part + ir[end:]
    marker = '\nattributes #0 = '
    if ir.count(marker) != 1:
        raise ValueError("Unexpected SDK EQ attribute table")
    return ir.replace(marker, '\ndeclare void @phon_eq_profile_start(i8*)\n'
                              'declare void @phon_eq_profile_irq(i8*)\n' + marker)


def main() -> None:
    ar, clang, archive, output = sys.argv[1:]
    obj = subprocess.check_output([ar, 'p', archive, 'hw_eq.c.o'])
    compiler = [clang, '--target=pi32v2', '-x', 'ir']
    ir = subprocess.check_output([*compiler, '-S', '-emit-llvm', '-o', '-', '-'], input=obj).decode()
    result = subprocess.check_output([*compiler, '-c', '-emit-llvm', '-o', '-', '-'],
                                     input=patch_ir(ir).encode())
    Path(output).write_bytes(result)


if __name__ == '__main__':
    main()

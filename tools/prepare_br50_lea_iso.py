#!/usr/bin/env python3
"""Redirect btctrler.a hci_send_iso_data() -> phon_lea_hci_send_iso_data() in LLVM IR."""

from pathlib import Path
import subprocess
import sys


def patch_ir(ir: str) -> str:
    if 'target triple = "pi32v2"' not in ir or 'define i32 @hci_send_iso_data(' not in ir:
        raise ValueError("Unexpected SDK btctrler hci_controller object")
    if '@phon_lea_hci_send_iso_data(' in ir:
        raise ValueError("SDK hci_controller object is already patched")

    sig = '\ndefine i32 @hci_send_iso_data('
    start = ir.index(sig)
    end = ir.index('\n}', start)
    node = ir[start:end]

    old_call = 'tail call void @hci_iso_handler(i8* %packet, i32 %conv)'
    new_call = 'tail call void @phon_lea_hci_send_iso_data(i8* %packet, i32 %conv)'
    if node.count(old_call) != 1:
        raise ValueError("Unexpected hci_send_iso_data body in SDK hci_controller object")
    node = node.replace(old_call, new_call, 1)
    ir = ir[:start] + node + ir[end:]

    old_decl = '\ndeclare void @hci_iso_handler(i8*, i32)'
    if ir.count(old_decl) != 1:
        raise ValueError("Unexpected hci_iso_handler declaration in SDK hci_controller object")
    new_decl = '\ndeclare void @phon_lea_hci_send_iso_data(i8*, i32)' + old_decl
    return ir.replace(old_decl, new_decl, 1)


def main() -> None:
    ar, clang, archive, output = sys.argv[1:]
    obj = subprocess.check_output([ar, 'p', archive, 'hci_controller.c.o'])
    compiler = [clang, '--target=pi32v2', '-x', 'ir']
    ir = subprocess.check_output([*compiler, '-S', '-emit-llvm', '-o', '-', '-'], input=obj).decode()
    result = subprocess.check_output([*compiler, '-c', '-emit-llvm', '-o', '-', '-'],
                                     input=patch_ir(ir).encode())
    Path(output).write_bytes(result)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Prepare an SDK LDAC object for extended playback on the development headset."""

from pathlib import Path
import re
import subprocess
import sys


def main() -> None:
    ar, clang, archive, output, mode = sys.argv[1:]
    if mode not in ("lean", "trace"):
        raise ValueError(f"Unknown LDAC patch mode: {mode}")
    obj = subprocess.check_output([ar, "p", archive, "ldac_tst.o"])
    compiler = [clang, "--target=pi32v2", "-x", "ir"]
    ir = subprocess.check_output(
        [*compiler, "-S", "-emit-llvm", "-o", "-", "-"], input=obj
    ).decode()

    # DWARF records Limit_flag at bit offset 72224 in this BR50 SDK object.
    metadata = r'!DIDerivedType\([^\n]*name: "Limit_flag"[^\n]*size: 32, offset: 72224\)'
    if 'target triple = "pi32v2"' not in ir or not re.search(metadata, ir):
        raise ValueError("Unexpected SDK LDAC object or Limit_flag layout")
    start = ir.index("\ndefine i32 @ldac_decoder_open(")
    end = ir.index("\n}", start)
    init = ir[start:end]
    pattern = (
        r"(?m)^  (?P<member>%\d+) = getelementptr inbounds i8, i8\* %0, i32 9028, [^\n]+\n"
        r"  (?P<flag>%\d+) = bitcast i8\* (?P=member) to i32\*, [^\n]+\n"
        r"  store i32 1(?=, i32\* (?P=flag), align 4, )"
    )
    init, changes = re.subn(pattern, lambda match: match[0][:-1] + "0", init)
    if changes != 1:
        raise ValueError("Unexpected SDK LDAC demo flag initialization")
    patched = ir[:start] + init + ir[end:]
    if mode == "trace":
        patched = add_profile(patched)
    compiled = subprocess.check_output(
        [*compiler, "-c", "-emit-llvm", "-o", "-", "-"], input=patched.encode()
    )
    Path(output).write_bytes(compiled)


def add_profile(patched: str) -> str:
    # These offsets are read only by the profiler; reject a different vendor ABI.
    for field, offset in (("dec_blk_len", 71648), ("dec_inf", 8480),
                          ("oput_data_left", 71872)):
        width = 128 if field == "dec_inf" else 32
        metadata = rf'!DIDerivedType\([^\n]*name: "{field}"[^\n]*size: {width}, offset: {offset}\)'
        if not re.search(metadata, patched):
            raise ValueError(f"Unexpected SDK LDAC {field} layout")

    start = patched.index("\ndefine i32 @ldac_unpack_para(")
    end = patched.index("\n}", start) + 2
    unpack = patched[start:end]
    old = "@ldac_unpack_para(%struct._st_ldacbt_handle*)"
    new = "@phon_ldac_unpack_para_impl(%struct._st_ldacbt_handle*, i32* %phon_output_us)"
    if unpack.count(old) != 1:
        raise ValueError("Unexpected LDAC unpack signature")
    unpack = unpack.replace(old, new, 1)
    output_call = "  %286 = tail call i32 @ldac_output_data(%struct._st_ldacbt_handle* nonnull %0)"
    if unpack.count(output_call) != 1:
        raise ValueError("Unexpected LDAC output call")
    unpack = unpack.replace(output_call, "  %phon_output_ctx = bitcast %struct._st_ldacbt_handle* %0 to i8*\n"
        "  %286 = call i32 @phon_ldac_profile_output(i8* %phon_output_ctx, i32* %phon_output_us)", 1)
    bridge = r"""

define i32 @ldac_unpack_para(%struct._st_ldacbt_handle* %ctx) {
  %ret = call i32 @phon_ldac_unpack_para_impl(%struct._st_ldacbt_handle* %ctx, i32* null)
  ret i32 %ret
}

define i32 @phon_ldac_unpack_para_timed(i8* %data, i32* %out_us) {
  %ctx = bitcast i8* %data to %struct._st_ldacbt_handle*
  %ret = call i32 @phon_ldac_unpack_para_impl(%struct._st_ldacbt_handle* %ctx, i32* %out_us)
  ret i32 %ret
}
"""
    patched = patched[:start] + unpack + bridge + patched[end:]
    start = patched.index("\ndefine i32 @ldac_dec_frame(")
    end = patched.index("\n}", start)
    frame = patched[start:end]
    header = "  %49 = tail call i32 @ldac_unpack_header(%struct._st_ldacbt_handle* nonnull %4)"
    unpack = "  %52 = tail call i32 @ldac_unpack_para(%struct._st_ldacbt_handle* nonnull %4)"
    pending = "  %11 = tail call i32 @ldac_output_data(%struct._st_ldacbt_handle* %4)"
    if any(frame.count(pattern) != 1 for pattern in (header, unpack, pending)):
        raise ValueError("Unexpected LDAC decoder control flow")
    header_match = re.search(re.escape(header) + r"[^\n]*(, !dbg !\d+)", frame)
    if header_match is None:
        raise ValueError("Missing SDK LDAC header debug location")
    location = header_match[1]
    frame = frame.replace(header_match[0], f"  %phon_begin = call i32 @phon_ldac_profile_begin(){location}\n"
                          f"{header_match[0]}\n  %phon_header_end = call i32 @phon_ldac_profile_begin(){location}", 1)
    frame = frame.replace(unpack, "  %52 = call i32 @phon_ldac_profile_decode(i8* %0, "
                          "i32 %phon_begin, i32 %phon_header_end)", 1)
    frame = frame.replace(pending, "  %11 = call i32 @phon_ldac_profile_output(i8* %0, i32* null)", 1)
    patched = patched[:start] + frame + patched[end:]
    declarations = r"""

declare i32 @phon_ldac_profile_begin()
declare i32 @phon_ldac_profile_decode(i8*, i32, i32)
declare i32 @phon_ldac_profile_output(i8*, i32*)
"""
    attributes = patched.index("\nattributes #0")
    return patched[:attributes] + declarations + patched[attributes:]


if __name__ == "__main__":
    main()

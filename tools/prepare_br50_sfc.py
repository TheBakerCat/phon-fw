#!/usr/bin/env python3
"""Add per-call flash policy to the br50 SFC object used by Phon."""

from pathlib import Path
import subprocess
import sys


TRACE_DECL = "declare void @phon_flash_trace_milestone(i8 zeroext)\n"

WRAPPERS = """
define hidden i32 @phon_sdk_flash_read_raw(i8* %buf, i32 %offset, i32 %len) section ".driver.bsp.text" {
entry:
  call void @phon_flash_trace_milestone(i8 zeroext 2)
  %lock = call i32 @os_mutex_pend(%struct.OS_SEM* @sfc_norflash_mutex, i32 0)
  %locked = icmp eq i32 %lock, 0
  br i1 %locked, label %read, label %failed

read:
  call void @phon_flash_trace_milestone(i8 zeroext 3)
  %rc = call i32 @norflash_origin_read(i8* %buf, i32 %offset, i32 %len)
  call void @phon_flash_trace_milestone(i8 zeroext 4)
  call i32 @os_mutex_post(%struct.OS_SEM* @sfc_norflash_mutex)
  call void @phon_flash_trace_milestone(i8 zeroext 5)
  ret i32 %rc

failed:
  ret i32 -1
}

define i32 @norflash_write(%struct.device* %device, i8* %buf, i32 %len, i32 %offset) section ".driver.bsp.text" {
  %rc = tail call i32 @phon_sfc_write_impl(%struct.device* %device, i8* %buf, i32 %len, i32 %offset, i1 false)
  ret i32 %rc
}

define hidden i32 @phon_sdk_flash_write(i8* %buf, i32 %len, i32 %offset) section ".driver.bsp.text" {
  call void @phon_flash_trace_milestone(i8 zeroext 3)
  %rc = call i32 @phon_sfc_write_impl(%struct.device* null, i8* %buf, i32 %len, i32 %offset, i1 true)
  call void @phon_flash_trace_milestone(i8 zeroext 5)
  ret i32 %rc
}

define i32 @norflash_erase(i32 %cmd, i32 %addr) section ".spi_code" {
  %rc = tail call i32 @phon_sfc_erase_impl(i32 %cmd, i32 %addr, i1 false)
  ret i32 %rc
}

define hidden i32 @phon_sdk_flash_erase_4k(i32 %addr) section ".driver.bsp.text" {
entry:
  call void @phon_flash_trace_milestone(i8 zeroext 2)
  %lock = call i32 @os_mutex_pend(%struct.OS_SEM* @sfc_norflash_mutex, i32 0)
  %locked = icmp eq i32 %lock, 0
  br i1 %locked, label %erase, label %failed

erase:
  %mode = getelementptr inbounds %struct.flash_info, %struct.flash_info* @flash_info, i32 0, i32 0
  %old_mode = load i8, i8* %mode, align 4
  store i8 0, i8* %mode, align 4
  call void @phon_flash_trace_milestone(i8 zeroext 3)
  %rc = call i32 @phon_sfc_erase_impl(i32 200, i32 %addr, i1 true)
  call void @phon_flash_trace_milestone(i8 zeroext 4)
  store i8 %old_mode, i8* %mode, align 4
  call i32 @os_mutex_post(%struct.OS_SEM* @sfc_norflash_mutex)
  call void @phon_flash_trace_milestone(i8 zeroext 5)
  ret i32 %rc

failed:
  ret i32 -1
}
"""


def add_per_call_policy(ir: str, name: str, replacement: str, condition: str, branch: str) -> str:
    signature_marker = f"define i32 @{name}("
    start = ir.index(signature_marker)
    end = ir.index("\n}", start)
    body = ir[start:end]
    if body.count("@check_flash_region_w_able(") != 1 or body.count(branch) != 1:
        raise ValueError(f"Unexpected software write check in SDK {name}")
    args_end = body.index(") ", len(signature_marker))
    body = body[:args_end] + ", i1 %phon_phon_range" + body[args_end:]
    body = body.replace(signature_marker, f"define internal i32 @{replacement}(", 1)
    body = body.replace(
        branch,
        "  %phon_check_required = xor i1 %phon_phon_range, true\n"
        f"  %phon_reject = and i1 {condition}, %phon_check_required\n"
        + branch.replace(condition, "%phon_reject", 1),
        1,
    )
    if name == "norflash_write":
        # The NULL-device capacity error (66) can equal the requested length.
        error_slot = "[ 66, %if.then11 ]"
        if body.count(error_slot) != 1 or body.count("if.then11:") != 1:
            raise ValueError("Unexpected NULL-device capacity error in SDK norflash_write")
        label_end = body.index("\n", body.index("if.then11:")) + 1
        body = (body[:label_end]
                + "  %phon_range_error = select i1 %phon_phon_range, i32 -1, i32 66\n"
                + body[label_end:])
        body = body.replace(error_slot, "[ %phon_range_error, %if.then11 ]", 1)
    return ir[:start] + body + ir[end:]


def transform_sfc_ir(ir: str) -> str:
    if ('target triple = "pi32v2"' not in ir
            or "@sfc_norflash_mutex = internal global %struct.OS_SEM " not in ir):
        raise ValueError("Unexpected br50 SFC module or mutex ABI")
    ir = add_per_call_policy(ir, "norflash_write", "phon_sfc_write_impl", "%cmp17",
                             "  br i1 %cmp17, label %if.then19, label %if.end28,")
    ir = add_per_call_policy(ir, "norflash_erase", "phon_sfc_erase_impl", "%cmp9",
                             "  br i1 %cmp9, label %do.body, label %if.end18,")
    # Keep declarations and debug metadata in the vendor module.
    attributes = ir.index("\nattributes #0")
    extra = WRAPPERS if "@phon_flash_trace_milestone(" in ir else f"{TRACE_DECL}{WRAPPERS}"
    return ir[:attributes] + "\n" + extra + ir[attributes:]


def main() -> None:
    ar, clang, archive, output = sys.argv[1:]
    member = subprocess.check_output([ar, "p", archive, "vm_sfc.c.o"])
    compiler = [clang, "--target=pi32v2", "-x", "ir"]
    ir = subprocess.check_output(
        [*compiler, "-S", "-emit-llvm", "-o", "-", "-"], input=member
    ).decode()
    ir = transform_sfc_ir(ir)
    obj = subprocess.check_output(
        [*compiler, "-c", "-emit-llvm", "-o", "-", "-"], input=ir.encode()
    )
    Path(output).write_bytes(obj)


if __name__ == "__main__":
    main()

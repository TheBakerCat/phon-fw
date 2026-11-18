#!/usr/bin/env python3
"""Developer USB-C Rescue, Live CDC Console, Crash-Dump Decoder & DFU Escape CLI.

Target Hardware: Haylou S40 (`JL7083F6` / `br50`).

Supported Operations:
1. `console`  : Connect to background USB-C CDC ACM (`/dev/cu.usbmodem*` or `/dev/ttyACM*`)
                to stream ANSI firmware logs or send interactive commands (`status`,
                `crash`, `rollback`, `dfu`).
2. `crash`    : Parse & symbolicate `0x1F4000` 4 KB crash sector dumps or individual
                128-byte `s40_crash_record_t` frames against `sdk.elf` / `sdk.lst`.
3. `dfu`      : Trigger driverless jump into MaskROM USB ISP DFU (`nvram_set_boot_state(2)`)
                via Custom Vendor HID escape (`0x53 0x34 0x30 0xDF`) or CDC `dfu` command.
"""

from __future__ import annotations

import argparse
import glob
import re
import shutil
import struct
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

FW_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))
from pack_s40_fw import crc16_xmodem, redact_pii  # noqa: E402

S40_CRASH_MAGIC = 0x53343021  # "S40!"
S40_CRASH_RECORD_SIZE = 128
S40_CRASH_SECTOR_ADDR = 0x1F4000
S40_CRASH_SECTOR_SIZE = 4096

S40_HID_ESCAPE_MAGIC = bytes([0x53, 0x34, 0x30, 0xDF])  # "S40\xDF"
DEFAULT_USB_VID = 0x4C4A  # JieLi "JL" VID


@dataclass
class CrashRecord:
    slot_index: int
    version: int
    crc16: int
    crc_valid: bool
    active_bank_base: int
    uptime_ms: int
    regs: tuple[int, ...]
    reti: int
    rets: int
    psr: int
    last_log: str


def parse_crash_record(raw128: bytes, slot_index: int = 0) -> CrashRecord | None:
    """Decode a 128-byte `s40_crash_record_t` slot (`None` if erased `0xFF`)."""
    if len(raw128) != S40_CRASH_RECORD_SIZE or raw128 == (b"\xff" * S40_CRASH_RECORD_SIZE):
        return None
    magic, version, crc16, active_bank, uptime_ms = struct.unpack_from("<IHHII", raw128, 0)
    if magic != S40_CRASH_MAGIC:
        return None
    calc_crc = crc16_xmodem(raw128[0x08:0x80])
    regs = struct.unpack_from("<16I", raw128, 0x10)
    reti, rets, psr = struct.unpack_from("<III", raw128, 0x50)
    raw_log = raw128[0x5C:0x80].split(b"\x00")[0].decode("utf-8", errors="replace")
    return CrashRecord(
        slot_index=slot_index,
        version=version,
        crc16=crc16,
        crc_valid=(crc16 == calc_crc),
        active_bank_base=active_bank,
        uptime_ms=uptime_ms,
        regs=regs,
        reti=reti,
        rets=rets,
        psr=psr,
        last_log=redact_pii(raw_log),
    )


def parse_crash_sector_or_dump(blob: bytes) -> list[CrashRecord]:
    """Extract all valid `s40_crash_record_t` entries from a 128 B, 4 KB, or 2 MB image."""
    if len(blob) == 0x200000:
        sector = blob[S40_CRASH_SECTOR_ADDR : S40_CRASH_SECTOR_ADDR + S40_CRASH_SECTOR_SIZE]
    elif len(blob) in (S40_CRASH_RECORD_SIZE, S40_CRASH_SECTOR_SIZE):
        sector = blob
    elif len(blob) % S40_CRASH_RECORD_SIZE == 0:
        sector = blob
    else:
        raise ValueError(
            f"Unsupported crash input size {len(blob)} B (expected 128 B, 4096 B, or 2 MB dump)"
        )

    records: list[CrashRecord] = []
    for idx in range(0, len(sector), S40_CRASH_RECORD_SIZE):
        rec = parse_crash_record(sector[idx : idx + S40_CRASH_RECORD_SIZE], slot_index=idx // 128)
        if rec is not None:
            records.append(rec)
    return records


def symbolicate_addresses(
    addrs: list[int],
    elf_path: Path | None = None,
    lst_path: Path | None = None,
) -> dict[int, str]:
    """Resolve `pi32v2` code addresses (`RETI`, `RETS`) via `llvm-symbolizer`, `addr2line`, or `.lst`."""
    resolved: dict[int, str] = {}
    if not addrs:
        return resolved

    if elf_path is not None and elf_path.is_file():
        for tool in ("llvm-symbolizer", "addr2line"):
            exe = shutil.which(tool)
            if exe is None:
                continue
            cmd = (
                [exe, f"--obj={elf_path}", "-f", "-s", "-i"]
                if tool == "llvm-symbolizer"
                else [exe, "-e", str(elf_path), "-f", "-s", "-p"]
            )
            cmd.extend(f"0x{a:08x}" for a in addrs)
            proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
            if proc.returncode == 0 and proc.stdout.strip():
                lines = [ln.strip() for ln in proc.stdout.splitlines() if ln.strip()]
                for i, addr in enumerate(addrs):
                    if i < len(lines) and "??" not in lines[i]:
                        resolved[addr] = redact_pii(lines[i])
                if resolved:
                    return resolved

    if lst_path is not None and lst_path.is_file():
        gnu_func_re = re.compile(r"^([0-9a-fA-F]{6,8})\s+<([^>]+)>:$")
        jieli_label_re = re.compile(r"^([A-Za-z_.$][A-Za-z0-9_.$]*):$")
        jieli_insn_re = re.compile(r"^\s*([0-9a-fA-F]{5,8}):\s+")
        sym_table: list[tuple[int, str]] = []
        pending_label: str | None = None
        for raw_line in lst_path.read_text(errors="replace").splitlines():
            stripped = raw_line.strip()
            if not stripped:
                continue
            m_gnu = gnu_func_re.match(stripped)
            if m_gnu:
                sym_table.append((int(m_gnu.group(1), 16), m_gnu.group(2)))
                pending_label = None
                continue
            m_lbl = jieli_label_re.match(stripped)
            if m_lbl:
                pending_label = m_lbl.group(1)
                continue
            if pending_label is not None:
                m_insn = jieli_insn_re.match(raw_line)
                if m_insn:
                    sym_table.append((int(m_insn.group(1), 16), pending_label))
                    pending_label = None
        sym_table.sort(key=lambda item: item[0])
        for addr in addrs:
            masked = addr & 0x07FFFFFF
            best: tuple[int, str] | None = None
            for sym_va, sym_name in sym_table:
                if (sym_va & 0x07FFFFFF) <= masked:
                    best = (sym_va & 0x07FFFFFF, sym_name)
                else:
                    break
            if best is not None and (masked - best[0]) < 0x10000:
                resolved[addr] = f"{best[1]}+0x{masked - best[0]:x}"

    return resolved


def format_crash_record(
    rec: CrashRecord,
    elf_path: Path | None = None,
    lst_path: Path | None = None,
) -> str:
    syms = symbolicate_addresses([rec.reti, rec.rets], elf_path=elf_path, lst_path=lst_path)
    bank_label = (
        "Bank 1 (0x001000)"
        if rec.active_bank_base == 0x001000
        else ("Bank 2 (0x0FB000)" if rec.active_bank_base == 0x0FB000 else f"0x{rec.active_bank_base:06x}")
    )
    reti_sym = f" ({syms[rec.reti]})" if rec.reti in syms else ""
    rets_sym = f" ({syms[rec.rets]})" if rec.rets in syms else ""
    lines = [
        f"=== S40 Crash Record [Slot #{rec.slot_index}] ===",
        f"  Version / CRC16 : v{rec.version} / 0x{rec.crc16:04x} ({'VALID' if rec.crc_valid else 'CORRUPT'})",
        f"  Active Bank     : {bank_label}",
        f"  Uptime          : {rec.uptime_ms} ms",
        f"  RETI (Fault PC) : 0x{rec.reti:08x}{reti_sym}",
        f"  RETS (Leaf LR)  : 0x{rec.rets:08x}{rets_sym}",
        f"  PSR / ICFG      : 0x{rec.psr:08x}",
    ]
    for row in range(0, 16, 4):
        reg_str = "  ".join(f"R{r:02d}=0x{rec.regs[r]:08x}" for r in range(row, row + 4))
        lines.append(f"  {reg_str}")
    lines.append(f"  Last Log Tail   : {rec.last_log!r}")
    return "\n".join(lines)


def auto_discover_cdc_port() -> str | None:
    patterns = ("/dev/cu.usbmodem*", "/dev/ttyACM*")
    for pat in patterns:
        matches = sorted(glob.glob(pat))
        if matches:
            return matches[0]
    return None


def build_hid_dfu_escape_report(report_id: int = 0x00, report_len: int = 64) -> bytes:
    """Construct the 64-byte Custom Vendor HID DFU escape payload (`0x53 0x34 0x30 0xDF`)."""
    assert report_len >= 5
    buf = bytearray(report_len)
    if report_id:
        buf[0] = report_id & 0xFF
        buf[1:5] = S40_HID_ESCAPE_MAGIC
    else:
        buf[0:4] = S40_HID_ESCAPE_MAGIC
    return bytes(buf)


def cmd_console(args: argparse.Namespace) -> int:
    port = args.port or auto_discover_cdc_port()
    if not port:
        print("No USB-C CDC ACM port found (/dev/cu.usbmodem* or /dev/ttyACM*).", file=sys.stderr)
        return 1
    try:
        import serial  # type: ignore[import-not-found]
    except ImportError:
        print(
            f"Detected port {port}; install pyserial (`pip install pyserial`) or run `screen {port} 115200`.",
            file=sys.stderr,
        )
        return 1

    with serial.Serial(port, baudrate=args.baud, timeout=0.2) as ser:
        if args.send:
            ser.write((args.send.strip() + "\n").encode("utf-8"))
            ser.flush()
            deadline = time.monotonic() + args.timeout
            while time.monotonic() < deadline:
                line = ser.readline()
                if line:
                    print(redact_pii(line.decode("utf-8", errors="replace")), end="")
            return 0

        print(f"Connected to S40 USB-C CDC console on {port} (Ctrl-C to exit)...")
        try:
            while True:
                chunk = ser.read(256)
                if chunk:
                    print(redact_pii(chunk.decode("utf-8", errors="replace")), end="", flush=True)
        except KeyboardInterrupt:
            print("\nDisconnected.")
    return 0


def cmd_dfu(args: argparse.Namespace) -> int:
    if args.dry_run:
        pkt = build_hid_dfu_escape_report(report_id=0, report_len=64)
        print(f"DRY-RUN HID DFU Escape (64 B): {pkt[:8].hex()}...")
        return 0

    # 1. Try driverless Custom Vendor HID (0x53 0x34 0x30 0xDF) first if hidapi is installed
    try:
        import hid  # type: ignore[import-not-found]

        for dev_info in hid.enumerate(args.vid, args.pid):
            if dev_info.get("usage_page") in (0xFF02, 0xFF00, 0):
                hdev = hid.device()
                hdev.open_path(dev_info["path"])
                hdev.write(b"\x00" + build_hid_dfu_escape_report(0, 64))
                hdev.close()
                print("Sent Custom HID DFU escape (0x53 0x34 0x30 0xDF) -> entering MaskROM USB ISP.")
                return 0
    except ImportError:
        pass

    # 2. Fallback to USB-C CDC ACM `dfu\n` command
    port = args.port or auto_discover_cdc_port()
    if port:
        args.send = "dfu"
        args.baud = 115200
        args.timeout = 0.5
        return cmd_console(args)

    print(
        "No active S40 Custom HID or CDC device found. Hardware fallback: "
        "hold [ANC] while plugging in USB-C to enter MaskROM USB DFU directly.",
        file=sys.stderr,
    )
    return 1


def cmd_crash(args: argparse.Namespace) -> int:
    blob = args.file.read_bytes()
    records = parse_crash_sector_or_dump(blob)
    if not records:
        print(f"No crash records found in {args.file.name} (0x1F4000 clean).")
        return 0
    for rec in records:
        print(format_crash_record(rec, elf_path=args.elf, lst_path=args.lst))
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Haylou S40 USB-C Rescue, Live CDC Console & Crash-Dump Symbolication CLI."
    )
    sub = parser.add_subparsers(dest="subcmd", required=True)

    p_con = sub.add_parser("console", help="Stream live USB-C CDC ACM logs or run a shell command")
    p_con.add_argument("--port", type=str, default=None, help="Serial device path (auto-detected if omitted)")
    p_con.add_argument("--baud", type=int, default=115200, help="Baud rate")
    p_con.add_argument("--send", type=str, default=None, help="Send single CDC command (status, crash, rollback, dfu)")
    p_con.add_argument("--timeout", type=float, default=1.0, help="Read timeout in seconds when using --send")

    p_crash = sub.add_parser("crash", help="Decode and symbolicate 0x1F4000 crash records")
    p_crash.add_argument("file", type=Path, help="Path to 128 B record, 4 KB sector, or 2 MB NOR flash dump")
    p_crash.add_argument("--elf", type=Path, default=None, help="Optional sdk.elf for addr2line/llvm-symbolizer")
    p_crash.add_argument("--lst", type=Path, default=None, help="Optional sdk.lst disassembly for symbol lookup")

    p_dfu = sub.add_parser("dfu", help="Reboot S40 into MaskROM USB ISP DFU via Custom HID or CDC")
    p_dfu.add_argument("--vid", type=lambda x: int(x, 0), default=DEFAULT_USB_VID, help="USB Vendor ID")
    p_dfu.add_argument("--pid", type=lambda x: int(x, 0), default=0, help="USB Product ID (0 = any)")
    p_dfu.add_argument("--port", type=str, default=None, help="Fallback CDC serial port")
    p_dfu.add_argument("--dry-run", action="store_true", help="Print Custom HID escape frame and exit")

    args = parser.parse_args(argv)
    if args.subcmd == "console":
        return cmd_console(args)
    if args.subcmd == "crash":
        return cmd_crash(args)
    if args.subcmd == "dfu":
        return cmd_dfu(args)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Developer USB-C Rescue, Live CDC Console, LED Probe, Cue Synth & Crash Decoder CLI.

Target Hardware: Phon S40 (`JL7083F6` / `br50`).

Supported Operations:
1. `console`               : Connect to background USB-C CDC ACM (`/dev/cu.usbmodem*` or
                             `/dev/ttyACM*`) to stream ANSI logs or send shell commands.
2. `led-probe`             : Safely step through unmapped GPIO LED candidates (`PC02`, `PA00`,
                             `PB00`, ...) at `2.4 mA` current-limited drive over USB-C CDC.
3. `tone`                  : Audition any of the 16 zero-DC polyphonic audio cues (`1..16`,
                             symbolic name, or `all`) over USB-C CDC.
4. `crash` / `crash-decode`: Parse & symbolicate `0x1F4000` 4 KB crash sector dumps or
                             128-byte `phon_crash_record_t` frames against `phon-fw-jl708n.elf`/`.lst`.
5. `dfu`                   : Trigger driverless jump into MaskROM USB ISP DFU
                             (`nvram_set_boot_state(2)`) via Custom Vendor HID (`53 34 30 DF`)
                             or CDC `dfu` fallback.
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
from pack_phon_fw import crc16_xmodem, redact_pii  # noqa: E402

PHON_CRASH_MAGIC = 0x50484F4E  # "PHON"
PHON_CRASH_RECORD_SIZE = 128
PHON_CRASH_SECTOR_ADDR = 0x1F4000
PHON_CRASH_SECTOR_SIZE = 4096

PHON_HID_ESCAPE_MAGIC = bytes([0x53, 0x34, 0x30, 0xDF])  # "S40\xDF"
DEFAULT_USB_VID = 0x4C4A  # JieLi "JL" VID

PHON_CUE_CATALOG: dict[int, tuple[str, str]] = {
    1: ("power_on", "Warm ascending major-add9 bell chord (C5-E5-G5-D6)"),
    2: ("power_off", "Gentle descending chord (D6-G5-E5-C5)"),
    3: ("bt_pairing", "Soft dual-pulse discovery sonar (A5-E5)"),
    4: ("bt_connected", "Crisp upward fifth (F5 -> C6)"),
    5: ("bt_disconnected", "Soft downward fourth (C6 -> G5)"),
    6: ("anc_on", "Velvet low-mid quiet-lock chime (G4 -> D4)"),
    7: ("anc_transparency", "Bright airy open-window shimmer (E5 -> B5)"),
    8: ("anc_adaptive", "Balanced adaptive harmonic (D5 -> A5)"),
    9: ("anc_off", "Neutral marimba single tap (E4)"),
    10: ("mode_ldac", "Hi-Res golden sparkle triad (C6-E6-G6)"),
    11: ("mode_le_audio", "Clean modern interval (A5 -> E6)"),
    12: ("mode_auracast", "Broadcast beacon triad (G5-C6-D6)"),
    13: ("volume_limit", "Subtle soft boundary tick (G6)"),
    14: ("gesture_tick", "<40 ms crisp tactile micro-click (Nod/Shake/Double-Tap)"),
    15: ("low_battery", "Gentle warm double chime (E4-C4)"),
    16: ("dfu_or_ota", "Service mode ascending triad (D5-F#5-A5)"),
}

# Safe GPIO LED candidates on S40 (PC03 Red LED, PB04 White LED; forbids PC07 RF bond, PC02 ext input, PC01 IMU, PB01..03, ADC0..4)
PHON_SAFE_LED_PINS: dict[str, int] = {
    "PC03": 35,
    "PA00": 0,
    "PB00": 16,
    "PB04": 20,
    "PC00": 32,
    "PC05": 37,
    "PC06": 38,
    "PD00": 48,
    "PD01": 49,
    "PD05": 53,
    "PD06": 54,
}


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
    """Decode a 128-byte `phon_crash_record_t` slot (`None` if erased `0xFF`)."""
    if len(raw128) != PHON_CRASH_RECORD_SIZE or raw128 == (b"\xff" * PHON_CRASH_RECORD_SIZE):
        return None
    magic, version, crc16, active_bank, uptime_ms = struct.unpack_from("<IHHII", raw128, 0)
    if magic != PHON_CRASH_MAGIC:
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
    """Extract all valid `phon_crash_record_t` entries from a 128 B, 4 KB, or 2 MB image."""
    if len(blob) == 0x200000:
        sector = blob[PHON_CRASH_SECTOR_ADDR : PHON_CRASH_SECTOR_ADDR + PHON_CRASH_SECTOR_SIZE]
    elif len(blob) in (PHON_CRASH_RECORD_SIZE, PHON_CRASH_SECTOR_SIZE):
        sector = blob
    elif len(blob) % PHON_CRASH_RECORD_SIZE == 0:
        sector = blob
    else:
        raise ValueError(
            f"Unsupported crash input size {len(blob)} B (expected 128 B, 4096 B, or 2 MB dump)"
        )

    records: list[CrashRecord] = []
    for idx in range(0, len(sector), PHON_CRASH_RECORD_SIZE):
        rec = parse_crash_record(sector[idx : idx + PHON_CRASH_RECORD_SIZE], slot_index=idx // 128)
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
        else (
            "Bank 2 (0x0FB000)"
            if rec.active_bank_base == 0x0FB000
            else f"0x{rec.active_bank_base:06x}"
        )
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
        buf[1:5] = PHON_HID_ESCAPE_MAGIC
    else:
        buf[0:4] = PHON_HID_ESCAPE_MAGIC
    return bytes(buf)


def build_led_probe_cdc_command(pin_spec: str | None = None) -> str:
    """Format a safe `led_probe [pin]` CDC command, validating against forbidden pins."""
    if pin_spec is None or pin_spec.strip() == "" or pin_spec.strip().lower() == "next":
        return "led_probe"
    tok = pin_spec.strip().upper()
    if tok in PHON_SAFE_LED_PINS:
        return f"led_probe {PHON_SAFE_LED_PINS[tok]}"
    try:
        pin_num = int(tok, 0)
    except ValueError as exc:
        valid = ", ".join(f"{k}({v})" for k, v in PHON_SAFE_LED_PINS.items())
        raise ValueError(f"Unknown LED pin '{pin_spec}'. Safe candidates: {valid}") from exc
    if pin_num not in PHON_SAFE_LED_PINS.values():
        valid = ", ".join(f"{k}({v})" for k, v in PHON_SAFE_LED_PINS.items())
        raise ValueError(
            f"Refusing to probe GPIO {pin_num} (not in safe unmapped LED allowlist: {valid})"
        )
    return f"led_probe {pin_num}"


def resolve_tone_cdc_command(cue_spec: str) -> str:
    """Resolve a numeric ID (`1..16`), symbolic name (`power_on`, `phon_cue_anc_on`), or `all`."""
    tok = cue_spec.strip().lower()
    if tok == "all":
        return "tone all"
    if tok.startswith("phon_cue_"):
        tok = tok[len("phon_cue_") :]
    for cid, (name, _desc) in PHON_CUE_CATALOG.items():
        if tok == name:
            return f"tone {cid}"
    try:
        cid = int(tok, 0)
    except ValueError as exc:
        names = ", ".join(f"{k}={v[0]}" for k, v in PHON_CUE_CATALOG.items())
        raise ValueError(f"Unknown audio cue '{cue_spec}'. Valid cues: all, {names}") from exc
    if cid not in PHON_CUE_CATALOG:
        raise ValueError(f"Audio cue ID {cid} out of range (expected 1..16 or 'all')")
    return f"tone {cid}"


def _send_cdc_termios(port: str, command: str, baud: int, timeout: float) -> int:
    import os
    import select
    import termios

    baud_map = {9600: termios.B9600, 115200: termios.B115200}
    if baud not in baud_map:
        raise ValueError(f"Unsupported termios baud rate: {baud}")
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        attr = termios.tcgetattr(fd)
        attr[0] = attr[1] = attr[3] = 0
        attr[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attr[4] = attr[5] = baud_map[baud]
        termios.tcsetattr(fd, termios.TCSANOW, attr)
        while select.select([fd], [], [], 0.03)[0]:
            if not os.read(fd, 4096):
                break
        os.write(fd, (command.strip() + "\r\n").encode("utf-8"))
        out = bytearray()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if select.select([fd], [], [], 0.05)[0]:
                chunk = os.read(fd, 4096)
                if chunk:
                    out.extend(chunk)
        if out:
            print(redact_pii(out.decode("utf-8", errors="replace")), end="")
    finally:
        os.close(fd)
    return 0


def send_cdc_command_once(port: str | None, command: str, baud: int = 115200, timeout: float = 1.0) -> int:
    resolved_port = port or auto_discover_cdc_port()
    if not resolved_port:
        print("No USB-C CDC ACM port found (/dev/cu.usbmodem* or /dev/ttyACM*).", file=sys.stderr)
        return 1
    try:
        import serial  # type: ignore[import-not-found]
    except ImportError:
        try:
            return _send_cdc_termios(resolved_port, command, baud, timeout)
        except OSError as exc:
            print(f"CDC port {resolved_port} busy/unavailable ({exc}); close picocom/screen first.", file=sys.stderr)
            return 1

    with serial.Serial(resolved_port, baudrate=baud, timeout=0.2) as ser:
        ser.write((command.strip() + "\n").encode("utf-8"))
        ser.flush()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            line = ser.readline()
            if line:
                print(redact_pii(line.decode("utf-8", errors="replace")), end="")
    return 0


def cmd_console(args: argparse.Namespace) -> int:
    if args.send:
        return send_cdc_command_once(args.port, args.send, baud=args.baud, timeout=args.timeout)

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
        print(f"Connected to S40 USB-C CDC console on {port} (Ctrl-C to exit)...")
        try:
            while True:
                chunk = ser.read(256)
                if chunk:
                    print(redact_pii(chunk.decode("utf-8", errors="replace")), end="", flush=True)
        except KeyboardInterrupt:
            print("\nDisconnected.")
    return 0


def cmd_led_probe(args: argparse.Namespace) -> int:
    if args.list:
        print("Safe S40 LED Probe Allowlist (2.4 mA current-limited -> High-Z restore):")
        for name, gpio_id in PHON_SAFE_LED_PINS.items():
            primary = " [Primary S40 candidate]" if name == "PC02" else ""
            print(f"  {name:4s} -> GPIO {gpio_id:2d}{primary}")
        return 0

    try:
        cdc_cmd = build_led_probe_cdc_command(args.pin)
    except ValueError as exc:
        print(str(exc), file=sys.stderr)
        return 2

    if args.dry_run:
        print(f"DRY-RUN CDC LED Probe: {cdc_cmd}")
        return 0

    if args.interactive and args.pin is None:
        print(
            "Interactive S40 LED Probe: press [Enter] to pulse next safe pin, "
            "type a pin name (e.g. PC02), or 'q' to quit."
        )
        while True:
            try:
                user_in = input("led-probe> ").strip()
            except (EOFError, KeyboardInterrupt):
                print()
                return 0
            if user_in.lower() in ("q", "quit", "exit"):
                return 0
            try:
                step_cmd = build_led_probe_cdc_command(user_in if user_in else None)
            except ValueError as exc:
                print(str(exc), file=sys.stderr)
                continue
            rc = send_cdc_command_once(args.port, step_cmd, baud=args.baud, timeout=args.timeout)
            if rc != 0:
                return rc

    return send_cdc_command_once(args.port, cdc_cmd, baud=args.baud, timeout=args.timeout)


def cmd_tone(args: argparse.Namespace) -> int:
    if args.list or args.cue is None:
        print("S40 Zero-DC Polyphonic Audio Cues (1..16):")
        for cid, (name, desc) in PHON_CUE_CATALOG.items():
            print(f"  {cid:2d}  {name:18s}  {desc}")
        return 0 if args.list else 2

    try:
        cdc_cmd = resolve_tone_cdc_command(args.cue)
    except ValueError as exc:
        print(str(exc), file=sys.stderr)
        return 2

    if args.dry_run:
        print(f"DRY-RUN CDC Tone Audition: {cdc_cmd}")
        return 0

    timeout = max(args.timeout, 8.0 if cdc_cmd == "tone all" else 1.2)
    return send_cdc_command_once(args.port, cdc_cmd, baud=args.baud, timeout=timeout)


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
        return send_cdc_command_once(port, "dfu", baud=115200, timeout=0.5)

    print(
        "No active S40 Custom HID or CDC device found. Hardware fallback: "
        "hold [ANC] while plugging in USB-C to enter MaskROM USB DFU directly.",
        file=sys.stderr,
    )
    return 1


def cmd_crash(args: argparse.Namespace) -> int:
    blob = args.file.read_bytes()
    crash_addr = getattr(args, "crash_addr", PHON_CRASH_SECTOR_ADDR)
    if len(blob) >= crash_addr + PHON_CRASH_SECTOR_SIZE:
        sector = blob[crash_addr : crash_addr + PHON_CRASH_SECTOR_SIZE]
        records = parse_crash_sector_or_dump(sector)
    else:
        records = parse_crash_sector_or_dump(blob)
    if not records:
        print(f"No crash records found in {args.file.name} (0x{crash_addr:06X} clean).")
        return 0
    for rec in records:
        print(format_crash_record(rec, elf_path=args.elf, lst_path=args.lst))
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Phon USB-C Rescue, Live CDC Console, LED Probe, Cue Synth & Crash Decoder CLI."
    )
    parser.add_argument("--board", type=str, default="phon_s40", help="Target board name (default: phon_s40)")
    sub = parser.add_subparsers(dest="subcmd", required=True)

    p_con = sub.add_parser("console", help="Stream live USB-C CDC ACM logs or run a shell command")
    p_con.add_argument("--port", type=str, default=None, help="Serial device path (auto-detected if omitted)")
    p_con.add_argument("--baud", type=int, default=115200, help="Baud rate")
    p_con.add_argument(
        "--send",
        type=str,
        default=None,
        help="Send single CDC command (help, status, crash, rollback, dfu, led_probe, tone)",
    )
    p_con.add_argument("--timeout", type=float, default=1.0, help="Read timeout in seconds when using --send")

    p_led = sub.add_parser(
        "led-probe",
        help="Safely pulse unmapped S40 LED GPIO candidates (2.4 mA -> High-Z) over USB-C CDC",
    )
    p_led.add_argument(
        "pin",
        nargs="?",
        default=None,
        help="Optional safe pin name/number (e.g. PC02, PA00, 34); omit to step next candidate",
    )
    p_led.add_argument("--interactive", "-i", action="store_true", help="Interactive [Enter]-to-step loop")
    p_led.add_argument("--list", action="store_true", help="List safe unmapped GPIO candidates and exit")
    p_led.add_argument("--port", type=str, default=None, help="Serial device path")
    p_led.add_argument("--baud", type=int, default=115200, help="Baud rate")
    p_led.add_argument("--timeout", type=float, default=1.2, help="Response timeout in seconds")
    p_led.add_argument("--dry-run", action="store_true", help="Validate & print CDC command without opening serial")

    p_tone = sub.add_parser(
        "tone",
        help="Audition S40 polyphonic audio cues (1..16, symbolic name, or 'all') over USB-C CDC",
    )
    p_tone.add_argument(
        "cue",
        nargs="?",
        default=None,
        help="Cue ID (1..16), symbolic name (e.g. power_on, anc_on, mode_ldac), or 'all'",
    )
    p_tone.add_argument("--list", action="store_true", help="List all 16 S40 audio cues and exit")
    p_tone.add_argument("--port", type=str, default=None, help="Serial device path")
    p_tone.add_argument("--baud", type=int, default=115200, help="Baud rate")
    p_tone.add_argument("--timeout", type=float, default=1.2, help="Response timeout in seconds")
    p_tone.add_argument("--dry-run", action="store_true", help="Validate & print CDC command without opening serial")

    p_crash = sub.add_parser(
        "crash",
        aliases=["crash-decode"],
        help="Decode and symbolicate 0x1F4000 crash records",
    )
    p_crash.add_argument("file", type=Path, help="Path to 128 B record, 4 KB sector, or 2 MB NOR flash dump")
    p_crash.add_argument("--elf", type=Path, default=None, help="Optional firmware ELF for addr2line/llvm-symbolizer")
    p_crash.add_argument("--lst", type=Path, default=None, help="Optional firmware .lst disassembly for symbol lookup")
    p_crash.add_argument("--crash-addr", type=lambda x: int(x, 0), default=PHON_CRASH_SECTOR_ADDR, help="Crash sector offset in 2 MB dump (default: 0x1F4000)")

    p_dfu = sub.add_parser("dfu", help="Reboot S40 into MaskROM USB ISP DFU via Custom HID or CDC")
    p_dfu.add_argument("--vid", type=lambda x: int(x, 0), default=DEFAULT_USB_VID, help="USB Vendor ID")
    p_dfu.add_argument("--pid", type=lambda x: int(x, 0), default=0, help="USB Product ID (0 = any)")
    p_dfu.add_argument("--port", type=str, default=None, help="Fallback CDC serial port")
    p_dfu.add_argument("--dry-run", action="store_true", help="Print Custom HID escape frame and exit")

    args = parser.parse_args(argv)
    if args.subcmd == "console":
        return cmd_console(args)
    if args.subcmd == "led-probe":
        return cmd_led_probe(args)
    if args.subcmd == "tone":
        return cmd_tone(args)
    if args.subcmd in ("crash", "crash-decode"):
        return cmd_crash(args)
    if args.subcmd == "dfu":
        return cmd_dfu(args)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())

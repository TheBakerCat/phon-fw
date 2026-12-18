#!/usr/bin/env python3
"""Plug-and-play USB-C Serial Terminal & Ultra-Low-Latency PHDV Viewer for Phon S40 DOOM.

Zero external dependencies (POSIX termios + native macOS CoreGraphics 60 Hz key-state
polling + multi-threaded serial I/O + C-speed dirty-row/cell ANSI diffing).

Auto-detects the Haylou S40 USB CDC ACM serial port (`/dev/cu.usbmodem*` on macOS,
`/dev/ttyACM*` on Linux) and switches to fast 120x80 binary RLE ("PHDV", Mode 2) for
25-35 FPS gameplay (press `3` for full 240x160 hi-res PHDV, `0`/`1` for firmware ANSI).

Controls:
  Headphones : Turn head = Gyroscope Yaw Turn | VOL+ = Forward | VOL- = Back
               PWR / Right-Earcup Touch = Fire | ANC = Use / Open Doors
               Hold ANC + VOL- (2s) = Safe Rollback to Bluetooth Headset Bank
  Keyboard   : W/S or Up/Down = Move | A/D or Left/Right = Turn | Z/X = Strafe
               Space/F/LCtrl = Fire | E/Enter = Use | Tab/M = Automap | Esc/P = Menu
               0/1/2/3/V = Video Mode | G = Toggle Gyro | R = Zero Gyro | +/- = Volume
               Shift+Q = Safe Bank Rollback | Shift+U = USB MaskROM DFU | Ctrl+C = Exit
               (Physical key polling works in any keyboard layout; Russian ЙЦУКЕН
                command shortcuts are also translated automatically!)

SPDX-License-Identifier: BSD-3-Clause
"""

from __future__ import annotations

import argparse
import ctypes
import glob
import os
import select
import shutil
import signal
import struct
import sys
import termios
import threading
import time
import tty


# Transparent Russian ЙЦУКЕН -> ASCII mapping for single-shot command keys & TTY fallback
RU_TO_EN = {
    "ц": "w", "Ц": "W",
    "ы": "s", "Ы": "S",
    "ф": "a", "Ф": "A",
    "в": "d", "В": "D",
    "я": "z", "Я": "Z",
    "ч": "x", "Ч": "X",
    "у": "e", "У": "E",
    "а": "f", "А": "F",
    "о": "j", "О": "J",
    "л": "k", "Л": "K",
    "м": "v", "М": "V",
    "п": "g", "П": "G",
    "к": "r", "К": "R",
    "з": "p", "З": "P",
    "ь": "m", "Ь": "M",
    "й": "q", "Й": "Q",
    "г": "u", "Г": "U",
    "т": "n", "Т": "N",
    "х": "[", "ъ": "]",
    "б": ",", "ю": ".",
}

# DOOM KEYD_* bit positions (matches apps/doom/src/phon_doom_input.c)
KEYD_A      = 1   # Use / Open / Select
KEYD_B      = 2   # Fire
KEYD_L      = 3   # Strafe Left
KEYD_R      = 4   # Strafe Right
KEYD_UP     = 5   # Forward
KEYD_DOWN   = 6   # Backward
KEYD_LEFT   = 7   # Turn Left
KEYD_RIGHT  = 8   # Turn Right
KEYD_START  = 9   # Menu
KEYD_SELECT = 10  # Automap

# macOS CoreGraphics ANSI hardware keycodes (layout-independent!) -> DOOM key bit
MAC_KVK_TO_BIT: tuple[tuple[int, int], ...] = (
    (13,  1 << KEYD_UP),      # W
    (126, 1 << KEYD_UP),      # Up Arrow
    (1,   1 << KEYD_DOWN),    # S
    (125, 1 << KEYD_DOWN),    # Down Arrow
    (0,   1 << KEYD_LEFT),    # A
    (123, 1 << KEYD_LEFT),    # Left Arrow
    (2,   1 << KEYD_RIGHT),   # D
    (124, 1 << KEYD_RIGHT),   # Right Arrow
    (6,   1 << KEYD_L),       # Z (Strafe Left)
    (43,  1 << KEYD_L),       # , (Strafe Left)
    (7,   1 << KEYD_R),       # X (Strafe Right)
    (47,  1 << KEYD_R),       # . (Strafe Right)
    (49,  1 << KEYD_B),       # Space (Fire)
    (3,   1 << KEYD_B),       # F (Fire)
    (59,  1 << KEYD_B),       # Left Ctrl (Fire)
    (14,  1 << KEYD_A),       # E (Use)
    (36,  1 << KEYD_A),       # Return (Use/Confirm)
    (48,  1 << KEYD_SELECT),  # Tab (Automap)
    (46,  1 << KEYD_SELECT),  # M (Automap)
    (53,  1 << KEYD_START),   # Esc (Menu)
    (35,  1 << KEYD_START),   # P (Menu)
)

# Command keys still sent as 1-byte ASCII even while 60 Hz CG polling owns gameplay holds
CMD_ONLY_BYTES = set(b"0123vVgGrRnN+-=_[]QU")

# Zero-allocation RLE repeat blocks (indexed by palette byte 0..255)
RLE_REPEAT_LUT: tuple[bytes, ...] = tuple(bytes((i,)) * 128 for i in range(256))

HALF_BLOCK_UTF8 = b"\xe2\x96\x80"  # U+2580 UPPER HALF BLOCK
SPACE_BYTE = b" "


class MacKeyPoller:
    """Zero-dependency 60 Hz macOS CoreGraphics HID key-state poller."""

    def __init__(self, enabled: bool) -> None:
        self._fn = None
        if not enabled or sys.platform != "darwin":
            return
        try:
            cg = ctypes.CDLL("/System/Library/Frameworks/CoreGraphics.framework/CoreGraphics")
            fn = cg.CGEventSourceKeyState
            fn.argtypes = [ctypes.c_uint32, ctypes.c_uint16]
            fn.restype = ctypes.c_bool
            _ = fn(1, 0)
            self._fn = fn
        except Exception:
            self._fn = None

    @property
    def active(self) -> bool:
        return self._fn is not None

    def read_mask(self) -> int:
        fn = self._fn
        if fn is None:
            return 0
        mask = 0
        for kvk, bit in MAC_KVK_TO_BIT:
            if fn(1, kvk):
                mask |= bit
        return mask


def encode_key_mask_pkt(mask: int) -> bytes:
    """Encode 14-bit held-key bitmask as [0xFE, lo7, hi7] (never collides with 0xFE)."""
    return bytes((0xFE, mask & 0x7F, (mask >> 7) & 0x7F))


def find_default_port() -> str | None:
    for pat in ("/dev/cu.usbmodem*", "/dev/tty.usbmodem*", "/dev/ttyACM*", "/dev/ttyUSB*"):
        matches = sorted(glob.glob(pat))
        if matches:
            return matches[0]
    return None


def open_serial_fd(port: str, baud: int = 115200) -> int:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    speed = getattr(termios, f"B{baud}", termios.B115200)
    attrs[4] = speed
    attrs[5] = speed
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return fd


def translate_host_keys(raw: bytes, commands_only: bool) -> bytes:
    """Translate arrow ESC sequences and Russian UTF-8 letters into clean 1-byte DOOM keys."""
    raw = (
        raw.replace(b"\x1b[A", b"w")
        .replace(b"\x1b[B", b"s")
        .replace(b"\x1b[C", b"d")
        .replace(b"\x1b[D", b"a")
    )
    try:
        text = raw.decode("utf-8")
    except UnicodeDecodeError:
        return bytes(b for b in raw if (not commands_only or b in CMD_ONLY_BYTES))
    out = bytearray()
    for ch in text:
        mapped = RU_TO_EN.get(ch, ch)
        code = ord(mapped)
        if code < 128 and (not commands_only or code in CMD_ONLY_BYTES):
            out.append(code)
    return bytes(out)


def _rgb15_to_xterm256(c: int) -> int:
    r = ((c & 0x1F) * 255) // 31
    g = (((c >> 5) & 0x1F) * 255) // 31
    b = (((c >> 10) & 0x1F) * 255) // 31
    if abs(r - g) < 10 and abs(g - b) < 10:
        if r < 8:
            return 16
        if r > 248:
            return 231
        return 232 + ((r - 8) * 24) // 247
    return 16 + 36 * ((r * 5) // 255) + 6 * ((g * 5) // 255) + ((b * 5) // 255)


class AnsiDiffRenderer:
    """High-speed stateful ANSI terminal renderer with C-speed dirty-row/cell diffing.

    Cuts terminal stdout traffic by 60-85% and eliminates per-frame palette string
    allocations so macOS Terminal.app / iTerm2 / Ghostty stay stutter-free at 35 FPS.
    """

    def __init__(self, use_256: bool = False) -> None:
        self.use_256 = use_256
        self._term_cols = 120
        self._term_lines = 42
        self._geom_dirty = True

        self._last_src_w = 0
        self._last_src_h = 0
        self._dst_w = 0
        self._dst_h = 0
        self._dst_rows = 0
        self._xs: tuple[int, ...] = ()
        self._ys: tuple[int, ...] = ()
        self._is_identity = False

        self._pal_bytes: bytes = b""
        self._rgb_fg: tuple[bytes, ...] = ()
        self._rgb_bg: tuple[bytes, ...] = ()
        self._pal_vals: tuple[int, ...] = ()

        self._prev_fb: bytes = b""
        self._prev_pal_bytes: bytes = b""
        self._prev_top_rows: list[bytes] = []
        self._prev_bot_rows: list[bytes] = []
        self._prev_status: bytes = b""
        self._need_full = True

        self._pos_cache: dict[tuple[int, int], bytes] = {}
        self._ui_win_start = time.monotonic()
        self._ui_win_frames = 0
        self._ui_fps_x10 = 0
        self.refresh_terminal_size()

    def mark_resized(self) -> None:
        self._geom_dirty = True

    def reset_screen(self) -> None:
        self._need_full = True
        self._prev_status = b""

    def refresh_terminal_size(self) -> None:
        term = shutil.get_terminal_size(fallback=(120, 42))
        if term.columns != self._term_cols or term.lines != self._term_lines:
            self._term_cols = max(40, term.columns)
            self._term_lines = max(18, term.lines)
            self._need_full = True
        self._geom_dirty = False

    def _ensure_geometry(self, w: int, h: int) -> None:
        if self._geom_dirty:
            self.refresh_terminal_size()
        if not self._need_full and w == self._last_src_w and h == self._last_src_h:
            return
        max_cols = self._term_cols
        max_rows = max(16, self._term_lines - 1)
        dst_w = min(max_cols, max(w, 120))
        dst_h = min(max_rows * 2, max(h, 80))
        if dst_w * h > dst_h * w:
            dst_w = max(40, (dst_h * w) // h)
        else:
            dst_h = max(32, ((dst_w * h) // w) & ~1)
        dst_rows = dst_h // 2

        if (
            w != self._last_src_w
            or h != self._last_src_h
            or dst_w != self._dst_w
            or dst_h != self._dst_h
        ):
            self._last_src_w = w
            self._last_src_h = h
            self._dst_w = dst_w
            self._dst_h = dst_h
            self._dst_rows = dst_rows
            self._xs = tuple((x * w) // dst_w for x in range(dst_w))
            self._ys = tuple((y * h) // dst_h for y in range(dst_h))
            self._is_identity = (dst_w == w and dst_h == h)
            self._prev_top_rows = [b""] * dst_rows
            self._prev_bot_rows = [b""] * dst_rows
            self._need_full = True

    def _ensure_palette(self, pal_bytes: bytes) -> bool:
        if pal_bytes == self._pal_bytes:
            return False
        pal = struct.unpack("<256H", pal_bytes)
        if self.use_256:
            fg = tuple(f"\x1b[38;5;{_rgb15_to_xterm256(c)}m".encode("ascii") for c in pal)
            bg = tuple(f"\x1b[48;5;{_rgb15_to_xterm256(c)}m".encode("ascii") for c in pal)
        else:
            fg = tuple(
                f"\x1b[38;2;{((c & 0x1F) * 255) // 31};{(((c >> 5) & 0x1F) * 255) // 31};{(((c >> 10) & 0x1F) * 255) // 31}m".encode(
                    "ascii"
                )
                for c in pal
            )
            bg = tuple(
                f"\x1b[48;2;{((c & 0x1F) * 255) // 31};{(((c >> 5) & 0x1F) * 255) // 31};{(((c >> 10) & 0x1F) * 255) // 31}m".encode(
                    "ascii"
                )
                for c in pal
            )
        self._pal_bytes = pal_bytes
        self._pal_vals = pal
        self._rgb_fg = fg
        self._rgb_bg = bg
        return True

    def _move_cursor(self, row1: int, col1: int) -> bytes:
        key = (row1, col1)
        seq = self._pos_cache.get(key)
        if seq is None:
            seq = f"\x1b[{row1};{col1}H".encode("ascii")
            self._pos_cache[key] = seq
        return seq

    def render(
        self,
        w: int,
        h: int,
        fps_x10: int,
        vol_pct: int,
        flags: int,
        pal_bytes: bytes,
        fb: bytes,
        cg_active: bool,
        notice: str = "",
    ) -> bytes:
        self._ensure_geometry(w, h)
        pal_changed = self._ensure_palette(pal_bytes)

        self._ui_win_frames += 1
        now = time.monotonic()
        dt = now - self._ui_win_start
        if dt >= 0.5:
            self._ui_fps_x10 = int((self._ui_win_frames * 10.0) / dt)
            self._ui_win_frames = 0
            self._ui_win_start = now

        full = self._need_full or pal_changed
        dst_w = self._dst_w
        dst_rows = self._dst_rows
        rgb_fg = self._rgb_fg
        rgb_bg = self._rgb_bg
        is_id = self._is_identity
        xs = self._xs
        ys = self._ys
        prev_top_rows = self._prev_top_rows
        prev_bot_rows = self._prev_bot_rows

        out: list[bytes] = [b"\x1b[?2026h\x1b[?25l\x1b[?7l"]
        append = out.append
        if full:
            append(b"\x1b[H")

        last_fg = -1
        last_bg = -1

        for tr in range(dst_rows):
            if is_id:
                off_t = (tr * 2) * w
                off_b = off_t + w
                rt = fb[off_t : off_t + w]
                rb = fb[off_b : off_b + w]
            else:
                off_t = ys[tr * 2] * w
                off_b = ys[tr * 2 + 1] * w
                rt = bytes(fb[off_t + sx] for sx in xs)
                rb = bytes(fb[off_b + sx] for sx in xs)

            prt = prev_top_rows[tr]
            prb = prev_bot_rows[tr]

            if not full and rt == prt and rb == prb:
                continue

            prev_top_rows[tr] = rt
            prev_bot_rows[tr] = rb

            if full:
                if tr > 0:
                    append(b"\x1b[0m\x1b[K\r\n")
                    last_fg = -1
                    last_bg = -1
                for x in range(dst_w):
                    ct = rt[x]
                    cb = rb[x]
                    if ct == cb:
                        if cb != last_bg:
                            append(rgb_bg[cb])
                            last_bg = cb
                        append(SPACE_BYTE)
                    else:
                        if ct != last_fg:
                            append(rgb_fg[ct])
                            last_fg = ct
                        if cb != last_bg:
                            append(rgb_bg[cb])
                            last_bg = cb
                        append(HALF_BLOCK_UTF8)
                continue

            # Incremental dirty-cell diff within changed row (only cursor-jump across >= 3 unchanged cells)
            row1 = tr + 1
            cur_col = -1
            x = 0
            while x < dst_w:
                if rt[x] == prt[x] and rb[x] == prb[x]:
                    # Look ahead: if < 3 unchanged cells before next dirty cell, just paint through!
                    nxt = x + 1
                    while nxt < dst_w and (nxt - x) < 3 and rt[nxt] == prt[nxt] and rb[nxt] == prb[nxt]:
                        nxt += 1
                    if cur_col == x and nxt < dst_w and (nxt - x) < 3:
                        pass  # cheaper to keep emitting linearly than emit 8-byte CUP escape
                    else:
                        x = nxt
                        continue
                if cur_col != x:
                    append(self._move_cursor(row1, x + 1))
                ct = rt[x]
                cb = rb[x]
                if ct == cb:
                    if cb != last_bg:
                        append(rgb_bg[cb])
                        last_bg = cb
                    append(SPACE_BYTE)
                else:
                    if ct != last_fg:
                        append(rgb_fg[ct])
                        last_fg = ct
                    if cb != last_bg:
                        append(rgb_bg[cb])
                        last_bg = cb
                    append(HALF_BLOCK_UTF8)
                x += 1
                cur_col = x

        gyro_on = bool(flags & 1)
        bank_num = 2 if (flags & 2) else 1
        map_num = (flags >> 2) & 0x0F
        if map_num == 0:
            map_num = 1
        if notice:
            status_str = f" {notice} "
        else:
            ui_fps = self._ui_fps_x10 if self._ui_fps_x10 > 0 else fps_x10
            status_str = (
                f" S40 DOOM [B{bank_num} | E1M{map_num} | {w}x{h} | S40 {fps_x10 // 10}.{fps_x10 % 10} / "
                f"Mac {ui_fps // 10}.{ui_fps % 10} FPS | Vol {vol_pct}% | "
                f"Gyro:{'ON' if gyro_on else 'OFF'} | {'60Hz' if cg_active else 'TTY'}] "
                f"N:Map G:Gyro +/-:Vol 0-3:Mode Q:BT U:DFU "
            )
        status_bytes = status_str[: max(20, self._term_cols - 1)].encode("utf-8", errors="ignore")
        if full or status_bytes != self._prev_status:
            self._prev_status = status_bytes
            append(self._move_cursor(dst_rows + 1, 1))
            append(b"\x1b[0;30;47m")
            append(status_bytes)
            append(b"\x1b[0m\x1b[K")
            if full:
                append(b"\x1b[J")
        append(b"\x1b[?2026l")

        self._need_full = False
        return b"".join(out)


def extract_doom_notice(raw: bytes) -> str | None:
    """Capture human-readable `[DOOM] ...` status lines (e.g. bank rollback messages)."""
    idx = raw.find(b"[DOOM]")
    if idx < 0:
        return None
    end = raw.find(b"\n", idx)
    seg = raw[idx : end if end >= 0 else idx + 120]
    try:
        return seg.decode("utf-8", errors="ignore").strip()
    except Exception:
        return None


def try_consume_phdv(buf: bytearray) -> tuple[int, int, int, int, int, bytes, bytes] | None:
    """Parse one complete PHDV RLE packet from `buf`, leaving trailing bytes intact."""
    idx = buf.find(b"PHDV")
    if idx < 0:
        return None
    if idx > 0:
        del buf[:idx]
    if len(buf) < 12 + 512:
        return None
    w, h, fps_x10, vol_pct, flags = struct.unpack_from("<HHHBB", buf, 4)
    if (w, h) not in ((120, 80), (240, 160)):
        del buf[:4]
        return None
    expect = w * h
    pos = 12 + 512
    n = len(buf)
    fb = bytearray(expect)
    out_pos = 0
    repeat_lut = RLE_REPEAT_LUT
    while out_pos < expect:
        if pos >= n:
            return None
        tag = buf[pos]
        pos += 1
        if tag < 128:
            lit = tag + 1
            if pos + lit > n:
                return None
            if out_pos + lit > expect:
                del buf[:4]
                return None
            fb[out_pos : out_pos + lit] = buf[pos : pos + lit]
            pos += lit
            out_pos += lit
        else:
            run = 257 - tag
            if pos >= n:
                return None
            if out_pos + run > expect:
                del buf[:4]
                return None
            val = buf[pos]
            pos += 1
            fb[out_pos : out_pos + run] = repeat_lut[val][:run]
            out_pos += run

    # Verify 4-byte end-of-frame trailer "PHDE" so dropped USB chunks never paint garbage
    if pos + 4 > n:
        return None
    if buf[pos : pos + 4] != b"PHDE":
        del buf[:4]
        return None
    pos += 4

    pal_bytes = bytes(buf[12 : 12 + 512])
    del buf[:pos]
    return w, h, fps_x10, vol_pct, flags, pal_bytes, bytes(fb)


def write_serial_nowait(ser_fd: int, data: bytes) -> None:
    if not data:
        return
    try:
        os.write(ser_fd, data)
    except (BlockingIOError, OSError):
        pass


def write_all_stdout(data: bytes) -> None:
    """Write complete frame atomically to stdout fd without Python TextIO overhead."""
    mv = memoryview(data)
    written = 0
    total = len(data)
    while written < total:
        n = os.write(1, mv[written:])
        if n <= 0:
            break
        written += n


def main() -> int:
    ap = argparse.ArgumentParser(description="Phon S40 DOOM USB-C Serial Viewer")
    ap.add_argument("port", nargs="?", help="Serial device path (auto-detected if omitted)")
    ap.add_argument("--baud", type=int, default=115200, help="Serial baud (USB CDC ignores baud)")
    ap.add_argument(
        "--ansi",
        action="store_true",
        help="Stay in direct firmware ANSI mode instead of auto-selecting fast 120x80 PHDV",
    )
    ap.add_argument(
        "--hires",
        action="store_true",
        help="Start in full 240x160 hi-res PHDV (Mode 3) instead of fast 120x80 PHDV (Mode 2)",
    )
    ap.add_argument(
        "--256",
        dest="use_256",
        action="store_true",
        help="Emit compact 256-color ANSI escapes (extra smooth on macOS Terminal.app)",
    )
    ap.add_argument(
        "--no-cg",
        action="store_true",
        help="Disable macOS 60 Hz CoreGraphics physical held-key polling (use TTY keys only)",
    )
    args = ap.parse_args()

    port = args.port or find_default_port()
    if not port:
        print(
            "No Haylou S40 USB serial port found (/dev/cu.usbmodem* or /dev/ttyACM*).\n"
            "Connect the headphones over USB-C and pass the device path explicitly.",
            file=sys.stderr,
        )
        return 1

    poller = MacKeyPoller(enabled=not args.no_cg)
    init_mode_cmd = b"3" if args.hires else b"2"
    print(
        f"Connecting to Phon S40 DOOM on {port} "
        f"({'60Hz HID holds' if poller.active else 'TTY keys'}, Ctrl+C to exit)..."
    )
    ser_fd = open_serial_fd(port, args.baud)

    stdin_fd = sys.stdin.fileno()
    is_tty = os.isatty(stdin_fd)
    old_tty = termios.tcgetattr(stdin_fd) if is_tty else None
    renderer = AnsiDiffRenderer(use_256=args.use_256)

    def _on_winch(_signum: int, _frame: object) -> None:
        renderer.mark_resized()

    if hasattr(signal, "SIGWINCH"):
        signal.signal(signal.SIGWINCH, _on_winch)

    # Shared latest-frame state between Serial/Input thread and Terminal Painter loop
    state_lock = threading.Lock()
    frame_cond = threading.Condition(state_lock)
    stop_evt = threading.Event()
    shared: dict[str, object] = {
        "phdv": None,
        "raw_ansi": bytearray(),
        "notice": "",
        "notice_until": 0.0,
        "reset_renderer": False,
        "last_mask": 0,
    }

    def io_worker() -> None:
        cur_mode = 0 if args.ansi else (3 if args.hires else 2)
        want_phdv = cur_mode in (2, 3)
        phdv_active = want_phdv
        mode_cmd = b"3" if cur_mode == 3 else b"2"
        rx_buf = bytearray()
        last_phdv_req = 0.0
        last_mask = 0
        last_mask_tx = 0.0

        if want_phdv:
            write_serial_nowait(ser_fd, mode_cmd)
            last_phdv_req = time.monotonic()

        rlist = [ser_fd, stdin_fd] if is_tty else [ser_fd]

        while not stop_evt.is_set():
            try:
                ready, _, _ = select.select(rlist, [], [], 0.008)
            except (InterruptedError, OSError):
                continue
            now = time.monotonic()

            if poller.active:
                cur_mask = poller.read_mask()
                if cur_mask != last_mask or (cur_mask != 0 and (now - last_mask_tx) >= 0.14):
                    write_serial_nowait(ser_fd, encode_key_mask_pkt(cur_mask))
                    last_mask = cur_mask
                    last_mask_tx = now
                    shared["last_mask"] = last_mask

            if is_tty and stdin_fd in ready:
                try:
                    raw_keys = os.read(stdin_fd, 64)
                except OSError:
                    stop_evt.set()
                    break
                if not raw_keys or b"\x03" in raw_keys:
                    stop_evt.set()
                    break
                keys = translate_host_keys(raw_keys, commands_only=poller.active)
                mode_changed = False
                for kb in keys:
                    if kb in (ord("0"), ord("1"), ord("2"), ord("3")):
                        cur_mode = kb - ord("0")
                        mode_changed = True
                    elif kb in (ord("v"), ord("V")):
                        cur_mode = (cur_mode + 1) % 4
                        mode_changed = True
                if mode_changed:
                    want_phdv = cur_mode in (2, 3)
                    phdv_active = want_phdv
                    if cur_mode in (2, 3):
                        mode_cmd = b"3" if cur_mode == 3 else b"2"
                    rx_buf.clear()
                    with frame_cond:
                        if not want_phdv:
                            shared["phdv"] = None
                        shared["reset_renderer"] = True
                if keys:
                    write_serial_nowait(ser_fd, keys)

            if ser_fd in ready:
                try:
                    chunk = os.read(ser_fd, 65536)
                except BlockingIOError:
                    chunk = b""
                except OSError:
                    stop_evt.set()
                    break
                if not chunk:
                    time.sleep(0.002)
                    continue

                if b"[DOOM]" in chunk:
                    msg = extract_doom_notice(chunk)
                    if msg:
                        with frame_cond:
                            shared["notice"] = msg
                            shared["notice_until"] = now + 4.0

                if phdv_active or b"PHDV" in chunk:
                    rx_buf.extend(chunk)
                    if b"PHDV" in rx_buf:
                        phdv_active = True
                    if want_phdv and b"PHDV" not in rx_buf:
                        if (now - last_phdv_req) >= 0.8:
                            write_serial_nowait(ser_fd, mode_cmd)
                            last_phdv_req = now
                        if len(rx_buf) > 16384:
                            del rx_buf[:-16]
                        continue

                    latest_pkt = None
                    while True:
                        pkt = try_consume_phdv(rx_buf)
                        if pkt is None:
                            if len(rx_buf) > 131072:
                                rx_buf.clear()
                            break
                        latest_pkt = pkt
                    if latest_pkt is not None:
                        with frame_cond:
                            shared["phdv"] = latest_pkt
                            frame_cond.notify()
                    continue

                with frame_cond:
                    raw_ansi: bytearray = shared["raw_ansi"]  # type: ignore[assignment]
                    raw_ansi.extend(chunk)
                    frame_cond.notify()

        with frame_cond:
            frame_cond.notify_all()

    worker = threading.Thread(target=io_worker, name="doom-serial-io", daemon=True)

    try:
        if is_tty:
            tty.setraw(stdin_fd)
        write_all_stdout(b"\x1b[2J\x1b[H\x1b[?25l\x1b[?7l")
        worker.start()

        while not stop_evt.is_set():
            with frame_cond:
                while (
                    not stop_evt.is_set()
                    and shared["phdv"] is None
                    and not shared["raw_ansi"]
                ):
                    frame_cond.wait(timeout=0.05)
                if stop_evt.is_set():
                    break
                if shared["reset_renderer"]:
                    renderer.reset_screen()
                    shared["reset_renderer"] = False
                pkt = shared["phdv"]
                shared["phdv"] = None
                raw_ansi_buf: bytearray = shared["raw_ansi"]  # type: ignore[assignment]
                raw_out = bytes(raw_ansi_buf) if raw_ansi_buf else b""
                raw_ansi_buf.clear()
                notice = str(shared["notice"]) if time.monotonic() < float(shared["notice_until"]) else ""

            if pkt is not None:
                ansi = renderer.render(*pkt, cg_active=poller.active, notice=notice)  # type: ignore[misc]
                write_all_stdout(ansi)
            elif raw_out:
                write_all_stdout(raw_out)
    except KeyboardInterrupt:
        stop_evt.set()
    finally:
        stop_evt.set()
        worker.join(timeout=0.5)
        if poller.active and shared["last_mask"]:
            write_serial_nowait(ser_fd, encode_key_mask_pkt(0))
        if old_tty is not None:
            termios.tcsetattr(stdin_fd, termios.TCSADRAIN, old_tty)
        os.close(ser_fd)
        write_all_stdout(b"\x1b[0m\x1b[?7h\x1b[?25h\x1b[?2026l\r\n")
        final_notice = str(shared["notice"])
        if final_notice:
            write_all_stdout((final_notice + "\r\n").encode("utf-8", errors="ignore"))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

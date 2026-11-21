#!/usr/bin/env python3
"""Host-side LDAC framing and PCM comparison tools; this is not a decoder.

Frame header fields agree with the Sony encoder's published frame packing:
https://android.googlesource.com/platform/external/libldac/+/94704431a4da8fbf32cb7c2f964d7aeb140300b9/src/pack_ldac.c
This tool accepts a raw concatenation of complete LDAC frames, or one complete
unfragmented A2DP LDAC media payload (including its one-byte media header).
It does not accept RTP, HCI or btsnoop data directly.
For Android H4 btsnoop captures use ldac_capture.py to extract frames first.
"""

from __future__ import annotations

import argparse
import json
import math
import struct
import sys
from dataclasses import asdict, dataclass
from pathlib import Path

RATES = (44100, 48000, 88200, 96000)
CHANNELS = ("mono", "dual", "stereo")


class FormatError(ValueError):
    """Input does not match the supported framing or PCM representation."""


class BitReader:
    """Bounded MSB-first reader for LDAC fields, independent of input alignment."""

    def __init__(self, data: bytes):
        self.data = data
        self.position = 0

    def read(self, width: int) -> int:
        if width < 1 or width > 32:
            raise FormatError("bit-field width must be 1..32")
        if self.position + width > len(self.data) * 8:
            raise FormatError("truncated bit field")
        value = 0
        for bit in range(self.position, self.position + width):
            value = (value << 1) | ((self.data[bit // 8] >> (7 - bit % 8)) & 1)
        self.position += width
        return value

    def read_signed(self, width: int) -> int:
        value = self.read(width)
        return value - (1 << width) if value & (1 << (width - 1)) else value


@dataclass(frozen=True)
class FrameHeader:
    sample_rate_hz: int
    channel_mode: str
    payload_bytes: int
    status: int

    @property
    def frame_bytes(self) -> int:
        return self.payload_bytes + 3

    @property
    def samples_per_channel(self) -> int:
        return 128 if self.sample_rate_hz <= 48000 else 256


def parse_header(data: bytes, offset: int = 0) -> FrameHeader:
    if offset < 0 or len(data) - offset < 3:
        raise FormatError(f"truncated frame header at offset {offset}")
    bits = BitReader(data[offset:offset + 3])
    if bits.read(8) != 0xAA:
        raise FormatError(f"invalid syncword at offset {offset}")
    rate_id = bits.read(3)
    channel_id = bits.read(2)
    payload_bytes = bits.read(9) + 1
    status = bits.read(2)
    if rate_id >= len(RATES):
        raise FormatError(f"unsupported sample-rate index {rate_id} at offset {offset}")
    if channel_id >= len(CHANNELS):
        raise FormatError(f"reserved channel index {channel_id} at offset {offset}")
    return FrameHeader(RATES[rate_id], CHANNELS[channel_id], payload_bytes, status)


def parse_frames(data: bytes) -> list[FrameHeader]:
    """Check frame boundaries, not compressed audio or decoder conformance."""
    if not data:
        raise FormatError("empty frame stream")
    frames = []
    offset = 0
    while offset < len(data):
        header = parse_header(data, offset)
        if header.frame_bytes > len(data) - offset:
            raise FormatError(f"truncated frame payload at offset {offset}")
        frames.append(header)
        offset += header.frame_bytes
    return frames


def parse_a2dp_payload(data: bytes) -> list[FrameHeader]:
    if not data:
        raise FormatError("empty A2DP payload")
    media_header = data[0]
    if media_header & 0xF0:
        raise FormatError("fragmented or reserved A2DP media header is unsupported")
    frame_count = media_header & 0x0F
    if frame_count == 0:
        raise FormatError("A2DP frame count is zero")
    frames = parse_frames(data[1:])
    if len(frames) != frame_count:
        raise FormatError(f"A2DP header declares {frame_count} frames, got {len(frames)}")
    return frames


def pcm_samples(data: bytes, width: int, channels: int) -> list[int]:
    if width not in (16, 24, 32) or channels not in (1, 2):
        raise FormatError("PCM width or channel count is unsupported")
    sample_bytes = width // 8
    if len(data) % (sample_bytes * channels):
        raise FormatError("PCM ends in a partial interleaved frame")
    if width == 24:
        return [int.from_bytes(data[i:i + 3], "little", signed=True)
                for i in range(0, len(data), 3)]
    code = "<h" if width == 16 else "<i"
    return [value[0] for value in struct.iter_unpack(code, data)]


def compare_pcm(reference: bytes, candidate: bytes, width: int, channels: int,
                tolerance: int = 0) -> dict[str, int | float | bool]:
    if tolerance < 0:
        raise FormatError("tolerance must be nonnegative")
    expected = pcm_samples(reference, width, channels)
    actual = pcm_samples(candidate, width, channels)
    if not expected or len(expected) != len(actual):
        raise FormatError("PCM inputs must contain the same nonzero number of samples")
    differences = [abs(a - b) for a, b in zip(expected, actual)]
    max_error = max(differences)
    return {
        "samples": len(expected),
        "frames": len(expected) // channels,
        "unequal_samples": sum(d != 0 for d in differences),
        "max_error_lsb": max_error,
        "rmse_lsb": math.sqrt(sum(d * d for d in differences) / len(differences)),
        "tolerance_lsb": tolerance,
        "matches": max_error <= tolerance,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    inspect = commands.add_parser("inspect", help="inspect complete LDAC frames")
    inspect.add_argument("input", type=Path)
    inspect.add_argument("--a2dp", action="store_true", help="input includes A2DP media header")
    compare = commands.add_parser("compare-pcm", help="compare interleaved signed little-endian PCM")
    compare.add_argument("reference", type=Path)
    compare.add_argument("candidate", type=Path)
    compare.add_argument("--width", type=int, choices=(16, 24, 32), required=True)
    compare.add_argument("--channels", type=int, choices=(1, 2), required=True)
    compare.add_argument("--tolerance", type=int, default=0, help="maximum sample error in LSB")
    decode = commands.add_parser("decode-ldac", help="decode raw LDAC frames to 24-bit LE PCM")
    decode.add_argument("input", type=Path)
    decode.add_argument("output", type=Path)
    args = parser.parse_args(argv)
    try:
        if args.command == "inspect":
            data = args.input.read_bytes()
            frames = parse_a2dp_payload(data) if args.a2dp else parse_frames(data)
            report = [dict(asdict(f), frame_bytes=f.frame_bytes,
                           samples_per_channel=f.samples_per_channel) for f in frames]
            print(json.dumps({"frame_count": len(frames), "frames": report}, indent=2))
            return 0
        if args.command == "decode-ldac":
            from ldac_payload import decode_frames

            header, pcm_bytes = decode_frames(args.input.read_bytes())
            args.output.write_bytes(pcm_bytes)
            channels = 1 if header.channel_mode == "mono" else 2
            print(json.dumps({
                "sample_rate_hz": header.sample_rate_hz,
                "channels": channels,
                "pcm_bytes": len(pcm_bytes),
                "frames": len(pcm_bytes) // (3 * channels),
            }, indent=2))
            return 0
        result = compare_pcm(args.reference.read_bytes(), args.candidate.read_bytes(),
                             args.width, args.channels, args.tolerance)
        print(json.dumps(result, indent=2))
        return 0 if result["matches"] else 1
    except (OSError, FormatError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())

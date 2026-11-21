#!/usr/bin/env python3
"""Inspect the first audio-block prefix of one complete LDAC frame.

The bit layout and band-to-quantization-unit mapping were checked against the
BR50 decoder's unpack_audio_block_ldac and its linked ga_nqus_ldac table. This
only reads metadata before scale factors and spectrum. It does not decode PCM.
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict, dataclass
from pathlib import Path

from ldac_lab import BitReader, FormatError, parse_header

# Indices 0 and 1 are unreachable because the bitstream encodes nbands - 2.
QUANTIZATION_UNITS = (0, 4, 8, 10, 12, 14, 16, 18, 20, 22, 24, 25, 26, 28, 30, 32, 34)


@dataclass(frozen=True)
class BlockPrefix:
    channels: int
    band_count: int
    quantization_units: int
    extension_present: bool
    extension_mode: int | None
    extension_lengths_bits: tuple[int, ...]
    gradient_mode: int
    prefix_bits: int


def parse_block_prefix(reader: BitReader, channels: int) -> BlockPrefix:
    """Parse one block at the current bit position and leave the reader after its prefix.

    The vendor BR50 table supports indices 0..16. The four-bit encoding can
    yield 17 bands; its table access is outside that range and is rejected here.
    Extension payloads are skipped without interpreting their meaning.
    """
    if channels not in (1, 2):
        raise FormatError("LDAC block must contain one or two channels")
    start = reader.position
    bands = reader.read(4) + 2
    if bands >= len(QUANTIZATION_UNITS):
        raise FormatError("LDAC band count exceeds the BR50 quantization-unit table")
    extension_present = bool(reader.read(1))
    extension_mode = reader.read(2) if extension_present else None
    lengths: list[int] = []
    if extension_mode == 3:
        for _ in range(channels):
            length = reader.read(7)
            lengths.append(length)
            # BitReader supports up to 32 bits per read. Preserve its bounds
            # check and avoid materializing up to 127 unused bits.
            while length:
                width = min(length, 32)
                reader.read(width)
                length -= width
    gradient_mode = reader.read(2)
    return BlockPrefix(channels, bands, QUANTIZATION_UNITS[bands], extension_present,
                       extension_mode, tuple(lengths), gradient_mode, reader.position - start)


def parse_first_block(frame: bytes) -> BlockPrefix:
    header = parse_header(frame)
    if len(frame) != header.frame_bytes:
        raise FormatError("expected exactly one complete LDAC frame")
    # Mono and dual-mono modes start with a one-channel block. Stereo
    # starts with a two-channel block; later block locations need full decode.
    channels = 2 if header.channel_mode == "stereo" else 1
    return parse_block_prefix(BitReader(frame[3:]), channels)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("frame", type=Path, help="one complete LDAC frame")
    args = parser.parse_args(argv)
    try:
        prefix = parse_first_block(args.frame.read_bytes())
        print(json.dumps(asdict(prefix), indent=2))
        return 0
    except (OSError, FormatError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())

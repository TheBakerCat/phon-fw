#!/usr/bin/env python3
"""Clean-room LDAC payload parser and frame decoder matching BR50 frame layout.

Supports both first-block metadata inspection (parse_block_prefix / parse_first_block)
and complete LDAC audio block + IMDCT/OLA decoding to signed 24-bit (Q23) PCM.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import asdict, dataclass
from pathlib import Path

from ldac_lab import BitReader, FormatError, FrameHeader, parse_frames, parse_header

# Indices 0 and 1 are unreachable because the bitstream encodes nbands - 2.
QUANTIZATION_UNITS = (0, 4, 8, 10, 12, 14, 16, 18, 20, 22, 24, 25, 26, 28, 30, 32, 34)
BAND_STARTS = (0, 2, 4, 6, 8, 10, 12, 14, 16, 20, 24, 28, 32, 36, 40, 44, 48, 52, 56, 60,
               64, 72, 80, 88, 96, 112, 128, 144, 160, 176, 192, 208, 224, 240, 256)
SAMPLES_PER_QU = (2, 2, 2, 2, 2, 2, 2, 2, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4,
                  8, 8, 8, 8, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16)
WORD_LENGTHS = (0, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16)
MAX_BANDS_BY_RATE = {44100: 12, 48000: 12, 88200: 16, 96000: 16}
DE_2DIM = (0, 1, 2, 4, 6, 8, 9, 10)
GA_IQF = (-2147483648, 1431655765, 613566757, 286331153, 138547332, 68174084, 33818640,
          16843009, 8405024, 4198404, 2098177, 1048832, 524352, 262160, 131076, 65537)
GA_RSF_15 = 32769

# Symmetric gradient resampling rows (0 <= k <= r // 2; upper half is 256 - row[r - k]).
GRAD_HALF = (
    128, 31, 17, 128, 12, 69, 10, 43, 128, 9, 31, 87, 8, 24, 62, 128, 8, 19, 47, 97,
    7, 17, 37, 75, 128, 7, 15, 31, 59, 103, 7, 13, 26, 48, 83, 128, 6, 12, 23, 41,
    69, 107, 6, 11, 20, 35, 58, 90, 128, 6, 11, 18, 31, 49, 76, 110, 6, 10, 17, 27,
    43, 66, 95, 128, 6, 10, 15, 24, 38, 57, 82, 112, 6, 9, 14, 22, 34, 50, 72, 98,
    128, 6, 9, 13, 20, 31, 45, 63, 87, 114, 6, 9, 13, 19, 28, 40, 56, 77, 101, 128,
    6, 8, 12, 18, 26, 36, 51, 69, 91, 115, 6, 8, 12, 17, 24, 33, 46, 62, 81, 104,
    128, 6, 8, 11, 16, 22, 31, 42, 56, 74, 94, 116, 5, 8, 11, 15, 21, 28, 38, 51,
    67, 85, 106, 128, 5, 8, 10, 14, 19, 26, 35, 47, 61, 78, 97, 117, 5, 7, 10, 14,
    18, 25, 33, 43, 56, 71, 88, 108, 128, 5, 7, 10, 13, 17, 23, 31, 40, 51, 65, 81,
    99, 118, 5, 7, 9, 13, 17, 22, 29, 37, 47, 60, 75, 91, 109, 128, 5, 7, 9, 12,
    16, 21, 27, 35, 44, 55, 69, 84, 101, 119, 5, 7, 9, 12, 15, 20, 25, 32, 41, 51,
    64, 78, 94, 110, 128, 5, 7, 9, 11, 15, 19, 24, 31, 38, 48, 59, 72, 87, 103, 119,
    5, 7, 9, 11, 14, 18, 23, 29, 36, 45, 55, 67, 81, 96, 112, 128, 5, 7, 8, 11,
    14, 17, 22, 27, 34, 42, 52, 63, 75, 89, 104, 120, 5, 7, 8, 11, 13, 17, 21, 26,
    32, 40, 48, 59, 70, 83, 98, 113, 128, 5, 7, 8, 10, 13, 16, 20, 25, 31, 37, 46,
    55, 66, 78, 91, 106, 120, 5, 6, 8, 10, 12, 15, 19, 24, 29, 35, 43, 52, 62, 73,
    86, 99, 113, 128, 5, 6, 8, 10, 12, 15, 18, 23, 28, 34, 41, 49, 58, 69, 81, 93,
    107, 121, 5, 6, 8, 10, 12, 15, 18, 22, 26, 32, 39, 46, 55, 65, 76, 88, 101, 114,
    128, 5, 6, 8, 9, 12, 14, 17, 21, 25, 31, 37, 44, 52, 61, 72, 83, 95, 108, 121,
    5, 6, 8, 9, 11, 14, 17, 20, 24, 29, 35, 42, 49, 58, 68, 78, 90, 102, 115, 128,
    5, 6, 8, 9, 11, 13, 16, 19, 23, 28, 33, 40, 47, 55, 64, 74, 85, 97, 109, 122,
    5, 6, 7, 9, 11, 13, 16, 19, 22, 27, 32, 38, 44, 52, 61, 70, 80, 92, 103, 116,
    128, 5, 6, 7, 9, 11, 13, 15, 18, 22, 26, 31, 36, 42, 49, 58, 66, 76, 87, 98,
    110, 122, 5, 6, 7, 9, 10, 12, 15, 18, 21, 25, 29, 34, 40, 47, 55, 63, 72, 82,
    93, 104, 116, 128, 5, 6, 7, 9, 10, 12, 14, 17, 20, 24, 28, 33, 39, 45, 52, 60,
    69, 78, 89, 99, 111, 122, 5, 6, 7, 8, 10, 12, 14, 17, 20, 23, 27, 32, 37, 43,
    50, 57, 66, 75, 84, 95, 105, 117, 128, 5, 6, 7, 8, 10, 12, 14, 16, 19, 22, 26,
    31, 36, 41, 48, 55, 62, 71, 80, 90, 101, 111, 122, 5, 6, 7, 8, 10, 11, 13, 16,
    18, 22, 25, 29, 34, 39, 45, 52, 60, 68, 77, 86, 96, 106, 117, 128, 5, 6, 7, 8,
    10, 11, 13, 15, 18, 21, 24, 28, 33, 38, 44, 50, 57, 65, 73, 82, 92, 102, 112, 123,
    5, 6, 7, 8, 9, 11, 13, 15, 17, 20, 24, 27, 32, 36, 42, 48, 55, 62, 70, 78,
    88, 97, 107, 118, 128, 5, 6, 7, 8, 9, 11, 13, 15, 17, 20, 23, 26, 31, 35, 40,
    46, 52, 59, 67, 75, 84, 93, 103, 113, 123,
)
SFC_WEIGHTS = (
    (1, 0, 0, 1, 1, 1, 2, 2, 2, 2, 2, 2, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 8),
    (0, 1, 1, 2, 3, 4, 4, 4, 4, 5, 6, 6, 6, 6, 6, 7, 7, 7, 7, 7, 7, 7, 8, 8, 8, 9, 10, 10, 11, 11, 12, 12, 12, 12),
    (0, 1, 1, 2, 3, 3, 3, 3, 3, 4, 4, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 6, 6, 6, 7, 8, 9, 9, 10, 10, 11, 11, 11),
    (0, 1, 3, 4, 5, 5, 6, 6, 6, 6, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 8, 8, 8, 8, 9, 9, 9, 10, 10, 10, 10),
    (0, 1, 3, 4, 5, 5, 6, 7, 7, 8, 8, 9, 9, 10, 10, 10, 10, 11, 11, 11, 11, 11, 11, 12, 12, 12, 12, 12, 12, 13, 13, 13, 13, 13),
    (1, 0, 1, 2, 2, 3, 3, 4, 4, 5, 6, 7, 7, 8, 8, 8, 9, 9, 9, 9, 9, 10, 10, 10, 10, 10, 10, 10, 11, 11, 11, 11, 11, 11),
    (0, 0, 1, 1, 2, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 5, 5, 6, 7, 7, 7, 8, 9, 9, 9, 9),
    (0, 0, 1, 2, 3, 4, 4, 5, 5, 6, 7, 7, 8, 8, 8, 8, 9, 9, 9, 9, 9, 10, 10, 10, 10, 11, 11, 11, 11, 12, 12, 12, 12, 12),
)
SF0_HUFF = (
    ((2, 0, 0), (2, 1, 1), (2, 2, 7), (3, 6, 6), (4, 14, 2), (5, 30, 5), (6, 62, 3), (6, 63, 4)),
    ((2, 1, 0), (2, 2, 1), (2, 3, 15), (4, 0, 2), (4, 1, 14), (5, 6, 3), (5, 5, 13), (6, 15, 4),
     (6, 14, 12), (7, 19, 5), (8, 35, 6), (8, 36, 7), (8, 37, 8), (8, 34, 9), (8, 33, 10), (8, 32, 11)),
    ((2, 2, 0), (3, 1, 1), (3, 7, 2), (3, 0, 31), (4, 13, 3), (4, 5, 30), (5, 12, 4), (5, 24, 5),
     (5, 25, 28), (5, 9, 29), (6, 27, 6), (6, 29, 27), (7, 33, 7), (7, 63, 8), (7, 56, 25),
     (7, 32, 26), (8, 106, 9), (8, 107, 10), (8, 104, 11), (8, 115, 12), (8, 121, 13), (8, 124, 14),
     (8, 125, 15), (8, 122, 16), (8, 123, 17), (8, 120, 18), (8, 114, 19), (8, 68, 20), (8, 69, 21),
     (8, 71, 22), (8, 70, 23), (8, 105, 24)),
    ((3, 0, 0), (3, 1, 1), (4, 4, 2), (4, 5, 3), (4, 6, 61), (4, 7, 62), (4, 8, 63), (5, 18, 4),
     (5, 19, 5), (5, 20, 58), (5, 21, 59), (5, 22, 60), (6, 46, 6), (6, 47, 7), (6, 48, 8),
     (6, 49, 56), (6, 50, 57), (7, 102, 9), (7, 103, 10), (7, 104, 53), (7, 105, 54), (7, 106, 55),
     (8, 214, 11), (8, 215, 12), (8, 216, 13), (8, 217, 14), (8, 218, 15), (8, 219, 16),
     (8, 220, 17), (8, 221, 18), (8, 222, 19), (8, 223, 20), (8, 224, 21), (8, 225, 22),
     (8, 226, 23), (8, 227, 24), (8, 228, 25), (8, 229, 26), (8, 230, 27), (8, 231, 28),
     (8, 232, 29), (8, 233, 30), (8, 234, 31), (8, 235, 32), (8, 236, 33), (8, 237, 34),
     (8, 238, 35), (8, 239, 36), (8, 240, 37), (8, 241, 38), (8, 242, 39), (8, 243, 40),
     (8, 244, 41), (8, 245, 42), (8, 246, 43), (8, 247, 44), (8, 248, 45), (8, 249, 46),
     (8, 250, 47), (8, 251, 48), (8, 252, 49), (8, 253, 50), (8, 254, 51), (8, 255, 52)),
)
SF1_HUFF = (
    ((1, 0, 0), (2, 3, 1), (2, 2, 3)),
    ((1, 1, 0), (2, 1, 7), (3, 0, 1), (4, 3, 6), (5, 4, 2), (6, 11, 3), (6, 10, 5)),
    ((1, 1, 0), (3, 1, 1), (3, 0, 15), (4, 4, 2), (4, 6, 14), (5, 14, 3), (5, 15, 4), (6, 21, 12),
     (6, 20, 13), (7, 44, 5), (7, 47, 11), (8, 90, 6), (8, 93, 7), (8, 92, 9), (8, 91, 10)),
    ((3, 0, 0), (3, 5, 1), (3, 7, 31), (4, 7, 2), (4, 12, 3), (4, 4, 4), (4, 2, 5), (4, 3, 6),
     (4, 5, 7), (4, 9, 8), (5, 16, 9), (6, 35, 10), (6, 26, 30), (7, 51, 11), (7, 54, 12),
     (7, 110, 13), (7, 111, 20), (7, 109, 21), (7, 108, 22), (7, 107, 23), (7, 106, 24),
     (7, 104, 25), (7, 105, 26), (7, 69, 27), (7, 68, 28), (7, 55, 29), (8, 96, 14),
     (8, 101, 15), (8, 98, 16), (8, 97, 17), (8, 99, 18), (8, 100, 19)),
)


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


@dataclass(frozen=True)
class DecodedChannel:
    idsf: tuple[int, ...]
    idwl1: tuple[int, ...]
    idwl2: tuple[int, ...]
    spectrum_q31: tuple[int, ...]


@dataclass(frozen=True)
class DecodedBlock:
    prefix: BlockPrefix
    grad_qu_l: int
    grad_qu_h: int
    grad_os_l: int
    grad_os_h: int
    nadjqus: int
    gradient: tuple[int, ...]
    channels: tuple[DecodedChannel, ...]


def parse_block_prefix(reader: BitReader, channels: int) -> BlockPrefix:
    """Parse one block header prefix and advance the reader past gradient_mode."""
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
    channels = 2 if header.channel_mode == "stereo" else 1
    return parse_block_prefix(BitReader(frame[3:]), channels)


def _resamp_grad(row: int, col: int) -> int:
    offset = ((row + 1) >> 1) * ((row >> 1) + 1)
    if col <= (row >> 1):
        return GRAD_HALF[offset + col]
    return 256 - GRAD_HALF[offset + (row - col)]


def _decode_huffman(reader: BitReader, table: tuple[tuple[int, int, int], ...]) -> int:
    bits = 0
    length = 0
    idx = 0
    while idx < len(table):
        length += 1
        bits = (bits << 1) | reader.read(1)
        while idx < len(table) and table[idx][0] < length:
            idx += 1
        while idx < len(table) and table[idx][0] == length:
            if table[idx][1] == bits:
                return table[idx][2]
            idx += 1
    raise FormatError("invalid LDAC Huffman code")


def _compute_gradient(grad_mode: int, qu_l: int, qu_h: int,
                      os_l: int, os_h: int, nqus: int) -> list[int]:
    grad = [-os_l if q < qu_h else -os_h for q in range(nqus)]
    if qu_h > qu_l:
        row = qu_h - qu_l - 1
        it = os_h - os_l
        end = min(qu_h, nqus)
        if it > 0:
            for q in range(qu_l, end):
                grad[q] += -1 - ((_resamp_grad(row, q - qu_l) * (it - 1)) >> 8)
        elif it < 0:
            for q in range(qu_l, end):
                grad[q] += 1 + ((_resamp_grad(row, q - qu_l) * (-1 - it)) >> 8)
    return grad


def _unpack_scale_factors(reader: BitReader, ch_idx: int, nqus: int,
                          ch0_idsf: list[int] | None) -> list[int]:
    sfc_mode = reader.read(1)
    idsf: list[int] = [0] * nqus
    if sfc_mode == 0:
        bitlen = reader.read(2) + 3
        offset = reader.read(5)
        wgt = SFC_WEIGHTS[reader.read(3)]
        table = SF0_HUFF[bitlen - 3]
        mask = (1 << bitlen) - 1
        val = offset + reader.read(bitlen)
        idsf[0] = val - wgt[0]
        for q in range(1, nqus):
            val += _decode_huffman(reader, table)
            if val > offset + mask:
                val -= (1 << bitlen)
            idsf[q] = val - wgt[q]
    elif ch_idx == 0:
        bitlen = reader.read(2) + 2
        if bitlen > 4:
            for q in range(nqus):
                idsf[q] = reader.read(5)
        else:
            offset = reader.read(5)
            wgt = SFC_WEIGHTS[reader.read(3)]
            for q in range(nqus):
                idsf[q] = offset + reader.read(bitlen) - wgt[q]
    else:
        assert ch0_idsf is not None
        bitlen = reader.read(2) + 2
        table = SF1_HUFF[bitlen - 2]
        sign_bit = 1 << (bitlen - 1)
        mask = (1 << bitlen) - 1
        for q in range(nqus):
            u = _decode_huffman(reader, table) & mask
            delta = u - (1 << bitlen) if (u & sign_bit) else u
            idsf[q] = (ch0_idsf[q] + delta) & 31
    for q, val in enumerate(idsf):
        if val < 0 or val > 31:
            raise FormatError(f"decoded scale factor out of 0..31 at qu {q}: {val}")
    return idsf


def _allocate_word_lengths(grad_mode: int, grad: list[int], nadjqus: int,
                           idsf: list[int], nqus: int) -> tuple[list[int], list[int]]:
    addwl = [0] * nqus
    if grad_mode != 0:
        for q in range(1, nqus):
            d = idsf[q] - idsf[q - 1]
            ad = abs(d)
            inc = 5 if ad > 5 else (ad - 1 if ad >= 2 else 0)
            if d > 0:
                addwl[q] += inc
            else:
                addwl[q - 1] += inc
    idwl1 = [0] * nqus
    idwl2 = [0] * nqus
    for q in range(nqus):
        s = idsf[q] + grad[q] + (addwl[q] if grad_mode != 0 else 0)
        if grad_mode == 1 and s > 0:
            tmp = s >> 1
        elif grad_mode == 2 and s > 0:
            tmp = (s * 3) >> 3
        elif grad_mode == 3 and s > 0:
            tmp = s >> 2
        else:
            tmp = s
        tmp = max(tmp, 1) + (1 if q < nadjqus else 0)
        if tmp > 15:
            idwl1[q] = 15
            idwl2[q] = min(tmp - 15, 15)
        else:
            idwl1[q] = tmp
    return idwl1, idwl2


def _unpack_channel_spectrum(reader: BitReader, nqus: int, idsf: list[int],
                             idwl1: list[int], idwl2: list[int],
                             framesmpls: int) -> list[int]:
    qspec = [0] * framesmpls
    for q in range(nqus):
        start, stop = BAND_STARTS[q], BAND_STARTS[q + 1]
        nsps = SAMPLES_PER_QU[q]
        wl_idx = idwl1[q]
        if wl_idx == 1:
            if nsps == 2:
                code = reader.read(3)
                v = DE_2DIM[code]
                qspec[start] = (v >> 2) - 1
                qspec[start + 1] = (v & 3) - 1
            else:
                for pos in range(start, stop, 4):
                    idx = reader.read(7)
                    if idx > 80:
                        raise FormatError(f"4D LDAC spectrum index out of range: {idx}")
                    qspec[pos] = (idx // 27) % 3 - 1
                    qspec[pos + 1] = (idx // 9) % 3 - 1
                    qspec[pos + 2] = (idx // 3) % 3 - 1
                    qspec[pos + 3] = idx % 3 - 1
        elif wl_idx > 1:
            bits = WORD_LENGTHS[wl_idx]
            for pos in range(start, stop):
                qspec[pos] = reader.read_signed(bits)

    rspec = [0] * framesmpls
    for q in range(nqus):
        if idwl2[q] > 0:
            bits = WORD_LENGTHS[idwl2[q]]
            for pos in range(BAND_STARTS[q], BAND_STARTS[q + 1]):
                rspec[pos] = reader.read_signed(bits)

    spec = [0] * framesmpls
    for q in range(nqus):
        sf = idsf[q]
        shift1 = 31 - sf
        iqf1 = GA_IQF[idwl1[q]]
        iqf2 = GA_IQF[idwl2[q]] if idwl2[q] > 0 else 0
        shift2 = 62 - sf
        for pos in range(BAND_STARTS[q], BAND_STARTS[q + 1]):
            prod1 = qspec[pos] * iqf1
            val = (prod1 >> shift1) if shift1 >= 0 else (prod1 << (-shift1))
            if iqf2:
                r32 = (rspec[pos] * iqf2) & 0xFFFFFFFF
                if r32 & 0x80000000:
                    r32 -= 0x100000000
                prod2 = r32 * GA_RSF_15
                val += (prod2 >> shift2) if shift2 >= 0 else (prod2 << (-shift2))
            spec[pos] = max(-0x80000000, min(0x7FFFFFFF, val))
    return spec


def _comp_window(n_samples: int) -> list[int]:
    win = [0] * n_samples
    for i in range(n_samples):
        s = math.sin(math.pi * (i + 0.5) / (2 * n_samples))
        ha0 = s * s
        ha1 = 1.0 - ha0
        win[i] = round((ha0 / (ha0 * ha0 + ha1 * ha1)) * (1 << 30))
    return win


def imdct_and_ola(spec_q31: list[int], overlap: list[int], n_samples: int) -> tuple[list[int], list[int]]:
    """Run LDAC Q31 IMDCT + squared-sine compensation window + overlap-add -> Q23 PCM."""
    m = n_samples // 2
    cos_t = [round(math.cos(2.0 * math.pi * (k + 0.125) / (2 * n_samples)) * (1 << 30))
             for k in range(m)]
    sin_t = [round(math.sin(2.0 * math.pi * (k + 0.125) / (2 * n_samples)) * (1 << 30))
             for k in range(m)]
    win = _comp_window(n_samples)
    pre = [((spec_q31[n_samples - 1 - 2 * k] * cos_t[k] - spec_q31[2 * k] * sin_t[k]) >> 30,
            (spec_q31[n_samples - 1 - 2 * k] * sin_t[k] + spec_q31[2 * k] * cos_t[k]) >> 30)
           for k in range(m)]
    ifft = []
    for n in range(m):
        sr = 0.0
        si = 0.0
        for k in range(m):
            ang = 2.0 * math.pi * n * k / m
            ca, sa = math.cos(ang), math.sin(ang)
            sr += pre[k][0] * ca - pre[k][1] * sa
            si += pre[k][0] * sa + pre[k][1] * ca
        ifft.append((round(sr) >> 5, round(si) >> 5))
    c = [0] * n_samples
    for k in range(m):
        c[2 * k] = (ifft[k][0] * cos_t[k] - ifft[k][1] * sin_t[k]) >> 33
        c[n_samples - 1 - 2 * k] = -((ifft[k][1] * cos_t[k] + ifft[k][0] * sin_t[k]) >> 33)
    pcm = [0] * n_samples
    for k in range(m):
        v0 = (overlap[k] * win[n_samples - 1 - k] - c[m - 1 - k] * win[k]) >> 30
        v1 = (overlap[m - 1 - k] * win[m - 1 - k] + c[k] * win[m + k]) >> 30
        pcm[k] = max(-8388608, min(8388607, v0))
        pcm[m + k] = max(-8388608, min(8388607, v1))
    return pcm, c[m:n_samples]


def decode_audio_block(reader: BitReader, channels: int, header: FrameHeader) -> DecodedBlock:
    prefix = parse_block_prefix(reader, channels)
    if prefix.band_count > MAX_BANDS_BY_RATE[header.sample_rate_hz]:
        raise FormatError("LDAC band count exceeds sample-rate ceiling")
    if prefix.gradient_mode == 0:
        qu_l, qu_h = reader.read(6), reader.read(6) + 1
        os_l, os_h = reader.read(5), reader.read(5)
        if qu_l > 49 or qu_h > 50 or qu_h < qu_l:
            raise FormatError("invalid LDAC gradient bounds in mode 0")
    else:
        qu_l, qu_h = reader.read(5), 26
        os_l, os_h = reader.read(5), 31
        if qu_l > 26:
            raise FormatError("invalid LDAC gradient lower bound")
    nadjqus = reader.read(5)
    nqus = prefix.quantization_units
    if nadjqus > nqus:
        raise FormatError("nadjqus exceeds quantization_units")
    grad = _compute_gradient(prefix.gradient_mode, qu_l, qu_h, os_l, os_h, nqus)

    ch0_idsf: list[int] | None = None
    decoded_channels: list[DecodedChannel] = []
    for ch in range(channels):
        idsf = _unpack_scale_factors(reader, ch, nqus, ch0_idsf)
        if ch == 0:
            ch0_idsf = idsf
        idwl1, idwl2 = _allocate_word_lengths(prefix.gradient_mode, grad, nadjqus, idsf, nqus)
        spec = _unpack_channel_spectrum(reader, nqus, idsf, idwl1, idwl2,
                                        header.samples_per_channel)
        decoded_channels.append(DecodedChannel(tuple(idsf), tuple(idwl1), tuple(idwl2), tuple(spec)))

    pad = (8 - (reader.position % 8)) % 8
    if pad:
        reader.read(pad)
    return DecodedBlock(prefix, qu_l, qu_h, os_l, os_h, nadjqus, tuple(grad),
                        tuple(decoded_channels))


def decode_frame(frame: bytes, overlap_lr: list[list[int]] | None = None
                 ) -> tuple[FrameHeader, list[list[int]], list[list[int]]]:
    """Decode one complete LDAC frame -> (header, [ch_pcm_q23...], updated_overlap)."""
    header = parse_header(frame)
    if len(frame) != header.frame_bytes:
        raise FormatError("expected exactly one complete LDAC frame")
    n_samples = header.samples_per_channel
    out_channels = 1 if header.channel_mode == "mono" else 2
    if overlap_lr is None:
        overlap_lr = [[0] * (n_samples // 2) for _ in range(out_channels)]
    reader = BitReader(frame[3:])
    block_counts = (1,) if header.channel_mode == "mono" else ((1, 1) if header.channel_mode == "dual" else (2,))
    pcm_out: list[list[int]] = []
    new_overlap: list[list[int]] = []
    ch_out_idx = 0
    for ch_in_blk in block_counts:
        blk = decode_audio_block(reader, ch_in_blk, header)
        for ch in blk.channels:
            pcm, ov = imdct_and_ola(list(ch.spectrum_q31), overlap_lr[ch_out_idx], n_samples)
            pcm_out.append(pcm)
            new_overlap.append(ov)
            ch_out_idx += 1
    return header, pcm_out, new_overlap


def decode_frames(data: bytes) -> tuple[FrameHeader, bytes]:
    """Decode a raw concatenation of LDAC frames into packed signed 24-bit LE PCM."""
    headers = parse_frames(data)
    offset = 0
    overlap: list[list[int]] | None = None
    out = bytearray()
    first = headers[0]
    for hdr in headers:
        if hdr.sample_rate_hz != first.sample_rate_hz or hdr.channel_mode != first.channel_mode:
            raise FormatError("stream changed LDAC rate or channel mode mid-stream")
        _, ch_pcms, overlap = decode_frame(data[offset:offset + hdr.frame_bytes], overlap)
        offset += hdr.frame_bytes
        if len(ch_pcms) == 1:
            for s in ch_pcms[0]:
                out.extend(int(s).to_bytes(3, "little", signed=True))
        else:
            for l_val, r_val in zip(ch_pcms[0], ch_pcms[1]):
                out.extend(int(l_val).to_bytes(3, "little", signed=True))
                out.extend(int(r_val).to_bytes(3, "little", signed=True))
    return first, bytes(out)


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

#!/usr/bin/env python3
"""
Deterministic Zero-GUI Plaintext `stream.bin` Compiler & Verifier for Haylou S40.

Target SoC : JieLi JL7083F6 (JL708N / br50)
Runtime    : media.a (jlstream_file_parse.c.o) plaintext TLV loader (magic != 'JS')

Architectural improvements over stock S40 v1.0.3.0 stream.bin:
  1. Strips 100% of Spatial Audio & Game Mode DSP bloat:
     Removes SOUND_SPLITTER (0xD911), SpatialEq1, 2BAND_MERGE (0x665C),
     EFFECT_DEV0 (0xA4E1), SPATIAL_EFFECTS (0x83E1), and DYNAMIC_EQ (0x87A0).
  2. Fixes Stock S40's 16-Bit LDAC Truncation Bug:
     Replaces legacy WDRC[12] (0xDEFE, port width 01->00 32b->16b) with
     32-bit NODE_UUID_LIMITER (0x4E5B, port width 01->01 32b->32b, -0.50 dBFS
     ceiling), preserving 24-bit Q23 Hi-Res audio end-to-end into JL_AUDDAC.
  3. Splits EQ into Stage 1 (TargetEq: S40's 12-band factory acoustic driver
     correction curve) + Stage 2 (MusicEq / UserPEQ: float Parametric EQ)
     placed AFTER the shared 32-bit MIXER2 so A2DP, USB-C UAC, and Line-In all
     receive acoustic driver correction and user PEQ.
  4. Adds full 24-bit LE Audio Unicast CIS ("LE_Audio_Media") and Auracast
     Broadcast BIS ("LE_Audio_Sink0") pipelines (0x99AA) alongside HFP/CCP
     Dual-Mic AI DNS Voice Call (0xBA11), USB-C UAC (0xDC8D), and Tone (0x7674).
"""

from __future__ import annotations

import argparse
import struct
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

# ---------------------------------------------------------------------------
# Pipeline Scene UUIDs (SDK/apps/earphone/audio/jlstream_event_handler.c)
# ---------------------------------------------------------------------------

PIPELINE_TONE_NORMAL = 0x7674
PIPELINE_A2DP        = 0xD96F
PIPELINE_LE_AUDIO    = 0x99AA
PIPELINE_ESCO        = 0xBA11
PIPELINE_PC_AUDIO    = 0xDC8D

# ---------------------------------------------------------------------------
# Node UUIDs (SDK/interface/media/framework/include/node_uuid.h)
# ---------------------------------------------------------------------------

NODE_UUID_LINEIN            = 0x0624
NODE_UUID_ENCODER           = 0x0A2C
NODE_UUID_CONVERT           = 0x1AA6
NODE_UUID_DECODER           = 0x1A85
NODE_UUID_SRC               = 0x1ECD
NODE_UUID_LE_AUDIO_SINK     = 0x2DFB
NODE_UUID_CVP_DMS_DNS       = 0x420E
NODE_UUID_LIMITER           = 0x4E5B
NODE_UUID_SOURCE_TAG        = 0x603A
NODE_UUID_EQ                = 0x737B
NODE_UUID_VOLUME_CTRLER     = 0x74E3
NODE_UUID_TONE              = 0x768A
NODE_UUID_BIT_WIDTH_CONVERT = 0x7DE5
NODE_UUID_KEY_TONE          = 0x8346
NODE_UUID_ESCO_RX           = 0x8458
NODE_UUID_ESCO_TX           = 0x849A
NODE_UUID_PLAY_SYNC         = 0x9B3B
NODE_UUID_BT_AUDIO_SYNC     = 0xA576
NODE_UUID_PC_MIC            = 0xB711
NODE_UUID_RING              = 0xCADC
NODE_UUID_ADC               = 0xD06D
NODE_UUID_PC_SPK            = 0xD186
NODE_UUID_DAC               = 0xDCCD
NODE_UUID_MIXER             = 0xE62A
NODE_UUID_SINK_TAG          = 0xEB56
NODE_UUID_PLC               = 0xED7F
NODE_UUID_A2DP_RX           = 0xF975

# Stripped bloat & 16-bit truncator UUIDs that MUST NEVER appear in stream.bin
FORBIDDEN_BLOAT_UUIDS: Dict[int, str] = {
    0x83E1: "NODE_UUID_SPATIAL_EFFECTS",
    0xA4E1: "NODE_UUID_EFFECT_DEV0",
    0xD911: "NODE_UUID_SOUND_SPLITTER",
    0x665C: "NODE_UUID_2BAND_MERGE",
    0x87A0: "NODE_UUID_DYNAMIC_EQ",
    0xDEFE: "NODE_UUID_WDRC_LEGACY_16BIT",
}

# Chunk 5 directory entry record types (effects_adj.h)
CFG_TYPE_EQ       = 0x01
CFG_TYPE_FORM     = 0x03
CFG_TYPE_PIPELINE = 0x04
CFG_TYPE_NAMEMAP  = 0x05


# ---------------------------------------------------------------------------
# JieLi Hash & CRC16 Primitives
# ---------------------------------------------------------------------------

def jbhash16(text: str | bytes) -> int:
    """Exact JieLi `_JBHash` (djb2 init=5381 truncated to uint16)."""
    raw = text.encode("ascii") if isinstance(text, str) else text
    h = 5381
    for b in raw:
        h = ((h << 5) + h + b) & 0xFFFFFFFF
    return h & 0xFFFF


def crc16_xmodem(data: bytes) -> int:
    """CRC-16/XMODEM (poly=0x1021, init=0x0000)."""
    crc = 0x0000
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def pack_tlv_chunk(chunk_type: int, payload: bytes) -> bytes:
    """Pack a top-level jlstream TLV chunk `[u8 type, u8 len_hi, u16 len_lo]`."""
    plen = len(payload)
    if plen > 0x3FFFF:
        raise ValueError(f"Chunk {chunk_type} payload too large: {plen}")
    flags = (plen >> 16) & 0x03
    len_lo = plen & 0xFFFF
    return struct.pack("<BBH", chunk_type, flags, len_lo) + payload


# ---------------------------------------------------------------------------
# Node Parameter Struct Builders (Matching JieLi br50 media.a C ABI)
# ---------------------------------------------------------------------------

def build_eq_blob(
    global_gain_db: float,
    bands: Sequence[Tuple[int, int, float, float]],
    is_bypass: int = 0,
) -> bytes:
    """
    Pack `struct eq_tool` (8B header + N * 16B `struct eq_seg_info`):
      float global_gain; int8 is_bypass; int8 seg_num; int16 reserve;
      struct eq_seg_info { u16 index; u16 iir_type; int32 freq; float gain; float q; }
    """
    hdr = struct.pack("<fbbh", float(global_gain_db), is_bypass, len(bands), 0)
    segs = b"".join(
        struct.pack("<HHiff", idx, iir_type, int(freq_hz), float(gain_db), float(q_val))
        for idx, (iir_type, freq_hz, gain_db, q_val) in enumerate(bands)
    )
    return hdr + segs


def build_s40_factory_target_eq_blob() -> bytes:
    """
    Haylou S40 v1.0.3.0 factory acoustic driver-resonance correction curve
    extracted verbatim from stock stream.bin `MusicEq` Mode 0 ('NARMAL').
    """
    return build_eq_blob(
        global_gain_db=-6.0,
        bands=[
            (0,    30,  0.0, 0.70),  # HPF 30 Hz subsonic protection
            (4,   135,  3.0, 2.00),  # Low-Shelf +3.0 dB @ 135 Hz (S=2.0)
            (2,   150, -5.5, 0.45),  # Peaking -5.5 dB @ 150 Hz
            (2,   265, -5.0, 0.70),  # Peaking -5.0 dB @ 265 Hz
            (2,   700, -1.5, 1.00),  # Peaking -1.5 dB @ 700 Hz
            (2,  1100, -2.5, 1.10),  # Peaking -2.5 dB @ 1100 Hz
            (2,  2500, -2.0, 2.20),  # Peaking -2.0 dB @ 2500 Hz
            (2,  6200, -7.0, 3.30),  # Peaking -7.0 dB @ 6200 Hz (40mm breakup notch)
            (2,  8000, -1.5, 4.00),  # Peaking -1.5 dB @ 8000 Hz
            (2, 10100, -1.0, 4.00),  # Peaking -1.0 dB @ 10100 Hz
            (7,    40,  0.0, 0.70),  # HP_ADV order=0 (bypassed)
            (8, 18000,  0.0, 0.70),  # LP_ADV order=0 (bypassed)
        ],
    )


def build_flat_user_peq_seed_blob() -> bytes:
    """
    Default neutral seed table for Stage 2 UserPEQ nodes in stream.bin.
    At runtime, up to 64 IEEE-754 float bands per channel are updated cleanly
    via JL_EQ / s40_hw_eq_direct.
    """
    octaves = [31, 62, 125, 250, 500, 1000, 2000, 4000, 8000, 16000, 24000, 32000]
    return build_eq_blob(
        global_gain_db=0.0,
        bands=[(2, f, 0.0, 0.70710678) for f in octaves],
    )


def build_limiter_32bit_blob(threshold_milli_db: int = -500) -> bytes:
    """
    Pack 60-byte `struct limiter_param_tool_set` (audio_limiter.h / limiter_node.c.o):
      int32 is_bypass = 0
      int32 attack_time = 1 ms
      int32 release_time = 400 ms
      int32 threshold = -500 (-0.50 dBFS * 1000)
      int32 hold_time = 400 (soft_limiter)
      int32 detect_time = 0
      int32 input_gain = 0 (0.00 dB)
      int32 output_gain = 0 (0.00 dB)
      int32 precision = 1 (highest 32-bit Q23 precision)
      int32 reserved[6] = {0}
    """
    return struct.pack(
        "<15i",
        0,                    # is_bypass
        1,                    # attack_time (ms)
        400,                  # release_time (ms)
        threshold_milli_db,   # threshold (-0.50 dBFS)
        400,                  # hold_time (soft_limiter)
        0,                    # detect_time
        0,                    # input_gain
        0,                    # output_gain
        1,                    # precision (highest)
        0, 0, 0, 0, 0, 0,     # reserve[6]
    )


# Calibrated Haylou S40 v1.0.3.0 hardware node blobs (preserved verbatim)
BLOB_VOL_TONE    = bytes.fromhex("001000d3ffffff010000000008000000")
BLOB_VOL_KTONE   = bytes.fromhex("001000d3ffffff010000000006000000")
BLOB_VOL_MEDIA   = bytes.fromhex("001000d3ffffff010000000010000000")
BLOB_VOL_LINEIN  = bytes.fromhex("006400d3ffffff010000000032000000")
BLOB_VOL_CALL    = bytes.fromhex("000f00ddffffff01fbffffff0f000000")
BLOB_BT_SYNC     = bytes.fromhex("0100")
BLOB_DAC_LR      = bytes.fromhex("3200080000")  # 50 ms buffer, DAC_OUTPUT_LR (0x08)
BLOB_LINEIN_ADC  = bytes.fromhex("2300000000000000000000000000")
BLOB_PLAY_SYNC   = bytes.fromhex("000020416400000000")
BLOB_CALL_SYNC   = bytes.fromhex("000048426400000001")
BLOB_MIXER2      = bytes.fromhex("01010101010101010101010100000000")
BLOB_A2DP_RX     = bytes.fromhex("00")
BLOB_LEA_SINK    = bytes.fromhex("01")          # ble_to_local_time = 1
BLOB_ESCO_ENC    = bytes.fromhex("0100640000000000803e000000000000")
BLOB_ESCO_ADC    = bytes.fromhex("06000000050005000600050005000400")  # ADC2 Talk + ADC1 FF
BLOB_USB_MIC_ADC = bytes.fromhex("04000000060106010601060106000400")
BLOB_PC_MIC      = bytes.fromhex("320008000000")

# Calibrated Haylou S40 Dual-Mic AI DNS ENC parameters (MICDNS420E1, 156 bytes)
BLOB_CVP_DMS_DNS = bytes.fromhex(
    "04020004010000c0400000c04000401f0000000000008000"
    "000001401f0000000000000000803f01401f000000000000"
    "b80b00000000b841295c0fc000008040ec51b83d01000080"
    "3fcdcccc3d000096c20ad7233d010000803f0000003f0000"
    "803f0000003f0000804100008041000048c2000080410000"
    "8041000048c200008cc2000000803f0000c04000005cc240"
    "1f0000900100000000000000"
)

BLOB_ESCO_UL_EQ = build_eq_blob(
    0.0,
    [
        (0, 130, 0.0, 0.70),
        (0, 130, 0.0, 0.70),
        (2, 113, 0.0, 0.70),
        (2, 240, 0.0, 0.70),
        (2, 509, 0.0, 0.70),
        (2, 1082, 0.0, 0.70),
        (2, 2299, 0.0, 0.70),
        (2, 4885, 0.0, 0.70),
        (2, 10378, 0.0, 0.70),
        (2, 21599, 0.0, 0.70),
        (7, 40, 0.0, 0.70),
        (8, 18000, 0.0, 0.70),
    ],
)

BLOB_ESCO_DL_EQ = build_eq_blob(
    0.0,
    [
        (2, 25, 0.0, 0.70),
        (2, 53, 0.0, 0.70),
        (2, 113, 0.0, 0.70),
        (2, 240, 0.0, 0.70),
        (2, 509, 0.0, 0.70),
        (2, 1082, 0.0, 0.70),
        (2, 2299, 0.0, 0.70),
        (2, 4885, 0.0, 0.70),
        (2, 10378, 0.0, 0.70),
        (2, 21600, 0.0, 0.70),
        (7, 40, 0.0, 0.70),
        (8, 18000, 0.0, 0.70),
    ],
)


# ---------------------------------------------------------------------------
# Graph & Configuration Specification
# ---------------------------------------------------------------------------

Edge = Tuple[int, int, int, int, int, int]  # (src_uuid, src_sub, src_port, dst_uuid, dst_sub, dst_port)


@dataclass(frozen=True)
class NamedNode:
    uuid: int
    subid: int
    name: str
    cfg_type: int | None = None
    cfg_name: str = "arg0"
    cfg_blob: bytes | None = None


def define_s40_graph() -> Tuple[
    List[Tuple[int, List[Edge]]],
    List[NamedNode],
    List[Tuple[int, int, int, int]],
    List[Tuple[int, int, int]],
    List[Tuple[int, int]],
]:
    """Return (pipelines, named_nodes, port_widths_32b, cross_bridges, pipeline_24bit_flags)."""

    # 1. Pipeline 0x7674: System Tone, KeyTone & Ring Prompt Mixer
    edges_tone: List[Edge] = [
        (NODE_UUID_TONE, 1, 0, NODE_UUID_DECODER, 1, 0),
        (NODE_UUID_DECODER, 1, 0, NODE_UUID_BT_AUDIO_SYNC, 1, 0),
        (NODE_UUID_BT_AUDIO_SYNC, 1, 0, NODE_UUID_VOLUME_CTRLER, 1, 0),
        (NODE_UUID_VOLUME_CTRLER, 1, 0, NODE_UUID_BIT_WIDTH_CONVERT, 14, 0),
        (NODE_UUID_BIT_WIDTH_CONVERT, 14, 1, NODE_UUID_DAC, 1, 0),

        (NODE_UUID_KEY_TONE, 1, 0, NODE_UUID_DECODER, 2, 0),
        (NODE_UUID_DECODER, 2, 0, NODE_UUID_SRC, 1, 0),
        (NODE_UUID_SRC, 1, 0, NODE_UUID_VOLUME_CTRLER, 2, 0),
        (NODE_UUID_VOLUME_CTRLER, 2, 0, NODE_UUID_BIT_WIDTH_CONVERT, 15, 0),
        (NODE_UUID_BIT_WIDTH_CONVERT, 15, 1, NODE_UUID_DAC, 19, 0),

        (NODE_UUID_RING, 1, 0, NODE_UUID_DECODER, 3, 0),
        (NODE_UUID_DECODER, 3, 0, NODE_UUID_BT_AUDIO_SYNC, 2, 0),
        (NODE_UUID_BT_AUDIO_SYNC, 2, 0, NODE_UUID_VOLUME_CTRLER, 3, 0),
        (NODE_UUID_VOLUME_CTRLER, 3, 0, NODE_UUID_BIT_WIDTH_CONVERT, 16, 0),
        (NODE_UUID_BIT_WIDTH_CONVERT, 16, 1, NODE_UUID_DAC, 20, 0),
    ]

    # 2. Pipeline 0xD96F: Clean 24-Bit Media Sink (A2DP SBC/AAC/LDAC 96k + LineIn + UAC Sink)
    #    Zero Spatial Audio! Shared MIXER2 -> TargetEq -> MusicEq -> 32-bit MusicLimiter -> DAC2
    edges_a2dp: List[Edge] = [
        # Branch A: A2DP Sink (SBC / AAC / LDAC 96 kHz 24-bit)
        (NODE_UUID_A2DP_RX, 8, 0, NODE_UUID_DECODER, 21, 0),
        (NODE_UUID_DECODER, 21, 0, NODE_UUID_PLC, 19, 0),
        (NODE_UUID_PLC, 19, 0, NODE_UUID_BT_AUDIO_SYNC, 28, 0),
        (NODE_UUID_BT_AUDIO_SYNC, 28, 0, NODE_UUID_VOLUME_CTRLER, 17, 0),
        (NODE_UUID_VOLUME_CTRLER, 17, 0, NODE_UUID_CONVERT, 7, 0),
        (NODE_UUID_CONVERT, 7, 1, NODE_UUID_MIXER, 7, 0),

        # Branch B: 3.5mm Wired Line-In ADC
        (NODE_UUID_LINEIN, 5, 0, NODE_UUID_PLAY_SYNC, 5, 1),
        (NODE_UUID_PLAY_SYNC, 5, 1, NODE_UUID_DECODER, 33, 0),
        (NODE_UUID_DECODER, 33, 0, NODE_UUID_VOLUME_CTRLER, 40, 0),
        (NODE_UUID_VOLUME_CTRLER, 40, 0, NODE_UUID_CONVERT, 8, 0),
        (NODE_UUID_CONVERT, 8, 1, NODE_UUID_MIXER, 7, 3),

        # Branch C: USB-C UAC 48/96 kHz 24-bit Sink Tag Bridge (from 0xDC8D)
        (NODE_UUID_SOURCE_TAG, 5, 0, NODE_UUID_CONVERT, 9, 0),
        (NODE_UUID_CONVERT, 9, 1, NODE_UUID_MIXER, 7, 5),

        # Unified 32-bit Q23 Hardware Float DSP Chain -> 24-bit JL_AUDDAC
        (NODE_UUID_MIXER, 7, 0, NODE_UUID_EQ, 46, 0),                 # Stage 1: TargetEq (12-band S40 driver)
        (NODE_UUID_EQ, 46, 0, NODE_UUID_EQ, 48, 0),                   # Stage 2: MusicEq (UserPEQ float)
        (NODE_UUID_EQ, 48, 0, NODE_UUID_LIMITER, 12, 0),              # Stage 3: 32-bit LIMITER (-0.50 dBFS)
        (NODE_UUID_LIMITER, 12, 0, NODE_UUID_BIT_WIDTH_CONVERT, 28, 0),
        (NODE_UUID_BIT_WIDTH_CONVERT, 28, 1, NODE_UUID_DAC, 31, 0),
    ]

    # 3. Pipeline 0x99AA: 24-Bit LE Audio Unicast CIS ("LE_Audio_Media") & Auracast BIS ("LE_Audio_Sink0")
    edges_le_audio: List[Edge] = [
        # Unicast 2-CIS LC3 Sink
        (NODE_UUID_LE_AUDIO_SINK, 1, 0, NODE_UUID_DECODER, 40, 0),
        (NODE_UUID_DECODER, 40, 0, NODE_UUID_PLC, 20, 0),
        (NODE_UUID_PLC, 20, 0, NODE_UUID_BT_AUDIO_SYNC, 30, 0),
        (NODE_UUID_BT_AUDIO_SYNC, 30, 0, NODE_UUID_VOLUME_CTRLER, 50, 0),
        (NODE_UUID_VOLUME_CTRLER, 50, 0, NODE_UUID_CONVERT, 10, 0),
        (NODE_UUID_CONVERT, 10, 1, NODE_UUID_EQ, 50, 0),              # LeaTargetEq
        (NODE_UUID_EQ, 50, 0, NODE_UUID_EQ, 51, 0),                   # LeaUserPEQ
        (NODE_UUID_EQ, 51, 0, NODE_UUID_LIMITER, 13, 0),              # LeaLimiter (32-bit)
        (NODE_UUID_LIMITER, 13, 0, NODE_UUID_BIT_WIDTH_CONVERT, 30, 0),
        (NODE_UUID_BIT_WIDTH_CONVERT, 30, 1, NODE_UUID_DAC, 32, 0),

        # Auracast Broadcast 2-BIS LC3 Sink
        (NODE_UUID_LE_AUDIO_SINK, 2, 0, NODE_UUID_DECODER, 41, 0),
        (NODE_UUID_DECODER, 41, 0, NODE_UUID_PLC, 21, 0),
        (NODE_UUID_PLC, 21, 0, NODE_UUID_BT_AUDIO_SYNC, 31, 0),
        (NODE_UUID_BT_AUDIO_SYNC, 31, 0, NODE_UUID_VOLUME_CTRLER, 51, 0),
        (NODE_UUID_VOLUME_CTRLER, 51, 0, NODE_UUID_CONVERT, 11, 0),
        (NODE_UUID_CONVERT, 11, 1, NODE_UUID_EQ, 52, 0),              # BisTargetEq
        (NODE_UUID_EQ, 52, 0, NODE_UUID_EQ, 53, 0),                   # BisUserPEQ
        (NODE_UUID_EQ, 53, 0, NODE_UUID_LIMITER, 14, 0),              # BisLimiter (32-bit)
        (NODE_UUID_LIMITER, 14, 0, NODE_UUID_BIT_WIDTH_CONVERT, 31, 0),
        (NODE_UUID_BIT_WIDTH_CONVERT, 31, 1, NODE_UUID_DAC, 33, 0),
    ]

    # 4. Pipeline 0xBA11: HFP / CCP Dual-Mic AI DNS Voice Call (ADC2 Talk + ADC1 FF ENC)
    edges_esco: List[Edge] = [
        # HFP eSCO Downlink
        (NODE_UUID_ESCO_RX, 4, 0, NODE_UUID_DECODER, 14, 0),
        (NODE_UUID_DECODER, 14, 0, NODE_UUID_PLC, 10, 0),
        (NODE_UUID_PLC, 10, 0, NODE_UUID_BT_AUDIO_SYNC, 11, 0),
        (NODE_UUID_BT_AUDIO_SYNC, 11, 0, NODE_UUID_VOLUME_CTRLER, 14, 0),
        (NODE_UUID_VOLUME_CTRLER, 14, 0, NODE_UUID_EQ, 18, 0),
        (NODE_UUID_EQ, 18, 0, NODE_UUID_BIT_WIDTH_CONVERT, 9, 0),
        (NODE_UUID_BIT_WIDTH_CONVERT, 9, 1, NODE_UUID_DAC, 10, 0),

        # CCP / LE Audio Call Downlink
        (NODE_UUID_LE_AUDIO_SINK, 3, 0, NODE_UUID_DECODER, 42, 0),
        (NODE_UUID_DECODER, 42, 0, NODE_UUID_PLC, 22, 0),
        (NODE_UUID_PLC, 22, 0, NODE_UUID_BT_AUDIO_SYNC, 32, 0),
        (NODE_UUID_BT_AUDIO_SYNC, 32, 0, NODE_UUID_VOLUME_CTRLER, 52, 0),
        (NODE_UUID_VOLUME_CTRLER, 52, 0, NODE_UUID_EQ, 18, 0),

        # Dual-Mic ENC Uplink (ADC2 Talk + ADC1 FF -> CVP_DMS_DNS -> EscoUlEq -> Encoder -> ESCO_TX)
        (NODE_UUID_ADC, 3, 0, NODE_UUID_CVP_DMS_DNS, 1, 0),
        (NODE_UUID_CVP_DMS_DNS, 1, 0, NODE_UUID_PLAY_SYNC, 2, 1),
        (NODE_UUID_PLAY_SYNC, 2, 1, NODE_UUID_EQ, 17, 0),
        (NODE_UUID_EQ, 17, 0, NODE_UUID_ENCODER, 3, 0),
        (NODE_UUID_ENCODER, 3, 0, NODE_UUID_ESCO_TX, 3, 0),
    ]

    # 5. Pipeline 0xDC8D: USB-C UAC 48/96 kHz 24-Bit Speaker + USB Mic
    edges_pc_audio: List[Edge] = [
        (NODE_UUID_PC_SPK, 1, 0, NODE_UUID_PLAY_SYNC, 14, 1),
        (NODE_UUID_PLAY_SYNC, 14, 1, NODE_UUID_DECODER, 34, 0),
        (NODE_UUID_DECODER, 34, 0, NODE_UUID_VOLUME_CTRLER, 47, 0),
        (NODE_UUID_VOLUME_CTRLER, 47, 0, NODE_UUID_SINK_TAG, 1, 0),

        (NODE_UUID_ADC, 13, 0, NODE_UUID_EQ, 47, 0),
        (NODE_UUID_EQ, 47, 0, NODE_UUID_PLAY_SYNC, 8, 1),
        (NODE_UUID_PLAY_SYNC, 8, 1, NODE_UUID_BIT_WIDTH_CONVERT, 29, 0),
        (NODE_UUID_BIT_WIDTH_CONVERT, 29, 1, NODE_UUID_PC_MIC, 1, 0),
    ]

    pipelines = [
        (PIPELINE_TONE_NORMAL, edges_tone),
        (PIPELINE_A2DP, edges_a2dp),
        (PIPELINE_LE_AUDIO, edges_le_audio),
        (PIPELINE_ESCO, edges_esco),
        (PIPELINE_PC_AUDIO, edges_pc_audio),
    ]

    target_eq_blob = build_s40_factory_target_eq_blob()
    user_peq_blob = build_flat_user_peq_seed_blob()
    limiter_blob = build_limiter_32bit_blob(-500)
    bypassed_eq_blob = build_eq_blob(0.0, [(2, 1000, 0.0, 0.70)], is_bypass=1)

    nodes: List[NamedNode] = [
        # Tone pipeline nodes
        NamedNode(NODE_UUID_VOLUME_CTRLER, 1, "Vol_SysTone", CFG_TYPE_FORM, "arg0", BLOB_VOL_TONE),
        NamedNode(NODE_UUID_VOLUME_CTRLER, 2, "Vol_SysKTone", CFG_TYPE_FORM, "arg0", BLOB_VOL_KTONE),
        NamedNode(NODE_UUID_VOLUME_CTRLER, 3, "Vol_SysRing", CFG_TYPE_FORM, "arg0", BLOB_VOL_TONE),
        NamedNode(NODE_UUID_BT_AUDIO_SYNC, 1, "Sync_SysTone", CFG_TYPE_FORM, "arg0", BLOB_BT_SYNC),
        NamedNode(NODE_UUID_BT_AUDIO_SYNC, 2, "Sync_SysRing", CFG_TYPE_FORM, "arg0", BLOB_BT_SYNC),
        NamedNode(NODE_UUID_DAC, 1, "DAC1", CFG_TYPE_FORM, "arg0", BLOB_DAC_LR),
        NamedNode(NODE_UUID_DAC, 19, "DAC19", CFG_TYPE_FORM, "arg0", BLOB_DAC_LR),
        NamedNode(NODE_UUID_DAC, 20, "DAC20", CFG_TYPE_FORM, "arg0", BLOB_DAC_LR),

        # A2DP / LineIn / UAC Media pipeline nodes
        NamedNode(NODE_UUID_A2DP_RX, 8, "A2DP_RX1", CFG_TYPE_FORM, "arg0", BLOB_A2DP_RX),
        NamedNode(NODE_UUID_BT_AUDIO_SYNC, 28, "Sync_BtmMusic", CFG_TYPE_FORM, "arg0", BLOB_BT_SYNC),
        NamedNode(NODE_UUID_VOLUME_CTRLER, 17, "Vol_BtmMusic", CFG_TYPE_FORM, "arg0", BLOB_VOL_MEDIA),
        NamedNode(NODE_UUID_LINEIN, 5, "linein_adc", CFG_TYPE_FORM, "arg0", BLOB_LINEIN_ADC),
        NamedNode(NODE_UUID_PLAY_SYNC, 5, "Sync_LinMusic", CFG_TYPE_FORM, "arg0", BLOB_PLAY_SYNC),
        NamedNode(NODE_UUID_VOLUME_CTRLER, 40, "Vol_LinMusic", CFG_TYPE_FORM, "arg0", BLOB_VOL_LINEIN),
        NamedNode(NODE_UUID_SOURCE_TAG, 5, "pcspk"),
        NamedNode(NODE_UUID_MIXER, 7, "MIXER2", CFG_TYPE_FORM, "arg0", BLOB_MIXER2),
        NamedNode(NODE_UUID_EQ, 46, "TargetEq", CFG_TYPE_EQ, "NARMAL", target_eq_blob),
        NamedNode(NODE_UUID_EQ, 48, "MusicEq", CFG_TYPE_EQ, "custom", user_peq_blob),
        NamedNode(NODE_UUID_LIMITER, 12, "MusicLimiter", CFG_TYPE_FORM, "arg0", limiter_blob),
        NamedNode(NODE_UUID_DAC, 31, "DAC2", CFG_TYPE_FORM, "arg0", BLOB_DAC_LR),

        # LE Audio Unicast CIS & Auracast BIS pipeline nodes
        NamedNode(NODE_UUID_LE_AUDIO_SINK, 1, "LE_Audio_Media", CFG_TYPE_FORM, "arg0", BLOB_LEA_SINK),
        NamedNode(NODE_UUID_BT_AUDIO_SYNC, 30, "Sync_LEAudio", CFG_TYPE_FORM, "arg0", BLOB_BT_SYNC),
        NamedNode(NODE_UUID_VOLUME_CTRLER, 50, "Vol_LEAudio", CFG_TYPE_FORM, "arg0", BLOB_VOL_MEDIA),
        NamedNode(NODE_UUID_EQ, 50, "LeaTargetEq", CFG_TYPE_EQ, "NARMAL", target_eq_blob),
        NamedNode(NODE_UUID_EQ, 51, "LeaUserPEQ", CFG_TYPE_EQ, "custom", user_peq_blob),
        NamedNode(NODE_UUID_LIMITER, 13, "LeaLimiter", CFG_TYPE_FORM, "arg0", limiter_blob),
        NamedNode(NODE_UUID_DAC, 32, "DAC4", CFG_TYPE_FORM, "arg0", BLOB_DAC_LR),

        NamedNode(NODE_UUID_LE_AUDIO_SINK, 2, "LE_Audio_Sink0", CFG_TYPE_FORM, "arg0", BLOB_LEA_SINK),
        NamedNode(NODE_UUID_BT_AUDIO_SYNC, 31, "Sync_Auracast", CFG_TYPE_FORM, "arg0", BLOB_BT_SYNC),
        NamedNode(NODE_UUID_VOLUME_CTRLER, 51, "Vol_Auracast", CFG_TYPE_FORM, "arg0", BLOB_VOL_MEDIA),
        NamedNode(NODE_UUID_EQ, 52, "BisTargetEq", CFG_TYPE_EQ, "NARMAL", target_eq_blob),
        NamedNode(NODE_UUID_EQ, 53, "BisUserPEQ", CFG_TYPE_EQ, "custom", user_peq_blob),
        NamedNode(NODE_UUID_LIMITER, 14, "BisLimiter", CFG_TYPE_FORM, "arg0", limiter_blob),
        NamedNode(NODE_UUID_DAC, 33, "DAC5", CFG_TYPE_FORM, "arg0", BLOB_DAC_LR),

        # HFP / CCP Dual-Mic ENC Voice Call pipeline nodes
        NamedNode(NODE_UUID_BT_AUDIO_SYNC, 11, "Sync_BtcCall", CFG_TYPE_FORM, "arg0", BLOB_BT_SYNC),
        NamedNode(NODE_UUID_VOLUME_CTRLER, 14, "Vol_BtcCall", CFG_TYPE_FORM, "arg0", BLOB_VOL_CALL),
        NamedNode(NODE_UUID_LE_AUDIO_SINK, 3, "LE_Audio_Call", CFG_TYPE_FORM, "arg0", BLOB_LEA_SINK),
        NamedNode(NODE_UUID_BT_AUDIO_SYNC, 32, "Sync_LeaCall", CFG_TYPE_FORM, "arg0", BLOB_BT_SYNC),
        NamedNode(NODE_UUID_VOLUME_CTRLER, 52, "Vol_LeaCall", CFG_TYPE_FORM, "arg0", BLOB_VOL_CALL),
        NamedNode(NODE_UUID_EQ, 18, "EscoDlEq", CFG_TYPE_EQ, "arg0", BLOB_ESCO_DL_EQ),
        NamedNode(NODE_UUID_DAC, 10, "DAC3", CFG_TYPE_FORM, "arg0", BLOB_DAC_LR),
        NamedNode(NODE_UUID_ADC, 3, "esco_adc", CFG_TYPE_FORM, "arg0", BLOB_ESCO_ADC),
        NamedNode(NODE_UUID_CVP_DMS_DNS, 1, "MICDNS420E1", CFG_TYPE_FORM, "arg0", BLOB_CVP_DMS_DNS),
        NamedNode(NODE_UUID_PLAY_SYNC, 2, "Sync_EscoUl", CFG_TYPE_FORM, "arg0", BLOB_CALL_SYNC),
        NamedNode(NODE_UUID_EQ, 17, "EscoUlEq", CFG_TYPE_EQ, "arg0", BLOB_ESCO_UL_EQ),
        NamedNode(NODE_UUID_ENCODER, 3, "EscoEncoder", CFG_TYPE_FORM, "arg0", BLOB_ESCO_ENC),

        # USB-C UAC Speaker & USB Mic pipeline nodes
        NamedNode(NODE_UUID_PLAY_SYNC, 14, "Sync_Pcspk", CFG_TYPE_FORM, "arg0", BLOB_PLAY_SYNC),
        NamedNode(NODE_UUID_VOLUME_CTRLER, 47, "Vol_PcspkMusic", CFG_TYPE_FORM, "arg0", BLOB_VOL_LINEIN),
        NamedNode(NODE_UUID_SINK_TAG, 1, "pcspk"),
        NamedNode(NODE_UUID_ADC, 13, "ADC13", CFG_TYPE_FORM, "arg0", BLOB_USB_MIC_ADC),
        NamedNode(NODE_UUID_EQ, 47, "EQ47", CFG_TYPE_EQ, "arg0", bypassed_eq_blob),
        NamedNode(NODE_UUID_PLAY_SYNC, 8, "Sync_Pcmic", CFG_TYPE_FORM, "arg0", BLOB_PLAY_SYNC),
        NamedNode(NODE_UUID_PC_MIC, 1, "PCMIC1", CFG_TYPE_FORM, "arg0", BLOB_PC_MIC),
    ]

    # Chunk 4: 32-bit Q23 port widths (1 = 32-bit/Q23, 0 = 16-bit)
    # Every EQ, Mixer, and Limiter in A2DP/UAC/LE-Audio/Auracast runs 01->01 (full 32-bit Q23)!
    port_widths_32b: List[Tuple[int, int, int, int]] = [
        # Up-converters into 32-bit Q23 domain
        (NODE_UUID_CONVERT, 7, 0, 1),
        (NODE_UUID_CONVERT, 8, 0, 1),
        (NODE_UUID_CONVERT, 9, 0, 1),
        (NODE_UUID_CONVERT, 10, 0, 1),
        (NODE_UUID_CONVERT, 11, 0, 1),

        # Shared Media 32-bit DSP chain (fixes stock S40 WDRC 32b->16b truncation bug!)
        (NODE_UUID_MIXER, 7, 1, 1),
        (NODE_UUID_EQ, 46, 1, 1),
        (NODE_UUID_EQ, 48, 1, 1),
        (NODE_UUID_LIMITER, 12, 1, 1),

        # LE Audio CIS & Auracast BIS 32-bit DSP chains
        (NODE_UUID_EQ, 50, 1, 1),
        (NODE_UUID_EQ, 51, 1, 1),
        (NODE_UUID_LIMITER, 13, 1, 1),
        (NODE_UUID_EQ, 52, 1, 1),
        (NODE_UUID_EQ, 53, 1, 1),
        (NODE_UUID_LIMITER, 14, 1, 1),
    ]

    # Chunk 7: Cross-pipeline bridge (USB-C UAC SINK_TAG[1] -> Media 0xD96F SOURCE_TAG[5])
    bridges = [
        (NODE_UUID_SINK_TAG, 1, PIPELINE_A2DP, 5),
    ]

    # Chunk 8: 24-bit Hi-Res stream enable flags
    pipeline_24bit = [
        (PIPELINE_TONE_NORMAL, 0),
        (PIPELINE_A2DP, 1),
        (PIPELINE_LE_AUDIO, 1),
        (PIPELINE_ESCO, 0),
        (PIPELINE_PC_AUDIO, 1),
    ]

    return pipelines, nodes, port_widths_32b, bridges, pipeline_24bit


# ---------------------------------------------------------------------------
# Binary TLV Serializer
# ---------------------------------------------------------------------------

def compile_stream_bin_bytes() -> bytes:
    """Compile the complete deterministic plaintext TLV `stream.bin` image."""
    pipelines, nodes, port_widths, bridges, pipe_24bit = define_s40_graph()

    # Chunk 0: Pipeline graph edges (must be at file offset 0)
    c0_parts: List[bytes] = []
    for pipe_uuid, edges in pipelines:
        edge_bytes = b"".join(struct.pack("<HBBHBB", *e) for e in edges)
        c0_parts.append(struct.pack("<HH", pipe_uuid, len(edge_bytes)) + edge_bytes)
    chunk0_payload = b"".join(c0_parts)

    # Chunk 2: Node name table (fixed 16-byte null-padded names -> entry_len = 19)
    c2_parts: List[bytes] = []
    for n in nodes:
        name_b = n.name.encode("ascii")
        if len(name_b) > 15:
            raise ValueError(f"Node name exceeds 15 ASCII chars: {n.name!r}")
        padded_name = name_b.ljust(16, b"\x00")
        c2_parts.append(struct.pack("<HHB", 3 + len(padded_name), n.uuid, n.subid) + padded_name)
    chunk2_payload = b"".join(c2_parts)

    # Chunk 4: 32-bit port width table
    chunk4_payload = b"".join(
        struct.pack("<HHBBB", 5, uuid, subid, in_32b, out_32b)
        for (uuid, subid, in_32b, out_32b) in port_widths
    )

    # Chunk 5: Node configuration directory + raw parameter structs
    # Header: 16B node_file_head (version = 0x0004)
    c5_head = struct.pack("<H14s", 0x0004, b"\x00" * 14)

    # Collect directory descriptors before computing exact chunk-relative offsets
    dir_specs: List[Tuple[int, int, int, int, int, int, int, bytes]] = []
    name_map_strings: Dict[int, str] = {}

    for n in nodes:
        if n.cfg_type is None or n.cfg_blob is None:
            continue
        nhash = jbhash16(n.name)
        chash = jbhash16(n.cfg_name)
        name_map_strings[chash] = n.cfg_name
        dir_specs.append((n.cfg_type, n.uuid, n.subid, 0, nhash, chash, 0, n.cfg_blob))

    # Pipeline parameter-group records (type 4)
    group_hash = jbhash16("group0")
    name_map_strings[group_hash] = "group0"
    for pipe_uuid, _ in pipelines:
        grp_blob = struct.pack("<HBxH", pipe_uuid, 1, group_hash)
        dir_specs.append((CFG_TYPE_PIPELINE, pipe_uuid, 0, 0xFF, 0xFFFF, 0xFFFF, 0xFF, grp_blob))

    # Name map table (type 5)
    namemap_blob = b"".join(
        struct.pack("<HB", hval, len(label.encode("ascii"))) + label.encode("ascii")
        for hval, label in sorted(name_map_strings.items())
    )
    dir_specs.append((CFG_TYPE_NAMEMAP, 0xFFFF, 0xFF, 0xFF, 0xFFFF, 0xFFFF, 0xFF, namemap_blob))

    # Directory layout: 16B head + N * 32B entries + 1B 0xFF terminator + 3B align pad
    dir_bytes_len = 16 + (len(dir_specs) * 32) + 1
    data_start_off = (dir_bytes_len + 3) & ~3
    pad_after_term = b"\x00" * (data_start_off - dir_bytes_len)

    dir_entries_bin: List[bytes] = []
    data_blobs_bin: List[bytes] = []
    cur_data_off = data_start_off

    for rtype, uuid, subid, mode_idx, nhash, chash, cfg_idx, blob in dir_specs:
        entry = struct.pack(
            "<BHBBHHBIH16s",
            rtype,
            uuid,
            subid,
            mode_idx,
            nhash,
            chash,
            cfg_idx,
            cur_data_off,
            len(blob),
            b"\x00" * 16,
        )
        dir_entries_bin.append(entry)
        data_blobs_bin.append(blob)
        cur_data_off += len(blob)

    chunk5_payload = (
        c5_head
        + b"".join(dir_entries_bin)
        + b"\xff"
        + pad_after_term
        + b"".join(data_blobs_bin)
    )

    # Chunk 7: Cross-pipeline SINK_TAG -> SOURCE_TAG bridges
    chunk7_payload = b"".join(
        struct.pack("<HHBHB", 6, sink_uuid, sink_sub, target_pipe, src_sub)
        for (sink_uuid, sink_sub, target_pipe, src_sub) in bridges
    )

    # Chunk 8: 24-bit Hi-Res pipeline flags
    chunk8_payload = b"".join(
        struct.pack("<HHB", pipe_uuid, 0x0001, is_24b)
        for (pipe_uuid, is_24b) in pipe_24bit
    )

    # Chunk 3: Deterministic stream CRC16 over graph + config chunks
    crc_val = crc16_xmodem(chunk0_payload + chunk2_payload + chunk4_payload + chunk5_payload)
    chunk3_payload = struct.pack("<H", crc_val)

    stream_image = b"".join(
        [
            pack_tlv_chunk(0, chunk0_payload),
            pack_tlv_chunk(2, chunk2_payload),
            pack_tlv_chunk(3, chunk3_payload),
            pack_tlv_chunk(4, chunk4_payload),
            pack_tlv_chunk(5, chunk5_payload),
            pack_tlv_chunk(7, chunk7_payload),
            pack_tlv_chunk(8, chunk8_payload),
        ]
    )
    return stream_image


# ---------------------------------------------------------------------------
# Strict Independent Binary Verifier (`--verify`)
# ---------------------------------------------------------------------------

def verify_stream_bin_bytes(data: bytes, expected_deterministic: bytes | None = None) -> Dict[str, int]:
    """
    Parse and audit a `stream.bin` image against every JL708N `jlstream_file_parse`
    and S40 custom firmware requirement. Raises AssertionError on any defect.
    """
    if len(data) < 64:
        raise AssertionError(f"stream.bin too short ({len(data)} bytes)")

    magic_u16 = struct.unpack_from("<H", data, 0)[0]
    if magic_u16 == 0x534A:
        raise AssertionError("stream.bin must be unencrypted plaintext TLV (magic != 0x534A 'JS')")

    if expected_deterministic is not None and data != expected_deterministic:
        raise AssertionError(
            f"On-disk stream.bin ({len(data)} B) differs from deterministic build ({len(expected_deterministic)} B)"
        )

    # 1. Parse top-level TLV chunks
    pos = 0
    chunk_order: List[int] = []
    chunks: Dict[int, bytes] = {}
    while pos < len(data):
        if pos + 4 > len(data):
            raise AssertionError(f"Truncated TLV chunk header at offset 0x{pos:X}")
        ctype, flags, len_lo = struct.unpack_from("<BBH", data, pos)
        plen = ((flags & 0x03) << 16) | len_lo
        if pos + 4 + plen > len(data):
            raise AssertionError(f"Chunk {ctype} overflows file at 0x{pos:X} (len={plen})")
        chunk_order.append(ctype)
        chunks[ctype] = data[pos + 4 : pos + 4 + plen]
        pos += 4 + plen

    if chunk_order[0] != 0:
        raise AssertionError(f"Chunk 0 must be at offset 0, got Chunk {chunk_order[0]}")

    for req_chunk in (0, 2, 3, 4, 5, 7, 8):
        if req_chunk not in chunks:
            raise AssertionError(f"Missing required TLV Chunk {req_chunk}")

    # 2. Parse Chunk 2 (Nodes) & verify zero forbidden bloat names/UUIDs
    p2 = chunks[2]
    off = 0
    nodes_by_key: Dict[Tuple[int, int], str] = {}
    while off < len(p2):
        elen, uuid, subid = struct.unpack_from("<HHB", p2, off)
        raw_name = p2[off + 5 : off + 2 + elen]
        name = raw_name.split(b"\x00", 1)[0].decode("ascii")
        if uuid in FORBIDDEN_BLOAT_UUIDS:
            raise AssertionError(f"Forbidden bloat node in Chunk 2: {FORBIDDEN_BLOAT_UUIDS[uuid]} (0x{uuid:04X})")
        if name == "SpatialEq1":
            raise AssertionError("Forbidden SpatialEq1 node found in Chunk 2")
        nodes_by_key[(uuid, subid)] = name
        off += 2 + elen

    # 3. Parse Chunk 0 (Pipelines) & verify zero Spatial/WDRC UUIDs + required topologies
    p0 = chunks[0]
    off = 0
    pipelines_parsed: Dict[int, List[Edge]] = {}
    while off < len(p0):
        puuid, elen = struct.unpack_from("<HH", p0, off)
        if elen == 0 or (elen % 8) != 0:
            raise AssertionError(f"Invalid edge block length {elen} for pipeline 0x{puuid:04X}")
        edges: List[Edge] = []
        for i in range(0, elen, 8):
            e = struct.unpack_from("<HBBHBB", p0, off + 4 + i)
            for endpoint_uuid in (e[0], e[3]):
                if endpoint_uuid in FORBIDDEN_BLOAT_UUIDS:
                    raise AssertionError(
                        f"Forbidden UUID 0x{endpoint_uuid:04X} ({FORBIDDEN_BLOAT_UUIDS[endpoint_uuid]}) "
                        f"in pipeline 0x{puuid:04X}"
                    )
            edges.append(e)
        pipelines_parsed[puuid] = edges
        off += 4 + elen

    required_pipelines = {
        PIPELINE_TONE_NORMAL,
        PIPELINE_A2DP,
        PIPELINE_LE_AUDIO,
        PIPELINE_ESCO,
        PIPELINE_PC_AUDIO,
    }
    missing_pipes = required_pipelines - set(pipelines_parsed.keys())
    if missing_pipes:
        raise AssertionError(f"Missing required pipelines: {[hex(x) for x in sorted(missing_pipes)]}")

    # Verify LE Audio Unicast CIS ("LE_Audio_Media") and Auracast BIS ("LE_Audio_Sink0") exist
    if nodes_by_key.get((NODE_UUID_LE_AUDIO_SINK, 1)) != "LE_Audio_Media":
        raise AssertionError("Missing LE_Audio_Media (Unicast CIS) source node")
    if nodes_by_key.get((NODE_UUID_LE_AUDIO_SINK, 2)) != "LE_Audio_Sink0":
        raise AssertionError("Missing LE_Audio_Sink0 (Auracast BIS) source node")

    # Verify Dual-Mic ENC Voice Call nodes exist in 0xBA11
    esco_uuids = {e[0] for e in pipelines_parsed[PIPELINE_ESCO]} | {e[3] for e in pipelines_parsed[PIPELINE_ESCO]}
    for req_call_uuid in (NODE_UUID_ESCO_RX, NODE_UUID_ESCO_TX, NODE_UUID_CVP_DMS_DNS, NODE_UUID_ADC):
        if req_call_uuid not in esco_uuids:
            raise AssertionError(f"Missing voice call node 0x{req_call_uuid:04X} in 0xBA11")

    # 4. Parse Chunk 4 (Port widths) & verify 24-bit LDAC 32b->32b Limiter fix
    p4 = chunks[4]
    off = 0
    port_map: Dict[Tuple[int, int], Tuple[int, int]] = {}
    while off < len(p4):
        elen, uuid, subid, in_w, out_w = struct.unpack_from("<HHBBB", p4, off)
        if elen != 5:
            raise AssertionError(f"Unexpected Chunk 4 entry_len={elen}")
        if uuid in FORBIDDEN_BLOAT_UUIDS:
            raise AssertionError(f"Forbidden UUID 0x{uuid:04X} in Chunk 4")
        port_map[(uuid, subid)] = (in_w, out_w)
        off += 2 + elen

    for lim_sub in (12, 13, 14):
        if port_map.get((NODE_UUID_LIMITER, lim_sub)) != (1, 1):
            raise AssertionError(f"LIMITER[{lim_sub}] must have 32b->32b port width (1, 1)")

    for eq_sub in (46, 48, 50, 51, 52, 53):
        if port_map.get((NODE_UUID_EQ, eq_sub)) != (1, 1):
            raise AssertionError(f"EQ[{eq_sub}] must have 32b->32b port width (1, 1)")

    # 5. Parse Chunk 5 (Directory, _JBHash integrity, Limiter 60B struct, S40 TargetEq curve)
    p5 = chunks[5]
    ver = struct.unpack_from("<H", p5, 0)[0]
    if ver != 0x0004:
        raise AssertionError(f"Unexpected Chunk 5 node_file_head version 0x{ver:04X}")

    off = 16
    found_target_eq = False
    found_limiter = False
    cfg_count = 0
    while off < len(p5):
        if p5[off] == 0xFF:
            break
        rtype, uuid, subid, mode_idx, nhash, chash, cfg_idx, doff, dsize, _ = struct.unpack_from(
            "<BHBBHHBIH16s", p5, off
        )
        if uuid in FORBIDDEN_BLOAT_UUIDS:
            raise AssertionError(f"Forbidden UUID 0x{uuid:04X} in Chunk 5")
        if doff + dsize > len(p5):
            raise AssertionError(f"Chunk 5 entry (0x{uuid:04X}, {subid}) overflows payload")
        if rtype in (CFG_TYPE_EQ, CFG_TYPE_FORM):
            expected_name = nodes_by_key.get((uuid, subid))
            if expected_name is None:
                raise AssertionError(f"Chunk 5 references unnamed node (0x{uuid:04X}, {subid})")
            if nhash != jbhash16(expected_name):
                raise AssertionError(
                    f"_JBHash mismatch for {expected_name!r}: got 0x{nhash:04X}, expected 0x{jbhash16(expected_name):04X}"
                )
        blob = p5[doff : doff + dsize]
        if (uuid, subid) == (NODE_UUID_EQ, 46):
            gg, bp, sn, _ = struct.unpack_from("<fbbh", blob, 0)
            if sn != 12 or bp != 0 or abs(gg - (-6.0)) > 1e-5:
                raise AssertionError("TargetEq[46] header does not match S40 12-band -6.0 dB curve")
            # Check band[7]: 6200 Hz, -7.0 dB, Q=3.30
            b7 = struct.unpack_from("<HHiff", blob, 8 + 7 * 16)
            if b7[1] != 2 or b7[2] != 6200 or abs(b7[3] - (-7.0)) > 1e-5 or abs(b7[4] - 3.30) > 1e-4:
                raise AssertionError(f"TargetEq[46] band[7] mismatch: {b7}")
            found_target_eq = True
        if (uuid, subid) == (NODE_UUID_LIMITER, 12):
            if dsize != 60:
                raise AssertionError(f"LIMITER[12] blob must be 60 bytes, got {dsize}")
            vals = struct.unpack("<15i", blob)
            if vals[0] != 0 or vals[3] != -500 or vals[8] != 1:
                raise AssertionError(f"LIMITER[12] unexpected params: {vals}")
            found_limiter = True
        cfg_count += 1
        off += 32

    if not found_target_eq or not found_limiter:
        raise AssertionError("Missing TargetEq[46] or MusicLimiter[12] parameter entry in Chunk 5")

    # 6. Verify Chunk 7 (UAC bridge) & Chunk 8 (24-bit Hi-Res flags)
    p7 = chunks[7]
    if p7 != struct.pack("<HHBHB", 6, NODE_UUID_SINK_TAG, 1, PIPELINE_A2DP, 5):
        raise AssertionError("Chunk 7 UAC SINK_TAG[1] -> 0xD96F SOURCE_TAG[5] bridge mismatch")

    p8 = chunks[8]
    flags_24b: Dict[int, int] = {}
    for i in range(0, len(p8), 5):
        puuid, marker, b24 = struct.unpack_from("<HHB", p8, i)
        if marker != 0x0001:
            raise AssertionError(f"Invalid Chunk 8 marker 0x{marker:04X}")
        flags_24b[puuid] = b24

    for hi_res_pipe in (PIPELINE_A2DP, PIPELINE_LE_AUDIO, PIPELINE_PC_AUDIO):
        if flags_24b.get(hi_res_pipe) != 1:
            raise AssertionError(f"Pipeline 0x{hi_res_pipe:04X} must have is_24bit=1 in Chunk 8")

    return {
        "size_bytes": len(data),
        "pipelines": len(pipelines_parsed),
        "named_nodes": len(nodes_by_key),
        "cfg_records": cfg_count,
        "crc16": struct.unpack_from("<H", chunks[3], 0)[0],
    }


def main(argv: Sequence[str] | None = None) -> int:
    repo_root = Path(__file__).resolve().parent.parent
    default_out = repo_root / "assets" / "stream.bin"

    parser = argparse.ArgumentParser(
        description="Deterministic plaintext TLV stream.bin compiler & verifier for Haylou S40."
    )
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        default=default_out,
        help="Target stream.bin path (default: assets/stream.bin)",
    )
    parser.add_argument(
        "--verify",
        action="store_true",
        help="Verify existing target stream.bin against all JL708N & 24-bit DSP invariants",
    )
    args = parser.parse_args(argv)

    deterministic_bytes = compile_stream_bin_bytes()

    if args.verify:
        if not args.output.is_file():
            print(f"ERROR: stream.bin not found at {args.output.name}", file=sys.stderr)
            return 1
        disk_bytes = args.output.read_bytes()
        stats = verify_stream_bin_bytes(disk_bytes, expected_deterministic=deterministic_bytes)
        print(
            f"[PASS] stream.bin verified: {stats['size_bytes']} B, "
            f"{stats['pipelines']} pipelines, {stats['named_nodes']} nodes, "
            f"{stats['cfg_records']} cfg entries, CRC16=0x{stats['crc16']:04X}, "
            f"24-bit Q23 LIMITER active, 0 Spatial/WDRC bloat."
        )
        return 0

    # Verify generated image before writing to disk
    stats = verify_stream_bin_bytes(deterministic_bytes)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(deterministic_bytes)
    print(
        f"[OK] Compiled {args.output.name} ({stats['size_bytes']} B, "
        f"{stats['pipelines']} pipelines, CRC16=0x{stats['crc16']:04X})"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())

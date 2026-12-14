#!/usr/bin/env python3
"""Tests for framing and PCM comparison; test payloads are not encoded audio."""

import subprocess
import struct
import json
import sys
import tempfile
import unittest
import random
from pathlib import Path

TOOLS = Path(__file__).resolve().parent.parent / "tools"
sys.path.insert(0, str(TOOLS))
import ldac_lab as lab  # noqa: E402
import ldac_capture as capture  # noqa: E402
import ldac_payload as payload  # noqa: E402


def frame(rate=3, channels=2, length=164, status=0):
    index = length - 1
    return bytes((0xAA, (rate << 5) | (channels << 3) | (index >> 6),
                  ((index & 63) << 2) | status)) + bytes(length)


class LdacLabTests(unittest.TestCase):
    def test_bitreader_random_alignment_and_signed_values(self):
        rng = random.Random(0x534C4443)
        for _ in range(100):
            data = rng.randbytes(16)
            reader = lab.BitReader(data)
            bits = "".join(f"{b:08b}" for b in data)
            while reader.position < len(bits):
                width = min(rng.randint(1, 32), len(bits) - reader.position)
                start = reader.position
                self.assertEqual(reader.read(width), int(bits[start:start + width], 2))
            with self.assertRaises(lab.FormatError):
                reader.read(1)
            self.assertEqual(reader.position, 128)
        self.assertEqual(lab.BitReader(b"\x80").read_signed(8), -128)
        self.assertEqual(lab.BitReader(b"\x7f").read_signed(8), 127)
        self.assertEqual(lab.BitReader(b"\xff\xff\xff\xff").read_signed(32), -1)

    def test_96khz_stereo_header_and_boundaries(self):
        # Header bytes are explicit: 96 kHz, stereo, 164 payload bytes, status 3.
        fixed = lab.parse_header(bytes.fromhex("aa728f"))
        self.assertEqual((fixed.sample_rate_hz, fixed.channel_mode, fixed.payload_bytes, fixed.status),
                         (96000, "stereo", 164, 3))
        headers = lab.parse_frames(frame() + frame(length=100, status=3))
        self.assertEqual((headers[0].sample_rate_hz, headers[0].channel_mode), (96000, "stereo"))
        self.assertEqual((headers[0].payload_bytes, headers[0].frame_bytes), (164, 167))
        self.assertEqual((headers[0].samples_per_channel, headers[1].status), (256, 3))

    def test_unsupported_invalid_and_truncated_frames(self):
        for data in (b"", b"\xaa\x70", b"\xab\x70\x00", frame(rate=4),
                     frame(channels=3), frame()[:-1], frame() + b"\xaa"):
            with self.subTest(data=data[:3]), self.assertRaises(lab.FormatError):
                lab.parse_frames(data)

    def test_a2dp_frame_count_and_fragment_rejection(self):
        self.assertEqual(len(lab.parse_a2dp_payload(b"\x02" + frame() + frame())), 2)
        for data in (b"", b"\x00", b"\x81" + frame(), b"\x02" + frame()):
            with self.subTest(data=data[:1]), self.assertRaises(lab.FormatError):
                lab.parse_a2dp_payload(data)

    def test_signed_packed_24_and_tolerance(self):
        ref = bytes.fromhex("000080 ffff7f 000000 ffffff")
        actual = bytes.fromhex("010080 feff7f 000000 ffffff")
        self.assertEqual(lab.pcm_samples(ref, 24, 2), [-8388608, 8388607, 0, -1])
        result = lab.compare_pcm(ref, actual, 24, 2, 1)
        self.assertEqual((result["frames"], result["unequal_samples"], result["max_error_lsb"]), (2, 2, 1))
        self.assertTrue(result["matches"])
        self.assertFalse(lab.compare_pcm(ref, actual, 24, 2)["matches"])

    def test_pcm_rejects_partial_empty_or_mismatched(self):
        for a, b, width, channels in ((b"", b"", 16, 1), (b"\x00", b"\x00", 16, 1),
                                      (bytes(4), bytes(8), 16, 2)):
            with self.subTest(width=width, channels=channels), self.assertRaises(lab.FormatError):
                lab.compare_pcm(a, b, width, channels)

    def test_cli_mismatch_and_malformed_exit_status(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            (path / "a").write_bytes(bytes(4))
            (path / "b").write_bytes(b"\x01\x00\x00\x00")
            command = [sys.executable, str(TOOLS / "ldac_lab.py"), "compare-pcm",
                       str(path / "a"), str(path / "b"), "--width", "16", "--channels", "2"]
            self.assertEqual(subprocess.run(command, capture_output=True).returncode, 1)
            (path / "b").write_bytes(b"\x01")
            self.assertEqual(subprocess.run(command, capture_output=True).returncode, 2)



def hci_record(payload, *, flags=0, drops=0, original=None, time_us=123):
    if original is None:
        original = len(payload)
    return struct.pack(">IIIIQ", original, len(payload), flags, drops, time_us) + payload


def hci_acl(payload, boundary=2, handle=0x12):
    return b"\x02" + struct.pack("<HH", handle | boundary << 12, len(payload)) + payload


def rtp(sequence, frames, *, rate=3, channels=2, extension=False, padding=0):
    flags = 0x80 | (0x10 if extension else 0) | (0x20 if padding else 0)
    header = struct.pack(">BBHII", flags, 96, sequence, 256 * sequence, 0x12345678)
    if extension:
        header += bytes.fromhex("01020001deadbeef")
    body = bytes([frames]) + frame(rate=rate, channels=channels) * frames
    return header + body + (bytes(padding - 1) + bytes([padding]) if padding else b"")


def l2cap(payload, cid=0x40):
    return struct.pack("<HH", len(payload), cid) + payload


def snoop(*records):
    return b"btsnoop\0" + struct.pack(">II", 1, 1002) + b"".join(records)


class LdacCaptureTests(unittest.TestCase):
    def test_fragmented_l2cap_and_rtp_options(self):
        payload = rtp(65535, 2, extension=True, padding=4)
        packet = l2cap(payload)
        data = snoop(hci_record(hci_acl(packet[:31])),
                     hci_record(hci_acl(packet[31:], boundary=1)),
                     hci_record(hci_acl(l2cap(rtp(0, 1)))))
        streams = capture.capture_streams(data)
        self.assertEqual(len(streams), 1)
        stream = streams[0]
        self.assertEqual((stream.packets, stream.frames, stream.gaps), (2, 3, 0))
        self.assertEqual((stream.rates, stream.modes), ({96000}, {"stereo"}))
        self.assertEqual(bytes(stream._data), frame() * 3)
        self.assertEqual(stream.decoded_samples, 3 * 256)

    def test_missing_fragment_and_drop_boundary_are_discarded(self):
        packet = l2cap(rtp(5, 1))
        interrupted = snoop(hci_record(hci_acl(packet[:16])),
                            hci_record(hci_acl(packet[16:], boundary=1), drops=1),
                            hci_record(hci_acl(l2cap(rtp(6, 1))), drops=1))
        streams = capture.capture_streams(interrupted)
        self.assertEqual((len(streams), streams[0].packets, streams[0].frames), (1, 1, 1))

    def test_l2cap_header_may_cross_acl_fragments(self):
        packet = l2cap(rtp(1, 1))
        data = snoop(hci_record(hci_acl(packet[:2])),
                     hci_record(hci_acl(packet[2:3], boundary=1)),
                     hci_record(hci_acl(packet[3:], boundary=1)))
        stream, = capture.capture_streams(data)
        self.assertEqual(bytes(stream._data), frame())

    def test_connection_reuse_and_two_directions_are_distinct(self):
        one = hci_record(hci_acl(l2cap(rtp(1, 1))))
        received = hci_record(hci_acl(l2cap(rtp(1, 1))), flags=1)
        disconnect = hci_record(bytes.fromhex("04050400120013"), flags=1)
        data = snoop(one, received, disconnect, one)
        streams = capture.capture_streams(data)
        self.assertEqual([s.packets for s in streams], [1, 1, 1])

    def test_rejects_untrustworthy_envelopes_and_capture_lengths(self):
        bad = [b"", b"btsnoop\0" + struct.pack(">II", 2, 1002),
               snoop(b"\x00"), snoop(struct.pack(">IIIIQ", 3, 4, 0, 0, 0) + b"abc")]
        for data in bad:
            with self.subTest(data=data), self.assertRaises(lab.FormatError):
                list(capture.l2cap_packets(data))
        with self.assertRaises(lab.FormatError):
            capture.rtp_ldac(rtp(1, 1, padding=2)[:-1] + b"\x00")
        fixed = snoop(hci_record(hci_acl(l2cap(rtp(1, 1), cid=0x0001))))
        self.assertEqual(capture.capture_streams(fixed), [])

    def test_cli_requires_contiguous_sequence_and_never_overwrites(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            source = path / "capture.log"
            output = path / "capture.ldac"
            cli = [sys.executable, str(TOOLS / "ldac_capture.py")]
            source.write_bytes(snoop(hci_record(hci_acl(l2cap(rtp(1, 1)))),
                                     hci_record(hci_acl(l2cap(rtp(3, 1))))))
            scan = subprocess.run(cli + ["scan", str(source)], capture_output=True, text=True)
            self.assertEqual(json.loads(scan.stdout)["streams"][0]["sequence_discontinuities"], 1)
            failed = subprocess.run(cli + ["extract", str(source), "1", str(output)], capture_output=True)
            self.assertEqual(failed.returncode, 2)
            self.assertFalse(output.exists())
            source.write_bytes(snoop(hci_record(hci_acl(l2cap(rtp(1, 1))))))
            success = subprocess.run(cli + ["extract", str(source), "1", str(output)], capture_output=True)
            self.assertEqual(success.returncode, 0)
            self.assertEqual(output.read_bytes(), frame())
            again = subprocess.run(cli + ["extract", str(source), "1", str(output)], capture_output=True)
            self.assertEqual(again.returncode, 2)
            self.assertEqual(output.read_bytes(), frame())
            source.write_bytes(snoop(hci_record(hci_acl(l2cap(rtp(1, 1))), drops=1)))
            lost = subprocess.run(cli + ["extract", str(source), "1", str(path / "lost.ldac")],
                                  capture_output=True)
            self.assertEqual(lost.returncode, 2)
            self.assertFalse((path / "lost.ldac").exists())

    def test_rejects_repeated_sequence_and_format_change(self):
        data = snoop(hci_record(hci_acl(l2cap(rtp(2, 1)))),
                     hci_record(hci_acl(l2cap(rtp(2, 1)))),
                     hci_record(hci_acl(l2cap(rtp(3, 1, rate=1)))))
        stream, = capture.capture_streams(data)
        self.assertEqual((stream.duplicates, stream.config_changes), (1, 1))


class LdacBlockPrefixTests(unittest.TestCase):
    def test_band_count_and_quantization_units_from_fixed_bytes(self):
        # 0000 0 00: two bands, no extension, gradient mode zero.
        first = payload.parse_block_prefix(lab.BitReader(bytes.fromhex("00")), 2)
        self.assertEqual((first.band_count, first.quantization_units, first.gradient_mode), (2, 8, 0))
        self.assertFalse(first.extension_present)
        self.assertIsNone(first.extension_mode)
        self.assertEqual(first.prefix_bits, 7)
        # 1110 0 11: sixteen bands and gradient mode three.
        last = payload.parse_block_prefix(lab.BitReader(bytes.fromhex("e6")), 1)
        self.assertEqual((last.band_count, last.quantization_units, last.gradient_mode), (16, 34, 3))
        with self.assertRaises(lab.FormatError):
            payload.parse_block_prefix(lab.BitReader(bytes.fromhex("f0")), 1)

    def test_extension_lengths_and_next_field_stereo(self):
        # Four bands, extension mode 3, 3-bit and 5-bit channel extensions,
        # followed by gradient mode 2.
        reader = lab.BitReader(bytes.fromhex("2e0e8554"))
        result = payload.parse_block_prefix(reader, 2)
        self.assertEqual((result.band_count, result.quantization_units), (4, 12))
        self.assertTrue(result.extension_present)
        self.assertEqual((result.extension_mode, result.extension_lengths_bits), (3, (3, 5)))
        self.assertEqual((result.gradient_mode, result.prefix_bits, reader.position), (2, 31, 31))

    def test_first_block_channel_count_follows_ldac_mode(self):
        # The same prefix has one extension in mono and two in stereo mode.
        mono = frame(channels=0)[:3] + bytes.fromhex("2e0ec0") + bytes(161)
        dual = frame(channels=1)[:3] + bytes.fromhex("2e0ec0") + bytes(161)
        stereo = frame(channels=2)[:3] + bytes.fromhex("2e0e8554") + bytes(160)
        for data in (mono, dual):
            result = payload.parse_first_block(data)
            self.assertEqual((result.channels, result.extension_lengths_bits, result.gradient_mode),
                             (1, (3,), 2))
        result = payload.parse_first_block(stereo)
        self.assertEqual((result.channels, result.extension_lengths_bits, result.gradient_mode),
                         (2, (3, 5), 2))

    def test_truncated_prefix_and_frame_boundaries(self):
        for bits in (b"", bytes.fromhex("2e"), bytes.fromhex("2e0e85")):
            with self.subTest(data=bits), self.assertRaises(lab.FormatError):
                payload.parse_block_prefix(lab.BitReader(bits), 2)
        with self.assertRaises(lab.FormatError):
            payload.parse_first_block(frame()[:-1])
        with self.assertRaises(lab.FormatError):
            payload.parse_first_block(frame() + b"\x00")
        with self.assertRaises(lab.FormatError):
            payload.parse_block_prefix(lab.BitReader(b"\x00"), 3)

    def test_extension_values_zero_to_two_skip_no_payload(self):
        for extension_mode, value in enumerate((0x08, 0x0a, 0x0c)):
            # 0000 1 [mode] 01, gradient field crosses the byte boundary.
            reader = lab.BitReader(bytes((value, 0x80)))
            result = payload.parse_block_prefix(reader, 1)
            self.assertEqual(result.extension_mode, extension_mode)
            self.assertEqual(result.extension_lengths_bits, ())
            self.assertEqual((result.gradient_mode, result.prefix_bits), (1, 9))

    def test_max_extension_is_bounded_and_preserves_following_bits(self):
        # Extension flag, mode 3, a single 127-bit field and mode 1.
        bits = "0000" + "1" + "11" + "1111111" + "1" * 127 + "01"
        data = int(bits.ljust((len(bits) + 7) // 8 * 8, "0"), 2).to_bytes((len(bits) + 7) // 8, "big")
        prefix = payload.parse_block_prefix(lab.BitReader(data), 1)
        self.assertEqual(prefix.extension_lengths_bits, (127,))
        self.assertEqual((prefix.gradient_mode, prefix.prefix_bits), (1, 143))
        with self.assertRaises(lab.FormatError):
            payload.parse_block_prefix(lab.BitReader(data[:-1]), 1)

    def test_all_supported_band_indices(self):
        expected = (8, 10, 12, 14, 16, 18, 20, 22, 24, 25, 26, 28, 30, 32, 34)
        for encoded, units in enumerate(expected):
            first_byte = encoded << 4  # no extension, gradient mode 0
            with self.subTest(encoded=encoded):
                parsed = payload.parse_block_prefix(lab.BitReader(bytes((first_byte,))), 1)
                self.assertEqual((parsed.band_count, parsed.quantization_units), (encoded + 2, units))


class _BitWriter:
    def __init__(self):
        self.bits: list[int] = []

    def write(self, val: int, width: int) -> None:
        for b in range(width - 1, -1, -1):
            self.bits.append((val >> b) & 1)

    def write_signed(self, val: int, width: int) -> None:
        self.write(val & ((1 << width) - 1), width)

    def align_byte(self) -> None:
        while len(self.bits) % 8:
            self.bits.append(0)

    def to_bytes(self) -> bytes:
        self.align_byte()
        out = bytearray()
        for i in range(0, len(self.bits), 8):
            byte = 0
            for b in self.bits[i:i + 8]:
                byte = (byte << 1) | b
            out.append(byte)
        return bytes(out)


def _encode_huff(writer: _BitWriter, table, sym: int) -> None:
    for length, code, entry_sym in table:
        if entry_sym == sym:
            writer.write(code, length)
            return
    raise AssertionError(f"symbol {sym} absent in Huffman table")


def _mdct_forward_hann(samples: list[int], n: int) -> list[float]:
    import math
    w = [math.sin(math.pi * (i + 0.5) / (2 * n)) ** 2 for i in range(2 * n)]
    xw = [samples[i] * w[i] for i in range(2 * n)]
    out = []
    for k in range(n):
        acc = sum(xw[i] * math.cos(math.pi / n * (i + 0.5 + n / 2.0) * (k + 0.5))
                  for i in range(2 * n))
        out.append(acc * (2.0 / n))
    return out


def _encode_synth_frame(rate_hz: int, ch_mode: str, bands: int, blocks_pcm: list[list[list[float]]],
                        *, grad_mode: int = 0, qu_l: int = 4, qu_h: int = 12,
                        os_l: int = 2, os_h: int = 6, nadj: int = 2,
                        sfc_modes: tuple[int, ...] = (0, 1), sf_bitlen_idx: int = 1) -> bytes:
    rate_idx = lab.RATES.index(rate_hz)
    ch_idx = lab.CHANNELS.index(ch_mode)
    bw = _BitWriter()
    nqus = payload.QUANTIZATION_UNITS[bands]
    n_samples = 128 if rate_hz <= 48000 else 256
    for blk_specs in blocks_pcm:
        chans = len(blk_specs)
        bw.write(bands - 2, 4)
        bw.write(0, 1)  # no ext
        bw.write(grad_mode, 2)
        if grad_mode == 0:
            bw.write(qu_l, 6)
            bw.write(qu_h - 1, 6)
            bw.write(os_l, 5)
            bw.write(os_h, 5)
            grad = payload._compute_gradient(0, qu_l, qu_h, os_l, os_h, nqus)
        else:
            bw.write(qu_l, 5)
            bw.write(os_l, 5)
            grad = payload._compute_gradient(grad_mode, qu_l, 26, os_l, 31, nqus)
        bw.write(nadj, 5)
        ch0_idsf: list[int] | None = None
        for ch_i, spec_q23 in enumerate(blk_specs):
            # Pick per-band scale factor matching subband peak
            idsf = []
            for q in range(nqus):
                a, b = payload.BAND_STARTS[q], payload.BAND_STARTS[q + 1]
                peak_norm = max(abs(spec_q23[p]) for p in range(a, b)) / float(1 << 23)
                sf = 31
                while sf > 6 and peak_norm < (0.45 * (2.0 ** (sf - 31))):
                    sf -= 1
                idsf.append(sf)
            mode = sfc_modes[min(ch_i, len(sfc_modes) - 1)]
            if ch_i == 1 and mode == 1:
                assert ch0_idsf is not None
                # Clamp diffs within blen range for clean Mode 2 diff test
                bl_idx = min(sf_bitlen_idx, 3)
                max_d = (1 << (bl_idx + 1)) - 1
                for q in range(nqus):
                    d = ((idsf[q] - ch0_idsf[q] + 16) % 32) - 16
                    if abs(d) > max_d:
                        idsf[q] = (ch0_idsf[q] + max(-max_d, min(max_d, d))) & 31
            else:
                # Choose mode 0 delta or mode 1 raw 5-bit so any spectrum fits without constraint
                if ch_i == 0:
                    ch0_idsf = idsf
            bw.write(mode, 1)
            if mode == 0:
                bl = 3  # blen = 6, delta range covers all 0..31 wrap
                bw.write(bl, 2)
                off, wi = 0, 0
                bw.write(off, 5)
                bw.write(wi, 3)
                wgt = payload.SFC_WEIGHTS[wi]
                prev = (idsf[0] + wgt[0]) & 63
                bw.write(prev, 6)
                for q in range(1, nqus):
                    cur = (idsf[q] + wgt[q]) & 63
                    u = (cur - prev) & 63
                    _encode_huff(bw, payload.SF0_HUFF[bl], u)
                    prev = cur
            elif ch_i == 0:
                bw.write(3, 2)  # bitlen = 5 raw
                for q in range(nqus):
                    bw.write(idsf[q], 5)
            else:
                bl_idx = min(sf_bitlen_idx, 3)
                bw.write(bl_idx, 2)
                bitlen = bl_idx + 2
                mask = (1 << bitlen) - 1
                for q in range(nqus):
                    d = ((idsf[q] - ch0_idsf[q] + 16) % 32) - 16
                    _encode_huff(bw, payload.SF1_HUFF[bl_idx], d & mask)

            idwl1, idwl2 = payload._allocate_word_lengths(grad_mode, grad, nadj, idsf, nqus)
            qspec = [0] * n_samples
            rspec = [0] * n_samples
            for q in range(nqus):
                a, b = payload.BAND_STARTS[q], payload.BAND_STARTS[q + 1]
                sf = idsf[q]
                scale = float(1 << 23) * (2.0 ** (sf - 31))
                w1 = payload.WORD_LENGTHS[idwl1[q]]
                max_q = (1 << (w1 - 1)) - 1 if w1 > 0 else 0
                for p in range(a, b):
                    norm = spec_q23[p] / scale if scale else 0.0
                    if idwl1[q] == 1:
                        qval = -1 if norm < -0.5 else (1 if norm > 0.5 else 0)
                    elif idwl1[q] > 1:
                        qval = max(-max_q, min(max_q, round(norm * (max_q + 0.5))))
                    else:
                        qval = 0
                    qspec[p] = qval
                    if idwl2[q] > 0:
                        rem_norm = norm - (qval / (max_q + 0.5))
                        w2 = payload.WORD_LENGTHS[idwl2[q]]
                        max_r = (1 << (w2 - 1)) - 1
                        # Quantize residual: residual step uses GA_IQF[w2] * GA_RSF_15 / 2^31
                        rscale = 1.0 / ((max_q + 0.5) * 1.0)
                        _ = rscale
                        rspec[p] = max(-max_r, min(max_r, round(rem_norm * 32767.5 * (max_r + 0.5))))
                if idwl1[q] == 1:
                    if b - a == 2:
                        t = ((qspec[a] + 1) << 2) | (qspec[a + 1] + 1)
                        bw.write(payload.DE_2DIM.index(t) if t in payload.DE_2DIM else 0, 3)
                    else:
                        for p in range(a, b, 4):
                            idx4 = (((qspec[p] + 1) * 27) + ((qspec[p + 1] + 1) * 9)
                                    + ((qspec[p + 2] + 1) * 3) + (qspec[p + 3] + 1))
                            bw.write(idx4, 7)
                elif idwl1[q] > 1:
                    for p in range(a, b):
                        bw.write_signed(qspec[p], w1)
            for q in range(nqus):
                if idwl2[q] > 0:
                    w2 = payload.WORD_LENGTHS[idwl2[q]]
                    for p in range(payload.BAND_STARTS[q], payload.BAND_STARTS[q + 1]):
                        bw.write_signed(rspec[p], w2)
        bw.align_byte()
    raw_payload = bw.to_bytes()
    plen = len(raw_payload)
    idx_len = plen - 1
    hdr = bytes((0xAA, (rate_idx << 5) | (ch_idx << 3) | (idx_len >> 6), ((idx_len & 63) << 2) | 0))
    return hdr + raw_payload


class LdacDecoderTests(unittest.TestCase):
    @staticmethod
    def _compile_c_decoder(tmp_dir: Path):
        import ctypes
        import os
        root = Path(__file__).resolve().parent.parent
        so_path = tmp_dir / "libphon_ldac_dec.so"
        cc = os.environ.get("CC", "cc")
        subprocess.run(
            [cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC",
             f"-I{root / 'dsp' / 'include'}", f"-I{root / 'dsp' / 'src'}",
             str(root / "dsp" / "src" / "ldac_dec.c"), "-o", str(so_path)],
            check=True,
        )
        lib = ctypes.CDLL(str(so_path))

        class LdacHdr(ctypes.Structure):
            _fields_ = [
                ("sample_rate_hz", ctypes.c_uint32),
                ("ch_mode", ctypes.c_int),
                ("payload_bytes", ctypes.c_uint16),
                ("samples_per_channel", ctypes.c_uint16),
                ("status", ctypes.c_uint8),
            ]

        lib.phon_ldac_dec_state_size.argtypes = []
        lib.phon_ldac_dec_state_size.restype = ctypes.c_size_t
        state_sz = lib.phon_ldac_dec_state_size()

        class LdacDec(ctypes.Structure):
            _fields_ = [("raw", ctypes.c_uint8 * state_sz)]

        lib.phon_ldac_dec_init.argtypes = [ctypes.POINTER(LdacDec)]
        lib.phon_ldac_dec_reset.argtypes = [ctypes.POINTER(LdacDec)]
        lib.phon_ldac_dec_frame.argtypes = [
            ctypes.POINTER(LdacDec), ctypes.c_char_p, ctypes.c_size_t,
            ctypes.POINTER(ctypes.c_int32), ctypes.c_size_t, ctypes.POINTER(LdacHdr),
        ]
        lib.phon_ldac_dec_frame.restype = ctypes.c_int
        return ctypes, lib, LdacDec, LdacHdr

    def test_roundtrip_tdac_and_c11_parity_48k_96k_modes(self):
        import math
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            ctypes, lib, LdacDec, LdacHdr = self._compile_c_decoder(tmp_path)

            configs = [
                (48000, "stereo", 12, 0, (0, 1)),
                (96000, "stereo", 16, 2, (1, 1)),
                (88200, "stereo", 16, 3, (0, 0)),
                (48000, "dual", 10, 1, (0,)),
                (44100, "mono", 10, 3, (0,)),
                (44100, "stereo", 12, 1, (1, 0)),
            ]
            for rate_hz, mode, bands, grad_mode, sfc_modes in configs:
                n = 128 if rate_hz <= 48000 else 256
                chans = 1 if mode == "mono" else 2
                total_frames = 5
                sig = [
                    [int(round(3200000.0 * math.sin(2.0 * math.pi * (900.0 + 400.0 * c) * i / rate_hz)))
                     for i in range(n * (total_frames + 1))]
                    for c in range(chans)
                ]
                encoded = bytearray()
                for f in range(total_frames):
                    specs = [_mdct_forward_hann(sig[c][f * n:(f + 2) * n], n) for c in range(chans)]
                    blocks = [[specs[0]], [specs[1]]] if mode == "dual" else [specs]
                    encoded.extend(_encode_synth_frame(
                        rate_hz, mode, bands, blocks, grad_mode=grad_mode,
                        qu_l=3, qu_h=15, os_l=1, os_h=7, nadj=3, sfc_modes=sfc_modes, sf_bitlen_idx=2,
                    ))

                hdr, py_pcm_bytes = payload.decode_frames(bytes(encoded))
                self.assertEqual((hdr.sample_rate_hz, hdr.channel_mode), (rate_hz, mode))

                dec = LdacDec()
                lib.phon_ldac_dec_init(ctypes.byref(dec))
                out_buf = (ctypes.c_int32 * (n * chans))()
                c_hdr = LdacHdr()
                c_pcm_bytes = bytearray()
                offset = 0
                for frame_hdr in lab.parse_frames(bytes(encoded)):
                    chunk = bytes(encoded[offset:offset + frame_hdr.frame_bytes])
                    offset += frame_hdr.frame_bytes
                    got_n = lib.phon_ldac_dec_frame(ctypes.byref(dec), chunk, len(chunk),
                                                   out_buf, n, ctypes.byref(c_hdr))
                    self.assertEqual(got_n, n)
                    for i in range(n * chans):
                        c_pcm_bytes.extend(int(out_buf[i]).to_bytes(3, "little", signed=True))

                parity = lab.compare_pcm(py_pcm_bytes, bytes(c_pcm_bytes), 24, chans, tolerance=3)
                self.assertTrue(parity["matches"], f"{rate_hz}/{mode}: {parity}")

                # Steady-state TDAC frame 3 must reconstruct the original waveform accurately
                py_samples = lab.pcm_samples(py_pcm_bytes, 24, chans)
                start_idx = 3 * n * chans
                for c in range(chans):
                    ref_slice = sig[c][3 * n:4 * n]
                    got_slice = [py_samples[start_idx + i * chans + c] for i in range(n)]
                    err = max(abs(a - b) for a, b in zip(ref_slice, got_slice))
                    self.assertLess(err, 60000, f"{rate_hz}/{mode} ch={c} max err={err}")

                # Verify CLI decode-ldac end-to-end
                ldac_file = tmp_path / f"{rate_hz}_{mode}.ldac"
                pcm_file = tmp_path / f"{rate_hz}_{mode}.pcm"
                ldac_file.write_bytes(bytes(encoded))
                cli = subprocess.run(
                    [sys.executable, str(TOOLS / "ldac_lab.py"), "decode-ldac",
                     str(ldac_file), str(pcm_file)],
                    capture_output=True, text=True, check=True,
                )
                meta = json.loads(cli.stdout)
                self.assertEqual(meta["sample_rate_hz"], rate_hz)
                self.assertEqual(pcm_file.read_bytes(), py_pcm_bytes)

    def test_residual_alloc_and_sfc_mode1_weighted_offset(self):
        # Construct an explicit mono frame exercising idwl2>0, idwl1=1 (2D+4D),
        # positive & negative gradient slope, and sfc_mode=1 weighted offset (bitlen=4).
        bw = _BitWriter()
        bands = 10  # nqus = 24
        bw.write(bands - 2, 4)
        bw.write(0, 1)  # no ext
        bw.write(0, 2)  # grad_mode = 0
        bw.write(2, 6)  # qu_l = 2
        bw.write(5, 6)  # qu_h = 6 (qu_h - 1 = 5)
        bw.write(0, 5)  # os_l = 0
        bw.write(26, 5) # os_h = 26 -> low bands keep idsf<=30 -> idwl2>0, high bands dip -> idwl1=1!
        bw.write(4, 5)  # nadj = 4
        # sfc_mode = 1, ch = 0, bl = 2 (bitlen = 4 <= 4 -> offset + weight)
        bw.write(1, 1)
        bw.write(2, 2)
        bw.write(16, 5) # off = 16
        bw.write(0, 3)  # wi = 0
        vals = [15 - q if q < 16 else 0 for q in range(24)]
        idsf = [16 + vals[q] - payload.SFC_WEIGHTS[0][q] for q in range(24)]
        for q in range(24):
            bw.write(vals[q], 4)
        grad = payload._compute_gradient(0, 2, 6, 0, 26, 24)
        idwl1, idwl2 = payload._allocate_word_lengths(0, grad, 4, idsf, 24)
        self.assertTrue(any(w == 1 for w in idwl1))
        self.assertTrue(any(w > 0 for w in idwl2))
        for q in range(24):
            ns = payload.SAMPLES_PER_QU[q]
            if idwl1[q] == 1:
                if ns == 2:
                    bw.write(0, 3)
                else:
                    for _ in range(ns // 4):
                        bw.write(40, 7)  # center zero (40 -> 1,1,1,1 -> 0,0,0,0)
            else:
                for p in range(ns):
                    bw.write_signed((p + q) % 3 - 1, payload.WORD_LENGTHS[idwl1[q]])
        for q in range(24):
            if idwl2[q] > 0:
                for p in range(payload.SAMPLES_PER_QU[q]):
                    bw.write_signed(1 if (p & 1) else -1, payload.WORD_LENGTHS[idwl2[q]])
        raw = bw.to_bytes()
        hdr = bytes((0xAA, (1 << 5) | (0 << 3) | ((len(raw) - 1) >> 6), (((len(raw) - 1) & 63) << 2)))
        frm = hdr + raw
        _, py_pcm = payload.decode_frames(frm)
        with tempfile.TemporaryDirectory() as tmp:
            ctypes, lib, LdacDec, LdacHdr = self._compile_c_decoder(Path(tmp))
            dec = LdacDec()
            lib.phon_ldac_dec_init(ctypes.byref(dec))
            out_buf = (ctypes.c_int32 * 128)()
            c_hdr = LdacHdr()
            self.assertEqual(lib.phon_ldac_dec_frame(ctypes.byref(dec), frm, len(frm),
                                                    out_buf, 128, ctypes.byref(c_hdr)), 128)
            c_pcm = b"".join(int(out_buf[i]).to_bytes(3, "little", signed=True) for i in range(128))
            self.assertEqual(lab.compare_pcm(py_pcm, c_pcm, 24, 1, tolerance=3)["matches"], True)

    def test_c11_decoder_rejects_invalid_inputs(self):
        with tempfile.TemporaryDirectory() as tmp:
            ctypes, lib, LdacDec, LdacHdr = self._compile_c_decoder(Path(tmp))
            dec = LdacDec()
            lib.phon_ldac_dec_init(ctypes.byref(dec))
            out_buf = (ctypes.c_int32 * 512)()
            c_hdr = LdacHdr()
            bad = b"\xab\x70\x00" + bytes(10)
            self.assertEqual(lib.phon_ldac_dec_frame(ctypes.byref(dec), bad, len(bad),
                                                    out_buf, 256, ctypes.byref(c_hdr)), -1)


if __name__ == "__main__":
    unittest.main()

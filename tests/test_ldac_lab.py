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


if __name__ == "__main__":
    unittest.main()

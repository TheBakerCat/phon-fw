#!/usr/bin/env python3
"""Extract consecutive LDAC frames from an Android H4 btsnoop capture.

Run `scan CAPTURE` to list anonymous stream numbers, then `extract CAPTURE
STREAM OUTPUT.ldac` to write a contiguous compressed fixture. Audio and device
identifiers are not printed. The input capture remains untouched.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import struct
import sys
from dataclasses import dataclass, field
from pathlib import Path

from ldac_lab import FormatError, FrameHeader, parse_a2dp_payload

SNOOP_HEADER = struct.Struct(">8sII")
SNOOP_RECORD = struct.Struct(">IIIIQ")
L2CAP_HEADER = struct.Struct("<HH")
ACL_HEADER = struct.Struct("<HH")
MAX_CAPTURED_RECORD = 1024 * 1024


@dataclass(frozen=True)
class L2capPacket:
    timestamp_us: int
    handle: int
    received: bool
    cid: int
    payload: bytes
    connection: int


@dataclass
class CaptureQuality:
    truncated_records: int = 0
    reported_drops: int = 0


@dataclass
class Stream:
    number: int
    packets: int = 0
    frames: int = 0
    gaps: int = 0
    duplicates: int = 0
    config_changes: int = 0
    encoded_bytes: int = 0
    decoded_samples: int = 0
    rates: set[int] = field(default_factory=set)
    modes: set[str] = field(default_factory=set)
    _last_sequence: int | None = None
    _last_config: tuple[int, str] | None = None
    _data: bytearray = field(default_factory=bytearray, repr=False)

    def add(self, sequence: int, frames: list[FrameHeader], audio: bytes, collect: bool) -> None:
        if self._last_sequence is not None:
            distance = (sequence - self._last_sequence) & 0xffff
            if distance == 0:
                self.duplicates += 1
            elif distance != 1:
                self.gaps += 1
        self._last_sequence = sequence
        self.packets += 1
        self.frames += len(frames)
        self.encoded_bytes += len(audio)
        for frame in frames:
            config = (frame.sample_rate_hz, frame.channel_mode)
            if self._last_config is not None and self._last_config != config:
                self.config_changes += 1
            self._last_config = config
            self.rates.add(frame.sample_rate_hz)
            self.modes.add(frame.channel_mode)
            self.decoded_samples += frame.samples_per_channel
        if collect:
            self._data.extend(audio)

    def report(self) -> dict[str, object]:
        return {
            "stream": self.number,
            "packets": self.packets,
            "frames": self.frames,
            "encoded_bytes": self.encoded_bytes,
            "samples_per_channel": self.decoded_samples,
            "sample_rates_hz": sorted(self.rates),
            "channel_modes": sorted(self.modes),
            "sequence_discontinuities": self.gaps,
            "duplicate_sequences": self.duplicates,
            "configuration_changes": self.config_changes,
        }


def l2cap_packets(data: bytes, quality: CaptureQuality | None = None):
    """Yield complete L2CAP packets in capture order, reassembling HCI ACL fragments."""
    if len(data) < SNOOP_HEADER.size:
        raise FormatError("truncated btsnoop header")
    magic, version, datalink = SNOOP_HEADER.unpack_from(data)
    if (magic, version, datalink) != (b"btsnoop\0", 1, 1002):
        raise FormatError("expected version 1 H4 btsnoop capture")
    pos = SNOOP_HEADER.size
    pending: dict[tuple[int, bool], tuple[int, int | None, bytearray]] = {}
    generations: dict[int, int] = {}
    previous_drops = 0
    while pos < len(data):
        if len(data) - pos < SNOOP_RECORD.size:
            raise FormatError("truncated btsnoop record header")
        original, captured, flags, drops, timestamp = SNOOP_RECORD.unpack_from(data, pos)
        pos += SNOOP_RECORD.size
        if captured > MAX_CAPTURED_RECORD or captured > original or captured > len(data) - pos:
            raise FormatError("invalid btsnoop record length")
        record = data[pos:pos + captured]
        pos += captured
        if drops != previous_drops:
            pending.clear()
            previous_drops = drops
        if quality is not None:
            quality.reported_drops = max(quality.reported_drops, drops)
        if captured != original:
            if quality is not None:
                quality.truncated_records += 1
            pending.clear()
            continue
        if len(record) >= 7 and record[0:3] == b"\x04\x05\x04" and record[3] == 0:
            handle = int.from_bytes(record[4:6], "little") & 0xfff
            generations[handle] = generations.get(handle, 0) + 1
            pending.pop((handle, False), None)
            pending.pop((handle, True), None)
        if not record or record[0] != 2:
            continue
        if len(record) < 1 + ACL_HEADER.size:
            raise FormatError("truncated HCI ACL header")
        handle_flags, size = ACL_HEADER.unpack_from(record, 1)
        fragment = record[1 + ACL_HEADER.size:]
        if size != len(fragment):
            raise FormatError("HCI ACL length does not match record")
        handle = handle_flags & 0xfff
        boundary = (handle_flags >> 12) & 3
        received = bool(flags & 1)
        key = (handle, received)
        if boundary != 1:
            pending.pop(key, None)
            if len(fragment) < L2CAP_HEADER.size:
                if boundary != 3:
                    pending[key] = (timestamp, None, bytearray(fragment))
                continue
            payload_size, cid = L2CAP_HEADER.unpack_from(fragment)
            expected = payload_size + L2CAP_HEADER.size
            if len(fragment) > expected:
                continue
            if boundary == 3 and len(fragment) != expected:
                continue
            if len(fragment) == expected:
                yield L2capPacket(timestamp, handle, received, cid, fragment[4:], generations.get(handle, 0))
            else:
                pending[key] = (timestamp, expected, bytearray(fragment))
        elif key in pending:
            started, expected, buf = pending[key]
            buf.extend(fragment)
            if expected is None:
                if len(buf) < L2CAP_HEADER.size:
                    continue
                payload_size, _ = L2CAP_HEADER.unpack_from(buf)
                expected = payload_size + L2CAP_HEADER.size
                pending[key] = (started, expected, buf)
            if len(buf) > expected:
                del pending[key]
            elif len(buf) == expected:
                del pending[key]
                _, cid = L2CAP_HEADER.unpack_from(buf)
                yield L2capPacket(started, handle, received, cid, bytes(buf[4:]), generations.get(handle, 0))


def rtp_ldac(payload: bytes) -> tuple[int, int, list[FrameHeader], bytes]:
    """Validate the RTP envelope and return sequence, SSRC, frames and raw LDAC."""
    if len(payload) < 13 or payload[0] >> 6 != 2:
        raise FormatError("not a complete RTP packet")
    first = payload[0]
    at = 12 + (first & 15) * 4
    if at > len(payload):
        raise FormatError("truncated RTP CSRC list")
    if first & 0x10:
        if at + 4 > len(payload):
            raise FormatError("truncated RTP extension header")
        words = int.from_bytes(payload[at + 2:at + 4], "big")
        at += 4 + words * 4
        if at > len(payload):
            raise FormatError("truncated RTP extension")
    end = len(payload)
    if first & 0x20:
        padding = payload[-1]
        if padding == 0 or padding > end - at:
            raise FormatError("invalid RTP padding")
        end -= padding
    body = payload[at:end]
    frames = parse_a2dp_payload(body)
    sequence = int.from_bytes(payload[2:4], "big")
    ssrc = int.from_bytes(payload[8:12], "big")
    return sequence, ssrc, frames, body[1:]


def capture_streams(data: bytes, quality: CaptureQuality | None = None,
                    collect: bool = True) -> list[Stream]:
    streams: dict[tuple[int, int, bool, int, int], Stream] = {}
    for packet in l2cap_packets(data, quality):
        # Dynamic L2CAP CIDs carry AVDTP media. Reject signalling and fixed CIDs.
        if packet.cid < 0x40:
            continue
        try:
            sequence, ssrc, frames, audio = rtp_ldac(packet.payload)
        except FormatError:
            continue
        key = (packet.handle, packet.connection, packet.received, packet.cid, ssrc)
        if key not in streams:
            streams[key] = Stream(number=len(streams) + 1)
        streams[key].add(sequence, frames, audio, collect)
    return list(streams.values())


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    scan = commands.add_parser("scan", help="list anonymous LDAC RTP streams")
    scan.add_argument("capture", type=Path)
    extract = commands.add_parser("extract", help="write one complete, consecutive frame stream")
    extract.add_argument("capture", type=Path)
    extract.add_argument("stream", type=int)
    extract.add_argument("output", type=Path)
    args = parser.parse_args(argv)
    try:
        quality = CaptureQuality()
        streams = capture_streams(args.capture.read_bytes(), quality, collect=args.command == "extract")
        quality_report = {
            "reported_drops": quality.reported_drops,
            "truncated_records": quality.truncated_records,
        }
        if args.command == "scan":
            print(json.dumps({"capture": quality_report, "streams": [stream.report() for stream in streams]},
                             indent=2))
            return 0
        if args.stream < 1 or args.stream > len(streams):
            raise FormatError("unknown stream number")
        stream = streams[args.stream - 1]
        if (quality.reported_drops or quality.truncated_records or stream.gaps or
                stream.duplicates or stream.config_changes):
            raise FormatError("capture has loss or stream is discontinuous or changes format; no fixture written")
        # Create only. Repeated extraction must not overwrite a fixture or capture.
        with args.output.open("xb") as output:
            output.write(stream._data)
        report = stream.report()
        report["capture"] = quality_report
        report["sha256"] = hashlib.sha256(stream._data).hexdigest()
        print(json.dumps(report, indent=2))
        return 0
    except (OSError, FormatError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Pure-Python Native Firmware Packer, Verifier & 2 MB NOR Dump Merger for Phon S40.

Target SoC: JieLi JL7083F6 (JL708N / br50), 2 MB internal SPI NOR, chip_key = 0x3496.

Capabilities:
1. Packs custom `app.bin` + `stream.bin` + S40 board assets into:
   - `phon_s40.ufw`: 13-entry Dual-Bank JLUFW v4 container (`flash.bin` 4 KB aligned +
     `flash2.bin` 256 B aligned), preserving factory `ANCIF` (0x1FE000) & `ANCIF1` (0x1FE100)
     by default (`type = 0x00`).
   - `phon_s40.phonota`: Signed raw passive-bank OTA image (`128 B` manifest header +
     `raw_flash[0x1020 : 0x1020 + el]` ciphertext, `CRC16-XMODEM`, `SHA-256`, and
     deterministic RFC 6979 NIST P-256 ECDSA signature).
2. Supports `--from-flash-dump <dump_2mb.bin>`:
   - Cryptographically recovers & verifies `chip_key` (`0x3496`) from Bank 1 / Bank 2.
   - Extracts factory `ANCIF` (`0x1FE000`) and `ANCIF1` (`0x1FE100`) calibration sectors.
   - Emits a merged 2 MB NOR image (`--output-merged-dump`) updating Bank 1/2 while
     keeping `VM` (`0x1F5000`), `BTIF` (`0x1FD000`), `ANCIF`/`ANCIF1` (`0x1FE000`), and
     `key_mac` (`0x1FF000`) 100% untouched, with strict Zero-PII MAC redaction in logs.
3. Self-contained bit-exact round-trip verifier (`--verify` / `--verify-ota`).
"""

from __future__ import annotations

import argparse
import binascii
import hashlib
import hmac
import os
import re
import struct
import sys
from dataclasses import dataclass
from pathlib import Path

FW_ROOT = Path(__file__).resolve().parent.parent
WORKSPACE_ROOT = FW_ROOT.parent
DEFAULT_BASE_UFW = Path(
    os.environ.get("PHON_BASE_UFW")
    or str(WORKSPACE_ROOT / "_archive/firmware/S40/v1.0.3.0/update_s40_1030.ufw")
)
DEFAULT_STREAM_BIN = FW_ROOT / "boards/phon_s40/assets/stream.bin"


def find_default_sdk_p11_bin() -> Path | None:
    cands: list[Path] = []
    for env_key in ("JIELI_BR50_SDK_DIR", "JIELI_SDK_ROOT"):
        env_val = os.environ.get(env_key)
        if env_val:
            cands.append(Path(env_val) / "cpu/br50/tools/p11_code.bin")
    cands.extend([
        Path("/sdk/cpu/br50/tools/p11_code.bin"),
        WORKSPACE_ROOT.parent.parent / "git-repos/jieli-gitlab/ai_test/jl708n/SDK/cpu/br50/tools/p11_code.bin",
    ])
    for cand in cands:
        if cand.is_file():
            return cand
    return None


def _ref_jl_crypt(data: bytes, key: int = 0xFFFF) -> bytes:
    out = bytearray(len(data))
    k = key & 0xFFFF
    for i, b in enumerate(data):
        out[i] = b ^ (k & 0xFF)
        k = ((k << 1) ^ (0x1021 if (k & 0x8000) else 0)) & 0xFFFF
    return bytes(out)


def derive_chip_key_from_tail(tail_32: bytes) -> int:
    assert len(tail_32) >= 32
    s = sum(tail_32[0:16]) & 0xFFFFFFFF
    low = s & 0xFF
    thr = 0xAA if low > 0xDF else (0x55 if low < 0x11 else low)
    res = 0
    for i in range(16):
        if thr > (tail_32[i] ^ tail_32[31 - i]):
            res |= 1 << (15 - i)
    return res & 0xFFFF


def crc16_xmodem(data: bytes, init: int = 0) -> int:
    """C-accelerated CRC-16/XMODEM (poly=0x1021)."""
    return binascii.crc_hqx(data, init & 0xFFFF)


def jl_crypt(data: bytes, key: int = 0xFFFF) -> bytes:
    return _ref_jl_crypt(data, key)


# GF(2)-linear 32-byte keystream tables for 10x faster jl_sector_crypt (~7 ms / MB)
_KS_LO = [int.from_bytes(_ref_jl_crypt(b"\x00" * 32, i), "little") for i in range(256)]
_KS_HI = [int.from_bytes(_ref_jl_crypt(b"\x00" * 32, i << 8), "little") for i in range(256)]


def jl_sector_crypt(data: bytes, chip_key: int, base_addr: int = 0) -> bytes:
    n = len(data)
    full = (n // 0x20) * 0x20
    out = bytearray(n)
    mv = memoryview(out)
    for off in range(0, full, 0x20):
        k = (chip_key ^ (((base_addr + off) >> 2) & 0xFFFF)) & 0xFFFF
        ks = _KS_LO[k & 0xFF] ^ _KS_HI[k >> 8]
        mv[off : off + 0x20] = (
            int.from_bytes(data[off : off + 0x20], "little") ^ ks
        ).to_bytes(0x20, "little")
    if full < n:
        k = (chip_key ^ (((base_addr + full) >> 2) & 0xFFFF)) & 0xFFFF
        mv[full:n] = _ref_jl_crypt(data[full:n], k)
    return bytes(out)


# =============================================================================
# Constants & Phon S40 2 MB SPI NOR Geometry
# =============================================================================
PHON_CHIP_KEY = 0x3496
PHON_FLASH_SIZE = 0x200000  # 2,097,152 B
PHON_BANK1_BASE = 0x001000
PHON_BANK1_DATA = 0x001020
PHON_BANK2_BASE = 0x0FB000
PHON_BANK2_DATA = 0x0FB020
PHON_BANK_MAX_EL = 0x0F7000  # 1,011,712 B (988 KB; leaves 0x1F3000 tentative & 0x1F4000 crash free)
PHON_TENTATIVE_META_OFF = 0x1F3000
PHON_CRASH_SECTOR_OFF = 0x1F4000
PHON_VM_OFF = 0x1F5000
PHON_VM_LEN = 0x008000
PHON_BTIF_OFF = 0x1FD000
PHON_BTIF_LEN = 0x001000
PHON_ANCIF_OFF = 0x1FE000
PHON_ANCIF_LEN = 0x000100
PHON_ANCIF1_OFF = 0x1FE100
PHON_ANCIF1_MAX_LEN = 0x000F00
PHON_KEY_MAC_OFF = 0x1FF000
PHON_KEY_MAC_LEN = 0x001000

STOCK_BANK_EL = 0x0EB594
FLASH_BURNER_TRAILER = bytes.fromhex("5f7869b1ae00ffff")

# .phonota 128-byte Signed OTA Container Header
PHONOTA_MAGIC = b"PHONOTA\x01"
PHONOTA_HW_ID = 0x00004A4C3730384E  # "JL708N"
PHONOTA_HEADER_SIZE = 128

# Published RFC 6979 §A.2.5 test scalar for standalone packer tests.
# Target firmware trusts only the key explicitly provisioned at build time.
DEFAULT_DEV_PRIVATE_SCALAR = 0xC9AFA9D845BA75166B5C215767B1D6934E50C3DB36E89B127B8A622B120F6721
DEFAULT_DEV_SIGNING_SEED = b"rfc6979-p256-default"

# Zero-PII redaction helper for any accidental colon/dash hex sequences
_MAC_RE = re.compile(r"(?:[0-9A-Fa-f]{2}[:-]){5}[0-9A-Fa-f]{2}")


def redact_pii(text: str) -> str:
    return _MAC_RE.sub("XX:XX:XX:XX:XX:XX", text)


def align_up(val: int, align: int) -> int:
    return (val + align - 1) & ~(align - 1)


# =============================================================================
# Pure-Python Deterministic NIST P-256 (secp256r1 / RFC 6979) ECDSA
# =============================================================================
_P256_P = 0xFFFFFFFF00000001000000000000000000000000FFFFFFFFFFFFFFFFFFFFFFFF
_P256_A = _P256_P - 3
_P256_B = 0x5AC635D8AA3A93E7B3EBBD55769886BC651D06B0CC53B0F63BCE3C3E27D2604B
_P256_N = 0xFFFFFFFF00000000FFFFFFFFFFFFFFFFBCE6FAADA7179E84F3B9CAC2FC632551
_P256_GX = 0x6B17D1F2E12C4247F8BCE6E563A440F277037D812DEB33A0F4A13945D898C296
_P256_GY = 0x4FE342E2FE1A7F9B8EE7EB4A7C0F9E162BCE33576B315ECECBB6406837BF51F5


def _p256_is_on_curve(pt: tuple[int, int] | None) -> bool:
    if pt is None:
        return True
    x, y = pt
    if not (0 <= x < _P256_P and 0 <= y < _P256_P):
        return False
    return (y * y - (x * x * x + _P256_A * x + _P256_B)) % _P256_P == 0


def _p256_add(
    p1: tuple[int, int] | None, p2: tuple[int, int] | None
) -> tuple[int, int] | None:
    if p1 is None:
        return p2
    if p2 is None:
        return p1
    x1, y1 = p1
    x2, y2 = p2
    if x1 == x2:
        if (y1 + y2) % _P256_P == 0:
            return None
        lam = ((3 * x1 * x1 + _P256_A) * pow(2 * y1, -1, _P256_P)) % _P256_P
    else:
        lam = ((y2 - y1) * pow(x2 - x1, -1, _P256_P)) % _P256_P
    x3 = (lam * lam - x1 - x2) % _P256_P
    y3 = (lam * (x1 - x3) - y1) % _P256_P
    return x3, y3


def _p256_mul(k: int, pt: tuple[int, int]) -> tuple[int, int] | None:
    res: tuple[int, int] | None = None
    addend: tuple[int, int] | None = pt
    scalar = k
    while scalar > 0:
        if scalar & 1:
            res = _p256_add(res, addend)
        addend = _p256_add(addend, addend)
        scalar >>= 1
    return res


def derive_dev_private_key(seed: bytes = DEFAULT_DEV_SIGNING_SEED) -> int:
    if seed == DEFAULT_DEV_SIGNING_SEED:
        return DEFAULT_DEV_PRIVATE_SCALAR
    digest = hashlib.sha256(seed).digest()
    d = (int.from_bytes(digest, "big") % (_P256_N - 1)) + 1
    return d


def p256_public_key_xy(priv_scalar: int) -> bytes:
    assert 1 <= priv_scalar < _P256_N
    pt = _p256_mul(priv_scalar, (_P256_GX, _P256_GY))
    assert pt is not None and _p256_is_on_curve(pt)
    return pt[0].to_bytes(32, "big") + pt[1].to_bytes(32, "big")


def _rfc6979_p256_k(priv_scalar: int, hash32: bytes) -> int:
    assert len(hash32) == 32
    x_bytes = priv_scalar.to_bytes(32, "big")
    h1_int = int.from_bytes(hash32, "big") % _P256_N
    h1_bytes = h1_int.to_bytes(32, "big")
    v = b"\x01" * 32
    k = b"\x00" * 32
    k = hmac.new(k, v + b"\x00" + x_bytes + h1_bytes, hashlib.sha256).digest()
    v = hmac.new(k, v, hashlib.sha256).digest()
    k = hmac.new(k, v + b"\x01" + x_bytes + h1_bytes, hashlib.sha256).digest()
    v = hmac.new(k, v, hashlib.sha256).digest()
    while True:
        v = hmac.new(k, v, hashlib.sha256).digest()
        cand = int.from_bytes(v, "big")
        if 1 <= cand < _P256_N:
            return cand
        k = hmac.new(k, v + b"\x00", hashlib.sha256).digest()
        v = hmac.new(k, v, hashlib.sha256).digest()


def ecdsa_p256_sign_digest(priv_scalar: int, digest32: bytes) -> bytes:
    """Sign a 32-byte SHA-256 digest with NIST P-256, returning 64-byte raw (r || s)."""
    assert len(digest32) == 32
    z = int.from_bytes(digest32, "big")
    k = _rfc6979_p256_k(priv_scalar, digest32)
    pt = _p256_mul(k, (_P256_GX, _P256_GY))
    assert pt is not None
    r = pt[0] % _P256_N
    assert r != 0
    s = (pow(k, -1, _P256_N) * (z + r * priv_scalar)) % _P256_N
    assert s != 0
    # Canonical low-S normalization
    if s > (_P256_N // 2):
        s = _P256_N - s
    return r.to_bytes(32, "big") + s.to_bytes(32, "big")


def ecdsa_p256_verify_digest(pubkey_xy64: bytes, digest32: bytes, sig_rs64: bytes) -> bool:
    """Verify a 64-byte raw (r || s) NIST P-256 signature against a 32-byte SHA-256 digest."""
    if len(pubkey_xy64) != 64 or len(digest32) != 32 or len(sig_rs64) != 64:
        return False
    qx = int.from_bytes(pubkey_xy64[:32], "big")
    qy = int.from_bytes(pubkey_xy64[32:], "big")
    if (qx == 0 and qy == 0) or not _p256_is_on_curve((qx, qy)):
        return False
    r = int.from_bytes(sig_rs64[:32], "big")
    s = int.from_bytes(sig_rs64[32:], "big")
    if not (1 <= r < _P256_N and 1 <= s < _P256_N):
        return False
    z = int.from_bytes(digest32, "big")
    w = pow(s, -1, _P256_N)
    u1 = (z * w) % _P256_N
    u2 = (r * w) % _P256_N
    pt = _p256_add(_p256_mul(u1, (_P256_GX, _P256_GY)), _p256_mul(u2, (qx, qy)))
    if pt is None:
        return False
    return (pt[0] % _P256_N) == r


# =============================================================================
# JLFS v22 & JLUFW v4 Extraction, Packing, and Verification
# =============================================================================
@dataclass
class UfwTemplate:
    chip_name: str
    ver: int
    data_off: int
    chip_key: int
    entries_meta: list[tuple[int, int, int, int, int, int, bytes, str, bytes]]
    flash1_root_4k: bytes  # raw_flash1[0x0000:0x1000]
    flash2_root_4k: bytes  # raw_flash2[0x0000:0x1000]
    bank_part_dir: bytes  # plain_bank[0x0040:0x0100] (VM, PRCT, BTIF, ANCIF, ANCIF1)
    stock_app_bin: bytes
    tone_en: bytes
    cfg_tool_bin: bytes
    p11_code_bin: bytes
    stock_stream_bin: bytes
    config_dat: bytes


def _build_jlfs_hdr(
    dcrc: int,
    addr: int,
    length: int,
    attr: int,
    res: int,
    idx: int,
    name: str,
) -> bytes:
    name_bytes = name.encode("ascii")
    assert len(name_bytes) < 16
    raw_name = name_bytes + b"\x00" + (b"\xff" * (16 - len(name_bytes) - 1))
    hdr = bytearray(32)
    struct.pack_into("<HHIIBBH", hdr, 0, 0, dcrc & 0xFFFF, addr, length, attr, res, idx)
    hdr[16:32] = raw_name
    hcrc = crc16_xmodem(bytes(hdr[2:32]))
    struct.pack_into("<H", hdr, 0, hcrc)
    return bytes(hdr)


def parse_inline_jlfs_chain(plain_bank: bytes, start_off: int, end_off: int) -> dict[str, bytes]:
    """Walk the inline JLFS v22 file chain from `start_off` to `end_off`."""
    files: dict[str, bytes] = {}
    pos = start_off
    while pos < end_off:
        if pos + 0x20 > end_off:
            raise ValueError(f"Truncated inline JLFS header at bank+0x{pos:06x}")
        hdr = plain_bank[pos : pos + 0x20]
        hcrc, dcrc, addr, length, _attr, _res, idx = struct.unpack_from("<HHIIBBH", hdr, 0)
        calc_hcrc = crc16_xmodem(hdr[2:32])
        if hcrc != calc_hcrc:
            raise ValueError(
                f"Inline JLFS header CRC mismatch at bank+0x{pos:06x}: 0x{hcrc:04x} != 0x{calc_hcrc:04x}"
            )
        name = hdr[16:32].split(b"\x00")[0].decode("ascii", errors="replace")
        if addr != 0x20 or length < 0x20 or pos + length > end_off:
            raise ValueError(
                f"Invalid inline JLFS entry {name!r} at bank+0x{pos:06x}: addr=0x{addr:x} len=0x{length:x}"
            )
        payload = plain_bank[pos + addr : pos + length]
        calc_dcrc = crc16_xmodem(payload) if len(payload) > 0 else 0x0000
        if dcrc != calc_dcrc:
            raise ValueError(
                f"Inline JLFS payload CRC mismatch on {name!r}: 0x{dcrc:04x} != 0x{calc_dcrc:04x}"
            )
        files[name] = payload
        pos += length
        if idx == 0x0001:
            break
    if pos != end_off:
        raise ValueError(f"Inline JLFS chain ended at 0x{pos:06x}, expected 0x{end_off:06x}")
    return files


def load_ufw_template(ufw_path: Path = DEFAULT_BASE_UFW) -> UfwTemplate:
    ufw = ufw_path.read_bytes()
    h0 = jl_crypt(ufw[:0x40], 0xFFFF)
    hcrc0, dir_crc, flen, n_ent, ver, data_off = struct.unpack_from("<HHIHHI", h0, 0)
    if hcrc0 != crc16_xmodem(h0[2:]) or flen != len(ufw):
        raise ValueError(f"Invalid base UFW header in {ufw_path.name}")
    if dir_crc != crc16_xmodem(ufw[0x40 : 0x40 + n_ent * 0x50]):
        raise ValueError(f"Invalid base UFW directory CRC in {ufw_path.name}")
    chip_name = h0[16:32].rstrip(b"\x00").decode("ascii", errors="replace")

    raw_entries: list[tuple[int, int, int, int, int, int, int, int, bytes, str]] = []
    chip_key = 0
    for i in range(n_ent):
        ent = jl_crypt(ufw[0x40 + i * 0x50 : 0x40 + (i + 1) * 0x50], 0xFFFF)
        b0, b1, idx, _dcrc, u6 = struct.unpack_from("<BBHHH", ent, 0)
        d_off, d_len, d_plen, e_off, e_len, addr_f = struct.unpack_from("<IIIIII", ent, 8)
        rest32 = ent[32:64]
        name = ent[64:80].split(b"\x00")[0].decode("utf-8", errors="replace")
        raw_entries.append((b0, b1, idx, u6, d_off, d_len, d_plen, e_off, e_len, addr_f, rest32, name))  # type: ignore[arg-type]
        if b0 == 0xFF and name == "tail.bin":
            chip_key = derive_chip_key_from_tail(ufw[d_off : d_off + d_len][:32])

    if chip_key != PHON_CHIP_KEY:
        raise ValueError(f"Unexpected template chip_key 0x{chip_key:04x} != 0x{PHON_CHIP_KEY:04x}")

    entries_meta: list[tuple[int, int, int, int, int, int, bytes, str, bytes]] = []
    flash_raws: dict[str, bytes] = {}
    for tup in raw_entries:
        b0, b1, idx, u6, d_off, d_len, d_plen, e_off, e_len, addr_f, rest32, name = tup  # type: ignore[misc]
        buf = bytearray(ufw[d_off : d_off + d_plen])
        if e_len:
            buf[e_off : e_off + e_len] = jl_sector_crypt(
                bytes(buf[e_off : e_off + e_len]), chip_key, base_addr=d_off
            )
        plain_payload = bytes(buf[:d_len])
        enc_flag = 1 if e_len > 0 else 0
        entries_meta.append((b0, b1, idx, u6, enc_flag, addr_f, rest32, name, plain_payload))
        if name in ("flash.bin", "flash2.bin"):
            flash_raws[name] = plain_payload

    f1 = flash_raws["flash.bin"]
    f2 = flash_raws["flash2.bin"]
    h1000 = jl_crypt(f1[0x1000:0x1020], 0xFFFF)
    _eh, _ed, _ecrc, _seq, el = struct.unpack_from("<HHHHI", h1000, 0)
    plain_bank = jl_sector_crypt(f1[0x1020 : 0x1020 + el], chip_key, base_addr=0)

    _ap_hcrc, _ap_dcrc, ap_addr, ap_len = struct.unpack_from("<HHII", plain_bank, 0x20)
    stock_app_bin = plain_bank[ap_addr : ap_addr + ap_len]
    inline_files = parse_inline_jlfs_chain(plain_bank, ap_addr + ap_len, el)

    return UfwTemplate(
        chip_name=chip_name,
        ver=ver,
        data_off=data_off,
        chip_key=chip_key,
        entries_meta=entries_meta,
        flash1_root_4k=f1[:0x1000],
        flash2_root_4k=f2[:0x1000],
        bank_part_dir=plain_bank[0x40:0x100],
        stock_app_bin=stock_app_bin,
        tone_en=inline_files["tone_en"],
        cfg_tool_bin=inline_files["cfg_tool.bin"],
        p11_code_bin=inline_files["p11_code.bin"],
        stock_stream_bin=inline_files["stream.bin"],
        config_dat=inline_files["config.dat"],
    )


def build_plain_bank(
    tmpl: UfwTemplate,
    app_bin: bytes,
    stream_bin: bytes,
    p11_code_bin: bytes | None = None,
    omit_tone: bool = False,
) -> bytes:
    """Construct plaintext Dual-Bank JLFS v22 image (`bank[0 : el]`)."""
    # Ensure app.bin is 4-byte aligned for XIP/JLFS safety
    if len(app_bin) % 4 != 0:
        app_bin = app_bin + (b"\xff" * (4 - (len(app_bin) % 4)))

    p11_payload = p11_code_bin if p11_code_bin is not None else tmpl.p11_code_bin

    ap_len = len(app_bin)
    ah_len = 0x100 + ap_len

    ap_dcrc = crc16_xmodem(app_bin)
    ap_hdr = _build_jlfs_hdr(
        dcrc=ap_dcrc,
        addr=0x000100,
        length=ap_len,
        attr=0x82,
        res=0xFF,
        idx=0x0000,
        name="app.bin",
    )

    area_body = ap_hdr + tmpl.bank_part_dir + app_bin
    assert len(area_body) == ah_len - 0x20
    ah_dcrc = crc16_xmodem(area_body)
    ah_hdr = _build_jlfs_hdr(
        dcrc=ah_dcrc,
        addr=0x04000100,
        length=ah_len,
        attr=0x83,
        res=0x02,
        idx=0x0000,
        name="app_area_head",
    )

    tail_specs = [
        ("tone_en", b"" if omit_tone else tmpl.tone_en, 0x83, 0x00, 0x0000),
        ("ALIGN_DIR", b"", 0x83, 0xFF, 0x0000),
        ("cfg_tool.bin", tmpl.cfg_tool_bin, 0x82, 0xFF, 0x0000),
        ("p11_code.bin", p11_payload, 0x82, 0xFF, 0x0000),
        ("stream.bin", stream_bin, 0x82, 0xFF, 0x0000),
        ("config.dat", tmpl.config_dat, 0x82, 0xFF, 0x0001),
    ]

    bank = bytearray(ah_hdr + area_body)
    for name, payload, attr, res, idx in tail_specs:
        if name == "stream.bin":
            # Align config.dat start and h1000.el to 4-byte boundaries with 0..3 erased 0xFF
            # tail bytes; stock update_s40_1030.ufw already lands on mod4==0 (0 pad bytes).
            rem = (len(bank) + 0x20 + len(payload)) % 4
            if rem != 0:
                payload = payload + (b"\xff" * (4 - rem))
        elif name == "config.dat":
            assert len(bank) % 4 == 0, f"config.dat start bank+0x{len(bank):06x} not 4-byte aligned"
            rem = (len(bank) + 0x20 + len(payload)) % 4
            if rem != 0:
                payload = payload + (b"\xff" * (4 - rem))
        dcrc = crc16_xmodem(payload) if payload else 0x0000
        thdr = _build_jlfs_hdr(
            dcrc=dcrc,
            addr=0x20,
            length=0x20 + len(payload),
            attr=attr,
            res=res,
            idx=idx,
            name=name,
        )
        bank.extend(thdr)
        bank.extend(payload)

    if len(bank) > PHON_BANK_MAX_EL:
        raise ValueError(
            f"Constructed bank size 0x{len(bank):06x} exceeds S40 passive bank limit 0x{PHON_BANK_MAX_EL:06x}"
        )
    return bytes(bank)


def build_h1000_encrypted(plain_bank: bytes, enc_bank: bytes, seq: int = 0) -> bytes:
    """Build and `jl_crypt(0xFFFF)`-encrypt the 32-byte `stBOOT_INFO_HEAD` (`h1000`)."""
    assert len(plain_bank) == len(enc_bank)
    el = len(plain_bank)
    ed = crc16_xmodem(plain_bank)
    ecrc = crc16_xmodem(enc_bank)
    h1000 = bytearray(b"\xff" * 32)
    struct.pack_into("<HHHHI", h1000, 0, 0, ed, ecrc, seq & 0xFFFF, el)
    eh = crc16_xmodem(bytes(h1000[2:32]))
    struct.pack_into("<H", h1000, 0, eh)
    return jl_crypt(bytes(h1000), 0xFFFF)


def verify_xip_zero_rollback_invariant() -> None:
    """Prove XIP-safe `0x00 * 32` overwrite produces `eh = 0xdfff != 0xac87`."""
    dec_zero = jl_crypt(b"\x00" * 32, 0xFFFF)
    eh = struct.unpack_from("<H", dec_zero, 0)[0]
    calc = crc16_xmodem(dec_zero[2:32])
    assert eh == 0xDFFF and calc == 0xAC87 and eh != calc, (
        f"Broken h1000 zero-overwrite invariant: eh=0x{eh:04x}, calc=0x{calc:04x}"
    )


def build_raw_flash_partition(
    root_4k: bytes,
    plain_bank: bytes,
    chip_key: int,
    align_unit: int,
    seq: int = 0,
) -> tuple[bytes, bytes, bytes]:
    """Build `flash.bin` (`align_unit=0x1000`) or `flash2.bin` (`align_unit=0x100`).

    Returns `(raw_flash, enc_bank, enc_h1000)`.
    """
    assert len(root_4k) == 0x1000
    enc_bank = jl_sector_crypt(plain_bank, chip_key, base_addr=0)
    enc_h1000 = build_h1000_encrypted(plain_bank, enc_bank, seq=seq)
    el = len(enc_bank)
    total_len = align_up(0x1020 + el + len(FLASH_BURNER_TRAILER), align_unit)
    pad_len = total_len - (0x1020 + el) - len(FLASH_BURNER_TRAILER)
    raw_flash = root_4k + enc_h1000 + enc_bank + (b"\xff" * pad_len) + FLASH_BURNER_TRAILER
    assert len(raw_flash) == total_len
    return raw_flash, enc_bank, enc_h1000


def build_ufw_container(
    tmpl: UfwTemplate,
    flash1_raw: bytes,
    flash2_raw: bytes,
    preserve_ancif: bool = True,
    ancif_override: bytes | None = None,
    ancif1_override: bytes | None = None,
) -> bytes:
    """Pack a JLUFW v4 image (11-entry when `preserve_ancif=True`, 13-entry when `False`).

    Important JLUFW entry-type uniqueness invariant (#92):
    `type = 0x00` is exclusively `UFW_TYPE_FLASH_BIN` (`"flash.bin"`). To preserve
    per-unit factory `ANCIF`/`ANCIF1` calibration in NOR (`0x1FE000`), omit `ANCIF`
    and `ANCIF1` from the directory (`n_ent = 11`, sequential `idx = 0..10`) and
    fill their `0x0640..0x0B20` data span with `0xFF` rather than setting `type=0x00`.
    """
    cur_off = 0x000600  # stock S40 first entry offset after 0x40 hdr + dir + 0xFF pad
    enc_dir = bytearray()
    data_blobs = bytearray()
    out_idx = 0

    for b0, b1, _orig_idx, u6, enc_flag, addr_f, rest32, name, orig_plain in tmpl.entries_meta:
        payload = orig_plain
        entry_type = b0
        if name == "flash.bin":
            payload = flash1_raw
        elif name == "flash2.bin":
            payload = flash2_raw
        elif name == "ANCIF":
            if preserve_ancif:
                d_plen = 0 if len(payload) == 0 else align_up(len(payload), 0x20)
                data_blobs.extend(b"\xff" * d_plen)
                cur_off += d_plen
                continue
            if ancif_override is not None:
                payload = ancif_override
        elif name == "ANCIF1":
            if preserve_ancif:
                d_plen = 0 if len(payload) == 0 else align_up(len(payload), 0x20)
                data_blobs.extend(b"\xff" * d_plen)
                cur_off += d_plen
                continue
            if ancif1_override is not None:
                payload = ancif1_override

        d_len = len(payload)
        d_plen = 0 if d_len == 0 else align_up(d_len, 0x20)
        d_off = cur_off
        dcrc = crc16_xmodem(payload)

        padded = bytearray(b"\xff" * d_plen)
        padded[:d_len] = payload
        e_off = 0
        e_len = d_plen if enc_flag else 0
        if e_len > 0:
            padded[:e_len] = jl_sector_crypt(bytes(padded[:e_len]), tmpl.chip_key, base_addr=d_off)

        ent = bytearray(0x50)
        struct.pack_into(
            "<BBHHHIIIIII",
            ent,
            0,
            entry_type,
            b1,
            out_idx,
            dcrc,
            u6,
            d_off,
            d_len,
            d_plen,
            e_off,
            e_len,
            addr_f,
        )
        ent[32:64] = rest32
        nm_bytes = name.encode("utf-8")[:15]
        ent[64 : 64 + len(nm_bytes)] = nm_bytes

        enc_dir.extend(jl_crypt(bytes(ent), 0xFFFF))
        data_blobs.extend(padded)
        cur_off += d_plen
        out_idx += 1

    n_ent = out_idx

    gap = b"\xff" * (0x000600 - (0x40 + len(enc_dir)))
    total_flen = 0x000600 + len(data_blobs)
    dir_crc = crc16_xmodem(bytes(enc_dir))

    h0 = bytearray(0x40)
    struct.pack_into("<HHIHHI", h0, 0, 0, dir_crc, total_flen, n_ent, tmpl.ver, tmpl.data_off)
    chip_bytes = tmpl.chip_name.encode("ascii")[:15]
    h0[16 : 16 + len(chip_bytes)] = chip_bytes
    hcrc0 = crc16_xmodem(bytes(h0[2:0x40]))
    struct.pack_into("<H", h0, 0, hcrc0)

    ufw = jl_crypt(bytes(h0), 0xFFFF) + bytes(enc_dir) + gap + bytes(data_blobs)
    assert len(ufw) == total_flen
    assert ufw[-16:].startswith(b"JLUFW\x00"), "Missing JLUFW trailer in constructed image"
    return ufw


def verify_ufw_container(ufw: bytes, expected_preserve_ancif: bool | None = None) -> dict[str, int]:
    """Comprehensive structural, cipher, JLFS, `h1000`, and `1:1` round-trip verifier."""
    verify_xip_zero_rollback_invariant()
    orig_sha = hashlib.sha256(ufw).hexdigest()
    assert len(ufw) >= 0x0600, "UFW image too small for header + directory"

    h0 = jl_crypt(ufw[:0x40], 0xFFFF)
    hcrc0, dir_crc, flen, n_ent, _ver, _data_off = struct.unpack_from("<HHIHHI", h0, 0)
    assert hcrc0 == crc16_xmodem(h0[2:]), "UFW outer header CRC mismatch"
    assert flen == len(ufw), "UFW length mismatch"
    assert 0x40 + n_ent * 0x50 <= 0x0600 and 0x40 + n_ent * 0x50 <= len(ufw), "UFW directory out of bounds"
    assert dir_crc == crc16_xmodem(ufw[0x40 : 0x40 + n_ent * 0x50]), "UFW dir_crc mismatch"
    assert ufw[-16:].startswith(b"JLUFW\x00"), "Missing JLUFW trailer"

    entries = []
    chip_key = 0
    for i in range(n_ent):
        ent = jl_crypt(ufw[0x40 + i * 0x50 : 0x40 + (i + 1) * 0x50], 0xFFFF)
        b0, _b1, idx, dcrc, _u6 = struct.unpack_from("<BBHHH", ent, 0)
        d_off, d_len, d_plen, e_off, e_len, addr_f = struct.unpack_from("<IIIIII", ent, 8)
        assert d_off <= len(ufw) and d_off + d_plen <= len(ufw) and d_len <= d_plen, "UFW entry span out of bounds"
        assert e_off + e_len <= d_plen, "UFW entry crypt span out of bounds"
        name = ent[64:80].split(b"\x00")[0].decode("utf-8", errors="replace")
        entries.append((i, b0, idx, dcrc, d_off, d_len, d_plen, e_off, e_len, addr_f, name))
        if b0 == 0xFF and name == "tail.bin":
            assert d_len >= 32, "tail.bin too short for chip key"
            tail_blob = ufw[d_off : d_off + d_len]
            chip_key = derive_chip_key_from_tail(tail_blob[:32])

    assert chip_key == PHON_CHIP_KEY, f"Unexpected chip_key 0x{chip_key:04x}"
    assert n_ent in (11, 13), f"Unexpected UFW directory entry count: {n_ent}"
    assert all(b == 0xFF for b in ufw[0x40 + n_ent * 0x50 : 0x0600]), "Non-0xFF dir padding"
    assert [e[-1] for e in entries if e[1] == 0x00] == ["flash.bin"], (
        f"UFW type=0x00 collision or missing flash.bin: {[e[-1] for e in entries if e[1] == 0x00]}"
    )
    if expected_preserve_ancif is True:
        assert n_ent == 11, f"Expected 11-entry preserve-ancif UFW, got {n_ent}"
        assert not any(e[-1] in ("ANCIF", "ANCIF1") or e[1] == 0x32 for e in entries)
        assert all(b == 0xFF for b in ufw[0x0640:0x0B20]), "Expected 0xFF fill in omitted ANCIF region"
    elif expected_preserve_ancif is False:
        assert n_ent == 13, f"Expected 13-entry UFW, got {n_ent}"

    flash_slices: dict[str, tuple[int, int, bytes]] = {}
    for exp_i, b0, idx, dcrc, d_off, d_len, d_plen, e_off, e_len, _addr_f, name in entries:
        assert idx == exp_i, f"UFW[{exp_i}] {name} non-sequential index {idx} != {exp_i}"
        if name in ("ANCIF", "ANCIF1"):
            assert b0 == 0x32, f"UFW[{exp_i}] {name} must have type=0x32"
        buf = bytearray(ufw[d_off : d_off + d_plen])
        if e_len:
            buf[e_off : e_off + e_len] = jl_sector_crypt(
                bytes(buf[e_off : e_off + e_len]), chip_key, base_addr=d_off
            )
        plain = bytes(buf[:d_len])
        assert crc16_xmodem(plain) == dcrc, f"UFW entry {name} CRC mismatch"
        if name in ("flash.bin", "flash2.bin"):
            flash_slices[name] = (d_off, d_len, ufw[d_off : d_off + d_len])

    assert "flash.bin" in flash_slices and "flash2.bin" in flash_slices
    re_ufw = bytearray(ufw)
    banks_plain: dict[str, bytes] = {}
    bank_el = 0

    for fname in ("flash.bin", "flash2.bin"):
        d_off, d_len, raw = flash_slices[fname]
        rh = jl_crypt(raw[0x00:0x20], 0xFFFF)
        assert struct.unpack_from("<H", rh, 0)[0] == crc16_xmodem(rh[2:0x20]), f"{fname} root hdr CRC"
        for off in range(0x20, 0xC0, 0x20):
            rent = jl_crypt(raw[off : off + 0x20], 0xFFFF)
            eh, ed, ea, el_r, _, _, _ = struct.unpack_from("<HHIIBBH", rent, 0)
            ename = rent[16:32].split(b"\x00")[0].decode("latin1", errors="replace")
            assert eh == crc16_xmodem(rent[2:0x20]), f"{fname} root entry {ename} CRC"
            if ename == "isd_config.ini":
                assert ed == crc16_xmodem(raw[ea : ea + el_r]), f"{fname} isd_config.ini CRC"

        h1000 = jl_crypt(raw[0x1000:0x1020], 0xFFFF)
        h_eh, h_ed, h_ecrc, _h_seq, h_el = struct.unpack_from("<HHHHI", h1000, 0)
        assert 0 < h_el <= PHON_BANK_MAX_EL and 0x1020 + h_el <= len(raw)
        assert h_eh == crc16_xmodem(h1000[2:0x20]), f"{fname} h1000 eh mismatch"

        bank_full = jl_sector_crypt(raw[0x1020:], chip_key, base_addr=0)
        assert h_ed == crc16_xmodem(bank_full[:h_el]), f"{fname} h1000 ed mismatch"
        assert h_ecrc == crc16_xmodem(raw[0x1020 : 0x1020 + h_el]), f"{fname} h1000 ecrc mismatch"

        ah_hcrc, ah_dcrc, ah_addr, ah_len = struct.unpack_from("<HHII", bank_full, 0x00)
        assert ah_addr == 0x04000100
        assert ah_hcrc == crc16_xmodem(bank_full[0x02:0x20])
        assert ah_dcrc == crc16_xmodem(bank_full[0x20:ah_len])

        ap_hcrc, ap_dcrc, ap_addr, ap_len = struct.unpack_from("<HHII", bank_full, 0x20)
        assert ap_addr == 0x000100 and ah_len == 0x100 + ap_len
        assert ap_hcrc == crc16_xmodem(bank_full[0x22:0x40])
        assert ap_dcrc == crc16_xmodem(bank_full[ap_addr : ap_addr + ap_len])

        inline_map = parse_inline_jlfs_chain(bank_full, ap_addr + ap_len, h_el)
        for req_name in ("tone_en", "ALIGN_DIR", "cfg_tool.bin", "p11_code.bin", "stream.bin", "config.dat"):
            assert req_name in inline_map, f"{fname} missing inline JLFS file {req_name}"
        assert h_el % 4 == 0, f"{fname} h1000.el 0x{h_el:06x} is not 4-byte aligned"
        cfg_off = h_el - 0x20 - len(inline_map["config.dat"])
        assert cfg_off % 4 == 0, f"{fname} config.dat offset 0x{cfg_off:06x} is not 4-byte aligned"

        re_raw = bytearray(raw)
        re_raw[0x00:0x20] = jl_crypt(rh, 0xFFFF)
        re_raw[0x1000:0x1020] = jl_crypt(h1000, 0xFFFF)
        re_raw[0x1020:] = jl_sector_crypt(bank_full, chip_key, base_addr=0)
        assert bytes(re_raw) == raw, f"{fname} round-trip mismatch"

        re_ufw[d_off : d_off + d_len] = re_raw
        banks_plain[fname] = bank_full[:h_el]
        bank_el = h_el
        p11_bytes = len(inline_map["p11_code.bin"])

    assert banks_plain["flash.bin"] == banks_plain["flash2.bin"], "Dual-bank plaintext mismatch"
    assert hashlib.sha256(re_ufw).hexdigest() == orig_sha, "UFW SHA-256 round-trip mismatch"
    return {
        "ufw_bytes": len(ufw),
        "bank_el": bank_el,
        "config_dat_off": cfg_off,
        "p11_bytes": p11_bytes,
        "chip_key": chip_key,
    }


# =============================================================================
# .phonota Signed BLE GATT OTA Image Builder & Verifier
# =============================================================================
def build_phonota_image(
    plain_bank: bytes,
    enc_bank: bytes,
    priv_scalar: int,
    fw_version: int = 0x00010000,
    chip_key: int = PHON_CHIP_KEY,
) -> bytes:
    """Build `.phonota`: 128-byte signed manifest + `raw_flash[0x1020 : 0x1020 + el]`."""
    assert len(plain_bank) == len(enc_bank)
    el = len(enc_bank)
    if el > PHON_BANK_MAX_EL:
        raise ValueError(f"OTA payload size 0x{el:06x} exceeds max 0x{PHON_BANK_MAX_EL:06x}")

    ecrc = crc16_xmodem(enc_bank)
    ed = crc16_xmodem(plain_bank)
    sha256_digest = hashlib.sha256(enc_bank).digest()
    ecdsa_sig = ecdsa_p256_sign_digest(priv_scalar, sha256_digest)

    hdr = bytearray(PHONOTA_HEADER_SIZE)
    hdr[0x00:0x08] = PHONOTA_MAGIC
    struct.pack_into(
        "<QIIHHHH",
        hdr,
        0x08,
        PHONOTA_HW_ID,
        fw_version & 0xFFFFFFFF,
        el,
        ecrc,
        ed,
        chip_key & 0xFFFF,
        0,
    )
    hdr_crc = crc16_xmodem(bytes(hdr[0x00:0x1E]))
    struct.pack_into("<H", hdr, 0x1E, hdr_crc)
    hdr[0x20:0x40] = sha256_digest
    hdr[0x40:0x80] = ecdsa_sig
    return bytes(hdr) + enc_bank


def verify_phonota_image(ota_bytes: bytes, pubkey_xy64: bytes) -> dict[str, int | str]:
    """Verify `.phonota` header CRC, payload length, CRC16, SHA-256, and ECDSA P-256 signature."""
    if len(ota_bytes) <= PHONOTA_HEADER_SIZE:
        raise ValueError("Truncated .phonota container")
    hdr = ota_bytes[:PHONOTA_HEADER_SIZE]
    payload = ota_bytes[PHONOTA_HEADER_SIZE:]
    if hdr[0x00:0x08] != PHONOTA_MAGIC:
        raise ValueError("Invalid .phonota magic")
    hw_id, fw_ver, el, ecrc, ed, chip_key, hdr_crc = struct.unpack_from("<QIIHHHH", hdr, 0x08)
    if hw_id != PHONOTA_HW_ID:
        raise ValueError(f"Unexpected .phonota hw_id 0x{hw_id:016x}")
    if hdr_crc != crc16_xmodem(hdr[0x00:0x1E]):
        raise ValueError(".phonota header CRC16 mismatch")
    if el != len(payload) or el > PHON_BANK_MAX_EL:
        raise ValueError(f".phonota payload length mismatch ({el} != {len(payload)})")
    if crc16_xmodem(payload) != ecrc:
        raise ValueError(".phonota ciphertext CRC16 (ecrc) mismatch")

    plain_bank = jl_sector_crypt(payload, chip_key, base_addr=0)
    if crc16_xmodem(plain_bank) != ed:
        raise ValueError(".phonota plaintext CRC16 (ed) mismatch")

    expected_sha256 = hdr[0x20:0x40]
    actual_sha256 = hashlib.sha256(payload).digest()
    if actual_sha256 != expected_sha256:
        raise ValueError(".phonota SHA-256 digest mismatch")

    sig64 = hdr[0x40:0x80]
    if not ecdsa_p256_verify_digest(pubkey_xy64, actual_sha256, sig64):
        raise ValueError(".phonota ECDSA P-256 signature verification FAILED")

    return {
        "fw_version": fw_ver,
        "image_size": el,
        "ecrc": ecrc,
        "ed": ed,
        "chip_key": chip_key,
        "sha256": actual_sha256.hex(),
    }


# =============================================================================
# 2 MB Hardware NOR Flash Dump Inspector & Safe Merger (--from-flash-dump)
# =============================================================================
@dataclass
class FlashDumpInfo:
    chip_key: int
    active_bank: int
    bank1_seq: int | None
    bank2_seq: int | None
    ancif_256: bytes
    ancif1_blob: bytes
    has_factory_mac: bool


def recover_chip_key_from_bank(enc_first_32: bytes, enc_bank: bytes, expected_ed: int) -> int:
    """Recover or confirm `chip_key` directly from encrypted `app_area_head` (`bank+0x00`)."""
    # Fast-path check for Phon S40's known chip_key = 0x3496
    for cand in (PHON_CHIP_KEY,):
        dec0 = jl_crypt(enc_first_32, cand)
        if dec0[16:30] == b"app_area_head\x00" and struct.unpack_from("<H", dec0, 0)[0] == crc16_xmodem(
            dec0[2:32]
        ):
            return cand

    # Exhaustive 16-bit LFSR search against "app_area_head\x00" + header CRC16 (< 40 ms in Python)
    for cand in range(0x10000):
        # Quick 1-byte filter: enc[16] ^ (k_at_16 & 0xFF) == ord('a')
        dec0 = jl_crypt(enc_first_32, cand)
        if dec0[16:30] == b"app_area_head\x00":
            hcrc = struct.unpack_from("<H", dec0, 0)[0]
            if hcrc == crc16_xmodem(dec0[2:32]):
                if expected_ed == 0 or crc16_xmodem(jl_sector_crypt(enc_bank, cand, 0)) == expected_ed:
                    return cand
    raise ValueError("Unable to recover valid JLFS chip_key from 2 MB NOR flash dump")


def inspect_flash_dump_2mb(dump: bytes) -> FlashDumpInfo:
    """Validate a 2 MB (`0x200000`) SPI NOR dump, recover `chip_key`, and extract `ANCIF`/`ANCIF1`."""
    if len(dump) != PHON_FLASH_SIZE:
        raise ValueError(
            f"Expected exact 2 MB ({PHON_FLASH_SIZE} B) NOR flash dump, got {len(dump)} B"
        )

    valid_banks: list[tuple[int, int, int, int, bytes]] = []
    for bank_num, base_off in ((1, PHON_BANK1_BASE), (2, PHON_BANK2_BASE)):
        raw_h = dump[base_off : base_off + 0x20]
        if raw_h in (b"\xff" * 32, b"\x00" * 32):
            continue
        h = jl_crypt(raw_h, 0xFFFF)
        eh, ed, ecrc, seq, el = struct.unpack_from("<HHHHI", h, 0)
        if eh == crc16_xmodem(h[2:32]) and 0 < el <= 0x0FA000 and base_off + 0x20 + el <= len(dump):
            enc_bank = dump[base_off + 0x20 : base_off + 0x20 + el]
            if ecrc == crc16_xmodem(enc_bank):
                valid_banks.append((bank_num, seq, ed, el, enc_bank))

    if not valid_banks:
        raise ValueError("Neither Bank 1 (0x001000) nor Bank 2 (0x0FB000) has a valid h1000 CRC in dump")

    # Select highest sequence valid bank (matching uboot.boot selection rule)
    valid_banks.sort(key=lambda item: item[1], reverse=True)
    active_bank, _top_seq, top_ed, _top_el, top_enc = valid_banks[0]
    chip_key = recover_chip_key_from_bank(top_enc[:32], top_enc, top_ed)

    b1_seq = next((b[1] for b in valid_banks if b[0] == 1), None)
    b2_seq = next((b[1] for b in valid_banks if b[0] == 2), None)

    ancif_256 = dump[PHON_ANCIF_OFF : PHON_ANCIF_OFF + PHON_ANCIF_LEN]
    ancif1_sector = dump[PHON_ANCIF1_OFF : PHON_ANCIF1_OFF + PHON_ANCIF1_MAX_LEN]
    # Trim trailing 0xFF padding on ANCIF1 while keeping 4-byte alignment (min 32 bytes if non-empty)
    trimmed_len = len(ancif1_sector.rstrip(b"\xff"))
    ancif1_len = align_up(max(trimmed_len, 32), 4) if trimmed_len > 0 else PHON_ANCIF1_MAX_LEN
    ancif1_blob = ancif1_sector[: min(ancif1_len, PHON_ANCIF1_MAX_LEN)]

    key_mac_sector = dump[PHON_KEY_MAC_OFF : PHON_KEY_MAC_OFF + PHON_KEY_MAC_LEN]
    has_factory_mac = any(b != 0xFF for b in key_mac_sector)

    return FlashDumpInfo(
        chip_key=chip_key,
        active_bank=active_bank,
        bank1_seq=b1_seq,
        bank2_seq=b2_seq,
        ancif_256=ancif_256,
        ancif1_blob=ancif1_blob,
        has_factory_mac=has_factory_mac,
    )


def merge_custom_bank_into_dump(
    dump_in: bytes,
    plain_bank: bytes,
    chip_key: int,
    target_bank: int = 1,
) -> tuple[bytes, int]:
    """Merge a custom bank into a 2 MB NOR flash dump while preserving all calibration/MAC sectors.

    Preserved byte-for-byte:
      - `0x000000..0x000FFF`: Root JLFS + `uboot.boot` + `isd_config.ini`
      - Opposite firmware bank (`Bank 2` when `target_bank == 1`, or `Bank 1` when `target_bank == 2`)
      - `0x1F5000..0x1FCFFF`: `VM`
      - `0x1FD000..0x1FDFFF`: `BTIF`
      - `0x1FE000..0x1FEFFF`: `ANCIF` + `ANCIF1` factory Hybrid ANC calibration
      - `0x1FF000..0x1FFFFF`: `key_mac` factory Bluetooth MAC & crystal trim
    """
    info = inspect_flash_dump_2mb(dump_in)
    if len(plain_bank) > PHON_BANK_MAX_EL:
        raise ValueError(f"Custom bank 0x{len(plain_bank):06x} exceeds max 0x{PHON_BANK_MAX_EL:06x}")

    max_existing_seq = max(
        s for s in (info.bank1_seq, info.bank2_seq, 0) if s is not None
    )
    new_seq = (max_existing_seq + 1) & 0xFFFF

    enc_bank = jl_sector_crypt(plain_bank, chip_key, base_addr=0)
    enc_h1000 = build_h1000_encrypted(plain_bank, enc_bank, seq=new_seq)

    merged = bytearray(dump_in)
    if target_bank == 1:
        slot_start, slot_end = PHON_BANK1_BASE, PHON_BANK2_BASE
    elif target_bank == 2:
        slot_start, slot_end = PHON_BANK2_BASE, PHON_TENTATIVE_META_OFF
    else:
        raise ValueError(f"Invalid target_bank {target_bank}; must be 1 or 2")

    merged[slot_start:slot_end] = b"\xff" * (slot_end - slot_start)
    merged[slot_start : slot_start + 0x20] = enc_h1000
    merged[slot_start + 0x20 : slot_start + 0x20 + len(enc_bank)] = enc_bank

    # Ensure 0x1F3000..0x1F3FFF (tentative boot) and 0x1F4000..0x1F4FFF (crash slot) start clean
    merged[PHON_TENTATIVE_META_OFF : PHON_TENTATIVE_META_OFF + 0x1000] = b"\xff" * 0x1000
    merged[PHON_CRASH_SECTOR_OFF : PHON_CRASH_SECTOR_OFF + 0x1000] = b"\xff" * 0x1000

    # Explicitly assert 100% preservation of all factory calibration & identity sectors
    assert merged[PHON_VM_OFF:PHON_FLASH_SIZE] == dump_in[PHON_VM_OFF:PHON_FLASH_SIZE], (
        "CRITICAL: Factory calibration/VM/MAC region [0x1F5000..0x200000) was modified!"
    )
    return bytes(merged), new_seq


# =============================================================================
# CLI Entrypoint
# =============================================================================
def parse_version_u32(ver_str: str) -> int:
    core = ver_str.strip().lstrip("vV").split("-", 1)[0].split("+", 1)[0]
    parts = [int(x, 0) for x in core.split(".") if x]
    while len(parts) < 3:
        parts.append(0)
    return ((parts[0] & 0xFF) << 16) | ((parts[1] & 0xFF) << 8) | (parts[2] & 0xFF)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Phon S40 (JL7083F6 / br50) Native Python Firmware Packer & NOR Dump Merger."
    )
    parser.add_argument("--board", type=str, default="phon_s40", help="Target board name under boards/ (default: phon_s40)")
    parser.add_argument("--chip-key", type=lambda x: int(x, 0), default=None, help="Expected/override UFW chip_key (e.g. 0x3496)")
    parser.add_argument("--base-ufw", type=Path, default=DEFAULT_BASE_UFW, help="Read-only base .ufw template")
    parser.add_argument("--app-bin", type=Path, default=None, help="Compiled custom app.bin (defaults to template if omitted)")
    parser.add_argument("--stream-bin", type=Path, default=None, help="Compiled stream.bin (defaults to boards/<board>/assets/stream.bin if present)")
    parser.add_argument("--use-stock-stream", action="store_true", help="Use stock template stream.bin instead of board stream.bin")
    parser.add_argument("--p11-bin", type=Path, default=None, help="Optional custom p11_code.bin override")
    parser.add_argument("--omit-tone", action="store_true", help="Omit stock voice prompt payload (keeps valid empty tone_en JLFS entry)")
    parser.add_argument("--omit-stream", action="store_true", help="Omit stream.bin payload (keeps valid empty 4-byte-aligned stream.bin JLFS entry)")
    parser.add_argument("--output-dir", type=Path, default=FW_ROOT / "build-fw", help="Output directory for packed images")
    parser.add_argument("--output-ufw", type=Path, default=None, help="Explicit output path for .ufw")
    parser.add_argument("--output-ota", type=Path, default=None, help="Explicit output path for .phonota")
    parser.add_argument("--fw-version", type=str, default="1.0.0", help="Semantic firmware version (e.g. 1.0.0)")
    signing = parser.add_mutually_exclusive_group()
    signing.add_argument("--signing-key-hex", help="32-byte hex ECDSA P-256 private scalar")
    signing.add_argument("--signing-key-file", type=Path, help="File containing a raw 32-byte big-endian ECDSA P-256 private scalar")
    parser.add_argument("--overwrite-ancif", action="store_true", help="Write ANCIF/ANCIF1 during UFW OTA (default: preserve factory ANCIF)")
    parser.add_argument("--from-flash-dump", type=Path, default=None, help="2 MB hardware NOR flash dump to extract ANCIF & merge")
    parser.add_argument("--output-merged-dump", type=Path, default=None, help="Output path for merged 2 MB NOR flash image")
    parser.add_argument("--merge-target-bank", type=int, choices=(1, 2), default=1, help="Target bank (1 or 2) when merging into 2 MB dump")
    parser.add_argument("--verify", type=Path, default=None, help="Verify an existing .ufw image and exit")
    parser.add_argument("--verify-ota", type=Path, default=None, help="Verify an existing .phonota image and exit")
    parser.add_argument("--print-pubkey", action="store_true", help="Print 64-byte ECDSA P-256 public key (X||Y hex) and exit")
    parser.add_argument("--write-public-key-header", type=Path, help="Write a C header with the explicitly configured public key and exit")
    args = parser.parse_args(argv)

    priv_scalar = derive_dev_private_key()
    try:
        if args.signing_key_file is not None:
            key_bytes = args.signing_key_file.read_bytes()
            if len(key_bytes) != 32:
                parser.error("signing key file must contain exactly 32 bytes")
            priv_scalar = int.from_bytes(key_bytes, "big")
        elif args.signing_key_hex is not None:
            priv_scalar = int(args.signing_key_hex, 16)
    except (OSError, ValueError):
        parser.error("could not read the ECDSA P-256 signing key")
    if not 1 <= priv_scalar < _P256_N:
        parser.error("signing key scalar is outside the P-256 range")

    pubkey_xy = p256_public_key_xy(priv_scalar)

    if args.write_public_key_header is not None:
        if args.signing_key_file is None and args.signing_key_hex is None:
            parser.error("writing a trusted public key requires an explicit signing key")
        rows = [
            "    " + ", ".join(f"0x{byte:02x}u" for byte in pubkey_xy[i:i + 8]) + ","
            for i in range(0, len(pubkey_xy), 8)
        ]
        header = "\n".join(["static const uint8_t phon_ota_trusted_key[64] = {", *rows, "};", ""])
        path = args.write_public_key_header
        if not path.is_file() or path.read_text(encoding="ascii") != header:
            path.write_text(header, encoding="ascii")
        return 0

    if args.print_pubkey:
        print(pubkey_xy.hex())
        return 0

    if args.verify is not None:
        ufw_data = args.verify.read_bytes()
        stats = verify_ufw_container(ufw_data)
        print(
            f"VERIFY UFW OK: {args.verify.name} ({stats['ufw_bytes']} B, "
            f"bank_el=0x{stats['bank_el']:06x}, chip_key=0x{stats['chip_key']:04x})"
        )
        return 0

    if args.verify_ota is not None:
        ota_data = args.verify_ota.read_bytes()
        info = verify_phonota_image(ota_data, pubkey_xy)
        print(
            f"VERIFY PHONOTA OK: {args.verify_ota.name} (image_size=0x{int(info['image_size']):06x}, "
            f"ecrc=0x{int(info['ecrc']):04x}, sha256={info['sha256']})"
        )
        return 0

    tmpl = load_ufw_template(args.base_ufw)
    chip_key = args.chip_key if args.chip_key is not None else tmpl.chip_key
    app_bin = args.app_bin.read_bytes() if args.app_bin is not None else tmpl.stock_app_bin

    board_stream_bin = FW_ROOT / "boards" / args.board / "assets" / "stream.bin"
    if args.omit_stream:
        stream_bin = b""
    elif args.stream_bin is not None:
        stream_bin = args.stream_bin.read_bytes()
    elif not args.use_stock_stream and board_stream_bin.is_file():
        stream_bin = board_stream_bin.read_bytes()
    elif not args.use_stock_stream and DEFAULT_STREAM_BIN.is_file() and args.board == "phon_s40":
        stream_bin = DEFAULT_STREAM_BIN.read_bytes()
    else:
        stream_bin = tmpl.stock_stream_bin

    if args.p11_bin is not None:
        p11_bin: bytes | None = args.p11_bin.read_bytes()
    elif args.app_bin is not None and (sdk_p11 := find_default_sdk_p11_bin()) is not None:
        p11_bin = sdk_p11.read_bytes()
    else:
        p11_bin = None

    ancif_override: bytes | None = None
    ancif1_override: bytes | None = None
    dump_bytes: bytes | None = None

    if args.from_flash_dump is not None:
        dump_bytes = args.from_flash_dump.read_bytes()
        dinfo = inspect_flash_dump_2mb(dump_bytes)
        if dinfo.chip_key != tmpl.chip_key:
            raise SystemExit(
                f"Dump chip_key 0x{dinfo.chip_key:04x} differs from template 0x{tmpl.chip_key:04x}"
            )
        ancif_override = dinfo.ancif_256
        ancif1_override = dinfo.ancif1_blob
        mac_str = "XX:XX:XX:XX:XX:XX (preserved)" if dinfo.has_factory_mac else "empty (0xFF)"
        print(
            redact_pii(
                f"Flash dump verified: chip_key=0x{dinfo.chip_key:04x}, active_bank={dinfo.active_bank}, "
                f"seq1={dinfo.bank1_seq}, seq2={dinfo.bank2_seq}, "
                f"ANCIF={len(ancif_override)}B, ANCIF1={len(ancif1_override)}B, key_mac={mac_str}"
            )
        )

    preserve_ancif = not args.overwrite_ancif
    plain_bank = build_plain_bank(
        tmpl,
        app_bin=app_bin,
        stream_bin=stream_bin,
        p11_code_bin=p11_bin,
        omit_tone=args.omit_tone,
    )
    flash1_raw, enc_bank, _enc_h1000 = build_raw_flash_partition(
        tmpl.flash1_root_4k, plain_bank, chip_key, align_unit=0x1000, seq=0
    )
    flash2_raw, _enc_bank2, _ = build_raw_flash_partition(
        tmpl.flash2_root_4k, plain_bank, chip_key, align_unit=0x0100, seq=0
    )

    ufw_out_bytes = build_ufw_container(
        tmpl,
        flash1_raw=flash1_raw,
        flash2_raw=flash2_raw,
        preserve_ancif=preserve_ancif,
        ancif_override=ancif_override if not preserve_ancif else None,
        ancif1_override=ancif1_override if not preserve_ancif else None,
    )
    ufw_stats = verify_ufw_container(ufw_out_bytes, expected_preserve_ancif=preserve_ancif)

    fw_ver_u32 = parse_version_u32(args.fw_version)
    ota_out_bytes = build_phonota_image(
        plain_bank=plain_bank,
        enc_bank=enc_bank,
        priv_scalar=priv_scalar,
        fw_version=fw_ver_u32,
        chip_key=chip_key,
    )
    ota_stats = verify_phonota_image(ota_out_bytes, pubkey_xy)

    out_dir = args.output_dir
    out_dir.mkdir(parents=True, exist_ok=True)
    out_ufw_path = args.output_ufw if args.output_ufw is not None else (out_dir / f"{args.board}.ufw")
    out_ota_path = args.output_ota if args.output_ota is not None else (out_dir / f"{args.board}.phonota")
    out_ufw_path.parent.mkdir(parents=True, exist_ok=True)
    out_ota_path.parent.mkdir(parents=True, exist_ok=True)

    out_ufw_path.write_bytes(ufw_out_bytes)
    out_ota_path.write_bytes(ota_out_bytes)

    if dump_bytes is not None:
        merged_path = (
            args.output_merged_dump
            if args.output_merged_dump is not None
            else (out_dir / "phon_merged_2mb.bin")
        )
        merged_path.parent.mkdir(parents=True, exist_ok=True)
        merged_dump, new_seq = merge_custom_bank_into_dump(
            dump_bytes,
            plain_bank=plain_bank,
            chip_key=tmpl.chip_key,
            target_bank=args.merge_target_bank,
        )
        merged_path.write_bytes(merged_dump)
        print(
            f"Wrote merged 2 MB NOR image: {merged_path.name} "
            f"(Bank {args.merge_target_bank} seq={new_seq}, ANCIF/BTIF/VM/MAC untouched)"
        )

    print(
        f"Packed UFW:     {out_ufw_path.name} ({len(ufw_out_bytes)} B, bank_el=0x{ufw_stats['bank_el']:06x}, "
        f"preserve_ancif={preserve_ancif}, sha256={hashlib.sha256(ufw_out_bytes).hexdigest()[:16]}...)"
    )
    print(
        f"Packed PHONOTA: {out_ota_path.name} ({len(ota_out_bytes)} B, ecrc=0x{int(ota_stats['ecrc']):04x}, "
        f"P-256 sig verified)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

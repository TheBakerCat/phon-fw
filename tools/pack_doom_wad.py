#!/usr/bin/env python3
"""
Pack a standard DOOM IWAD (e.g., Shareware doom1.wad) into a compact S40 XIP WAD
and C source file for Phon S40 (JL7083F6 / BR50, 988 KB dual-bank OTA slot).

Pipeline:
  1. Trim source IWAD to selected map(s) (default: E1M1), keeping all E1M1
     single-player monsters, weapons, props, pickups, HUD, music, and SFX.
  2. Run GbaWadUtil to bake ROM-in-place DOOM_IWAD_VERSION=15 tables
     (COLPOOL, TEXCOLS, COLRUNS, SECLINES, 12B side_t, 32B line_t, 20B seg_t,
      GBAPAL, GBASTATE, GBAMOBJ, GBAWEAP, GBAMISC, GBATEXT, GBAVER).
  3. Post-process into S40 XIP WAD format:
     - Deduplicate repeated Doomguy pain levels & monster diagonal/gib frames
       via shared WAD directory offsets (all sprite names remain valid).
     - Compress COLPOOL into 32-column (4096 B) standard raw LZ4-HC blocks.
     - Compress sprites, flats, menu/WI/TITLEPIC pages with raw LZ4-HC blocks
       (compatible with BR50 MaskROM LZ4_decompress_safe_usingDict @ 0xfff9c
       and the portable host C11 raw LZ4 block decoder).
     - Keep startup/level-pinned lumps (GBA*, GBAPAL, TEXTURE1, TEXCOLS,
       COLRUNS, COLORMAP, ST*, map geometry, D_* MUS, GENMIDI) raw in XIP Flash.
     - Encode DS* SFX lumps as 4-bit IMA-ADPCM streamed directly from XIP Flash.
     - Append LZ4TOC lump while preserving uncompressed sizes in filelump_t.size.

SPDX-License-Identifier: BSD-3-Clause
"""

import argparse
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

LUMP_RAW = 0
LUMP_LZ4 = 1
LUMP_COLPOOL_LZ4 = 2
LUMP_IMA_ADPCM = 3

MAP_LUMPS = {
    "THINGS", "LINEDEFS", "SIDEDEFS", "VERTEXES", "SEGS",
    "SSECTORS", "NODES", "SECTORS", "REJECT", "BLOCKMAP",
}

IMA_INDEX_TABLE = [
    -1, -1, -1, -1, 2, 4, 6, 8,
    -1, -1, -1, -1, 2, 4, 6, 8,
]
IMA_STEP_TABLE = [
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31,
    34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130, 143,
    157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544,
    598, 658, 724, 796, 876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878,
    2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894,
    6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899, 15289, 16818,
    18500, 20350, 22385, 24623, 27086, 29794, 32767,
]

E1M1_SPRITE_PREFIXES = {
    "PUNG", "PISG", "PISF", "SHTG", "SHTF", "PUFF", "BLUD",
    "POSS", "SPOS", "TROO", "BAL1",
    "BAR1", "BEXP", "CBRA", "ELEC", "COLU", "POL5",
    "SHOT", "CLIP", "AMMO", "SHEL", "SBOX",
    "STIM", "MEDI", "BON1", "BON2", "ARM1", "ARM2",
}

E1M2_EXTRA_SPRITE_PREFIXES = {
    "BPAK", "RKEY", "CSAW", "SAWG", "SOUL",
}

E1M1_PLAY_CORPSE_LUMPS = {"PLAYN0", "PLAYW0"}

E1M1_SFX_LUMPS = {
    "DSPISTOL", "DSSHOTGN", "DSPUNCH", "DSBAREXP",
    "DSPOSACT", "DSPOSIT1", "DSPOSIT2", "DSPOSIT3",
    "DSPOPAIN", "DSPODTH1", "DSPODTH2", "DSPODTH3",
    "DSBGSIT1", "DSBGSIT2", "DSBGACT", "DSBGDTH1", "DSBGDTH2",
    "DSFIRSHT", "DSFIRXPL", "DSCLAW",
    "DSPLPAIN", "DSPLDETH", "DSPDIEHI", "DSOOF",
    "DSITEMUP", "DSWPNUP", "DSGETPOW",
    "DSDOROPN", "DSDORCLS", "DSBDOPN", "DSBDCLS",
    "DSPSTART", "DSPSTOP", "DSSTNMOV",
    "DSSWTCHN", "DSSWTCHX", "DSNOWAY", "DSTINK",
}

E1M2_EXTRA_SFX_LUMPS = {
    "DSSAWUP", "DSSAWIDL", "DSSAWFUL", "DSSAWHIT",
}

DROP_NON_E1M1_LUMPS = {
    "WIMAP0", "WIMAP1", "WIMAP2", "HELP2", "HELP1", "CREDIT",
    "D_INTER", "D_VICTOR", "D_INTROA", "ENDTEXT", "ENDOOM",
    "WILV01", "WILV02", "WILV03", "WILV04", "WILV05", "WILV06", "WILV07", "WILV08",
    "WIA00000", "WIA00001", "WIA00002", "WIA00100", "WIA00101", "WIA00102",
    "WIA00200", "WIA00201", "WIA00202", "WIA00300", "WIA00301", "WIA00302",
    "WIA00400", "WIA00401", "WIA00402", "WIA00500", "WIA00501", "WIA00502",
    "WIA00600", "WIA00601", "WIA00602", "WIA00700", "WIA00701", "WIA00702",
    "WIA00800", "WIA00801", "WIA00802", "WIA00900", "WIA00901", "WIA00902",
    "WISPLAT", "WIURH0", "WIURH1",
}

LZ4_BIN = shutil.which("lz4")


def read_wad(path: Path):
    data = path.read_bytes()
    ident, numlumps, infotableofs = struct.unpack_from("<4sII", data, 0)
    if ident not in (b"IWAD", b"PWAD"):
        raise ValueError(f"Not a WAD file: {path}")
    lumps = []
    for i in range(numlumps):
        ofs, sz, raw_name = struct.unpack_from("<II8s", data, infotableofs + i * 16)
        name = raw_name.split(b"\x00", 1)[0].decode("ascii", errors="replace").upper()
        lumps.append((name, data[ofs:ofs + sz]))
    return ident, lumps


def write_wad(path: Path, ident: bytes, lumps):
    body = bytearray()
    directory = bytearray()
    header_size = 12
    for name, payload in lumps:
        while len(body) % 4 != 0:
            body.append(0)
        ofs = header_size + len(body)
        body.extend(payload)
        name_b = name.encode("ascii")[:8].ljust(8, b"\x00")
        directory.extend(struct.pack("<II8s", ofs, len(payload), name_b))
    while len(body) % 4 != 0:
        body.append(0)
    infotableofs = header_size + len(body)
    header = struct.pack("<4sII", ident, len(lumps), infotableofs)
    path.write_bytes(header + bytes(body) + bytes(directory))


def lz4_decompress_block(src: bytes, raw_len: int) -> bytes:
    """Reference raw LZ4 block decompressor for build-time round-trip verification."""
    out = bytearray()
    ip = 0
    n = len(src)
    while ip < n:
        token = src[ip]
        ip += 1
        lit_len = token >> 4
        if lit_len == 15:
            while True:
                b = src[ip]
                ip += 1
                lit_len += b
                if b != 255:
                    break
        out.extend(src[ip:ip + lit_len])
        ip += lit_len
        if ip >= n:
            break
        offset = src[ip] | (src[ip + 1] << 8)
        ip += 2
        if offset == 0 or offset > len(out):
            raise ValueError(f"Bad LZ4 offset {offset} at out={len(out)}")
        match_len = (token & 0x0F) + 4
        if (token & 0x0F) == 15:
            while True:
                b = src[ip]
                ip += 1
                match_len += b
                if b != 255:
                    break
        pos = len(out) - offset
        for _ in range(match_len):
            out.append(out[pos])
            pos += 1
    if len(out) != raw_len:
        raise ValueError(f"LZ4 size mismatch: got {len(out)} expected {raw_len}")
    return bytes(out)


def lz4_compress_block_py(src: bytes) -> bytes:
    """Fallback pure-Python raw LZ4 block compressor."""
    n = len(src)
    if n == 0:
        return b""
    out = bytearray()
    hash_table = {}
    anchor = 0
    ip = 0
    mflimit = n - 12
    matchlimit = n - 5

    def write_len(val: int):
        while val >= 255:
            out.append(255)
            val -= 255
        out.append(val)

    while ip < mflimit:
        key = src[ip:ip + 4]
        ref = hash_table.get(key)
        hash_table[key] = ip
        if ref is not None and (ip - ref) <= 65535 and src[ref:ref + 4] == key:
            ml = 4
            max_ml = matchlimit - ip
            while ml < max_ml and src[ref + ml] == src[ip + ml]:
                ml += 1
            lit_len = ip - anchor
            out.append((min(lit_len, 15) << 4) | min(ml - 4, 15))
            if lit_len >= 15:
                write_len(lit_len - 15)
            out.extend(src[anchor:ip])
            offset = ip - ref
            out.append(offset & 0xFF)
            out.append((offset >> 8) & 0xFF)
            if ml - 4 >= 15:
                write_len((ml - 4) - 15)
            end_ip = ip + ml
            for pos in range(ip + 1, min(end_ip, mflimit)):
                hash_table[src[pos:pos + 4]] = pos
            ip = end_ip
            anchor = ip
        else:
            ip += 1

    lit_len = n - anchor
    out.append(min(lit_len, 15) << 4)
    if lit_len >= 15:
        write_len(lit_len - 15)
    out.extend(src[anchor:n])
    return bytes(out)


def lz4_compress_block(src: bytes) -> bytes:
    """Use lz4 -12 (LZ4-HC) when available to extract a single raw LZ4 block."""
    if len(src) == 0:
        return b""
    if LZ4_BIN and len(src) <= 65536:
        r = subprocess.run(
            [LZ4_BIN, "-12", "-B4", "--no-frame-crc", "-c"],
            input=src, capture_output=True
        )
        if r.returncode == 0 and len(r.stdout) >= 15 and r.stdout[:4] == b"\x04\x22\x4d\x18":
            flg = r.stdout[4]
            hdr_len = 7 + (8 if (flg & 0x08) else 0)
            blk_sz = struct.unpack_from("<I", r.stdout, hdr_len)[0]
            if (blk_sz & 0x80000000) == 0 and blk_sz > 0:
                raw_blk = r.stdout[hdr_len + 4:hdr_len + 4 + blk_sz]
                # Check there is no second block (EndMark == 0)
                end_mark = struct.unpack_from("<I", r.stdout, hdr_len + 4 + blk_sz)[0]
                if end_mark == 0:
                    return raw_blk
    return lz4_compress_block_py(src)


def encode_ima_adpcm_from_dmx(dmx: bytes, target_rate: int) -> bytes:
    """Decode DMX 8-bit unsigned PCM lump, resample to target_rate, encode 4-bit IMA-ADPCM."""
    if len(dmx) < 8:
        return struct.pack("<HHIhBB", 0x0011, target_rate, 0, 0, 0, 0)
    fmt, src_rate, count = struct.unpack_from("<HHI", dmx, 0)
    if fmt != 3 or src_rate == 0:
        return struct.pack("<HHIhBB", 0x0011, target_rate, 0, 0, 0, 0)
    if count > 32 and len(dmx) >= 8 + count:
        pcm_u8 = dmx[8 + 16:8 + count - 16]
    else:
        pcm_u8 = dmx[8:8 + min(count, len(dmx) - 8)]
    if len(pcm_u8) == 0:
        return struct.pack("<HHIhBB", 0x0011, target_rate, 0, 0, 0, 0)

    src_s16 = [((b - 128) << 8) for b in pcm_u8]
    if src_rate != target_rate:
        out_len = max(1, int(round(len(src_s16) * target_rate / src_rate)))
        resampled = []
        ratio = src_rate / target_rate
        last_idx = len(src_s16) - 1
        for i in range(out_len):
            pos = i * ratio
            i0 = int(pos)
            i1 = min(i0 + 1, last_idx)
            frac = pos - i0
            v = int(round(src_s16[i0] * (1.0 - frac) + src_s16[i1] * frac))
            resampled.append(max(-32768, min(32767, v)))
        samples = resampled
    else:
        samples = src_s16

    pred = 0
    step_idx = 0
    nibbles = []
    for s in samples:
        step = IMA_STEP_TABLE[step_idx]
        diff = s - pred
        code = 0
        if diff < 0:
            code = 8
            diff = -diff
        vpdiff = step >> 3
        if diff >= step:
            code |= 4
            diff -= step
            vpdiff += step
        step >>= 1
        if diff >= step:
            code |= 2
            diff -= step
            vpdiff += step
        step >>= 1
        if diff >= step:
            code |= 1
            vpdiff += step
        if code & 8:
            pred -= vpdiff
        else:
            pred += vpdiff
        pred = max(-32768, min(32767, pred))
        step_idx = max(0, min(88, step_idx + IMA_INDEX_TABLE[code]))
        nibbles.append(code)

    packed = bytearray((len(nibbles) + 1) // 2)
    for i, nib in enumerate(nibbles):
        if (i & 1) == 0:
            packed[i >> 1] = nib & 0x0F
        else:
            packed[i >> 1] |= (nib & 0x0F) << 4

    hdr = struct.pack("<HHIhBB", 0x0011, target_rate, len(samples), 0, 0, 0)
    return hdr + bytes(packed)


def collect_used_flats(src_lumps, keep_maps):
    """Collect exact flat names referenced by sectors of `keep_maps` (+ animated ranges)."""
    used = {"NUKAGE1", "NUKAGE2", "NUKAGE3", "FWATER1", "FWATER2", "FWATER3", "FWATER4", "F_SKY1"}
    n = len(src_lumps)
    for i, (name, _) in enumerate(src_lumps):
        if name in keep_maps:
            j = i + 1
            while j < n and src_lumps[j][0] in MAP_LUMPS:
                if src_lumps[j][0] == "SECTORS":
                    lp = src_lumps[j][1]
                    for off in range(0, len(lp), 26):
                        for fl in struct.unpack_from("<8s8s", lp, off + 4):
                            used.add(fl.split(b"\x00", 1)[0].decode("ascii", errors="replace").upper())
                j += 1
    return used


def decimate_patch_2x2(data: bytes) -> bytes:
    """2x-H column sharing + 2x-V pixel-pair smoothing inside valid Doom patch_t posts."""
    if len(data) < 12:
        return data
    w, h, lo, to = struct.unpack_from("<HHhh", data, 0)
    if w < 4 or w > 320 or h == 0 or h > 240 or 8 + w * 4 > len(data):
        return data
    coloffs = list(struct.unpack_from(f"<{w}I", data, 8))

    def extract_col_2v(ofs):
        p = ofs
        out_c = bytearray()
        while p < len(data):
            td = data[p]
            if td == 0xFF:
                out_c.append(0xFF)
                return bytes(out_c)
            if p + 3 >= len(data):
                return None
            length = data[p + 1]
            pix_start = p + 3
            if pix_start + length >= len(data):
                return None
            post = bytearray(data[p : pix_start + length + 1])
            for k in range(0, length - 1, 2):
                post[3 + k + 1] = post[3 + k]
            out_c.extend(post)
            p = pix_start + length + 1
        return None

    hdr_sz = 8 + w * 4
    body = bytearray()
    col_map = {}
    new_offs = []
    for x in range(w):
        col = extract_col_2v(coloffs[x & ~1])
        if col is None:
            return data
        o = col_map.get(col)
        if o is None:
            o = hdr_sz + len(body)
            col_map[col] = o
            body.extend(col)
        new_offs.append(o)
    hdr = struct.pack(f"<HHhh{w}I", w, h, lo, to, *new_offs)
    res = hdr + bytes(body)
    return res if len(res) <= len(data) else data


def decimate_texcols_colpool(texcols_bytes: bytes, colpool_bytes: bytes) -> tuple[bytes, bytes]:
    """2x-H column sharing + 2x-V smoothing across COLPOOL via TEXCOLS uint16 indices."""
    numtex = struct.unpack_from("<I", texcols_bytes, 0)[0]
    offs = list(struct.unpack_from(f"<{numtex}I", texcols_bytes, 4))
    n_orig_cols = len(colpool_bytes) // 128
    new_col_map = {}
    new_cols = []
    out_tc = bytearray(texcols_bytes[:4 + 4 * numtex])
    new_offs = []
    for t in range(numtex):
        start = offs[t]
        end = offs[t + 1] if t + 1 < numtex else len(texcols_bytes)
        w = (end - start) // 2
        cids = list(struct.unpack_from(f"<{w}H", texcols_bytes, start))
        new_offs.append(len(out_tc))
        mapped = []
        for x in range(w):
            src_cid = cids[x & ~1] if (x & 1) and x > 0 else cids[x]
            if src_cid >= n_orig_cols:
                mapped.append(src_cid)
                continue
            col = colpool_bytes[src_cid * 128 : (src_cid + 1) * 128]
            col = bytes(col[y & ~1] for y in range(128))
            nid = new_col_map.get(col)
            if nid is None:
                nid = len(new_cols)
                new_col_map[col] = nid
                new_cols.append(col)
            mapped.append(nid)
        out_tc.extend(struct.pack(f"<{w}H", *mapped))
    for t, o in enumerate(new_offs):
        struct.pack_into("<I", out_tc, 4 + t * 4, o)
    return bytes(out_tc), b"".join(new_cols)


def smooth_2x2_flat(pl: bytes) -> bytes:
    out = bytearray(4096)
    for y in range(0, 64, 2):
        row = bytearray(64)
        base = y * 64
        for x in range(0, 64, 2):
            v = pl[base + x]
            row[x] = v
            row[x + 1] = v
        out[base : base + 64] = row
        out[base + 64 : base + 128] = row
    return bytes(out)


def smooth_2x2_page(pl: bytes, w: int = 240, h: int = 160) -> bytes:
    if len(pl) != w * h:
        return pl
    out = bytearray(len(pl))
    for y in range(0, h, 2):
        for x in range(0, w, 2):
            v = pl[y * w + x]
            out[y * w + x] = v
            out[y * w + x + 1] = v
            out[(y + 1) * w + x] = v
            out[(y + 1) * w + x + 1] = v
    return bytes(out)


def trim_iwad(src_lumps, keep_maps, keep_demos):
    """Trim standard IWAD to selected map(s) before feeding GbaWadUtil."""
    e1_compact_set = keep_maps.issubset({"E1M1", "E1M2"})
    keep_spr = set(E1M1_SPRITE_PREFIXES)
    keep_sfx = set(E1M1_SFX_LUMPS)
    if "E1M2" in keep_maps:
        keep_spr |= E1M2_EXTRA_SPRITE_PREFIXES
        keep_sfx |= E1M2_EXTRA_SFX_LUMPS
    used_flats = collect_used_flats(src_lumps, keep_maps) if e1_compact_set else None
    keep_wilv = {f"WILV{int(m[1]) - 1}{int(m[3]) - 1}" for m in keep_maps if len(m) == 4 and m[0] == "E"}

    out = []
    i = 0
    n = len(src_lumps)
    in_sprites = False
    in_flats = False
    while i < n:
        name, payload = src_lumps[i]
        if len(name) == 4 and name[0] == "E" and name[2] == "M" and name[1].isdigit() and name[3].isdigit():
            if name in keep_maps:
                out.append((name, payload))
                i += 1
                while i < n and src_lumps[i][0] in MAP_LUMPS:
                    out.append(src_lumps[i])
                    i += 1
                continue
            else:
                i += 1
                while i < n and src_lumps[i][0] in MAP_LUMPS:
                    i += 1
                continue
        if name in ("S_START", "SS_START"):
            in_sprites = True
            out.append((name, payload))
            i += 1
            continue
        if name in ("S_END", "SS_END"):
            in_sprites = False
            out.append((name, payload))
            i += 1
            continue
        if name in ("F_START", "FF_START"):
            in_flats = True
            out.append((name, payload))
            i += 1
            continue
        if name in ("F_END", "FF_END"):
            in_flats = False
            out.append((name, payload))
            i += 1
            continue
        if in_sprites and e1_compact_set:
            if name == "PLAYW0":
                for ch in "ABCDEFGHIJKLMNOPQRSTUV":
                    out.append((f"PLAY{ch}0", payload))
                out.append((name, payload))
                i += 1
                continue
            if name[:4] not in keep_spr and name not in E1M1_PLAY_CORPSE_LUMPS:
                i += 1
                continue
        if in_flats and used_flats is not None and len(payload) == 4096 and name not in used_flats:
            i += 1
            continue
        if name.startswith("DEMO") and name not in keep_demos:
            i += 1
            continue
        if e1_compact_set and name in DROP_NON_E1M1_LUMPS and name not in keep_wilv:
            i += 1
            continue
        if e1_compact_set and name.startswith("DS") and name not in keep_sfx:
            i += 1
            continue
        if name.startswith("D_E") and name[2:] not in keep_maps:
            i += 1
            continue
        if name in ("D_VICTOR", "D_INTROA"):
            i += 1
            continue
        if name.startswith("DP"):
            i += 1
            continue
        out.append((name, payload))
        i += 1
    return out


def pack_colpool_lz4(raw_colpool: bytes, chunk_cols: int = 32) -> bytes:
    """Split 128-byte-column COLPOOL into chunk_cols-column LZ4-HC blocks."""
    col_size = 128
    assert len(raw_colpool) % col_size == 0
    total_cols = len(raw_colpool) // col_size
    num_chunks = (total_cols + chunk_cols - 1) // chunk_cols
    hdr_size = 8 + num_chunks * 8
    chunks_meta = []
    chunks_data = bytearray()
    for c in range(num_chunks):
        start_col = c * chunk_cols
        end_col = min(total_cols, start_col + chunk_cols)
        raw_chunk = raw_colpool[start_col * col_size:end_col * col_size]
        comp_chunk = lz4_compress_block(raw_chunk)
        assert lz4_decompress_block(comp_chunk, len(raw_chunk)) == raw_chunk
        ofs = hdr_size + len(chunks_data)
        chunks_meta.append((ofs, len(comp_chunk), len(raw_chunk)))
        chunks_data.extend(comp_chunk)
        while len(chunks_data) % 4 != 0:
            chunks_data.append(0)

    out = bytearray()
    out.extend(struct.pack("<II", num_chunks, chunk_cols))
    for ofs, comp_len, raw_len in chunks_meta:
        out.extend(struct.pack("<IHH", ofs, comp_len, raw_len))
    out.extend(chunks_data)
    return bytes(out)


def remap_compact_alias(name: str, by_name: dict) -> str:
    """Return canonical lump name to share payload for compact single-bank fit."""
    # 1. Doomguy HUD face pain levels 2..4 -> reuse pain level 1 (bloody)
    #    Keeps full healthy (0), hurt (1), ouch, grin, kill, god, dead animations!
    if name.startswith("STF") and len(name) >= 6:
        for pfx in ("STFST", "STFTR", "STFTL", "STFOUCH", "STFEVL", "STFKILL"):
            if name.startswith(pfx):
                idx = len(pfx)
                if idx < len(name) and name[idx] in ("2", "3", "4"):
                    cand = name[:idx] + "1" + name[idx + 1:]
                    if cand in by_name:
                        return cand
    # 2. Monster gib frames -> reuse final normal death frame
    if name.startswith(("POSS", "SPOS")) and len(name) == 6 and name[4] in "MNOPQRSTU":
        cand = name[:4] + "L0"
        if cand in by_name:
            return cand
    if name.startswith("TROO") and len(name) == 6 and name[4] in "NOPQRSTU":
        cand = "TROOM0"
        if cand in by_name:
            return cand
    # 3. Monster 8-angle rotations -> alias diagonals (2/8 -> 1, 4/6 -> 5) for 4-way crisp facing
    if name.startswith(("POSS", "SPOS", "TROO")) and len(name) == 8:
        rot1, rot2 = name[5], name[7]
        if (rot1, rot2) in (("2", "8"), ("8", "2")):
            cand = name[:4] + name[4] + "1"
            if cand in by_name:
                return cand
        if (rot1, rot2) in (("4", "6"), ("6", "4")):
            cand = name[:4] + name[4] + "5"
            if cand in by_name:
                return cand
    # 4. Duplicate monster sight/death SFX variants -> share canonical variant 1
    sfx_aliases = {
        "DSPOSIT2": "DSPOSIT1",
        "DSPOSIT3": "DSPOSIT1",
        "DSPODTH2": "DSPODTH1",
        "DSPODTH3": "DSPODTH1",
        "DSBGSIT2": "DSBGSIT1",
        "DSBGDTH2": "DSBGDTH1",
    }
    if name in sfx_aliases and sfx_aliases[name] in by_name:
        return sfx_aliases[name]
    return name


def main():
    ap = argparse.ArgumentParser(description="Pack S40 compressed XIP DOOM WAD")
    ap.add_argument("--iwad", required=True, type=Path, help="Input doom1.wad (Shareware)")
    ap.add_argument("--gbawadutil", required=True, type=Path, help="Path to GbaWadUtil binary")
    ap.add_argument("--maps", default="E1M1", help="Comma-separated map list (default: E1M1)")
    ap.add_argument("--sfx-rate", type=int, default=8000, help="IMA-ADPCM SFX rate (11025, 8000, 5000, 4500)")
    ap.add_argument("--compact", action="store_true", default=True, help="Enable compact E1 deduplication")
    ap.add_argument("--compact-2x", action="store_true", default=False, help="Enable 2x column/flat/patch packing for multi-map dual-bank fit")
    ap.add_argument("--out-wad", required=True, type=Path, help="Output S40 compressed WAD path")
    ap.add_argument("--out-c", type=Path, help="Optional generated C .rodata source file")
    args = ap.parse_args()

    keep_maps = {m.strip().upper() for m in args.maps.split(",") if m.strip()}
    keep_demos = set()

    ident, orig_lumps = read_wad(args.iwad)
    orig_by_name = {name: payload for name, payload in orig_lumps}
    trimmed_lumps = trim_iwad(orig_lumps, keep_maps, keep_demos)

    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        trim_wad = td_path / "trimmed.wad"
        gba_wad = td_path / "gba.wad"
        write_wad(trim_wad, ident, trimmed_lumps)

        res = subprocess.run(
            [str(args.gbawadutil), "-in", str(trim_wad), "-out", str(gba_wad)],
            capture_output=True, text=True
        )
        if res.returncode != 0:
            print(res.stdout, file=sys.stderr)
            print(res.stderr, file=sys.stderr)
            sys.exit(res.returncode)

        _, gba_lumps = read_wad(gba_wad)

    # Restore raw MUS lumps for OPL2 FM synth & append GENMIDI from original IWAD.
    # Also prune gbadoom.wad's unused multi-episode WI/menu graphics when E1 compact.
    e1_compact_set = keep_maps.issubset({"E1M1", "E1M2"})
    compact_2x = args.compact_2x or (len(keep_maps) > 1)
    keep_wilv = {f"WILV{int(m[1]) - 1}{int(m[3]) - 1}" for m in keep_maps if len(m) == 4 and m[0] == "E"}
    keep_sfx = set(E1M1_SFX_LUMPS) | (E1M2_EXTRA_SFX_LUMPS if "E1M2" in keep_maps else set())
    KEEP_MENU_MIN = {
        "M_DOOM", "M_NGAME", "M_OPTION", "M_QUITG", "M_SKULL1", "M_SKULL2",
        "M_SKILL", "M_JKILL", "M_ROUGH", "M_HURT", "M_ULTRA", "M_NMARE",
        "M_PAUSE", "M_ENDGAM", "M_NEWG",
    }
    final_in = []
    has_genmidi = False
    for name, payload in gba_lumps:
        if e1_compact_set and name in DROP_NON_E1M1_LUMPS and name not in keep_wilv:
            continue
        if e1_compact_set and name.startswith("WILV") and name not in keep_wilv:
            continue
        if e1_compact_set and name.startswith("WIA"):
            continue
        if e1_compact_set and name.startswith("M_") and name not in KEEP_MENU_MIN:
            continue
        if e1_compact_set and name.startswith("DS") and name not in keep_sfx:
            continue
        if name.startswith("D_") and name in orig_by_name:
            final_in.append((name, orig_by_name[name]))
        elif name == "GENMIDI":
            has_genmidi = True
            final_in.append((name, payload))
        else:
            final_in.append((name, payload))
    if not has_genmidi and "GENMIDI" in orig_by_name:
        final_in.append(("GENMIDI", orig_by_name["GENMIDI"]))
    if "D_INTER" not in {n for n, _ in final_in} and "D_E1M1" in orig_by_name:
        # Zero-cost deduped alias so E1M1->E1M2 intermission music plays cleanly
        final_in.append(("D_INTER", orig_by_name["D_E1M1"]))

    final_by_name = {name: payload for name, payload in final_in}
    decim_texcols = None
    decim_colpool = None
    if compact_2x and "TEXCOLS" in final_by_name and "COLPOOL" in final_by_name:
        decim_texcols, decim_colpool = decimate_texcols_colpool(
            final_by_name["TEXCOLS"], final_by_name["COLPOOL"]
        )

    # Lumps safe to LZ4-compress (loaded via W_CacheLumpNum into frame-pinned LRU
    # or copied out immediately): sprites, flats, fullscreen pages, M_*, WI*, ST*.
    # Keep startup/level-pinned lumps RAW in XIP Flash (0 SRAM):
    #   GBA*, GBAPAL, TEXTURE1, TEXCOLS, COLRUNS, COLORMAP, map lumps, D_*, GENMIDI, STCFN*, STBAR, STNUM*
    FULLSCREEN_PAGES = {"TITLEPIC", "CREDIT", "HELP2", "HELP1", "HELP", "INTERPIC", "BUNNYPIC"}
    PINNED_ST_PREFIXES = ("STCFN", "STBAR", "STT", "STYS", "STG", "STKEYS", "STARMS", "STPB", "WINUM")
    EXTRA_SFX_ALIASES = {
        "DSBDOPN": "DSDOROPN",
        "DSBDCLS": "DSDORCLS",
        "DSSAWHIT": "DSSAWFUL",
        "DSPDIEHI": "DSPLDETH",
        "DSSWTCHX": "DSSWTCHN",
    }

    in_sprites = False
    in_flats = False
    packed_entries = []  # (name, stored_bytes, raw_size, codec)
    stats = {"raw": [0, 0], "lz4": [0, 0, 0], "colpool": [0, 0], "adpcm": [0, 0, 0]}

    for name, payload in final_in:
        src_name = name
        if args.compact and e1_compact_set:
            alias = remap_compact_alias(name, final_by_name)
            if compact_2x:
                alias = EXTRA_SFX_ALIASES.get(alias, alias)
            if alias != name and alias in final_by_name:
                payload = final_by_name[alias]
                src_name = alias
            if compact_2x and name.startswith("STF") and len(name) >= 6:
                for pfx in ("STFST", "STFTR", "STFTL", "STFOUCH", "STFEVL", "STFKILL"):
                    if name.startswith(pfx) and name[len(pfx)] in "1234":
                        cand = name[:len(pfx)] + "0" + name[len(pfx) + 1:]
                        if cand in final_by_name:
                            payload = final_by_name[cand]
                            src_name = cand
                            break

        if name in ("S_START", "SS_START"):
            in_sprites = True
            packed_entries.append((name, b"", 0, LUMP_RAW))
            continue
        if name in ("S_END", "SS_END"):
            in_sprites = False
            packed_entries.append((name, b"", 0, LUMP_RAW))
            continue
        if name in ("F_START", "FF_START"):
            in_flats = True
            packed_entries.append((name, b"", 0, LUMP_RAW))
            continue
        if name in ("F_END", "FF_END"):
            in_flats = False
            packed_entries.append((name, b"", 0, LUMP_RAW))
            continue

        if compact_2x and name == "REJECT":
            # p_setup.c:289 officially supports 0-length REJECT (rejectmatrix = NULL)
            packed_entries.append((name, b"", 0, LUMP_RAW))
            continue

        if compact_2x and name == "TEXCOLS" and decim_texcols is not None:
            packed_entries.append((name, decim_texcols, len(decim_texcols), LUMP_RAW))
            stats["raw"][0] += 1
            stats["raw"][1] += len(decim_texcols)
            continue

        if name == "COLPOOL" and len(payload) > 0:
            cp_src = decim_colpool if (compact_2x and decim_colpool is not None) else payload
            cp = pack_colpool_lz4(cp_src, chunk_cols=32)
            packed_entries.append((name, cp, len(cp_src), LUMP_COLPOOL_LZ4))
            stats["colpool"][0] += len(cp_src)
            stats["colpool"][1] += len(cp)
            continue

        if name.startswith("DS") and len(payload) > 0:
            dmx = orig_by_name.get(src_name, None)
            if dmx is not None:
                adpcm = encode_ima_adpcm_from_dmx(dmx, args.sfx_rate)
                packed_entries.append((name, adpcm, len(adpcm), LUMP_IMA_ADPCM))
                stats["adpcm"][0] += 1
                stats["adpcm"][1] += len(payload)
                stats["adpcm"][2] += len(adpcm)
                continue

        if name == "GBAPAL" and len(payload) > 14 * 256 * 2:
            # Keep gamma 0 (14 palettes x 256 RGB15 = 7,168 B; saves 28.7 KB!)
            payload = payload[:14 * 256 * 2]

        if compact_2x:
            if name == "TITLEPIC":
                payload = smooth_2x2_page(payload)
            elif in_flats and len(payload) == 4096:
                payload = smooth_2x2_flat(payload)
            elif in_sprites or (name.startswith(("M_", "WI")) and not name.startswith("WINUM")):
                payload = decimate_patch_2x2(payload)

        # Compressible via W_CacheLumpNum LRU (sprites, flats, pages, menus, WI).
        # Keep STF* raw (ST_loadGraphics stores permanent pointers in _g->faces[]).
        is_lz4_eligible = (
            in_sprites
            or in_flats
            or name in FULLSCREEN_PAGES
            or name.startswith(("M_", "WI"))
        )
        if name.startswith(PINNED_ST_PREFIXES):
            is_lz4_eligible = False

        if is_lz4_eligible and len(payload) >= 64:
            comp = lz4_compress_block(payload)
            assert lz4_decompress_block(comp, len(payload)) == payload
            if len(comp) + 8 < len(payload):
                packed_entries.append((name, comp, len(payload), LUMP_LZ4))
                stats["lz4"][0] += 1
                stats["lz4"][1] += len(payload)
                stats["lz4"][2] += len(comp)
                continue

        packed_entries.append((name, payload, len(payload), LUMP_RAW))
        stats["raw"][0] += 1
        stats["raw"][1] += len(payload)

    # Deduplicate identical stored payloads (shares filepos in WAD!)
    toc_bytes = bytearray()
    for _, stored, _, codec in packed_entries:
        toc_bytes.extend(struct.pack("<IBBBB", len(stored), codec, 0, 0, 0))
    toc_self_size = len(toc_bytes) + 8
    toc_bytes.extend(struct.pack("<IBBBB", toc_self_size, LUMP_RAW, 0, 0, 0))
    packed_entries.append(("LZ4TOC", bytes(toc_bytes), len(toc_bytes), LUMP_RAW))

    header_size = 12
    body = bytearray()
    directory = bytearray()
    dedup_ofs = {}
    dedup_saved = 0
    for name, stored, raw_size, _ in packed_entries:
        if len(stored) == 0:
            ofs = header_size + len(body)
        elif stored in dedup_ofs:
            ofs = dedup_ofs[stored]
            dedup_saved += len(stored)
        else:
            while len(body) % 4 != 0:
                body.append(0)
            ofs = header_size + len(body)
            dedup_ofs[stored] = ofs
            body.extend(stored)
        name_b = name.encode("ascii")[:8].ljust(8, b"\x00")
        directory.extend(struct.pack("<II8s", ofs, raw_size, name_b))

    while len(body) % 4 != 0:
        body.append(0)
    infotableofs = header_size + len(body)
    wad_bytes = struct.pack("<4sII", b"IWAD", len(packed_entries), infotableofs) + bytes(body) + bytes(directory)

    args.out_wad.parent.mkdir(parents=True, exist_ok=True)
    args.out_wad.write_bytes(wad_bytes)

    print(f"Packed S40 WAD: {args.out_wad} -> {len(wad_bytes):,} B ({len(wad_bytes)/1024:.1f} KB), {len(packed_entries)} lumps (dedup saved {dedup_saved/1024:.1f} KB, lz4={LZ4_BIN or 'py'})")
    print(f"  RAW lumps    : {stats['raw'][0]:4d} lumps, {stats['raw'][1]:7,d} B ({stats['raw'][1]/1024:.1f} KB)")
    print(f"  LZ4 lumps    : {stats['lz4'][0]:4d} lumps, {stats['lz4'][1]:7,d} B -> {stats['lz4'][2]:7,d} B ({stats['lz4'][2]/1024:.1f} KB)")
    print(f"  COLPOOL LZ4  : {stats['colpool'][0]:7,d} B -> {stats['colpool'][1]:7,d} B ({stats['colpool'][1]/1024:.1f} KB)")
    print(f"  ADPCM SFX    : {stats['adpcm'][0]:4d} lumps, {stats['adpcm'][1]:7,d} B -> {stats['adpcm'][2]:7,d} B ({stats['adpcm'][2]/1024:.1f} KB) @ {args.sfx_rate} Hz")

    if args.out_c:
        args.out_c.parent.mkdir(parents=True, exist_ok=True)
        with args.out_c.open("w") as f:
            f.write("/* Auto-generated S40 compressed XIP DOOM WAD (.rodata). */\n")
            f.write("#include <stdint.h>\n\n")
            f.write(f"const unsigned int phon_doom_wad_len = {len(wad_bytes)}u;\n")
            f.write("const unsigned char phon_doom_wad_data[] __attribute__((aligned(4))) = {\n")
            for ofs in range(0, len(wad_bytes), 16):
                chunk = wad_bytes[ofs:ofs + 16]
                f.write("    " + ",".join(f"0x{b:02x}" for b in chunk) + ",\n")
            f.write("};\n")
        print(f"Generated C XIP table: {args.out_c}")


if __name__ == "__main__":
    main()

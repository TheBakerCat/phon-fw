#!/usr/bin/env python3
"""Offline structural, cryptographic, JLFS v22, and Dual-Bank verifier for Phon S40 `.ufw`.

Verifies both custom variable-size Phon firmware images (`build-br50/phon_s40.ufw`,
11-entry `--preserve-ancif` or 13-entry) and stock/patched `.ufw` containers, plus
optional companion `.phonota` NIST P-256 ECDSA signature verification.

SPDX-License-Identifier: BSD-3-Clause
"""

from __future__ import annotations

import argparse
import hashlib
import os
import sys
from pathlib import Path

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import pack_phon_fw as pack  # noqa: E402


def _resolve_signing_key(cli_key: str, ota_path: Path) -> int:
    candidates: list[Path] = []
    if cli_key:
        candidates.append(Path(cli_key))
    env_key = os.environ.get("PHON_OTA_KEY_FILE")
    if env_key:
        candidates.append(Path(env_key))
    candidates.extend([
        ota_path.parent / "ota-dev-ephemeral.key",
        TOOLS_DIR.parent.parent / "_archive/ota-keys/ota-test.key",
        TOOLS_DIR.parent / ".agent-tmp/ota-test.key",
    ])
    for key_path in candidates:
        if key_path.is_file() and key_path.stat().st_size == 32:
            return int.from_bytes(key_path.read_bytes(), "big")
    return pack.derive_dev_private_key()


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Verify Phon JLUFW (.ufw) & optional .phonota")
    ap.add_argument(
        "--board",
        default="phon_s40",
        help="Board artifact prefix (default: phon_s40)",
    )
    ap.add_argument(
        "--chip-key",
        type=lambda x: int(x, 0),
        default=None,
        help="Optional expected chip_key (e.g. 0x3496)",
    )
    ap.add_argument(
        "ufw",
        nargs="?",
        default="",
        help="Path to .ufw image to verify (default: build-br50/<board>.ufw)",
    )
    ap.add_argument(
        "--ota",
        default="",
        help="Optional companion .phonota image to verify (auto-checked if sibling .phonota exists)",
    )
    ap.add_argument(
        "--signing-key-file",
        default="",
        help="Optional 32-byte P-256 signing key file (auto-checks PHON_OTA_KEY_FILE / build dir)",
    )
    args = ap.parse_args(argv)

    ufw_path = Path(args.ufw) if args.ufw else (TOOLS_DIR.parent / f"build-br50/{args.board}.ufw")
    if not ufw_path.is_file():
        print(f"ERROR: UFW image not found: {ufw_path.name}", file=sys.stderr)
        return 1

    ufw_bytes = ufw_path.read_bytes()
    sha256_hex = hashlib.sha256(ufw_bytes).hexdigest()
    stats = pack.verify_ufw_container(ufw_bytes)
    if stats["bank_el"] % 4 != 0 or stats["config_dat_off"] % 4 != 0:
        print(
            f"ERROR: unaligned inline JLFS layout (bank_el=0x{stats['bank_el']:06x}, "
            f"config_dat_off=0x{stats['config_dat_off']:06x})",
            file=sys.stderr,
        )
        return 1
    if args.chip_key is not None and stats["chip_key"] != args.chip_key:
        print(
            f"ERROR: chip_key mismatch (expected 0x{args.chip_key:04x}, got 0x{stats['chip_key']:04x})",
            file=sys.stderr,
        )
        return 1
    print(
        f"UFW OK: file={ufw_path.name} bytes={stats['ufw_bytes']} "
        f"bank_el=0x{stats['bank_el']:06x} config_dat_off=0x{stats['config_dat_off']:06x} "
        f"p11_bytes={stats['p11_bytes']} chip_key=0x{stats['chip_key']:04x} sha256={sha256_hex}"
    )

    ota_path = Path(args.ota) if args.ota else ufw_path.with_suffix(".phonota")
    if ota_path.is_file():
        priv = _resolve_signing_key(args.signing_key_file, ota_path)
        pub = pack.p256_public_key_xy(priv)
        ota_info = pack.verify_phonota_image(ota_path.read_bytes(), pub)
        ecrc_val = ota_info.get("ecrc", ota_info.get("expected_crc16", 0))
        print(
            f"OTA OK: file={ota_path.name} image_size=0x{ota_info['image_size']:06x} "
            f"ecrc=0x{ecrc_val:04x} ecdsa_p256=VERIFIED"
        )

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

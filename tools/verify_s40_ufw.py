#!/usr/bin/env python3
"""Offline structural, cryptographic, JLFS v22, and Dual-Bank verifier for Haylou S40 `.ufw`.

Verifies both custom variable-size open-firmware images (`build-br50/s40_custom.ufw`,
11-entry `--preserve-ancif` or 13-entry) and stock/patched `.ufw` containers, plus
optional companion `.s40ota` NIST P-256 ECDSA signature verification.

SPDX-License-Identifier: Apache-2.0
"""

from __future__ import annotations

import argparse
import hashlib
import sys
from pathlib import Path

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import pack_s40_fw as pack  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Verify Haylou S40 JLUFW (.ufw) & optional .s40ota")
    ap.add_argument(
        "ufw",
        nargs="?",
        default=str(TOOLS_DIR.parent / "build-br50/s40_custom.ufw"),
        help="Path to .ufw image to verify (default: build-br50/s40_custom.ufw)",
    )
    ap.add_argument(
        "--ota",
        default="",
        help="Optional companion .s40ota image to verify (auto-checked if sibling .s40ota exists)",
    )
    ap.add_argument(
        "--signing-key-file",
        default="",
        help="Optional 32-byte P-256 signing key file (auto-uses .agent-tmp/ota-test.key if present)",
    )
    args = ap.parse_args(argv)

    ufw_path = Path(args.ufw)
    if not ufw_path.is_file():
        print(f"ERROR: UFW image not found: {ufw_path.name}", file=sys.stderr)
        return 1

    ufw_bytes = ufw_path.read_bytes()
    sha256_hex = hashlib.sha256(ufw_bytes).hexdigest()
    stats = pack.verify_ufw_container(ufw_bytes)
    print(
        f"UFW OK: file={ufw_path.name} bytes={stats['ufw_bytes']} "
        f"bank_el=0x{stats['bank_el']:06x} p11_bytes={stats['p11_bytes']} "
        f"chip_key=0x{stats['chip_key']:04x} sha256={sha256_hex}"
    )

    ota_path = Path(args.ota) if args.ota else ufw_path.with_suffix(".s40ota")
    if ota_path.is_file():
        key_path = Path(args.signing_key_file) if args.signing_key_file else (TOOLS_DIR.parent / ".agent-tmp/ota-test.key")
        if key_path.is_file() and key_path.stat().st_size == 32:
            priv = int.from_bytes(key_path.read_bytes(), "big")
        else:
            priv = pack.derive_dev_private_key()
        pub = pack.p256_public_key_xy(priv)
        ota_info = pack.verify_s40ota_image(ota_path.read_bytes(), pub)
        ecrc_val = ota_info.get("ecrc", ota_info.get("expected_crc16", 0))
        print(
            f"OTA OK: file={ota_path.name} image_size=0x{ota_info['image_size']:06x} "
            f"ecrc=0x{ecrc_val:04x} ecdsa_p256=VERIFIED"
        )

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

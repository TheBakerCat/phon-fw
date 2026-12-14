#!/usr/bin/env python3
"""Deterministic UFW & .phonota container fuzzer verifying strict rejection without uncaught crashes."""

import os
import random
import sys
import unittest
from pathlib import Path

TESTS_DIR = Path(__file__).resolve().parent
TOOLS_DIR = TESTS_DIR.parent / "tools"
REPO_ROOT = TESTS_DIR.parent.parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import pack_phon_fw as pack  # noqa: E402


class TestUfwAndOtaFuzz(unittest.TestCase):
    def test_fuzz_ufw_and_phonota_containers(self) -> None:
        rng = random.Random(0x5446555A)
        stock_ufw = Path(
            os.environ.get("PHON_BASE_UFW")
            or str(REPO_ROOT / "_archive" / "firmware" / "S40" / "v1.0.3.0" / "update_s40_1030.ufw")
        )
        base_bytes = stock_ufw.read_bytes() if stock_ufw.is_file() else bytearray(4096)

        # 2,000 mutated / truncated / header-corrupted .ufw images
        for i in range(2000):
            mode = i & 3
            if mode == 0:
                buf = bytes(rng.getrandbits(8) for _ in range(rng.randint(0, 2048)))
            elif mode == 1:
                cut = rng.randint(0, min(len(base_bytes), 4096))
                buf = base_bytes[:cut]
            else:
                # Targeted byte mutations in header, directory, and bank regions of a small buffer slice
                mut = bytearray(base_bytes[: min(len(base_bytes), 65536)])
                for _ in range(rng.randint(1, 6)):
                    pos = rng.randrange(len(mut))
                    mut[pos] ^= rng.randint(1, 255)
                buf = bytes(mut)

            with self.assertRaises((AssertionError, ValueError)):
                pack.verify_ufw_container(buf)

        # 1,000 mutated .phonota headers & tampered P-256 signatures
        priv = pack.derive_dev_private_key()
        pub = pack.p256_public_key_xy(priv)
        plain = b"PHON-S40-FUZZ-PAYLOAD" * 8
        enc = pack.jl_sector_crypt(plain, pack.PHON_CHIP_KEY, base_addr=0)
        valid_ota = bytearray(pack.build_phonota_image(plain, enc, priv))
        # Confirm valid baseline passes
        info = pack.verify_phonota_image(bytes(valid_ota), pub)
        self.assertEqual(info["image_size"], len(enc))

        for i in range(1000):
            if i < 200:
                mut_ota = bytes(rng.getrandbits(8) for _ in range(rng.randint(0, 512)))
            elif i < 400:
                mut_ota = bytes(valid_ota[: rng.randint(0, len(valid_ota) - 1)])
            else:
                m = bytearray(valid_ota)
                for _ in range(rng.randint(1, 4)):
                    idx = rng.randrange(len(m))
                    m[idx] ^= rng.randint(1, 255)
                if bytes(m) == bytes(valid_ota):
                    m[-1] ^= 0x01
                mut_ota = bytes(m)
            with self.assertRaises((AssertionError, ValueError)):
                pack.verify_phonota_image(mut_ota, pub)


if __name__ == "__main__":
    unittest.main()

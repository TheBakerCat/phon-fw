#!/usr/bin/env python3
"""End-to-end verification suite for `pack_s40_fw.py`, `usb_rescue_cli.py`, and `stream.bin`.

Tests:
1. Bit-exact 1:1 SHA-256 round-trip against stock `update_s40_1030.ufw` + external `verify_s40_ufw.py`.
2. Custom variable-length `app.bin` + `stream.bin` packing into `.ufw` (`ANCIF` preserved) & `.s40ota`.
3. `h1000` `jl_crypt(0xFFFF)` round-trip and XIP-safe `0x00*32 -> eh=0xdfff != 0xac87` proof.
4. NIST P-256 ECDSA signature verification and tamper rejection on `.s40ota`.
5. `--from-flash-dump` 2 MB NOR dump `chip_key` recovery, Bank 1/2 merge, calibration/MAC
   preservation (`0x1F5000..0x200000`), and strict Zero-PII log redaction.
6. `usb_rescue_cli.py` `0x1F4000` `s40_crash_record_t` decoding, `.lst` symbolication, & HID DFU frame.
7. `compile_stream_bin.py --verify` integration check (when `compile_stream_bin.py` is present).
"""

from __future__ import annotations

import hashlib
import os
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

FW_ROOT = Path(__file__).resolve().parent.parent
TOOLS_DIR = FW_ROOT / "tools"
sys.path.insert(0, str(TOOLS_DIR))

import pack_s40_fw as pack  # noqa: E402
import usb_rescue_cli as rescue  # noqa: E402

STOCK_UFW = FW_ROOT.parent / "firmware/S40/v1.0.3.0/update_s40_1030.ufw"
EXPECTED_STOCK_SHA256 = "af3d0f9e6abe6c05d72fdf1bc2e6c3175ee607bd07311ceaaeca88da2a59b92c"


class TestPackAndStream(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        if not STOCK_UFW.is_file():
            raise unittest.SkipTest("Base stock UFW template not present in workspace")
        cls.tmpl = pack.load_ufw_template(STOCK_UFW)
        cls.priv_key = pack.derive_dev_private_key()
        cls.pub_key = pack.p256_public_key_xy(cls.priv_key)

    def test_01_stock_1to1_roundtrip_and_external_verifier(self) -> None:
        plain_bank = pack.build_plain_bank(
            self.tmpl,
            app_bin=self.tmpl.stock_app_bin,
            stream_bin=self.tmpl.stock_stream_bin,
        )
        f1, _enc1, _h1 = pack.build_raw_flash_partition(
            self.tmpl.flash1_root_4k, plain_bank, self.tmpl.chip_key, align_unit=0x1000, seq=0
        )
        f2, _enc2, _h2 = pack.build_raw_flash_partition(
            self.tmpl.flash2_root_4k, plain_bank, self.tmpl.chip_key, align_unit=0x0100, seq=0
        )
        rebuilt = pack.build_ufw_container(
            self.tmpl, flash1_raw=f1, flash2_raw=f2, preserve_ancif=False
        )
        self.assertEqual(hashlib.sha256(rebuilt).hexdigest(), EXPECTED_STOCK_SHA256)

        stats = pack.verify_ufw_container(rebuilt, expected_preserve_ancif=False)
        self.assertEqual(stats["bank_el"], pack.STOCK_BANK_EL)
        if pack.EXTERNAL_VERIFY_SCRIPT.is_file():
            import verify_s40_ufw as ext_v  # type: ignore[import-not-found]

            raw1 = rebuilt[0x02EDE0 : 0x02EDE0 + 0x0ED000]
            ext_v.verify_block_xref_hygiene(
                "flash.bin",
                pack.jl_sector_crypt(raw1[0x1020:], pack.S40_CHIP_KEY, base_addr=0),
                is_patched=False,
            )

    def test_02_h1000_roundtrip_and_xip_zero_rollback(self) -> None:
        pack.verify_xip_zero_rollback_invariant()
        sample_plain = b"\x5a\xa5\x12\x34" * 1024
        sample_enc = pack.jl_sector_crypt(sample_plain, pack.S40_CHIP_KEY, base_addr=0)
        enc_h1000 = pack.build_h1000_encrypted(sample_plain, sample_enc, seq=42)
        dec_h1000 = pack.jl_crypt(enc_h1000, 0xFFFF)
        eh, ed, ecrc, seq, el = struct.unpack_from("<HHHHI", dec_h1000, 0)
        self.assertEqual(eh, pack.crc16_xmodem(dec_h1000[2:32]))
        self.assertEqual(ed, pack.crc16_xmodem(sample_plain))
        self.assertEqual(ecrc, pack.crc16_xmodem(sample_enc))
        self.assertEqual(seq, 42)
        self.assertEqual(el, len(sample_plain))

    def test_03_custom_variable_bank_and_ecdsa_s40ota(self) -> None:
        # Build a compact synthetic clean-slate app.bin (e.g., 128 KB + non-aligned tail)
        synthetic_app = os.urandom(131070)
        stream_path = FW_ROOT / "assets/stream.bin"
        custom_stream = (
            stream_path.read_bytes() if stream_path.is_file() else self.tmpl.stock_stream_bin
        )

        plain_bank = pack.build_plain_bank(self.tmpl, app_bin=synthetic_app, stream_bin=custom_stream)
        f1, enc_bank, _ = pack.build_raw_flash_partition(
            self.tmpl.flash1_root_4k, plain_bank, self.tmpl.chip_key, align_unit=0x1000, seq=0
        )
        f2, _, _ = pack.build_raw_flash_partition(
            self.tmpl.flash2_root_4k, plain_bank, self.tmpl.chip_key, align_unit=0x0100, seq=0
        )
        ufw_bytes = pack.build_ufw_container(self.tmpl, f1, f2, preserve_ancif=True)
        stats = pack.verify_ufw_container(ufw_bytes, expected_preserve_ancif=True)
        self.assertEqual(stats["bank_el"], len(plain_bank))

        sdk_p11 = pack.find_default_sdk_p11_bin()
        if sdk_p11 is not None:
            p11_blob = sdk_p11.read_bytes()
            self.assertEqual(len(p11_blob), 10244)
            plain_352 = pack.build_plain_bank(
                self.tmpl, app_bin=synthetic_app, stream_bin=custom_stream, p11_code_bin=p11_blob
            )
            f1_352, _, _ = pack.build_raw_flash_partition(
                self.tmpl.flash1_root_4k, plain_352, self.tmpl.chip_key, align_unit=0x1000, seq=0
            )
            f2_352, _, _ = pack.build_raw_flash_partition(
                self.tmpl.flash2_root_4k, plain_352, self.tmpl.chip_key, align_unit=0x0100, seq=0
            )
            ufw_352 = pack.build_ufw_container(self.tmpl, f1_352, f2_352, preserve_ancif=True)
            stats_352 = pack.verify_ufw_container(ufw_352, expected_preserve_ancif=True)
            self.assertEqual(stats_352["p11_bytes"], 10244)

        ota_bytes = pack.build_s40ota_image(
            plain_bank=plain_bank,
            enc_bank=enc_bank,
            priv_scalar=self.priv_key,
            fw_version=0x00010203,
        )
        info = pack.verify_s40ota_image(ota_bytes, self.pub_key)
        self.assertEqual(info["fw_version"], 0x00010203)
        self.assertEqual(info["image_size"], len(enc_bank))

        # Verify 1-bit tamper in ciphertext is rejected
        tampered_payload = bytearray(ota_bytes)
        tampered_payload[pack.S40OTA_HEADER_SIZE + 17] ^= 0x01
        with self.assertRaises(ValueError):
            pack.verify_s40ota_image(bytes(tampered_payload), self.pub_key)

        # Verify 1-bit tamper in ECDSA signature is rejected
        tampered_sig = bytearray(ota_bytes)
        tampered_sig[0x45] ^= 0x80
        with self.assertRaises(ValueError):
            pack.verify_s40ota_image(bytes(tampered_sig), self.pub_key)

        # Verify wrong public key is rejected
        wrong_pub = pack.p256_public_key_xy(pack.derive_dev_private_key(b"different-key"))
        with self.assertRaises(ValueError):
            pack.verify_s40ota_image(ota_bytes, wrong_pub)

    def test_04_flash_dump_2mb_merge_and_zero_pii(self) -> None:
        # Build a synthetic 2 MB hardware NOR flash dump with Bank 1 (seq=2) & Bank 2 (seq=7)
        dump = bytearray(b"\xff" * pack.S40_FLASH_SIZE)
        dump[0x0000:0x1000] = self.tmpl.flash1_root_4k

        small_bank = pack.build_plain_bank(
            self.tmpl, app_bin=b"\x00\x80\x00\x80" * 4096, stream_bin=self.tmpl.stock_stream_bin
        )
        enc_small = pack.jl_sector_crypt(small_bank, pack.S40_CHIP_KEY, base_addr=0)
        dump[pack.S40_BANK1_BASE : pack.S40_BANK1_DATA] = pack.build_h1000_encrypted(
            small_bank, enc_small, seq=2
        )
        dump[pack.S40_BANK1_DATA : pack.S40_BANK1_DATA + len(enc_small)] = enc_small

        dump[pack.S40_BANK2_BASE : pack.S40_BANK2_DATA] = pack.build_h1000_encrypted(
            small_bank, enc_small, seq=7
        )
        dump[pack.S40_BANK2_DATA : pack.S40_BANK2_DATA + len(enc_small)] = enc_small

        # Populate synthetic factory VM, BTIF, ANCIF, ANCIF1, and key_mac sectors
        vm_pattern = b"VM_TEST_DATA_" * 2520 + b"END!"
        btif_pattern = b"BTIF_CFG" * 512
        ancif_pattern = bytes(range(256))
        ancif1_pattern = (b"\xa4\x00\x11\x22" * 240) + (b"\xff" * (0xF00 - 960))
        key_mac_pattern = b"\xaa\xbb\xcc\xdd\xee\xff" + (b"\x42" * (0x1000 - 6))

        dump[pack.S40_VM_OFF : pack.S40_VM_OFF + 0x8000] = vm_pattern
        dump[pack.S40_BTIF_OFF : pack.S40_BTIF_OFF + 0x1000] = btif_pattern
        dump[pack.S40_ANCIF_OFF : pack.S40_ANCIF_OFF + 0x100] = ancif_pattern
        dump[pack.S40_ANCIF1_OFF : pack.S40_ANCIF1_OFF + 0xF00] = ancif1_pattern
        dump[pack.S40_KEY_MAC_OFF : pack.S40_KEY_MAC_OFF + 0x1000] = key_mac_pattern

        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            dump_in = tmp_dir / "s40_hw_dump_2mb.bin"
            dump_out = tmp_dir / "s40_merged_2mb.bin"
            app_in = tmp_dir / "custom_app.bin"
            dump_in.write_bytes(bytes(dump))
            app_in.write_bytes(b"\x11\x22\x33\x44" * 8192)

            proc = subprocess.run(
                [
                    sys.executable,
                    str(TOOLS_DIR / "pack_s40_fw.py"),
                    "--app-bin",
                    str(app_in),
                    "--from-flash-dump",
                    str(dump_in),
                    "--output-dir",
                    str(tmp_dir),
                    "--output-merged-dump",
                    str(dump_out),
                    "--merge-target-bank",
                    "1",
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, msg=proc.stderr + proc.stdout)
            synthetic_mac_lower = ":".join(("aa", "bb", "cc", "dd", "ee", "ff"))
            self.assertIn("XX:XX:XX:XX:XX:XX", proc.stdout)
            self.assertNotIn(synthetic_mac_lower, proc.stdout.lower())

            merged = dump_out.read_bytes()
            self.assertEqual(len(merged), pack.S40_FLASH_SIZE)
            # Factory regions [0x1F5000..0x200000) must be 100% untouched
            self.assertEqual(merged[pack.S40_VM_OFF :], bytes(dump[pack.S40_VM_OFF :]))
            # Passive Bank 2 must also be untouched when merging into Bank 1
            self.assertEqual(
                merged[pack.S40_BANK2_BASE : pack.S40_TENTATIVE_META_OFF],
                bytes(dump[pack.S40_BANK2_BASE : pack.S40_TENTATIVE_META_OFF]),
            )
            # Tentative boot sector 0x1F3000 & crash sector 0x1F4000 must be clean 0xFF
            self.assertEqual(
                merged[pack.S40_TENTATIVE_META_OFF : pack.S40_TENTATIVE_META_OFF + 0x1000],
                b"\xff" * 0x1000,
            )
            self.assertEqual(
                merged[pack.S40_CRASH_SECTOR_OFF : pack.S40_CRASH_SECTOR_OFF + 0x1000],
                b"\xff" * 0x1000,
            )
            # New Bank 1 must now be active with seq == 8 (7 + 1)
            minfo = pack.inspect_flash_dump_2mb(merged)
            self.assertEqual(minfo.active_bank, 1)
            self.assertEqual(minfo.bank1_seq, 8)
            self.assertEqual(minfo.bank2_seq, 7)

    def test_05_usb_rescue_crash_decoder_and_hid_escape(self) -> None:
        rec = bytearray(128)
        regs = tuple(0x1000 + i for i in range(16))
        struct.pack_into("<II", rec, 0x08, 0x000FB000, 14850)
        struct.pack_into("<16I", rec, 0x10, *regs)
        struct.pack_into("<III", rec, 0x50, 0x04002348, 0x04002100, 0x00000071)
        synthetic_mac_upper = ":".join(("AA", "BB", "CC", "DD", "EE", "FF"))
        log_msg = f"bt init fault at {synthetic_mac_upper}".encode("ascii") + b"\x00"
        rec[0x5C : 0x5C + len(log_msg)] = log_msg
        crc = pack.crc16_xmodem(bytes(rec[0x08:0x80]))
        struct.pack_into("<IHH", rec, 0x00, rescue.S40_CRASH_MAGIC, 1, crc)

        sector = bytearray(b"\xff" * 4096)
        sector[0:128] = rec

        with tempfile.TemporaryDirectory() as tmp:
            # 1. GNU objdump (`040020f0 <symbol>:`) format
            gnu_lst = Path(tmp) / "gnu_sdk.lst"
            gnu_lst.write_text(
                "040020f0 <s40_bt_gatt_init>:\n"
                " 4002100:\tcall4 0x4002340\n"
                "04002340 <s40_faulty_helper>:\n"
                " 4002348:\tlw r0, [r1+0]\n"
            )
            parsed = rescue.parse_crash_sector_or_dump(bytes(sector))
            self.assertEqual(len(parsed), 1)
            self.assertTrue(parsed[0].crc_valid)
            rendered_gnu = rescue.format_crash_record(parsed[0], lst_path=gnu_lst)
            self.assertIn("s40_faulty_helper+0x8", rendered_gnu)
            self.assertIn("s40_bt_gatt_init+0x10", rendered_gnu)
            self.assertIn("XX:XX:XX:XX:XX:XX", rendered_gnu)
            self.assertNotIn(synthetic_mac_upper, rendered_gnu)

            # 2. JieLi LLVM pi32v2 objdump (`symbol:\n 40020f0: ...`) format (`s40_sdk.lst`)
            jieli_lst = Path(tmp) / "s40_sdk.lst"
            jieli_lst.write_text(
                "Disassembly of section .text:\n\n"
                "s40_bt_gatt_init:\n"
                " 40020f0:    76 04             \t[--sp] = {rets, r6-r4}\n"
                " 4002100:    80 ff 40 02 00 00 \tcall 0x240 <s40_faulty_helper : 4002340 >\n\n"
                "s40_faulty_helper:\n"
                " 4002340:    00 60             \tr0 = [r0+0x0]\n"
                " 4002348:    10 60             \tr0 = [r1+0x0]\n"
            )
            rendered_jieli = rescue.format_crash_record(parsed[0], lst_path=jieli_lst)
            self.assertIn("s40_faulty_helper+0x8", rendered_jieli)
            self.assertIn("s40_bt_gatt_init+0x10", rendered_jieli)
            self.assertIn("XX:XX:XX:XX:XX:XX", rendered_jieli)
            self.assertNotIn(synthetic_mac_upper, rendered_jieli)

        hid_pkt = rescue.build_hid_dfu_escape_report()
        self.assertEqual(len(hid_pkt), 64)
        self.assertEqual(hid_pkt[:4], bytes([0x53, 0x34, 0x30, 0xDF]))

    def test_07_usb_rescue_led_probe_and_tone_subcommands(self) -> None:
        self.assertEqual(rescue.build_led_probe_cdc_command(None), "led_probe")
        self.assertEqual(rescue.build_led_probe_cdc_command("PC02"), "led_probe 34")
        self.assertEqual(rescue.build_led_probe_cdc_command("34"), "led_probe 34")
        # Forbidden pins (PC07=39 RF bond, PC03=35 hold, PC01=33 IMU, PB01=17 ADKEY, PA05=5 mic)
        for forbidden in ("PC07", "39", "PC03", "35", "PC01", "33", "PB01", "17", "5"):
            with self.assertRaises(ValueError):
                rescue.build_led_probe_cdc_command(forbidden)

        self.assertEqual(rescue.resolve_tone_cdc_command("1"), "tone 1")
        self.assertEqual(rescue.resolve_tone_cdc_command("power_on"), "tone 1")
        self.assertEqual(rescue.resolve_tone_cdc_command("S40_CUE_MODE_LDAC"), "tone 10")
        self.assertEqual(rescue.resolve_tone_cdc_command("16"), "tone 16")
        self.assertEqual(rescue.resolve_tone_cdc_command("all"), "tone all")
        for bad_cue in ("0", "17", "nonexistent"):
            with self.assertRaises(ValueError):
                rescue.resolve_tone_cdc_command(bad_cue)

        self.assertEqual(rescue.main(["led-probe", "--dry-run"]), 0)
        self.assertEqual(rescue.main(["led-probe", "PC02", "--dry-run"]), 0)
        self.assertEqual(rescue.main(["led-probe", "--list"]), 0)
        self.assertEqual(rescue.main(["tone", "anc_on", "--dry-run"]), 0)
        self.assertEqual(rescue.main(["tone", "all", "--dry-run"]), 0)
        self.assertEqual(rescue.main(["tone", "--list"]), 0)

    def test_06_compile_stream_bin_verify_if_present(self) -> None:
        compiler = TOOLS_DIR / "compile_stream_bin.py"
        if compiler.is_file():
            proc = subprocess.run(
                [sys.executable, str(compiler), "--verify"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, msg=proc.stderr + proc.stdout)


if __name__ == "__main__":
    unittest.main()

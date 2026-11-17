# Haylou S40 (`JL7083F6` / `br50`) Clean-Slate Open Firmware

Clean-slate, zero-RCSP, deblobbed C11 firmware, cross-compilation build system, native Python image packager, and USB-C anti-brick developer suite for the **Haylou S40** over-ear wireless ANC headphones (**JieLi `JL7083F6`** / `JL708N` family, silicon codename **`br50`**, dual-core 32-bit `q32DSP` `pi32v2` `r3` + IEEE-754 FPU + `P11` `q32s` coprocessor, `384 KB` internal SRAM, `2 MB` Dual-IO SPI NOR Flash).

For companion client integration (`huylo::core` C++20/C99 SDK and Android, iOS, and Desktop apps), see **[`docs/INDEX.md`](docs/INDEX.md)**.

---

## 1. Architectural Highlights & Deblobbing Summary

| Subsystem | Stock `v1.0.3.0` Limitation / Closed Blob | Clean-Slate `s40-firmware` Replacement |
|---|---|---|
| **Control Protocol & BT** | Closed `rcsp_stack.a` + Classic `SPP` (`_DAT_00441550+0x1b` lockup) + broken `FD3D` EQ persistence | **Zero `rcsp_stack.a`, Zero `SPP`** (`TCFG_BT_SUPPORT_SPP=0`); clean binary **BLE GATT v1** (`MTU 517`, `DLE 251 B`, `LE 2M PHY`, `CTKD`), runtime-switchable **96 kHz 24-bit LDAC**, **LE Audio (`2-CIS`)**, and **Auracast (`2-BIS` + `BASS 0x184F`)** (`src/bt_and_gatt/`) |
| **Hardware PEQ & Audio** | Closed `lib_eq_design_coeff.a`, Spatial/Game bloat, 16-bit `WDRC[12]` (`0xDEFE`) truncating 24-bit LDAC | **Zero `lib_eq_design_coeff.a`, Zero `SpatialAudio.a`**; direct **64-section/ch IEEE-754 float `JL_EQ`** (`0x00FE0C00` factored SOS, `20` Tier-1 + `108` Tier-2 DMA spill slots, Stage-1 S40 acoustic driver correction + Stage-2 64-band L/R PEQ) + 32-bit `LIMITER` (`0x4E5B`) restoring **24-bit (`Q23`) LDAC** (`src/audio_and_eq/`, `tools/compile_stream_bin.py`) |
| **Hybrid ANC** | Risk of overwriting per-unit `ANCIF` calibration or colliding on `VM ID 8` | Verbatim factory Hybrid ANC (`JL_ANC` `0x00F10500`) reusing `ANCIF` (`0x1FE000`) & `ANCIF1` (`0x1FE100`) with `ANC_DUT_MIC_CMP_GAIN_ENABLE=0` (`VM ID 8` guard) |
| **6-Axis IMU & Smart Sleep** | Closed `SomatosensoryControl.a` (`>45 KB` SRAM) + unused IMU during idle | **Zero `SomatosensoryControl.a`**; clean C11 `ICM-42607-P` (`0x60`/`0x67`) driver on `PB03`/`PB02` (`PC01` VDD), `<2 ms` non-destructive `INT1`/`INT2` GPIO auto-probe, 3D **Nod / Shake / Shell Double-Tap** DSP, and **P11 (`q32s`) `P11_NVRAM` `2 Hz` WOM Deep Sleep** (`~16–22 uA`) (`src/p11_and_imu/`) |
| **Dual-Bank OTA & Rescue** | Closed `update.a` (XIP 4 KB sector-erase hazard), slow 225s RCSP OTA, zero USB DFU recovery | **Zero `update.a`**; clean C11 **Dual-Bank NOR OTA** (`+32` offset, `CRC16-XMODEM` + `SHA-256` + `ECDSA P-256` TOCTOU readback, `0x1F5000` tentative boot guard, XIP-safe `0x00*32 -> eh=0xDFFF` rollback), `[ANC]+VBUS` pre-OS MaskROM USB DFU, non-maskable `P11_WDT` reset, `0x1F4000` crash persistence, and background **USB-C CDC + Custom HID** (`src/boot_and_bsp/`) |

---

## 2. Repository Layout

```text
s40-firmware/
├── CMakeLists.txt              # Dual-mode build: Mode A (Host ASan/UBSan) & Mode B (br50/pi32v2)
├── Makefile                    # Convenience targets: make test, make stream, make toolchain, make fw
├── assets/
│   └── stream.bin              # Deterministically compiled 24-bit zero-Spatial jlstream graph
├── cmake/
│   ├── pi32v2-toolchain.cmake  # CMake cross-toolchain for JieLi pi32v2 (r3 + +fprev1)
│   ├── s40_full_integration_test.c
│   └── br50_shim/              # Clean out-of-tree SDK config headers & link glue
├── docs/
│   └── INDEX.md                # Host SDK (huylo::core) & Android/iOS/Desktop integration guides
├── include/s40/                # Public C11 headers across all 4 firmware subsystems
├── ld/
│   ├── s40_sdk_ld.c            # Out-of-tree JL7083F6 (br50) 383 KB SRAM / 2 MB XIP linker template
│   └── s40_used_list.c         # Pruned LTO symbol roots
├── src/
│   ├── boot_and_bsp/           # app_main.c, s40_bsp.c, s40_usb_console.c, s40_dualbank_ota.c
│   ├── bt_and_gatt/            # s40_bt_manager.c, s40_gatt_server.c, s40_le_audio_auracast.c, s40_battery.c
│   ├── audio_and_eq/           # s40_hw_eq_direct.c, s40_audio_pipeline.c, s40_anc_controller.c
│   └── p11_and_imu/            # s40_icm42607p.c, s40_head_gestures.c, s40_smart_sleep.c, p11_wom_overlay.c
├── tests/                      # Host C11 ASan/UBSan unit suites + Python packer/stream verification
└── tools/
    ├── compile_stream_bin.py   # Zero-GUI plaintext TLV stream.bin compiler & verifier
    ├── pack_s40_fw.py          # Native Python JLUFW v4 + signed .s40ota packer & 2 MB dump merger
    ├── setup_toolchain.sh      # Bootstraps pi32v2 v2.5.3 toolchain & linux/amd64 container
    └── usb_rescue_cli.py       # Live USB-C CDC console, 0x1F4000 crash symbolicator & HID DFU CLI
```

---

## 3. Quick Start: Host Verification & Cross-Compilation

### Mode A — Native Host Verification (`< 1s`, macOS & Linux)

Compiles all 15 firmware `.c` modules across all 4 subsystems with `-DS40_HOST_TEST=1 -fsanitize=address,undefined -Wall -Wextra -Werror` and runs all 7 C + Python test suites:

```bash
make test
# Equivalent to:
# cmake -S . -B build-host -GNinja && cmake --build build-host && ctest --test-dir build-host --output-on-failure
```

### Mode B — Target `JL7083F6` (`br50` / `pi32v2` r3 + `+fprev1` LTO) Build

Preprocesses `ld/s40_sdk_ld.c` into `build-br50/` (mounting the external `JL708N` SDK strictly read-only `:ro`), links against the pruned `.a` set, extracts `app.bin`, and packs both **`build-br50/s40_custom.ufw`** and **`build-br50/s40_custom.s40ota`**:

```bash
./tools/setup_toolchain.sh
make fw
```

---

## 4. Firmware Packaging & 2 MB Hardware NOR Flash Dump Merging

`tools/pack_s40_fw.py` runs natively in Python 3 on macOS and Linux with zero proprietary post-build binaries:

```bash
# Pack custom app.bin + assets/stream.bin into s40_custom.ufw (ANCIF preserved) & signed s40_custom.s40ota:
python3 tools/pack_s40_fw.py --app-bin build-br50/app.bin --output-dir build-br50

# Merge custom firmware into a 2 MB hardware SPI NOR flash dump while preserving
# factory VM (0x1F5000), BTIF (0x1FD000), ANCIF/ANCIF1 (0x1FE000), and key_mac (0x1FF000):
python3 tools/pack_s40_fw.py \
    --app-bin build-br50/app.bin \
    --from-flash-dump path/to/s40_dump_2mb.bin \
    --output-merged-dump build-br50/s40_merged_2mb.bin \
    --merge-target-bank 1
```

---

## 5. Developer USB-C Console, Crash Decoding & Anti-Brick Escape Hatches

1. **Live Background USB-C CDC Console**:
   ```bash
   python3 tools/usb_rescue_cli.py console
   python3 tools/usb_rescue_cli.py console --send status
   ```
2. **Decode & Symbolicate `0x1F4000` Crash Records**:
   ```bash
   python3 tools/usb_rescue_cli.py crash path/to/s40_dump_2mb.bin --lst build-br50/s40_sdk.lst
   ```
3. **Three Independent Anti-Brick Escape Hatches**:
   - **Software CLI (`Custom Vendor HID 0x53 0x34 0x30 0xDF`)**: `python3 tools/usb_rescue_cli.py dfu`
   - **Pre-OS Hardware Chord A (`< 10 ms`)**: Hold **`[ANC]`** while plugging in USB-C -> enters MaskROM USB ISP DFU (`0x000FFF78`).
   - **Pre-OS Hardware Chord B (`< 10 ms`)**: Hold **`[ANC] + [Vol-]`** at boot -> XIP-safe `0x00 * 32` `h1000` invalidation (`eh = 0xDFFF != 0xAC87`) rolling back to the opposite bank.

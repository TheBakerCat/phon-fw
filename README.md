# Phon S40 (`JL7083F6` / `br50` & `JL701N` / `br28`) Firmware

Clean-slate, zero-RCSP, deblobbed **7-layer modular C11 firmware**, dual-mode cross-compilation build system, native Python image packager, 16-event zero-DC polyphonic audio cue synthesizer, and USB-C anti-brick developer suite for the **Phon S40** over-ear wireless ANC headphones (**JieLi `JL7083F6`** / `JL708N` family, silicon codename **`br50`**, dual-core 32-bit `q32DSP` `pi32v2` `r3` + IEEE-754 FPU + `P11` `q32s` coprocessor, `384 KB` internal SRAM, `2 MB` Dual-IO SPI NOR Flash) with portable board/HAL support for `JL701N` (`br28`).

- **Wire Protocol (`phon-proto`)**: **[`deps/phon-proto/include/phon/proto/`](deps/phon-proto/include/phon/proto/protocol.h)**
- **7-Layer Architecture & Hardware Bring-Up**: **[`docs/FIRMWARE_ARCHITECTURE.md`](docs/FIRMWARE_ARCHITECTURE.md)**
- **Host SDK (`phon::core`) & Companion App Integration**: **[`docs/INDEX.md`](docs/INDEX.md)**
- **License**: **BSD-3-Clause** ([`LICENSE`](LICENSE))

---

## 1. Architectural Highlights & Deblobbing Summary

| Subsystem | Stock `v1.0.3.0` Limitation / Closed Blob | Phon Firmware Modular Replacement |
|---|---|---|
| **Architecture & HAL** | Monolithic SDK tree with platform `#ifdef` tangles | **7-layer acyclic C11 packages** (`platform/{hal,br50,br28,sim}` → `bsp` → `drivers` → `dsp` → `services` → `proto` → `app`) with **zero silicon/SDK `#ifdef`s** outside `platform/` |
| **Control Protocol & BT** | Closed `rcsp_stack.a` + Classic `SPP` lockups + broken `FD3D` EQ persistence | **Zero `rcsp_stack.a`, Zero `SPP`**; clean binary **BLE GATT v1** (`MTU 517`, `DLE 251 B`, `LE 2M PHY`, `CTKD`, [`phon/proto/gatt_wire.h`](deps/phon-proto/include/phon/proto/gatt_wire.h), `"PH"` v1 framing, UUID `50484F4E-5334-3000-0001..0004-000000000000`), runtime-switchable **96 kHz 24-bit LDAC**, **LE Audio (`2-CIS`)**, and **Auracast (`2-BIS` + `BASS 0x184F`)** |
| **Hardware PEQ, DAC & Cues** | Closed `lib_eq_design_coeff.a`, Spatial bloat, 16-bit `WDRC[12]` truncating 24-bit LDAC | **Zero `lib_eq_design_coeff.a`, Zero `SpatialAudio.a`**; capless **Differential `JL_AUDDAC` (`DAC_MODE_DIFF=1`)**, direct **64-section/ch float `JL_EQ`** (`0x00FE0C00`), 32-bit `LIMITER` (`Q23`), PEQ Studio + psychoacoustics + 48 kHz convolver, and **16 zero-DC polyphonic audio cues** (`dsp/src/cue_synth.c`, GATT `0x42`/`0x43`) |
| **Hybrid ANC & Smart ANC v2** | Risk of overwriting per-unit `ANCIF` calibration or colliding on `VM ID 8` | Verbatim factory Hybrid ANC (`JL_ANC`) reusing `ANCIF` (`0x1FE000`) & `ANCIF1` (`0x1FE100`) with `ANC_DUT_MIC_CMP_GAIN_ENABLE=0`, plus adaptive Smart ANC v2, fit calibration, and anti-shock DRC |
| **6-Axis IMU & Smart Sleep** | Closed `SomatosensoryControl.a` (`>45 KB` SRAM) + unused IMU during idle | **Zero `SomatosensoryControl.a`**; clean C11 `ICM-42607-P` (`0x60`/`0x67`) driver (`drivers/`), `<2 ms` non-destructive `INT1`/`INT2` GPIO auto-probe, 3D **Nod / Shake / Shell Double-Tap** DSP, and **P11 (`q32s`) `2 Hz` WOM Deep Sleep** (`~16–22 uA`) |
| **Dual-Bank OTA & Rescue** | Closed `update.a` (XIP 4 KB sector-erase hazard), slow 225s RCSP OTA, zero USB DFU recovery | **Zero `update.a`**; Dual-Bank NOR OTA (`CRC16-XMODEM` + `SHA-256` + `ECDSA P-256` TOCTOU readback, `0x1F3000` `"PHTB"` tentative guard, `0x1F4000` `"PHON"` crash store, `0x1F5000..0x1FCFFF` `VM` protected, XIP-safe `0x00*32 -> eh=0xDFFF` rollback), `[ANC]+VBUS` MaskROM DFU, real `br50` **USB-C SIE `CDC + Custom HID + UAC`**, and safe `2.4 mA` `led_probe` |

---

## 2. 7-Layer Modular Repository Layout

```text
phon-fw/
├── CMakeLists.txt              # Layer-ordered orchestrator (Host CTest, br50, br28)
├── Makefile                    # Convenience targets: make test, make stream, make fw, make fw-br28
├── Dockerfile                  # Multi-stage host ASan/UBSan build & verification image
├── assets/
│   └── stream.bin              # Deterministically compiled 24-bit zero-Spatial jlstream graph
├── boards/
│   └── phon_s40/               # Phon S40 pinout, PB01 ADKEY table, LiPo curve, electrical limits
├── cmake/
│   ├── pi32v2-toolchain.cmake  # CMake cross-toolchain for JieLi pi32v2 (r3 + +fprev1)
│   ├── br50_firmware.cmake     # JL7083F6 (br50) LTO link, .ufw & .phonota packaging
│   ├── br28_firmware.cmake     # JL701N (br28) skeleton cross-compilation & link
│   └── s40_package.cmake       # Shared -Wall -Wextra -Werror & ASan/UBSan package helpers
├── deps/
│   └── phon-proto/             # Shared C11/C++20 wire protocol submodule
├── platform/                   # Layer 0: HAL, common_util, and silicon/sim backends
│   ├── hal/                    # s40_hal: pure C11 vendor-neutral headers (s40/hal/*.h)
│   ├── common_util/            # Clean-room crypto, KV store, ringbuf, printf, ICSD/r0b compat
│   ├── sim/                    # s40_platform_sim: deterministic host simulator (2 MB NOR, IMU, DAC, USB, BT)
│   ├── br50/                   # s40_platform_br50: JL7083F6 silicon drivers, P11 q32s WOM, linker & LTO
│   └── br28/                   # s40_platform_br28: JL701N skeleton backend
├── bsp/                        # Layer 1 (s40_bsp): board pins, ADKEY ladder, 2.4 mA safe led_probe
├── drivers/                    # Layer 2 (s40_drivers): ICM-42607-P FIFO, MREG1 WOM & INT1 auto-probe
├── dsp/                        # Layer 3 (s40_dsp): PEQ Studio, convolver, psychoacoustics, LC3/LDAC, Smart ANC
├── services/                   # Layer 4 (s40_services): OTA, tentative boot, crash, battery, ANC, BT, sleep, CDC
├── proto/                      # Layer 5 (s40_proto): "PH" v1 CRC16 codec & GATT opcode dispatcher
├── app/                        # Layer 6 (s40_app): Pre-OS s40_early_boot(), s40_app_init(), s40_app_tick()
├── docs/                       # Architecture, GATT v1, Audio, BT, IMU, and OTA specifications
├── tests/                      # Mode A C11 ASan/UBSan unit/integration suites + Python packer/fuzz suites
└── tools/
    ├── compile_stream_bin.py   # Zero-GUI plaintext TLV stream.bin compiler & verifier
    ├── pack_phon_fw.py         # Native Python JLUFW v4 + signed .phonota packer & 2 MB dump merger
    ├── verify_phon_ufw.py      # Offline UFW & .phonota structural + ECDSA P-256 verifier
    ├── setup_toolchain.sh      # Bootstraps pi32v2 toolchain & linux/amd64 container
    └── usb_rescue_cli.py       # Live USB-C CDC console, led-probe, tone audition, crash decoder & HID DFU
```

---

## 3. Quick Start: Host Verification & Cross-Compilation

### Mode A — Native Host Verification (macOS & Linux)

Compiles all firmware packages with `-fsanitize=address,undefined -Wall -Wextra -Werror` and runs all 29 C11 unit/integration + Python test suites:

```bash
make test
```

### Mode B — Target `JL7083F6` (`br50` / `pi32v2` r3 + `+fprev1` LTO) Build

Compiles `platform/br50/` + Layers 1–6 against the read-only `JL708N` SDK (`JIELI_BR50_SDK_DIR`), links `phon-fw-jl708n.elf`, extracts `app.bin`, packs **`build-br50/phon_s40.ufw`** and **`build-br50/phon_s40.phonota`**, and verifies them with `tools/verify_phon_ufw.py`:

```bash
./tools/setup_toolchain.sh
make fw
```

Optional environment overrides (all cleanly decoupled from local paths):
- `PHON_TOOLCHAIN_DIR` — path to `pi32v2` toolchain (default: `/opt/jieli/pi32v2`, then local cache)
- `JIELI_BR50_SDK_DIR` / `JIELI_BR28_SDK_DIR` — read-only JieLi SDK roots
- `PHON_BASE_UFW` — base `.ufw` container template for `pack_phon_fw.py`
- `PHON_OTA_KEY_FILE` — 32-byte raw P-256 signing scalar (if unset, an ephemeral dev key is generated in the build directory)

### Mode C — Target `JL701N` (`br28`) Skeleton Build

```bash
make fw-br28
```

---

## 4. Firmware Packaging & Verification

```bash
# Pack custom app.bin + assets/stream.bin into phon_s40.ufw (ANCIF preserved) & signed phon_s40.phonota:
python3 tools/pack_phon_fw.py --app-bin build-br50/app.bin --output-dir build-br50

# Verify UFW & .phonota integrity + P-256 signature:
python3 tools/verify_phon_ufw.py build-br50/phon_s40.ufw
```

---

## 5. Developer USB-C Console, Safe LED Probe, Cue Audition & Anti-Brick Escapes

1. **Live Background USB-C CDC Console**:
   ```bash
   python3 tools/usb_rescue_cli.py console
   python3 tools/usb_rescue_cli.py console --send status
   ```
2. **Safe `2.4 mA` Interactive LED GPIO Discovery & 16-Cue Audition**:
   ```bash
   python3 tools/usb_rescue_cli.py led-probe --interactive
   python3 tools/usb_rescue_cli.py tone --list
   python3 tools/usb_rescue_cli.py tone all
   ```
3. **Decode & Symbolicate `0x1F4000` Crash Records**:
   ```bash
   python3 tools/usb_rescue_cli.py crash-decode path/to/s40_dump_2mb.bin --lst build-br50/phon-fw-jl708n.lst
   ```
4. **Three Independent Anti-Brick Escape Hatches**:
   - **Software CLI (`Custom Vendor HID 0x53 0x34 0x30 0xDF`)**: `python3 tools/usb_rescue_cli.py dfu`
   - **Pre-OS Hardware Chord A (`< 10 ms`)**: Hold **`[ANC]`** while plugging in USB-C -> enters MaskROM USB ISP DFU (`0x000FFF78`).
   - **Pre-OS Hardware Chord B (`< 10 ms`)**: Hold **`[ANC] + [Vol-]`** at boot -> XIP-safe `0x00 * 32` `h1000` invalidation (`eh = 0xDFFF != 0xAC87`) rolling back to the opposite bank.

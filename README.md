# Haylou S40 (`JL7083F6` / `br50`) Clean-Slate Open Firmware

Clean-slate, zero-RCSP, deblobbed **7-layer modular C11 firmware**, dual-mode cross-compilation build system, native Python image packager, 16-event zero-DC polyphonic audio cue synthesizer, and USB-C anti-brick developer suite for the **Haylou S40** over-ear wireless ANC headphones (**JieLi `JL7083F6`** / `JL708N` family, silicon codename **`br50`**, dual-core 32-bit `q32DSP` `pi32v2` `r3` + IEEE-754 FPU + `P11` `q32s` coprocessor, `384 KB` internal SRAM, `2 MB` Dual-IO SPI NOR Flash).

- **7-Layer Architecture & Hardware Bring-Up**: **[`docs/FIRMWARE_ARCHITECTURE.md`](docs/FIRMWARE_ARCHITECTURE.md)**
- **Host SDK (`huylo::core`) & Companion App Integration**: **[`docs/INDEX.md`](docs/INDEX.md)**

---

## 1. Architectural Highlights & Deblobbing Summary

| Subsystem | Stock `v1.0.3.0` Limitation / Closed Blob | Clean-Slate `s40-firmware` v2 Modular Replacement |
|---|---|---|
| **Architecture & HAL** | Monolithic SDK tree with platform `#ifdef` tangles | **7-layer acyclic C11 packages** (`platform/{hal,br50,sim}` → `bsp` → `drivers` → `dsp` → `services` → `proto` → `app`) with **zero `CONFIG_CPU_BR50` / `S40_HOST_TEST` `#ifdef`s** outside `platform/` |
| **Control Protocol & BT** | Closed `rcsp_stack.a` + Classic `SPP` (`_DAT_00441550+0x1b` lockup) + broken `FD3D` EQ persistence | **Zero `rcsp_stack.a`, Zero `SPP`**; clean binary **BLE GATT v1** (`MTU 517`, `DLE 251 B`, `LE 2M PHY`, `CTKD`, [`s40/proto/gatt_wire.h`](proto/include/s40/proto/gatt_wire.h)), runtime-switchable **96 kHz 24-bit LDAC**, **LE Audio (`2-CIS`)**, and **Auracast (`2-BIS` + `BASS 0x184F`)** |
| **Hardware PEQ, DAC & Cues** | Closed `lib_eq_design_coeff.a`, Spatial bloat, 16-bit `WDRC[12]` truncating 24-bit LDAC | **Zero `lib_eq_design_coeff.a`, Zero `SpatialAudio.a`**; capless **Differential `JL_AUDDAC` (`DAC_MODE_DIFF=1`)**, direct **64-section/ch float `JL_EQ`** (`0x00FE0C00`), 32-bit `LIMITER` (`Q23`), and **16 zero-DC polyphonic audio cues** (`dsp/src/cue_synth.c`, GATT `0x42`/`0x43`) |
| **Hybrid ANC** | Risk of overwriting per-unit `ANCIF` calibration or colliding on `VM ID 8` | Verbatim factory Hybrid ANC (`JL_ANC` `0x00F10500`) reusing `ANCIF` (`0x1FE000`) & `ANCIF1` (`0x1FE100`) with `ANC_DUT_MIC_CMP_GAIN_ENABLE=0` (`VM ID 8` guard) (`services/src/anc_mgr.c`) |
| **6-Axis IMU & Smart Sleep** | Closed `SomatosensoryControl.a` (`>45 KB` SRAM) + unused IMU during idle | **Zero `SomatosensoryControl.a`**; clean C11 `ICM-42607-P` (`0x60`/`0x67`) driver (`drivers/`), `<2 ms` non-destructive `INT1`/`INT2` GPIO auto-probe, 3D **Nod / Shake / Shell Double-Tap** DSP, and **P11 (`q32s`) `2 Hz` WOM Deep Sleep** (`~16–22 uA`) |
| **Dual-Bank OTA & Rescue** | Closed `update.a` (XIP 4 KB sector-erase hazard), slow 225s RCSP OTA, zero USB DFU recovery | **Zero `update.a`**; Dual-Bank NOR OTA (`CRC16-XMODEM` + `SHA-256` + `ECDSA P-256` TOCTOU readback, `0x1F3000` tentative guard, `0x1F4000` crash store, `0x1F5000..0x1FCFFF` `VM` protected, XIP-safe `0x00*32 -> eh=0xDFFF` rollback), `[ANC]+VBUS` MaskROM DFU, real `br50` **USB-C SIE `CDC + Custom HID`**, and safe `2.4 mA` `led_probe` |

---

## 2. 7-Layer Modular Repository Layout

```text
s40-firmware/
├── CMakeLists.txt              # Crisp layer-ordered orchestrator (Mode A Host & Mode B br50)
├── Makefile                    # Convenience targets: make test, make stream, make toolchain, make fw
├── assets/
│   └── stream.bin              # Deterministically compiled 24-bit zero-Spatial jlstream graph
├── cmake/
│   ├── pi32v2-toolchain.cmake  # CMake cross-toolchain for JieLi pi32v2 (r3 + +fprev1)
│   └── s40_package.cmake       # Shared -Wall -Wextra -Werror & ASan/UBSan package helpers
├── platform/                   # Layer 0: Hardware Abstraction Layer & Interchangeable Backends
│   ├── hal/                    # s40_hal: 9 pure C11 vendor-neutral headers (s40/hal/*.h)
│   ├── sim/                    # s40_platform_sim: Deterministic host simulator (2 MB NOR, IMU, DAC, USB, BT)
│   └── br50/                   # s40_platform_br50: Real JL7083F6 silicon drivers, P11 q32s WOM, linker & LTO
├── bsp/                        # Layer 1 (s40_bsp): S40 board pins, ADKEY ladder, 2.4 mA safe led_probe
├── drivers/                    # Layer 2 (s40_drivers): ICM-42607-P FIFO, MREG1 WOM & INT1 auto-probe
├── dsp/                        # Layer 3 (s40_dsp): RBJ->JL_EQ SOS, 64-band PEQ, 16-event cue_synth, 3D gestures
├── services/                   # Layer 4 (s40_services): OTA, tentative boot, crash, 1% bat, ANC, audio, BT, sleep, CDC
├── proto/                      # Layer 5 (s40_proto): s40/proto/gatt_wire.h + "S4" v1 CRC16 codec & dispatcher
├── app/                        # Layer 6 (s40_app): Pre-OS s40_early_boot(), s40_app_init(), s40_app_tick()
├── docs/                       # FIRMWARE_ARCHITECTURE.md + Host SDK & Companion App integration guides
├── tests/                      # Mode A C11 ASan/UBSan unit/integration suites + Python packer/CLI suite
└── tools/
    ├── compile_stream_bin.py   # Zero-GUI plaintext TLV stream.bin compiler & verifier
    ├── pack_s40_fw.py          # Native Python JLUFW v4 + signed .s40ota packer & 2 MB dump merger
    ├── setup_toolchain.sh      # Bootstraps pi32v2 v2.5.3 toolchain & linux/amd64 container
    └── usb_rescue_cli.py       # Live USB-C CDC console, led-probe, tone audition, crash decoder & HID DFU
```

---

## 3. Quick Start: Host Verification & Cross-Compilation

### Mode A — Native Host Verification (`< 1s`, macOS & Linux)

Compiles all 7 firmware packages (`s40_hal` + `s40_platform_sim` + `s40_bsp` + `s40_drivers` + `s40_dsp` + `s40_services` + `s40_proto` + `s40_app`) with `-fsanitize=address,undefined -Wall -Wextra -Werror` and runs all C11 unit/integration + Python test suites:

```bash
make test
# Equivalent to:
# cmake -S . -B build-host -GNinja && cmake --build build-host && ctest --test-dir build-host --output-on-failure
```

### Mode B — Target `JL7083F6` (`br50` / `pi32v2` r3 + `+fprev1` LTO) Build

Compiles `platform/br50/` + Layers 1–6 against the read-only `JL708N` SDK, preprocesses `s40_sdk_ld.c` into `build-br50/`, links `s40_sdk.elf`, extracts `app.bin`, and packs both **`build-br50/s40_custom.ufw`** and **`build-br50/s40_custom.s40ota`**:

```bash
./tools/setup_toolchain.sh
make fw
```

The default image includes compact codec, PEQ, DAC and SRAM diagnostics. Use
`make fw AUDIO_TRACE=ON` for the triggered graph trace, PCM balance, IRQ
profiling and timing histograms. Both modes write to `build-br50` and include
the PEQ worker and its quiet hardware selftest. Run `make fw` again to restore
the ordinary build after collecting traces.

Development builds link a generated copy of the JieLi LDAC object with its 600-second demo timer disabled. Remove this build step once the independent decoder replaces the SDK module. Use `make fw LDAC_BENCH=OFF` to reproduce the original timer.

For a signed BLE OTA test, place a local raw 32-byte P-256 signing scalar in `.agent-tmp/ota-test.key` with mode `0600`. The standard build embeds its public key and signs the matching `.s40ota`. Reuse the same local file for updates to the provisioned headset. Repacking a provisioned `app.bin` directly requires the matching `--signing-key-file`.

---

## 4. Firmware Packaging & 2 MB Hardware NOR Flash Dump Merging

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
   python3 tools/usb_rescue_cli.py crash-decode path/to/s40_dump_2mb.bin --lst build-br50/s40_sdk.lst
   ```
4. **Three Independent Anti-Brick Escape Hatches**:
   - **Software CLI (`Custom Vendor HID 0x53 0x34 0x30 0xDF`)**: `python3 tools/usb_rescue_cli.py dfu`
   - **Pre-OS Hardware Chord A (`< 10 ms`)**: Hold **`[ANC]`** while plugging in USB-C -> enters MaskROM USB ISP DFU (`0x000FFF78`).
   - **Pre-OS Hardware Chord B (`< 10 ms`)**: Hold **`[ANC] + [Vol-]`** at boot -> XIP-safe `0x00 * 32` `h1000` invalidation (`eh = 0xDFFF != 0xAC87`) rolling back to the opposite bank.

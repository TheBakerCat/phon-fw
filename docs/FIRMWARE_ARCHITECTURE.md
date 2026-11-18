# S40 Clean-Slate Firmware v2 — 7-Layer Modular Architecture & Hardware Bring-Up Guide

**Target Silicon**: JieLi **`JL7083F6`** (`JL708N` family, silicon codename **`br50`**, dual-core 32-bit `q32DSP` `pi32v2` `r3` + IEEE-754 `+fprev1` FPU + `P11` `q32s` sensor/PMU coprocessor, `384 KB` SRAM, `2 MB` Dual-IO SPI NOR Flash).

This document defines the **7-layer strictly acyclic package architecture** of `s40-firmware`, the zero-`#ifdef` Hardware Abstraction Layer (`s40_hal`) boundary, how to progressively replace remaining silicon static archives inside `platform/br50/` without touching any upper package, and the step-by-step physical bring-up procedure on Haylou S40 hardware (`S40_A`).

---

## 1. 7-Layer Acyclic Package Architecture

Every line of application, protocol, service, DSP, driver, and board logic in `s40-firmware` compiles **identically** on both native macOS/Linux (`clang`/`gcc` `-fsanitize=address,undefined -Wall -Wextra -Werror`) and `JL7083F6` silicon (`pi32v2` `r3` + `+fprev1` LTO) with **zero `#ifdef CONFIG_CPU_BR50` and zero `#ifdef S40_HOST_TEST` directives** outside `platform/`.

```mermaid
flowchart TB
    subgraph L6["Layer 6 — Application Orchestrator (app/)"]
        APP["s40_app\nheadset_app.c | main.c"]
    end

    subgraph L5["Layer 5 — Wire Protocol & Codec (proto/)"]
        PROTO["s40_proto\ngatt_wire.h | gatt_codec.c | gatt_dispatcher.c"]
    end

    subgraph L4["Layer 4 — Stateful Domain Services (services/)"]
        SVC["s40_services\nota_dualbank | ota_crypto | tentative_boot | crash_store\nbattery | anc_mgr | audio_router | bt_audio_mgr | smart_sleep | usb_console"]
    end

    subgraph L123["Layers 1–3 — Pure Hardware-Agnostic Foundations"]
        DSP["Layer 3: s40_dsp (dsp/)\nbiquad_sos | peq_engine | s40_driver_curve\ncue_synth (16 cues) | head_gestures"]
        DRV["Layer 2: s40_drivers (drivers/)\nicm42607p_core | icm42607p_wom_probe"]
        BSP["Layer 1: s40_bsp (bsp/)\nboard_pins.h | board_init | adkey | led_probe"]
    end

    subgraph L0["Layer 0 — Pure C11 HAL Contract & Interchangeable Backends (platform/)"]
        HAL["s40_hal (platform/hal/include/s40/hal/*.h)\ntypes | gpio | i2c | adc | flash | pm | usb | audio_hw | bt_radio"]
        SIM["Mode A Backend: s40_platform_sim (platform/sim/)\nDeterministic 2 MB NOR, ICM-42607-P, DAC PCM, USB CDC/HID & BT/GATT Simulator"]
        BR50["Mode B Backend: s40_platform_br50 (platform/br50/)\nReal JL7083F6 Silicon: USB SIE CDC+HID, Diff JL_AUDDAC, JL_EQ, JL_ANC, BT/BLE, P11 q32s"]
    end

    APP --> PROTO
    APP --> SVC
    PROTO --> SVC
    SVC --> DSP
    SVC --> DRV
    SVC --> BSP
    DRV --> BSP
    DSP --> HAL
    DRV --> HAL
    BSP --> HAL
    SVC --> HAL
    PROTO --> HAL
    APP --> HAL
    SIM -.->|"Implements s40_hal_* (Host CTest)"| HAL
    BR50 -.->|"Implements s40_hal_* (pi32v2 ELF)"| HAL
```

### 1.1 Layer Inventory & Dependency Matrix

| Layer | CMake Target | Directory | Allowed Dependencies | Responsibility |
| :---: | :--- | :--- | :--- | :--- |
| **0 (Contract)** | `s40_hal` (`INTERFACE`) | [`../platform/hal/`](../platform/hal/CMakeLists.txt) | Standard C11 `<stdint.h>`, `<stdbool.h>`, `<stddef.h>` **only** | 9 minimal, vendor-neutral C11 headers (`s40/hal/*.h`). Leaks zero JieLi SDK types, macros, or register names. |
| **0 (Sim)** | `s40_platform_sim` | [`../platform/sim/`](../platform/sim/) | `s40_hal`, C11 stdlib | Deterministic in-memory 2 MB SPI NOR flash, virtual `ICM-42607-P` (`0x69`) + `INT1` routing, programmable SARADC, captured stereo DAC cue ring, USB CDC/HID buffers, and software NIST P-256 ECDSA verifier. |
| **0 (Silicon)** | `s40_platform_br50` | [`../platform/br50/`](../platform/br50/) | `s40_hal`, read-only `JL708N` SDK | Real `JL7083F6` (`br50`) hardware drivers, `sdk_cfg/*.c`, `P11` `q32s` `572 B` WOM ISR loader, `s40_sdk_ld.c` linker template, and LTO root list. |
| **1** | `s40_bsp` | [`../bsp/`](../bsp/CMakeLists.txt) | `s40_hal` | S40 schematic pinout (`board_pins.h`), `<= 20 mA` charger clamp, `PB01` 4-button + rescue chord ADKEY scanner (`adkey.c`), safe `2.4 mA` interactive LED pin probe (`led_probe.c`), and pre-OS / board init (`board_init.c`). |
| **2** | `s40_drivers` | [`../drivers/`](../drivers/) | `s40_bsp`, `s40_hal` |Deblobbed `ICM-42607-P` (`0x60`/`0x67`) 6-axis IMU driver, `MREG1` indirect access, earcup coordinate transform (`-X=Up, -Y=Fwd, -Z=Right`), `12.5 Hz` LP `WOM`, and `< 2 ms` non-destructive `INT1`/`INT2` GPIO auto-probe. |
| **3** | `s40_dsp` | [`../dsp/`](../dsp/) | `s40_hal` *(pure math)* | 8-topology RBJ → `JL_EQ` factored SOS designer (`biquad_sos.c`), 64-band L/R float PEQ + 12-band S40 driver voicing + 64-frame crossfade (`peq_engine.c`), **16-event zero-DC polyphonic audio cue synthesizer** (`cue_synth.c`), and 3D `Nod`/`Shake`/`Double-Tap` classifier (`head_gestures.c`). |
| **4** | `s40_services` | [`../services/`](../services/) | `s40_dsp`, `s40_drivers`, `s40_bsp`, `s40_hal` | Dual-Bank NOR OTA (`ota_dualbank.c`, `ota_crypto.c`), `0x1F3000` tentative boot guard (`tentative_boot.c`), `0x1F4000` `s40_crash_record_t` store (`crash_store.c`), 1% IR-compensated battery filter (`battery.c`), factory `ANCIF` manager (`anc_mgr.c`), 24-bit stream & cue router (`audio_router.c`), zero-reboot BT mode switcher (`bt_audio_mgr.c`), 4-tier `P11` Smart Sleep (`smart_sleep.c`), and USB-C CDC/HID console (`usb_console.c`). |
| **5** | `s40_proto` | [`../proto/`](../proto/) | `s40_services`, `s40_hal` | Self-contained C11/C++20 wire header ([`gatt_wire.h`](../proto/include/s40/proto/gatt_wire.h)), `CRC-16/CCITT-FALSE` `"S4"` v1 frame codec (`gatt_codec.c`), and table-driven opcode `0x01..0x43` + `0004` OTA window dispatcher (`gatt_dispatcher.c`). |
| **6** | `s40_app` | [`../app/`](../app/) | `s40_proto`, `s40_services`, `s40_dsp`, `s40_drivers`, `s40_bsp`, `s40_hal` | Pre-RTOS `s40_early_boot()`, full subsystem bring-up + `S40_CUE_POWER_ON` (`s40_app_init()`), and deterministic non-blocking superloop/RTOS tick (`s40_app_tick()`). |

---

## 2. Non-Negotiable Architectural Invariants

1. **Strict HAL Isolation (`0` Platform `#ifdef`s Above Layer 0)**:
   - `grep -rnE "CONFIG_CPU_BR50|S40_HOST_TEST" bsp drivers dsp services proto app` **must always return 0 matches**.
   - Upper packages never include JieLi SDK headers (`system/includes.h`, `asm/gpio.h`, `audio_dac.h`, etc.); every hardware touchpoint routes through the 9 headers in [`../platform/hal/include/s40/hal/`](../platform/hal/include/s40/hal/).
2. **Acyclic Upward-Free Dependency Graph**:
   - Lower layers never `#include` headers from higher layers. Asynchronous hardware events (BLE ATT writes, Classic BT connection changes, Custom HID DFU escapes) cross upward strictly via typed function-pointer callbacks registered at `init` time (`s40_hal_bt_init()`, `s40_hal_usb_init()`).
3. **Single-Responsibility File Discipline (`<= 260` Lines)**:
   - Every `.c` module in `bsp/`, `drivers/`, `dsp/`, `services/`, `proto/`, and `app/` owns one cohesive concern and compiles cleanly under `-Wall -Wextra -Werror`.
4. **Hardware Safety Guards Enforced in Both `bsp/` and `platform/br50/`**:
   - **`PC07` (`GPIO 39`) Untouchable RF Co-Package Guard**: `s40_hal_gpio_configure()` and `s40_hal_gpio_write()` unconditionally reject pin `39`.
   - **Internal Charger Clamp (`<= 20 mA`)**: `s40_hal_pm_init_rails_and_charger()` clamps `max_ma <= 20` so `JL7083F6`'s internal `VPWR` linear charger never fights S40's external USB-C LiPo charger IC.
   - **`VM` (`0x1F5000..0x1FCFFF`) / Factory `ANCIF` Preservation**: Flash HAL write/erase gates block all operations `>= 0x1F5000` (`VM`, `BTIF`, `ANCIF`, `key_mac`), tentative boot metadata lives at `0x1F3000`, crash records live at `0x1F4000`, and `ANC_DUT_MIC_CMP_GAIN_ENABLE = 0` (`mic_cmp_en = 0` in RAM) prevents firmware from overwriting per-unit acoustic calibration at `0x1FE000` / `0x1FE100`.

---

## 3. Deblobbing Status & How to Replace Remaining `.a` Archives Inside `platform/br50/`

### 3.1 Current Static Archive Footprint

`s40-firmware` already eliminates **5 major proprietary application/DSP blobs** present in stock `v1.0.3.0`:
- **Removed (`0 B` linked)**: `rcsp_stack.a`, `update.a`, `SomatosensoryControl.a`, `lib_eq_design_coeff.a`, and `SpatialAudio.a` / `3DSpatial.a`.

All remaining JieLi silicon/controller static archives (`cpu.a`, `system.a`, `device.a`, `btctrler.a`, `btstack.a`, `le_audio_profile.a`, `media.a`, `vm.a`, `crypto_toolbox_Osize.a`, and standard audio codecs `lib_ldac_dec.a`, `lib_lc3_codec.a`, `lib_bt_aac_dec_rom_ext.a`, `lib_sbc_msbc.a`) are **100% quarantined inside `platform/br50/`**.

### 3.2 Step-by-Step Recipe for Replacing Any Remaining `.a` Archive

Because Layers 1–6 depend solely on `s40/hal/*.h`, replacing a remaining `.a` archive requires **zero edits to `bsp/`, `drivers/`, `dsp/`, `services/`, `proto/`, `app/`, or `tests/`**:

1. **Crypto (`crypto_toolbox_Osize.a` → Pure C11 `uECC` / P-256)**:
   - Only `s40_hal_ecdsa_p256_verify()` in `platform/br50/hal_flash_sfc.c` calls `uECC_verify()`. Drop `platform/sim/`'s constant-time/portable C11 P-256 verifier into `platform/br50/`, remove `crypto_toolbox_Osize.a` from `platform/br50/CMakeLists.txt`, and verify with `make fw`.
2. **NVRAM / VM (`vm.a` + `cfg_tool.a` + `fs.a`)**:
   - Once factory `CFG_DAC_TRIM_INFO` and `CFG_BT_MAC_ADDR` (`0x1FF000`) are read directly via `s40_hal_flash_read()` + `jl_crypt`, `syscfg_read()` in `platform/br50/hal_audio_hw.c` and `hal_bt_radio.c` can be replaced by a 120-line direct `0x1FD000` / `0x1F5000` TLV reader.
3. **Audio Graph (`media.a` / `lib_limiter.a` / `lib_gain_mix.a`)**:
   - `JL_AUDDAC` (`0x00F10000`), `JL_EQ` (`0x00FE0C00`), and `JL_ANC` (`0x00F10500`) DMA registers are already documented in `.agent/topics/custom_fw_03_hw_eq_anc_and_audio_pipeline.md`. Replacing `jlstream` inside `platform/br50/hal_audio_hw.c` swaps `jlstream_*` calls for direct ring-buffer DMA feeding `JL_EQ` → `JL_AUDDAC` while `s40_hal_audio_init_diff_dac()`, `s40_hal_audio_write_cue_pcm()`, `s40_hal_eq_push_slots()`, and `s40_hal_anc_apply()` keep their exact signatures.

---

## 4. Physical Hardware Bring-Up Checklist (`S40_A`)

Follow this sequence in order on physical Haylou S40 hardware so every escape hatch and analog rail is verified safely before wireless soak testing:

### Step 1 — Mandatory 2 MB Factory Flash Backup & Safe Image Merge
1. Dump the full `2,097,152 B` (`0x200000`) SPI NOR image (`s40_factory_2mb.bin`) and store an immutable offline copy (preserving per-headset `VM` `0x1F5000..0x1FCFFF`, `BTIF` `0x1FD000`, `ANCIF` `0x1FE000`, `ANCIF1` `0x1FE100`, and `key_mac` `0x1FF000`).
2. Build Mode A & Mode B and merge into Bank 1 while keeping Bank 2 (`v1.0.3.0`) intact as an instant dual-bank fallback:
   ```bash
   make test && make fw
   python3 tools/pack_s40_fw.py \
       --app-bin build-br50/app.bin \
       --from-flash-dump path/to/s40_factory_2mb.bin \
       --output-merged-dump build-br50/s40_merged_2mb.bin \
       --merge-target-bank 1
   ```
   *(Alternatively, cross-flash `build-br50/s40_custom.ufw` over stock RCSP OTA or MaskROM USB ISP; `pack_s40_fw.py` sets `ANCIF` entry `type = 0x00` so factory ANC calibration is never overwritten).*

### Step 2 — Pre-OS Escape Hatches (`< 10 ms` Boot Verification)
- **Hardware Bank Rollback Chord**: Hold **`[ANC] + [Vol-]`** (`PB01` parallel `2.26 kΩ`) at power-on to verify `s40_early_boot()` zeroes the active bank's `h1000` (`0x00*32` → `eh = 0xDFFF`) and boots the opposite bank.
- **MaskROM USB ISP DFU Chord**: Hold **`[ANC]`** while plugging in USB-C (`VBUS == 1`) to verify `s40_bsp_early_rescue_check()` enters JieLi MaskROM USB ISP Loader (`VID 0x4C4A`).

### Step 3 — Real `br50` USB-C SIE `CDC ACM` + Custom HID Bring-Up
1. Boot `s40-firmware` normally and plug in a USB-C data cable.
2. Verify `platform/br50/hal_usb_composite.c` enumerates **`"Haylou S40 OpenFW"`** (`CDC ACM` `/dev/cu.usbmodem*` or `/dev/ttyACM*` + Custom Vendor HID `0xFF02`) without interrupting Bluetooth:
   ```bash
   python3 tools/usb_rescue_cli.py console --send status
   python3 tools/usb_rescue_cli.py console --send help
   ```
3. Verify `status` reports `active_bank`, `vbat_mv`, `imu_online=1` (`WHO_AM_I=0x60`), and `int_pin` auto-probe result.

### Step 4 — Safe `2.4 mA` Interactive LED GPIO Discovery (`led-probe`)
Because stock S40 `v1.0.3.0` drove status LEDs via P11/PWM macros not exposed in `stream.bin`, use the current-limited (`S40_GPIO_OUT_HIGH_2MA4` / `LOW_2MA4` → `S40_GPIO_HIGHZ`) allowlist probe (`PC02` first, then `PA00, PB00, PB04, PC00, PC05, PC06, PD00, PD01, PD05, PD06`):
```bash
python3 tools/usb_rescue_cli.py led-probe --list
python3 tools/usb_rescue_cli.py led-probe --interactive
```
Record which GPIO illuminates the white and/or red/amber earcup indicator LEDs while confirming `PC07`, `PC03`, `PC01`, `PB01..03`, and `ADC0..4` are strictly blocked.

### Step 5 — Differential Capless `JL_AUDDAC` (`DAC_MODE_DIFF == 1`) & 16 Zero-DC Audio Cues
1. Confirm **zero turn-on pop/click** in the earcups on boot and verify **`S40_CUE_POWER_ON` (`1`)** plays the warm ascending `C5-E5-G5-D6` chord cleanly across Left and Right drivers (proving `config_audio_dac_output_mode = DAC_MODE_DIFF`, `vcm_cap_en = 0`, `CFG_DAC_TRIM_INFO`, and 24-bit `Q23` expansion on the dedicated cue `audio_dac_channel`).
2. Audition all 16 synthesized earcons interactively over USB-C CDC:
   ```bash
   python3 tools/usb_rescue_cli.py tone --list
   python3 tools/usb_rescue_cli.py tone all
   python3 tools/usb_rescue_cli.py tone anc_on
   ```
3. Press physical `[ANC]` on the earcup to verify `ANC_ON (6)` → `ANC_TRANSPARENCY (7)` → `ANC_ADAPTIVE (8)` → `ANC_OFF (9)` cues and Hybrid ANC transitions.

### Step 6 — On-Air Bluetooth (`LDAC` + `BLE GATT v1` + `2-CIS` + `Auracast`) & `P11` Sleep
1. Verify BLE scanner discovers `"S40-OpenFW"` advertising Service UUID `4855594C-4F53-3430-0001-000000000000` (`Flags = 0x02`) and Classic BT Inquiry discovers `"S40-OpenFW"`.
2. Pair from `PHONE_A` (`CTKD` single prompt), verify `S40_CUE_BT_CONNECTED (4)` plays, stream `96 kHz / 24-bit LDAC`, test `0x10..0x13` 64-band PEQ and `0x42..0x43` Cue Config over GATT `0002`, and verify lay-flat `P11` `WOM` deep sleep + `< 500 ms` pickup wake.

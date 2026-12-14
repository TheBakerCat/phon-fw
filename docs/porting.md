# Porting Guide

`phon-fw` separates hardware-specific code into two layers beneath the portable core (`bsp/`, `drivers/`, `dsp/`, `services/`, `proto/`, `app/`):

- **Board descriptors (`boards/<board>/`)** — pinout, ADKEY ladder, LiPo OCV curve, flash partition offsets, charger limits, BT/USB identities, optional Stage-1 driver curve, and optional `stream.bin`.
- **Platform backends (`platform/<soc>/`)** — pure C11 implementations of the HAL headers under [`platform/hal/include/phon/hal/`](../platform/hal/include/phon/hal/).

`check_hal_isolation` in [`tests/CMakeLists.txt`](../tests/CMakeLists.txt) enforces that nothing above `platform/` includes vendor SDK headers, SoC SFR macros, or target conditionals (`CONFIG_CPU_*`, `PHON_PLATFORM_*`, `PHON_HOST_TEST`).

## 1. Adding a new board (`boards/<board>/`)

Use [`boards/phon_s40/`](../boards/phon_s40/) (production `br50` board) and [`boards/generic_br28/`](../boards/generic_br28/) (minimal `br28` reference board) as templates.

### Required files

```text
boards/<board>/
├── board.cmake
├── CMakeLists.txt
├── include/phon/
│   ├── board/active_board.h
│   └── boards/<board>.h
├── src/
│   ├── <board>_board.c
│   └── <board>_driver_curve.c   # optional
└── assets/
    └── stream.bin               # optional (for JL708N / jlstream targets)
```

1. **`board.cmake`** — included early by [`CMakeLists.txt`](../CMakeLists.txt) to parameterize packaging and artifacts:
   ```cmake
   set(PHON_BOARD_SOC "br50")
   set(PHON_BOARD_SLUG "<slug>")
   set(PHON_BOARD_CHIP_KEY "0x3496")
   set(PHON_BOARD_STREAM_BIN "${CMAKE_CURRENT_LIST_DIR}/assets/stream.bin") # or ""
   set(PHON_BOARD_ARTIFACT_PREFIX "phon_<board>")
   set(PHON_BOARD_BASE_UFW_NAME "<base_template.ufw>") # or ""
   ```
2. **`CMakeLists.txt`** — define `phon_board_<board>` and alias `phon_board` (`c_std_11`, linking `phon_hal` and `phon::proto`), exposing both `../include` and `include/`.
3. **`include/phon/boards/<board>.h` & `include/phon/board/active_board.h`** — define board identity, `PHON_IO_PORT*` pin mappings (use `PHON_PIN_NONE` for absent pins), unmapped GPIO probe masks, charger safety ceilings, ADKEY timing, and flash geometry. `active_board.h` maps `PHON_ACTIVE_*` macros used by platform/USB/BT glue.
4. **`src/<board>_board.c`** — populate `const phon_board_descriptor_t` (contract in [`boards/include/phon/board/descriptor.h`](../boards/include/phon/board/descriptor.h)) and implement:
   ```c
   const phon_board_descriptor_t *phon_board_descriptor(void);
   ```
   - Set `pin_rf_bond_untouchable = PHON_PIN_NONE` unless the PCB has an untouchable RF bond pin like S40's `PC07`.
   - Set `charger_safety_max_ma` and `charger_safety_full_v_enum` explicitly if an external charger IC sits in front of `VPWR`.
   - For a flat Stage-1 driver curve (like `generic_br28`), set `driver_curve_bands = NULL`, `driver_curve_count = 0`, `driver_curve_global_gain_db = 0.0f`. Otherwise add a `phon_driver_curve_band_t[]` table as in [`boards/phon_s40/src/phon_s40_driver_curve.c`](../boards/phon_s40/src/phon_s40_driver_curve.c).
5. **Optional `assets/stream.bin`** — generate and verify a board's 24-bit `jlstream` topology with:
   ```bash
   python3 tools/compile_stream_bin.py --board <board> --verify
   ```
6. **Verify and wire into CI / releases**:
   - Host verification (ASan + UBSan + `check_hal_isolation`):
     ```bash
     make test PHON_BOARD=<board>
     ```
   - Add `<board>` to `matrix.board` in [`.github/workflows/ci.yml`](../.github/workflows/ci.yml) and the `test` loop in [`.gitlab-ci.yml`](../.gitlab-ci.yml).
   - Once ready for signed releases, add one entry (`board`, `slug`, `soc`, `sdk_repo`, `sdk_commit`, `base_ufw_url`, `base_ufw_sha256`, `elf_name`) under `jobs.build-firmware.strategy.matrix.include` in [`.github/workflows/release.yml`](../.github/workflows/release.yml).

## 2. Adding a new SoC backend (`platform/<soc>/`)

Compare the three existing backends:
- [`platform/sim/`](../platform/sim/) — deterministic host simulator (flash, ECDSA, BLE GATT, audio/ANC, sensors).
- [`platform/br28/`](../platform/br28/) — `JL701N` (`br28` / `pi32v2`) skeleton with standalone startup and minimal linker map.
- [`platform/br50/`](../platform/br50/) — full `JL7083F6` (`br50` / `pi32v2`) backend over read-only JieLi SDK archives.

To bring up a new `<soc>`:

1. **Implement the HAL headers in [`platform/hal/include/phon/hal/`](../platform/hal/include/phon/hal/)**:
   - Bus & peripherals: `gpio.h`, `led.h`, `touch.h`, `adc.h`, `i2c.h`, `pm.h`, `sram.h`.
   - Storage: `flash.h`, `flash_layout.h`.
   - Audio & diagnostics: `audio_hw.h`, `audio_profile.h`, `audio_balance.h`, `graph_trace.h`.
   - Connectivity: `bt_radio.h`, `usb.h`.
   - Read board pins, charger clamps, flash offsets, and BT/USB names from `phon_board_descriptor()` instead of hardcoding board constants inside `platform/<soc>/`.
2. **Isolate vendor SDK headers and defines** — keep all vendor `-I` paths and `-D` macros `PRIVATE` to `phon_platform_<soc>` in `platform/<soc>/CMakeLists.txt` (never export them `PUBLIC` into `phon_board` or `phon_core`).
3. **Add the link/pack pipeline** — add `cmake/<soc>_firmware.cmake` (linker script, post-link binary extraction, optional `.ufw`/`.phonota` packing) and wire a `PHON_TARGET_<SOC>` option in [`CMakeLists.txt`](../CMakeLists.txt) and [`Makefile`](../Makefile).

## 3. Connecting to `phon-proto`, `libphon`, and Auto-OTA

1. **`phon-proto` (`deps/phon-proto`)**:
   - Assign a unique numeric ID in [`deps/phon-proto/include/phon/proto/gatt_wire.h`](../deps/phon-proto/include/phon/proto/gatt_wire.h) (alongside `PHON_MODEL_ID_S40`) and set `bt_model_id`, `bt_supported_codecs`, and `bt_feature_flags` in `phon_board_descriptor_t`.
   - Firmware returns those fields in `GET_CAPABILITIES` (`0x05`) and returns `model_name` in `GET_BUILD_INFO` (`0x0C`).
2. **`libphon` & companion apps**:
   - Register the board profile in `libphon`'s `DeviceRegistry` (`phon_board_slug_for_model()` / `phon_board_slug_for_name()`) mapping `model_id` (and `model_name`) to `board_slug`.
3. **Auto-OTA artifact naming**:
   - [`.github/workflows/release.yml`](../.github/workflows/release.yml) stages release assets by `slug` as:
     - `phon-<slug>-<ver>.phonota` (signed BLE OTA image)
     - `phon-<slug>-<ver>.ufw` (initial/DFU container, when applicable)
     - `phon-<slug>-<ver>-ota-pubkey.hex`
     - `<elf_name>-<ver>.elf`
     - `SHA256SUMS.txt`
   - Companion apps resolve `board_slug` via `GET_CAPABILITIES` / `libphon` to pick `phon-<slug>-<ver>.phonota` from GitHub Releases and verify its P-256 signature before streaming over `OTA_BEGIN` (`0x30`) / `OTA_DATA` (`0x0004`) / `OTA_FINALIZE` (`0x32`).

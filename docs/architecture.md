# Architecture & Hardware Safety

`phon-fw` targets the Haylou S40 over-ear ANC headset built around the JieLi `JL7083F6` (`br50` — dual-core 32-bit `pi32v2` `r3` with hardware float `+fprev1`, a `P11` `q32s` low-power coprocessor, 384 KB SRAM, and 2 MB SPI NOR flash). A minimal `JL701N` (`br28`) skeleton target also builds from the same upper layers.

## Package layout

The codebase is split into seven layers with strictly one-way dependencies. Everything above `platform/` compiles identically on macOS/Linux (ASan + UBSan) and on `pi32v2` without any `#ifdef CONFIG_CPU_BR50` or `#ifdef PHON_HOST_TEST` conditionals — CI checks this automatically (`check_hal_isolation`).

```text
app/        Headset boot sequence, button/event wiring, main tick
  -> proto/     "PH" v1 frame codec and GATT opcode dispatcher
  -> services/  OTA, tentative boot, crash store, battery, ANC, BT modes, sleep, USB console
  -> dsp/       RBJ -> JL_EQ biquads, 64-band PEQ, factory curve, convolver, psychoacoustics,
                16-event cue synth, head gestures, Smart ANC DSP
  -> drivers/   ICM-42607-P 6-axis IMU (FIFO, MREG1 WOM, INT pin probe)
  -> bsp/       Board descriptor (`boards/phon_s40/`, `boards/generic_br28/`), ADKEY ladder, LED probe
  -> platform/  HAL headers (platform/hal/), host simulator (platform/sim/),
                common C11 utilities/crypto (platform/common_util/),
                and silicon backends (platform/br50/, platform/br28/)
```

Hardware callbacks (BLE writes, BT connection events, USB HID commands) travel upward only through function pointers registered during init (`phon_hal_bt_init()`, `phon_hal_usb_init()`). Lower layers never include headers from upper layers.

## What SDK blobs are replaced

All remaining JieLi static archives are confined to `platform/br50/` and `cmake/br50_firmware.cmake`.

Already removed or replaced with open C11 code:
- Application & DSP blobs: `rcsp_stack.a`, `update.a`, `SomatosensoryControl.a`, `lib_eq_design_coeff.a`, `SpatialAudio.a`, `lib_limiter.a`, `lib_advaudio_plc.a`, `lib_esco_audio_plc.a`, `lib_icsd_common_v2.a`, `aec.a`, `lib_resample_fast_cal.a`.
- Utility & crypto blobs: `crypto_toolbox_Osize.a` (AES, CMAC, CCM, SHA-256, HMAC, P-256 ECDH/ECDSA), `printf.a`, `ascii.a`, `math_fast_func.a`, `lib_gain_mix.a`, `cbuf.a`, `lbuf.a`, and `btctrler.a(aes_hw.c.o)` (replaced in `platform/br50/open_crypto_bridge.c` with a cross-core-locked, bounce-buffered, timeout-guarded `JL_AES` driver).

Still linked inside `platform/br50/`:
- Core OS, radio, and storage: `cpu.a`, `system.a`, `btctrler.a` (minus `aes_hw.c.o`), `btstack.a`, `le_audio_profile.a`, `media.a`, `vm.a`, `fs.a`, `cfg_tool.a`.
- Standard audio codecs: `lib_lc3_codec.a`, `lib_ldac_dec.a` (open C11 decoder available via `-DPHON_OPEN_LDAC_DEC=ON`), `lib_bt_aac_dec_rom_ext.a`, `lib_sbc_msbc.a`, `lib_jl_codec_common.a`.

Because upper layers only see `phon/hal/*.h`, replacing another `.a` archive stays inside `platform/br50/` and `platform/common_util/`.

## Hardware safety guards

A few board-level constraints on the S40 PCB are enforced in code rather than left to convention:

- **`PC07` (GPIO 39) is untouchable.** It is bonded internally to the RF current circuit. Both `phon_hal_gpio_configure()` and `phon_hal_gpio_write()` reject pin 39 unconditionally.
- **Internal charger clamped to `<= 20 mA`.** The S40 charges its LiPo cell through an external USB-C charger IC. `phon_hal_pm_init_rails_and_charger()` clamps the SoC's internal `VPWR` linear charger so the two chargers never fight.
- **Factory flash partitions (`>= 0x1F5000`) are write-protected.** The flash HAL blocks writes and erases at or above `0x1F5000`, keeping `VM` (`0x1F5000..0x1FCFFF`), `BTIF` (`0x1FD000`), per-unit `ANCIF` / `ANCIF1` acoustic calibration (`0x1FE000` / `0x1FE100`), and `key_mac` (`0x1FF000`) intact. Firmware metadata lives below that line: tentative boot guard at `0x1F3000` and append-only crash records at `0x1F4000`.
- **Factory ANC calibration is read-only.** `ANC_DUT_MIC_CMP_GAIN_ENABLE` is kept at `0` so firmware never overwrites the unit's factory microphone calibration.
- **Confirmed LED pins.** On S40 hardware, Red is `PC03` and White is `PB04`. Both stay High-Z at boot until driven by `led_mgr`.

## Flash map (2 MB SPI NOR)

| Range | Size | Contents |
| :--- | :---: | :--- |
| `0x000000..0x000FFF` | `4 KB` | Bootloader (`uboot`) |
| `0x001000..0x0FAFFF` | `1000 KB` | Firmware Bank 1 (`32 B` `h1000` header + encrypted image, max payload `0x0F7000`) |
| `0x0FB000..0x1F2FFF` | `992 KB` | Firmware Bank 2 (`32 B` `h1000` header + encrypted image) |
| `0x1F3000..0x1F3FFF` | `4 KB` | Tentative boot guard (`PHTB`) |
| `0x1F4000..0x1F4FFF` | `4 KB` | Crash dump store (`PHON`, 32 × `128 B` slots) |
| `0x1F5000..0x1FCFFF` | `32 KB` | `VM` / KV storage (protected from OTA) |
| `0x1FD000..0x1FFFFF` | `12 KB` | Factory `BTIF`, `ANCIF`/`ANCIF1`, `key_mac` (read-only) |

## First-time bring-up on a new unit

1. **Back up the full 2 MB factory NOR flash first.** Keep an offline copy before flashing anything — `ANCIF` and `key_mac` are unique to each headset.
2. **Build and run tests:**
   ```bash
   make test
   ./tools/setup_toolchain.sh
   make fw
   ```
   To merge into Bank 1 of a raw 2 MB backup while leaving stock firmware in Bank 2:
   ```bash
   python3 tools/pack_phon_fw.py \
       --app-bin build-br50/app.bin \
       --from-flash-dump factory_2mb.bin \
       --output-merged-dump build-br50/merged_2mb.bin \
       --merge-target-bank 1
   ```
   Or flash `build-br50/phon_s40.ufw` via stock RCSP OTA or MaskROM USB ISP (`pack_phon_fw.py` marks `ANCIF` with `type = 0x00` so factory calibration is preserved).
3. **Check recovery chords early:** verify `[ANC]` + USB-C plug enters MaskROM DFU (`VID 0x4C4A`) and `[ANC] + [Vol-]` on power-on rolls back to the opposite bank.
4. **Verify USB-C console and audio:** plug in USB-C, run `python3 tools/usb_rescue_cli.py console --send status`, check `active_bank`, `vbat_mv`, and `imu_online=1`, then audition cues with `python3 tools/usb_rescue_cli.py tone all`.

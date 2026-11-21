# 64-Band Float Hardware PEQ (`JL_EQ`), Differential `JL_AUDDAC`, 16 Audio Cues & Hybrid ANC Guide

**Authoritative Firmware Sources**:
- [`../dsp/include/s40/dsp/biquad_sos.h`](../dsp/include/s40/dsp/biquad_sos.h) & [`../dsp/src/biquad_sos.c`](../dsp/src/biquad_sos.c)
- [`../dsp/include/s40/dsp/peq_engine.h`](../dsp/include/s40/dsp/peq_engine.h), [`../dsp/src/peq_engine.c`](../dsp/src/peq_engine.c) & [`../dsp/src/s40_driver_curve.c`](../dsp/src/s40_driver_curve.c)
- [`../dsp/include/s40/dsp/cue_synth.h`](../dsp/include/s40/dsp/cue_synth.h) & [`../dsp/src/cue_synth.c`](../dsp/src/cue_synth.c)
- [`../services/include/s40/services/anc_mgr.h`](../services/include/s40/services/anc_mgr.h) & [`../services/include/s40/services/audio_router.h`](../services/include/s40/services/audio_router.h)
- [`../platform/br50/hal_audio_hw.c`](../platform/br50/hal_audio_hw.c) & [`../platform/br50/sdk_cfg/sdk_media_cfg.c`](../platform/br50/sdk_cfg/sdk_media_cfg.c)
- [`../tools/compile_stream_bin.py`](../tools/compile_stream_bin.py)

---

## 1. Media DSP Architecture & Differential `DAC_MODE_DIFF` Hardware Pipeline

### 1.1 Why Stock S40 Custom EQ Was Broken — And How `s40-firmware` Fixes It

In stock S40 firmware (`v1.0.3.0`), both factory acoustic voicing and user presets shared a single 12-band `MusicEq` node (`0x737B`, `subid=48`), followed by a legacy 16-bit `WDRC[12]` (`0xDEFE`) node:
1. Selecting Custom EQ (`mode 5`) **overwrote Haylou's acoustic driver-resonance cuts** (including a `-7.0 dB` notch at `6.2 kHz` for the 40 mm driver breakup peak) and reset `global_gain` from `-6.0 dB` to `0.0 dB` — causing an immediate `+9..+11 dB` loudness jump and harsh treble glare even with all 10 sliders at `0 dB`.
2. Legacy `WDRC[12]` had port width `0100` (`32-bit in -> 16-bit out`), silently truncating 24-bit `96 kHz` LDAC streams down to 16-bit before the DAC.
3. USB-C `UAC` (`pcspk`) and 3.5 mm `Line-In` were wired straight into `MIXER2`, bypassing EQ completely.

`s40-firmware` solves all three defects in [`../tools/compile_stream_bin.py`](../tools/compile_stream_bin.py), [`../dsp/src/peq_engine.c`](../dsp/src/peq_engine.c), and [`../platform/br50/hal_audio_hw.c`](../platform/br50/hal_audio_hw.c):

```mermaid
flowchart LR
    subgraph Inputs["Unified 24-Bit (Q23) Media Mixer"]
        A2DP["A2DP (LDAC 96k / AAC / SBC)"] --> MIX["MIXER (0xE62A)\n32-bit Q23"]
        UAC["USB-C UAC (48/96k 24-bit)"] --> MIX
        LIN["3.5mm Line-In"] --> MIX
    end

    MIX --> PEQ["S40 PEQ\n64 sections per channel\n10 factory sections with -6 dB + up to 54 user sections"]
    PEQ --> LIM["32-Bit LIMITER (0x4E5B)\nPort 0101 (24-bit Q23)\nCeiling -0.50 dBFS"]
    LEA["LE Audio / Auracast\nSeparate SDK EQ and limiter paths"] --> DAC
    CUES["16-Event Zero-DC Cue Synth\ncue_synth.c -> Dedicated DAC Channel\n(S16 -> 24-bit Q23 Auto-Scaled)"] --> DAC
    LIM --> DAC["JL_AUDDAC (24-Bit Capless Diff LR)\nDAC_MODE_DIFF = 1, vcm_cap_en = 0"]
```

The OpenFW media graph packs factory sections first, followed by the enabled user
sections. Factory correction defaults to on. GATT opcode `0x13` removes the
curve and its −6 dB gain together, freeing ten sections per channel.

The A2DP path can run PEQ in a dedicated RTOS task. Select `peq worker on` in
the USB console while A2DP is stopped, then restart playback. The worker owns
one SDK frame and synchronously waits for JL_EQ. The graph publishes the
processed frame to the limiter, carries its timestamp unchanged, and includes
the retained PCM in the delay reported to BT sync. Use `peq worker off` to run
both stages in the graph task on the same boot. The default is synchronous
operation in the graph until the separate task is validated on hardware.

### 1.2 Real `JL7083F6` (`br50`) Capless Differential `JL_AUDDAC` Initialization

Haylou S40 drives its 40 mm dynamic transducers in **capless H-bridge differential stereo mode** (`DACLP/DACLN` and `DACRP/DACRN`, no external `VCM` decoupling capacitor). `platform/br50/sdk_cfg/sdk_media_cfg.c` and `platform/br50/hal_audio_hw.c` enforce the exact silicon bring-up sequence proven in `JL708N` SDK `audio_setup.c`:

- **Compile-Time Differential Assertion**: `const int config_audio_dac_output_mode = DAC_MODE_DIFF;` (`1`, guarded by `_Static_assert(DAC_MODE_DIFF == 1, ...)` — never `0` which selects `DAC_MODE_SINGLE`!).
- **Analog Clock & Trim Calibration**:
  1. `audio_common_init()` with `efuse_get_audio_vbg_trim()` and differential crystal clock `AUDIO_COMMON_CLK_DIF_XOSC` + `audio_common_clock_open()`.
  2. Reads `AD_CH_AUDIO_HPVDD` (`s40_hal_adc_read_hpvdd_mv() > 1500 mV` → `DAC_HPVDD_18V`, else `DAC_HPVDD_12V`).
  3. Initializes `struct dac_platform_data` with S40's exact analog bias (`output = DAC_OUTPUT_LR`, `vcm_cap_en = 0`, `performance_mode = DAC_MODE_HIGH_PERFORMANCE`, `bit_width = DATA_BIT_WIDE_24BIT`, `l_ana_gain = 3`, `r_ana_gain = 3`, `pa_isel0 = 4`, `pa_isel1 = 6`, `dcc_level = 14`, `mute_delay_isel = 1`, `mute_delay_time = 20`, `max_sample_rate = 96000`).
  4. Loads factory `CFG_DAC_TRIM_INFO` from `syscfg_read()` (`audio_dac_set_trim_value()`, falling back to `audio_dac_do_trim()` if absent) so DC offset across the capless differential bridge is nulled to `< 0.5 mV`.
  5. Opens a dedicated `struct audio_dac_channel` for polyphonic audio cues (`s40_hal_audio_write_cue_pcm()`), expanding `int16_t` stereo samples left by `8` bits into 32-bit `Q23` words whenever `dac_hdl.bit_width == DATA_BIT_WIDE_24BIT`.

### 1.3 Exact Stage 1 Factory Acoustic Curve (`s40_driver_curve.c`)

When Stage 1 is enabled (`default = true`), firmware applies the exact 12-band acoustic correction extracted verbatim from stock S40 `stream.bin` (`MusicEq` Mode 0, `S40_DRIVER_COMP_GLOBAL_GAIN_DB = -6.00 dB`):

| Index | Filter Topology | $f_0$ (`Hz`) | Gain (`dB`) | $Q$ / Slope | Acoustic Role |
| :---: | :--- | :---: | :---: | :---: | :--- |
| `0` | 2nd-Order High-Pass (`HP`) | `30` | `0.00` | `Q = 0.70` | Subsonic excursion protection |
| `1` | Slope Low-Shelf (`LS_S`) | `135` | `+3.00` | `S = 2.00` | Sub-bass warmth shelf |
| `2` | Peaking (`PEQ`) | `150` | `-5.50` | `Q = 0.45` | Upper-bass bloat cut |
| `3` | Peaking (`PEQ`) | `265` | `-5.00` | `Q = 0.70` | Lower-mid mud cut |
| `4` | Peaking (`PEQ`) | `700` | `-1.50` | `Q = 1.00` | Earcup boxiness trim |
| `5` | Peaking (`PEQ`) | `1100` | `-2.50` | `Q = 1.10` | Internal cup reflection trim |
| `6` | Peaking (`PEQ`) | `2500` | `-2.00` | `Q = 2.20` | Pinna glare trim |
| `7` | Peaking (`PEQ`) | `6200` | **`-7.00`** | `Q = 3.30` | Primary 40 mm driver breakup notch |
| `8` | Peaking (`PEQ`) | `8000` | `-1.50` | `Q = 4.00` | Sibilance trim |
| `9` | Peaking (`PEQ`) | `10100` | `-1.00` | `Q = 4.00` | Upper-treble peak trim |
| `10..11` | Bypassed (`HP_ADV` / `LP_ADV`) | `40` / `18000` | `0.00` | Bypassed | Reserved unity slots |

### 1.4 App UI Visualization & Measurement Rig Workflow

1. **Primary User Curve Canvas (`SoundScreen.kt` / `EqualizerCanvasView.swift` / `desktop_ui.cpp`)**:
   - Plot **Stage 2 (`user_bands_l` / `user_bands_r`) + user preamp** relative to `0.0 dB` as the primary interactive curve.
   - Provide an optional secondary trace toggle (*"Show Factory Driver Compensation Overlay"*) rendering Stage 1's FR as a dashed reference curve.
   - Provide a **Channel Mode Selector** (`Linked Stereo [ch_mask = 0x03]` vs. `Independent Left [0x01] / Right [0x02]`).
2. **Acoustic Measurement Rig Toggle (`S40_OP_PEQ_DRIVER_COMP_TOGGLE = 0x13`)**:
   - **Keep `enabled = 1` (`true`)** whenever importing AutoEQ / Squiglink profiles measured on stock Haylou S40 in *"Default / Normal"* EQ mode.
   - **Set `enabled = 0` (`false`)** when measuring raw uncompensated driver response on an IEC 60318-4 (`711`) or GRAS 45CA coupler.

---

## 2. Why Firmware Synthesizes Factored SOS On-Chip (Rather Than Raw Biquads Over GATT)

Clients send **physical acoustic parameters** `(band_idx, ch_mask, enabled, type, freq_hz, q, gain_db)` in IEEE-754 `float32` via `PEQ_SET_BANDS_BATCH` (`0x11`):

1. **Autonomous Sample-Rate Adaptation (`44.1 / 48 / 88.2 / 96 kHz` & `16 / 32 kHz`)**:
   - When switching from `96 kHz` LDAC to `48 kHz` Auracast or USB-C `UAC` while the companion app is closed, `s40_audio_router` immediately re-runs `s40_peq_commit(new_fs)` on-chip using the `pi32v2` hardware FPU (`+fprev1`).
2. **JieLi `JL_EQ` (`0x00FE0C00`) Non-Standard Factored SOS Layout**:
   - Each 32-byte hardware slot (`20` Tier-1 slots in EQ SRAM `0x002F0000` + `108` Tier-2 DMA SRAM spill slots at `JL_EQ->FLT_ADR`) consumes factored 4-multiply coefficients (`s40_biquad_raw_to_jl_sos` in [`../dsp/src/biquad_sos.c`](../dsp/src/biquad_sos.c)):
     $$\text{coeff}[0] = \frac{b_0}{a_0}, \quad \text{coeff}[1] = -\frac{a_2}{a_0}, \quad \text{coeff}[2] = \frac{b_2}{b_0}, \quad \text{coeff}[3] = -\frac{a_1}{a_0}, \quad \text{coeff}[4] = \frac{b_1}{b_0}$$
3. **Compact MTU-517 Batching**:
   - Each band wire descriptor is `16 B`, packing `31` bands into one `506 B` BLE packet (`<= 512 B` ATT payload) — updating all `64` bands in `< 45 ms` over 3 GATT packets.

---

## 3. All 8 Filter Topologies & AutoEQ / EqualizerAPO Import Mapping

| `s40_biquad_type_t` (`biquad_sos.h`) | Wire Value | EqualizerAPO / Squiglink Token(s) | RBJ Parameters Used | Notes |
| :--- | :---: | :--- | :--- | :--- |
| `S40_BIQUAD_PEAKING` | `0` | `PK`, `PEQ` | `freq_hz`, `q`, `gain_db` | Unity bypass if `\|gain_db\| < 1e-4` |
| `S40_BIQUAD_LOW_SHELF` | `1` | `LSC`, `LS`, `LSQ` | `freq_hz`, **`q`** ($Q$-based RBJ!), `gain_db` | $\alpha = \frac{\sin\omega_0}{2Q}\sqrt{2}$ (`LSC` with $Q$; default `Q = 0.7071f` if omitted) |
| `S40_BIQUAD_HIGH_SHELF` | `2` | `HSC`, `HS`, `HSQ` | `freq_hz`, **`q`** ($Q$-based RBJ!), `gain_db` | $Q$-parameterized RBJ High-Shelf |
| `S40_BIQUAD_LPF` | `3` | `LPQ`, `LP` | `freq_hz`, `q` | 2nd-order Low-Pass (`Q = 0.7071` Butterworth) |
| `S40_BIQUAD_HPF` | `4` | `HPQ`, `HP` | `freq_hz`, `q` | 2nd-order High-Pass |
| `S40_BIQUAD_NOTCH` | `5` | `NO` | `freq_hz`, `q` | Band-reject zero at $\omega_0$ |
| `S40_BIQUAD_BANDPASS` | `6` | `BP` | `freq_hz`, `q` | Constant `0 dB` peak gain RBJ Band-Pass |
| `S40_BIQUAD_ALLPASS` | `7` | `AP` | `freq_hz`, `q` | Flat `0 dB` magnitude, phase shift $\phi(\omega)$ for L/R phase alignment |

> [!CAUTION]
> **Enum Order Difference vs. Legacy `huylo::EqFilterType` (`types.hpp:159`)**:
> Legacy `huylo::EqFilterType` had `LowShelf = 0, Peak = 1, HighShelf = 2`. In `s40-firmware` ([`biquad_sos.h`](../dsp/include/s40/dsp/biquad_sos.h)), **`S40_BIQUAD_PEAKING = 0`, `S40_BIQUAD_LOW_SHELF = 1`, `S40_BIQUAD_HIGH_SHELF = 2`**. Always translate via an explicit `switch` inside `S40CustomGattDriver`.

---

## 4. Analytical Auto-Preamp, `20–30 Hz` Slider Throttling & `0.45 * Fs` Nyquist Guard

1. **Analytical Auto-Preamp**:
   - Evaluate 384 log-spaced frequencies across `[10 Hz .. min(0.45 * Fs - 1, 43200 Hz)]` (excluding disabled bands and bands with `freq_hz >= 0.45 * Fs`), find peak positive gain `boost_db`, and send `PEQ_SET_PREAMP` (`0x10`) with `-(boost_db + 0.2f)` clamped to `[-36.0f, +18.0f]` so the `-0.50 dBFS` safety `LIMITER` never pumps vocals.
2. **Latest-Wins Slider Coalescing (`20–30 Hz`)**:
   - Redraw UI locally at `60–120 fps`, accumulate touched band indices in a `uint64_t dirty_mask`, and flush every `40 ms` (`PEQ_SET_PREAMP` → `PEQ_SET_BANDS_BATCH` → single `PEQ_COMMIT`) so all modified bands execute one glitch-free 64-frame raised-cosine crossfade (`S40_PEQ_XFADE_FRAMES = 64`).
3. **`0.45 * Fs` Nyquist Auto-Bypass (`S40_PEQ_NYQUIST_GUARD_RATIO`)**:
   - At `96,000 Hz` LDAC, ultrasonic bands up to `43,200 Hz` are active; at `48,000 Hz` (`LE Audio` / `AAC` / `UAC`), firmware unity-bypasses bands `>= 21,600 Hz` in `JL_EQ` while preserving their RAM settings so they automatically re-engage on `96 kHz` LDAC.

---

## 5. 16-Event Zero-DC Polyphonic Audio Cues & Client Customization (`0x42` / `0x43`)

Instead of storing bulky compressed voice prompts in NOR flash, [`../dsp/src/cue_synth.c`](../dsp/src/cue_synth.c) synthesizes **16 zero-pop musical earcons** procedurally in `< 3 KB` of code:
- **Zero-Click Acoustic Guarantees**: Every cue applies a smooth raised-cosine attack (`>= 8 ms`) and release (`>= 15 ms`), starts at exact `(L=0, R=0)`, ends at exact `(L=0, R=0)`, projects out residual DC offset (`|mean| < 2 LSB`), defaults to gentle `-12 dBFS` (`vol_pct = 60`), and caps hard peak level at `<= -6 dBFS` (`vol_pct = 100`).

### 5.1 Complete 16-Event Cue Catalog (`s40_cue_id_t` in `cue_synth.h`)

| `cue_id` | Mask Bit (`1u << (id - 1)`) | Enum Constant | Musical Voicing | Firmware Trigger |
| :---: | :---: | :--- | :--- | :--- |
| `1` | `0x00000001` (`bit 0`) | `S40_CUE_POWER_ON` | Ascending `C5-E5-G5-D6` warm bell chord | `s40_app_init()` boot completion |
| `2` | `0x00000002` (`bit 1`) | `S40_CUE_POWER_OFF` | Descending `D6-G5-E5-C5` warm fade | `3 s` `[Power]` hold (blocking before `PC03` release) |
| `3` | `0x00000004` (`bit 2`) | `S40_CUE_BT_PAIRING` | Soft dual-pulse sonar (`A5-E5`) | Classic/BLE discoverable pairing entry |
| `4` | `0x00000008` (`bit 3`) | `S40_CUE_BT_CONNECTED` | Crisp upward fifth (`F5 → C6`) | Host link connected |
| `5` | `0x00000010` (`bit 4`) | `S40_CUE_BT_DISCONNECTED` | Soft downward fourth (`C6 → G5`) | Host link disconnected |
| `6` | `0x00000020` (`bit 5`) | `S40_CUE_ANC_ON` | Velvet low-mid lock chime (`G4 → D4`) | Switch to `S40_ANC_ON` (`PB01` or GATT `0x02`) |
| `7` | `0x00000040` (`bit 6`) | `S40_CUE_ANC_TRANSPARENCY` | Bright airy shimmer (`E5 → B5`) | Switch to `S40_ANC_TRANSPARENCY` |
| `8` | `0x00000080` (`bit 7`) | `S40_CUE_ANC_ADAPTIVE` | Balanced harmonic (`D5 → A5`) | Switch to `S40_ANC_ADAPTIVE` |
| `9` | `0x00000100` (`bit 8`) | `S40_CUE_ANC_OFF` | Neutral marimba tap (`E4`) | Switch to `S40_ANC_OFF` |
| `10` | `0x00000200` (`bit 9`) | `S40_CUE_MODE_LDAC` | Hi-Res golden sparkle triad (`C6-E6-G6`) | Switch to `Classic LDAC (96 kHz)` |
| `11` | `0x00000400` (`bit 10`) | `S40_CUE_MODE_LE_AUDIO` | Clean modern interval (`A5 → E6`) | Switch to `LE Audio Unicast (2-CIS)` |
| `12` | `0x00000800` (`bit 11`) | `S40_CUE_MODE_AURACAST` | Broadcast beacon triad (`G5-C6-D6`) | Join `Auracast Broadcast (2-BIS)` |
| `13` | `0x00001000` (`bit 12`) | `S40_CUE_VOLUME_LIMIT` | Subtle soft boundary tick (`G6`) | Min/max volume step boundary |
| `14` | `0x00002000` (`bit 13`) | `S40_CUE_GESTURE_TICK` | `< 40 ms` crisp tactile micro-click | `Nod`, `Shake`, or `Shell Double-Tap` recognized |
| `15` | `0x00004000` (`bit 14`) | `S40_CUE_LOW_BATTERY` | Gentle warm double chime (`E4-C4`) | Discharge crosses `15%` or `5%` threshold |
| `16` | `0x00008000` (`bit 15`) | `S40_CUE_DFU_OR_OTA` | Service ascending triad (`D5-F#5-A5`) | MaskROM DFU jump (blocking) or OTA start |

### 5.2 Companion App Earcon Settings UX (`S40_OP_SET_CUE_CONFIG = 0x42`, `GET = 0x43`)

Expose an **"Audio Cues & Earcons"** card in Settings backed by opcodes `0x43` (hydrate on connect) and `0x42` (`[enabled:u8, volume_pct:u8 (0..100), enabled_mask_le32:u32_le]`):
- **Master Toggle (`enabled`)**: Instant "Silent Library / Sleeping Partner Mode" muting all earcons without losing individual bitmask preferences.
- **Earcon Volume Slider (`volume_pct = 0..100%`, default `60%`)**: Independent of media A2DP volume so quiet nighttime listening at `10%` media volume never blasts full-scale system chimes.
- **Category Switches** (mapping cleanly onto `enabled_mask` bits `0..15`):
  - *Power Chimes* (`bits 0..1` = `0x0003`)
  - *Bluetooth Connection & Pairing* (`bits 2..4` = `0x001C`)
  - *ANC & Transparency Transitions* (`bits 5..8` = `0x01E0`)
  - *Audio Mode / Codec Badges* (`bits 9..11` = `0x0E00`)
  - *3D Gesture Tactile Click* (`bit 13` = `0x2000`)
  - *Low Battery & Service Alerts* (`bits 12, 14, 15` = `0xD000`)

---

## 6. Hybrid ANC, Transparency & Physical `PB01` Button Synchronization

| Parameter | `s40-firmware` Wire Value (`anc_mgr.h`) | Hardware `JL_ANC` (`0x00F10500`) Action |
| :--- | :---: | :--- |
| **`mode = S40_ANC_OFF`** | `0` | Powers down FF/FB/Trans IIR paths (`fade_gain = 0x0000`) + plays `S40_CUE_ANC_OFF` |
| **`mode = S40_ANC_ON`** | `1` | Factory calibrated Stereo Hybrid `FF + FB + CMP` (`375 kHz`, `ANCIF` `0x1FE000` + `ANCIF1` `0x1FE100`) + plays `S40_CUE_ANC_ON` |
| **`mode = S40_ANC_TRANSPARENCY`** | `2` | Stereo `TRANS` IIR (`gain_sign = 0x44`, natural passthrough) + plays `S40_CUE_ANC_TRANSPARENCY` |
| **`mode = S40_ANC_ADAPTIVE`** | `3` | Hardware `ENV_ADAPTIVE_GAIN_LITE` dynamic ambient depth scaling + plays `S40_CUE_ANC_ADAPTIVE` |
| **`depth = S40_ANC_DEPTH_MILD`** | `1` | `Q14 = 0x1000` (`4096` = `-12.04 dB` ANC attenuation depth) |
| **`depth = S40_ANC_DEPTH_MODERATE`** | `2` | `Q14 = 0x2000` (`8192` = `-6.02 dB` ANC attenuation depth) |
| **`depth = S40_ANC_DEPTH_DEEP`** | `3` | `Q14 = 0x4000` (`16384` = `0.00 dB` full factory Hybrid ANC depth) |
| **`wind_cancel`** | `0` or `1` | Attenuates low-frequency exterior FF mic (`ADC0/ADC1`) wind buffeting |

Pressing the physical `[ANC]` button on the S40 earcup (`PB01` `3.0 kΩ` ladder step in [`../app/src/headset_app.c`](../app/src/headset_app.c)) cycles `OFF (0) → ANC ON (1) → TRANSPARENCY (2) → ADAPTIVE (3) → OFF (0)`, plays the corresponding velvet/shimmer cue, and immediately pushes `0x7F` **`S40_EVT_ANC_MODE_CHANGED` (`0x03`)** on characteristic `...0003`.

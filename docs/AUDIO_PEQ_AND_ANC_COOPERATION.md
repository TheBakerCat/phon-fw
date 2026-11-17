# 64-Band Float Hardware PEQ (`JL_EQ`) & Hybrid ANC Client Cooperation Guide

**Authoritative Firmware Sources**:
- [`../include/s40/s40_audio_eq.h`](../include/s40/s40_audio_eq.h)
- [`../src/audio_and_eq/s40_hw_eq_direct.c`](../src/audio_and_eq/s40_hw_eq_direct.c)
- [`../src/audio_and_eq/s40_anc_controller.c`](../src/audio_and_eq/s40_anc_controller.c)
- [`../src/audio_and_eq/s40_audio_pipeline.c`](../src/audio_and_eq/s40_audio_pipeline.c)
- [`../tools/compile_stream_bin.py`](../tools/compile_stream_bin.py)

---

## 1. Two-Stage DSP Architecture: Factory Driver Voicing vs. User 64-Band PEQ

### 1.1 Why Stock S40 Custom EQ Was Broken — And How `s40-firmware` Fixes It

In stock S40 firmware (`v1.0.3.0`), both factory acoustic voicing and user presets shared a single 12-band `MusicEq` node (`0x737B`, `subid=48`), followed by a legacy 16-bit `WDRC[12]` (`0xDEFE`) node:
1. Selecting Custom EQ (`mode 5`) **overwrote Haylou's acoustic driver-resonance cuts** (including a `-7.0 dB` notch at `6.2 kHz` for the 40 mm driver breakup peak) and reset `global_gain` from `-6.0 dB` to `0.0 dB` — causing an immediate `+9..+11 dB` loudness jump and harsh treble glare even with all 10 sliders at `0 dB`.
2. Legacy `WDRC[12]` had port width `0100` (`32-bit in -> 16-bit out`), silently truncating 24-bit `96 kHz` LDAC streams down to 16-bit before the DAC.
3. USB-C `UAC` (`pcspk`) and 3.5 mm `Line-In` were wired straight into `MIXER2`, bypassing EQ completely.

`s40-firmware` solves all three defects in [`../tools/compile_stream_bin.py`](../tools/compile_stream_bin.py) and [`../src/audio_and_eq/s40_hw_eq_direct.c`](../src/audio_and_eq/s40_hw_eq_direct.c):

```mermaid
flowchart LR
    subgraph Inputs["Unified 24-Bit (Q23) Media Mixer"]
        A2DP["A2DP (LDAC 96k / AAC / SBC)"] --> MIX["MIXER (0xE62A)\n32-bit Q23"]
        LEA["LE Audio (2-CIS / 2-BIS LC3)"] --> MIX
        UAC["USB-C UAC (48/96k 24-bit)"] --> MIX
        LIN["3.5mm Line-In"] --> MIX
    end

    MIX --> STG1["Stage 1: Driver Acoustic Comp\n12-Band Factory S40 Curve (-6.0 dB)\nToggleable via Opcode 0x13"]
    STG1 --> STG2["Stage 2: User 64-Band Float PEQ\nJL_EQ @ 0x00FE0C00 (64 L + 64 R = 128 Slots)\n64-Frame Raised-Cosine Crossfade"]
    STG2 --> LIM["Stage 3: 32-Bit LIMITER (0x4E5B)\nPort 0101 (24-bit Q23 Intact!)\nBrickwall Safety Ceiling @ -0.50 dBFS"]
    LIM --> DAC["JL_AUDDAC (24-Bit Capless Diff LR)"]
```

### 1.2 Exact Stage 1 Factory Acoustic Curve (`k_s40_factory_driver_curve`)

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

### 1.3 App UI Visualization & Measurement Rig Workflow

1. **Primary User Curve Canvas (`SoundScreen.kt` / `EqualizerCanvasView.swift` / `desktop_ui.cpp`)**:
   - Plot **Stage 2 (`user_bands_l` / `user_bands_r`) + user preamp** relative to `0.0 dB` as the primary interactive curve. When all user bands are `0 dB`, the headphones sound factory-balanced out of the box.
   - Provide an optional secondary trace toggle (*"Show Factory Driver Compensation Overlay"*) that renders Stage 1's FR as a subtle dashed reference curve and the composite `Stage 1 + Stage 2` transfer function.
   - Provide a **Channel Mode Selector** (`Linked Stereo [ch_mask = 0x03]` vs. `Independent Left [0x01] / Right [0x02]`) so audiophiles or users with asymmetric hearing can calibrate Left and Right earcups independently across all 64 bands.
2. **Acoustic Measurement Rig Toggle (`S40_OP_PEQ_DRIVER_COMP_TOGGLE = 0x13`)**:
   - Expose an *"Acoustic Calibration: Factory S40 Target (Recommended)"* toggle under **Advanced DSP Settings**.
   - **Keep `enabled = 1` (`true`)** whenever importing AutoEQ / Squiglink profiles that were measured on stock Haylou S40 in *"Default / Normal"* EQ mode (because those measurements already include Stage 1!).
   - **Set `enabled = 0` (`false`)** when placing `S40_A` on an IEC 60318-4 (`711`) or GRAS 45CA measurement rig to capture the raw uncompensated electro-acoustic driver response and generate a custom replacement curve in Stage 2.

---

## 2. Why Firmware Synthesizes Factored SOS On-Chip (Rather Than Raw Biquads Over GATT)

Clients send **physical acoustic parameters** `(band_idx, ch_mask, enabled, type, freq_hz, q, gain_db)` in IEEE-754 `float32` via `PEQ_SET_BANDS_BATCH` (`0x11`) rather than pre-baked $z$-domain coefficients `[b0, b1, b2, a1, a2]`. Three hardware constraints make this split essential:

1. **Autonomous Sample-Rate Adaptation (`44.1 / 48 / 88.2 / 96 kHz` & `16 / 32 kHz`)**:
   - Digital biquad coefficients warp nonlinearly with sample rate ($\omega_0 = 2\pi f_0 / f_s$). When a user switches from `96 kHz` LDAC on `PHONE_A` to `48 kHz` USB-C `UAC` or `48 kHz` Auracast on a TV **while the companion app is closed**, `s40_bt_set_audio_mode()` / `s40_audio_pipeline_open()` immediately re-runs `s40_peq_commit(new_fs)` on-chip using the `pi32v2` hardware FPU (`+fprev1`). If GATT carried raw SOS floats, switching sample rates without the app connected would shift every filter frequency by `2x`!
2. **JieLi `JL_EQ` (`0x00FE0C00`) Non-Standard Factored SOS Layout**:
   - `JL_EQ` does **not** consume Direct-Form `[b0, b1, b2, a1, a2]`. Each 32-byte hardware slot (`20` Tier-1 slots in EQ SRAM `0x002F0000` + `108` Tier-2 DMA SRAM spill slots at `JL_EQ->FLT_ADR`) requires factored 4-multiply coefficients (`s40_biquad_raw_to_jl_sos` in `s40_hw_eq_direct.c:213`):
     $$\text{coeff}[0] = \frac{b_0}{a_0}, \quad \text{coeff}[1] = -\frac{a_2}{a_0}, \quad \text{coeff}[2] = \frac{b_2}{b_0}, \quad \text{coeff}[3] = -\frac{a_1}{a_0}, \quad \text{coeff}[4] = \frac{b_1}{b_0}$$
   - Keeping JieLi's register-level factorization and `s40_biquad_sos_is_stable()` Jury/discriminant pole check (`|p| < 1.0f`) inside firmware insulates `huylo::core` from silicon-specific register layouts.
3. **Compact MTU-517 Batching**:
   - Each band wire descriptor is exactly `16 B` (`4 B` header + `3 x float32`), packing `31` bands into one `506 B` BLE packet (`<= 512 B` ATT payload) — updating all `64` bands in `< 45 ms` over 3 GATT packets.

---

## 3. All 8 Filter Topologies & AutoEQ / EqualizerAPO Import Mapping

`huylo::core` should evaluate the **exact same RBJ Audio EQ Cookbook equations** as `s40_biquad_design_sos()` (`s40_hw_eq_direct.c`) so the app's frequency-response canvas matches the headphone's hardware DMA output within `±0.01 dB`:

| `s40_biquad_type_t` | Wire Value | EqualizerAPO / Squiglink Token(s) | RBJ Parameters Used | Notes |
| :--- | :---: | :--- | :--- | :--- |
| `S40_BIQUAD_PEAKING` | `0` | `PK`, `PEQ` | `freq_hz`, `q`, `gain_db` | Unity bypass if `|gain_db| < 1e-4` |
| `S40_BIQUAD_LOW_SHELF` | `1` | `LSC`, `LS`, `LSQ` | `freq_hz`, **`q`** ($Q$-based RBJ!), `gain_db` | $\alpha = \frac{\sin\omega_0}{2Q}\sqrt{2}$ (`LSC` with $Q$, directly compatible with AutoEQ/Squiglink! If importing legacy EqualizerAPO `LS` without `Q`, default `Q = 0.7071f`) |
| `S40_BIQUAD_HIGH_SHELF` | `2` | `HSC`, `HS`, `HSQ` | `freq_hz`, **`q`** ($Q$-based RBJ!), `gain_db` | $Q$-parameterized RBJ High-Shelf (default `Q = 0.7071f` if omitted in APO text) |
| `S40_BIQUAD_LPF` | `3` | `LPQ`, `LP` | `freq_hz`, `q` | 2nd-order Low-Pass (`Q = 0.7071` Butterworth; cascade two identical sections at `Q = 0.7071` for Linkwitz-Riley `LR4`) |
| `S40_BIQUAD_HPF` | `4` | `HPQ`, `HP` | `freq_hz`, `q` | 2nd-order High-Pass |
| `S40_BIQUAD_NOTCH` | `5` | `NO` | `freq_hz`, `q` | Band-reject zero at $\omega_0$ ($b_0=1, b_1=-2\cos\omega_0, b_2=1$) |
| `S40_BIQUAD_BANDPASS` | `6` | `BP` | `freq_hz`, `q` | Constant `0 dB` peak gain RBJ Band-Pass ($b_0=\alpha, b_1=0, b_2=-\alpha$) |
| `S40_BIQUAD_ALLPASS` | `7` | `AP` | `freq_hz`, `q` | Flat `0 dB` magnitude, phase shift $\phi(\omega)$ for L/R phase alignment |

> [!CAUTION]
> **Notice Enum Order Difference vs. Legacy `huylo::EqFilterType` (`types.hpp:159`)**:
> Legacy `huylo::EqFilterType` had `LowShelf = 0, Peak = 1, HighShelf = 2`. In `s40-firmware` (`s40_audio_eq.h:85`), **`S40_BIQUAD_PEAKING = 0`, `S40_BIQUAD_LOW_SHELF = 1`, `S40_BIQUAD_HIGH_SHELF = 2`**. Always translate via an explicit `switch` inside `S40CustomGattDriver`!

---

## 4. Analytical Auto-Preamp Calculation (Preventing Digital Clipping)

Although `s40-firmware` places a 32-bit `NODE_UUID_LIMITER` (`0x4E5B`) at `-0.50 dBFS` after Stage 2 to prevent harsh DAC wrap/clipping, relying on a dynamic limiter during heavy bass boosts (`+8 dB @ 60 Hz`) pumps midrange vocals. **Companion apps should enable "Auto-Preamp" by default**, analytically computing peak positive gain across the cascade and setting `PEQ_SET_PREAMP` (`0x10`) so steady-state gain never exceeds `-0.2 dBFS`:

```cpp
// Recommended C++20 Auto-Preamp Evaluator for huylo::core (extends eq_response.hpp)
struct AutoPreampResult {
    float preamp_l_db = 0.0f;
    float preamp_r_db = 0.0f;
    float max_boost_l_db = 0.0f;
    float max_boost_r_db = 0.0f;
};

// Evaluate 384 log-spaced frequencies across [10 Hz .. min(0.45 * fs, 43200 Hz)]
[[nodiscard]] AutoPreampResult compute_auto_preamp(
    std::span<const S40PeqBand> bands_l,
    std::span<const S40PeqBand> bands_r,
    uint32_t sample_rate_hz,
    float safety_margin_db = 0.2f) noexcept
{
    const double f_nyq_guard = 0.45 * static_cast<double>(sample_rate_hz);
    const double f_min = 10.0;
    const double f_max = std::min(f_nyq_guard - 1.0, 43200.0);

    auto peak_db_for_channel = [&](std::span<const S40PeqBand> bands) -> float {
        double max_db = 0.0;
        constexpr int kPoints = 384;
        for (int i = 0; i < kPoints; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(kPoints - 1);
            const double f_probe = f_min * std::pow(f_max / f_min, t);
            double mag2 = 1.0;
            for (const auto& b : bands) {
                if (!b.enabled || b.freq_hz >= f_nyq_guard) continue; // Respects 0.45*Fs bypass!
                const auto coeff = design_rbj_biquad(b, sample_rate_hz);
                mag2 *= biquad_magnitude_squared(coeff, f_probe, sample_rate_hz);
            }
            const double db = 10.0 * std::log10(std::max(mag2, 1e-20));
            if (db > max_db) max_db = db;
        }
        return static_cast<float>(max_db);
    };

    const float boost_l = peak_db_for_channel(bands_l);
    const float boost_r = peak_db_for_channel(bands_r);
    // Clamp to S40_OP_PEQ_SET_PREAMP wire limits [-36.0f, +18.0f]
    const float pre_l = (boost_l > 0.0f) ? std::clamp(-(boost_l + safety_margin_db), -36.0f, 18.0f) : 0.0f;
    const float pre_r = (boost_r > 0.0f) ? std::clamp(-(boost_r + safety_margin_db), -36.0f, 18.0f) : 0.0f;
    return {pre_l, pre_r, boost_l, boost_r};
}
```

> [!TIP]
> **Preserve Stereo Balance When Linked vs. Unlinked**: If Left and Right channels have slightly different room/ear calibration boosts (e.g., `boost_l = +3.5 dB`, `boost_r = +5.0 dB`) and the user wants to **preserve their intentional `1.5 dB` L/R loudness offset**, apply `-max(boost_l, boost_r) - 0.2f` (`-5.2 dB`) equally to **both** `preamp_l_db` and `preamp_r_db`! Only apply asymmetric preamps when the user explicitly unlinks L/R preamp sliders.

---

## 5. Real-Time Slider Throttling & Atomic Batching (`20–30 Hz`)

On `s40_peq_commit()` (`0x12`), `s40_hw_eq_direct.c` snapshots the active biquad states (`prev_stage1_l/r`, `prev_stage2_l/r`) and performs a **64-frame raised-cosine waveform crossfade** (`S40_PEQ_XFADE_FRAMES = 64` — `0.67 ms` @ `96 kHz`, `1.33 ms` @ `48 kHz`) so hot-swapping filter types, frequencies, or band counts never clicks or pops.

To keep UI dragging at `60–120 fps` silky-smooth without saturating the BLE queue or restarting the 64-frame crossfade on every touch pixel:

1. **Decouple Local Canvas Rendering from BLE Transmission**:
   - Update local UI state and redraw `EqResponseCanvas` immediately at `60–120 Hz` on pointer move.
   - Mark touched `band_idx` entries in a `uint64_t dirty_mask_l, dirty_mask_r` bitset.
2. **Coalesce & Throttle BLE Flushes at `20–30 Hz` (`33–50 ms` interval) with Single-Flight Backpressure**:
   - Run a `40 ms` (`25 Hz`) ticker while any slider is being dragged (plus an immediate final flush on `onTouchUp` / `onDragEnd`).
   - If the previous GATT transaction is still awaiting its `0x91`/`0x92` response, **do not enqueue another packet** — simply keep accumulating bits into `dirty_mask` until the in-flight response completes (**latest-wins coalescing**).
3. **Transaction Batching Sequence per Flush**:
   - **Step A** *(only if preamp changed by `>= 0.05 dB`)*: Send `S40_OP_PEQ_SET_PREAMP` (`0x10`, `8 B` payload).
   - **Step B**: Pack all dirty bands into `S40_OP_PEQ_SET_BANDS_BATCH` (`0x11`, up to `31` bands per packet; if a single slider is dragged on linked stereo, `count = 1` with `ch_mask = 0x03` = `17 B` payload!). For a full 64-band preset import, send **3 batch packets** (`bands 0..30`, `bands 31..61`, `bands 62..63`) **before** calling commit.
   - **Step C**: Send **one** `S40_OP_PEQ_COMMIT` (`0x12`, `0 B` payload) at the end of the batch so all modified bands crossfade atomically in a single hardware pass!

---

## 6. Handling the `0.45 * Fs` Nyquist Auto-Bypass in the App UI

In `s40_hw_eq_direct.c`, `S40_PEQ_NYQUIST_GUARD_RATIO = 0.45f` protects biquad bilinear warping near Nyquist:

| Active Codec / Transport | `sample_rate_hz` (`Fs`) | Active Passband Ceiling (`0.45 * Fs`) | Behavior of Bands with `freq_hz >= 0.45 * Fs` |
| :--- | :---: | :---: | :--- |
| **Classic A2DP — LDAC (`96 kHz`)** | `96,000 Hz` | **`43,200 Hz`** | Ultrasonic Hi-Res air bands (`20 kHz .. 43.1 kHz`) **100% active** in `JL_EQ`! |
| **Classic A2DP — LDAC (`88.2 kHz`)** | `88,200 Hz` | **`39,690 Hz`** | Bands `< 39.69 kHz` active; `>= 39.69 kHz` unity-bypassed |
| **LE Audio (`2-CIS` / `2-BIS`), AAC, USB-C `UAC`** | `48,000 Hz` | **`21,600 Hz`** | Bands `>= 21,600 Hz` (e.g. a `30 kHz` LDAC air shelf) **auto-bypassed to `[1,0,0,0,0]`** in hardware while **retaining the user's band definition in RAM**! |
| **Classic A2DP — SBC / AAC (`44.1 kHz`)** | `44,100 Hz` | **`19,845 Hz`** | Bands `>= 19,845 Hz` auto-bypassed cleanly |

### Required App Graph UX
- Subscribe to `S40_EVT_AUDIO_MODE_CHANGED` (`0x04` on `0003`) and read `sample_rate_hz` from `GET_DEVICE_STATE` (`0x01`).
- Extend the EQ X-axis logarithmic scale to `10 Hz .. 45 kHz` when `sample_rate_hz > 48000` (or provide a `20 kHz / 45 kHz` zoom toggle).
- Whenever `freq_hz >= 0.45f * sample_rate_hz`, **do NOT delete or clamp the user's band**:
  1. Exclude that band from the active solid FR curve and from `compute_auto_preamp()` (since firmware bypasses it to unity `0 dB` at `48 kHz`!).
  2. Shade the region `[0.45 * Fs .. Fs/2]` on the graph with a subtle vertical boundary line labeled `"Nyquist Guard (21.6 kHz @ 48 kHz)"` and render any band handles inside that zone as dimmed/hollow pills with tooltip: *"Auto-bypassed at 48 kHz; automatically re-activates on 96 kHz LDAC."*

---

## 7. Hybrid ANC, Transparency & Physical `PB01` Button Synchronization

### 7.1 Clean Enum Mapping (No Inverted Depth Wire Values!)

> [!WARNING]
> **Critical Difference vs. Stock S40 (`huylo::AncDepthLevel` in `types.hpp:115`)**:
> Stock S40 `v1.0.3.0` (`F2/F3` config `0x000B`) inverted depth on the wire (`0x00 = High`, `0x02 = Low`) and lacked Wind Noise support in Adaptive mode. **`s40-firmware` uses intuitive ascending enums (`1 = Mild`, `2 = Moderate`, `3 = Deep`) and orthogonal Wind-Noise suppression**:

| Parameter | `s40-firmware` Wire Value (`s40_audio_eq.h`) | Hardware `JL_ANC` (`0x00F10500`) Action |
| :--- | :--- | :--- |
| **`mode = S40_ANC_OFF`** | `0` | Powers down FF/FB/Trans IIR paths (`fade_gain = 0x0000`) |
| **`mode = S40_ANC_ON`** | `1` | Factory calibrated Stereo Hybrid `FF + FB + CMP` (`375 kHz`, `ANCIF` `0x1FE000` + `ANCIF1` `0x1FE100`) |
| **`mode = S40_ANC_TRANSPARENCY`** | `2` | Stereo `TRANS` IIR (`gain_sign = 0x44`, natural passthrough) |
| **`mode = S40_ANC_ADAPTIVE`** | `3` | Hardware `ENV_ADAPTIVE_GAIN_LITE` dynamic ambient depth scaling |
| **`depth = S40_ANC_DEPTH_MILD`** | `1` | `Q14 = 0x1000` (`4096` = `-12.04 dB` ANC attenuation depth) |
| **`depth = S40_ANC_DEPTH_MODERATE`** | `2` | `Q14 = 0x2000` (`8192` = `-6.02 dB` ANC attenuation depth) |
| **`depth = S40_ANC_DEPTH_DEEP`** | `3` | `Q14 = 0x4000` (`16384` = `0.00 dB` full factory Hybrid ANC depth) |
| **`wind_cancel`** | `0` or `1` | Attenuates low-frequency exterior FF mic (`ADC0/ADC1`) wind buffeting while keeping in-cup FB (`ADC3/ADC4`) stable |

*(Note: `SET_ANC_MODE` `0x02` always validates `1 <= depth <= 3`. When sending `S40_ANC_OFF (0)` or `S40_ANC_TRANSPARENCY (2)`, pass the last selected `depth` `1..3` — never `0` — so firmware caches the user's preferred depth for the next `PB01` button press!)*

### 7.2 Optimistic UI & Physical `PB01` (`3.0 kΩ`) Button Sync Rules

1. **Optimistic App Taps**:
   - When the user taps an ANC mode pill (`Off` / `ANC` / `Transparency` / `Adaptive`), depth chip (`Mild` / `Moderate` / `Deep`), or `Wind Reduction` switch in the app:
     1. Immediately transition the UI pill state and record `pending_anc_seq = next_seq`.
     2. Send `S40_OP_SET_ANC_MODE (0x02)` `[mode, depth, wind]`.
     3. On `0x82` `STATUS_OK`, clear `pending_anc_seq`. On timeout or error (`status != 0`), roll back the UI pill to the last confirmed state and surface a non-intrusive toast.
2. **Physical `[ANC]` Button Sync via `0003` (`S40_EVT_ANC_MODE_CHANGED = 0x03`)**:
   - Pressing the physical `[ANC]` button on the S40 earcup (`PB01` `3.0 kΩ` ladder step in `app_main.c:118-139`) cycles:
     $$\text{OFF (0)} \longrightarrow \text{ANC ON (1)} \longrightarrow \text{TRANSPARENCY (2)} \longrightarrow \text{ADAPTIVE (3)} \longrightarrow \text{OFF (0)}$$
     preserving the cached `depth` (`1..3`) and `wind_cancel` (`0|1`), and immediately pushes **`0x7F` `S40_EVT_ANC_MODE_CHANGED` (`[0x03, next_mode, depth, wind]`)** on characteristic `...0003`.
   - Upon receiving `S40_EVT_ANC_MODE_CHANGED`, update `DeviceState` immediately (and cancel/supersede any older optimistic state) so the app UI animates in `< 25 ms` when the user presses the physical headphone button!

# 1% Battery Telemetry, Smart Lay-Flat Deep Sleep (`P11` + `WOM`) & 3D Head Gestures

**Authoritative Firmware Sources**:
- [`../bsp/include/s40/bsp/board_pins.h`](../bsp/include/s40/bsp/board_pins.h)
- [`../drivers/include/s40/drivers/icm42607p.h`](../drivers/include/s40/drivers/icm42607p.h) & [`../drivers/src/icm42607p_core.c`](../drivers/src/icm42607p_core.c)
- [`../dsp/include/s40/dsp/head_gestures.h`](../dsp/include/s40/dsp/head_gestures.h) & [`../dsp/src/head_gestures.c`](../dsp/src/head_gestures.c)
- [`../services/include/s40/services/battery.h`](../services/include/s40/services/battery.h) & [`../services/src/battery.c`](../services/src/battery.c)
- [`../services/include/s40/services/smart_sleep.h`](../services/include/s40/services/smart_sleep.h) & [`../services/src/smart_sleep.c`](../services/src/smart_sleep.c)
- [`../platform/br50/p11/p11_wom_isr.c`](../platform/br50/p11/p11_wom_isr.c) & [`../platform/br50/p11/p11_loader.c`](../platform/br50/p11/p11_loader.c)

---

## 1. True 1% Battery Telemetry & Playtime Estimation

### 1.1 On-Chip 4-Stage Sensing & Compensation Pipeline (`services/src/battery.c`)

Haylou S40 (`JL7083F6`) has no external I2C fuel-gauge IC, and stock firmware (`v1.0.3.0`) artificially quantized reporting into coarse `10%` jumps. `s40-firmware` unlocks smooth, monotonic **`1%` (`0..100%`) + millivolt (`mV`)** telemetry:

1. **Ratiometric Bandgap SARADC + 8-Sample Trimmed Mean**:
   - Samples `10-bit` `AD_CH_PMU_VBAT` (`1/4 * VBAT`) against internal eFuse-trimmed `MBG08` (`800 mV`) reference every `1,000 ms`, discarding `min` and `max` outliers across an 8-sample window to reject `3-DH5` / `LE 2M` RF burst droop.
2. **State-Aware Dynamic Load IR-Sag & Charge Polarization Compensation**:
   - **Discharging**: Computes $V_{\text{OCV}} = V_{\text{BAT}} + I_{\text{load}} \cdot R_{\text{int}}$, summing active subsystem draws (`Idle = 8 mA`, `AAC/SBC/LC3 = 16 mA`, `96 kHz LDAC = +12 mA`, `Hybrid ANC = +10 mA`) across `R_int = 180 mΩ` (`225 mΩ` below the `3460 mV` knee) — **preventing fake 3–5% battery drops when toggling LDAC or ANC!**
   - **Charging (`VBUS` present)**: Subtracts `28 mV` polarization rise (tapering above `4110 mV` CV entry; latching `100%` `full` at `>= 4155 mV`). *Hardware safety note*: S40 charges its pouch cell via a dedicated PCB charger IC while `JL7083F6`'s internal `VPWR` charger is locked `<= 20 mA / 4.20 V` (`S40_CHARGER_MAX_MA`).
3. **12-Point Calibrated S40 LiPo Curve (`k_s40_lipo_curve` from `v1.0.3.0` `app.bin+0xAD700`)**:

| SoC (`%`) | `0%` | `5%` | `10%` | `20%` | `30%` | `40%` | `50%` | `60%` | `70%` | `80%` | `90%` | `100%` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`V_OCV` (`mV`)** | `3100` | `3200` | `3400` | `3460` | `3540` | `3630` | `3710` | `3770` | `3830` | `3890` | `3940` | `4120` |

4. **Direction-Locked Monotonic Hysteresis (`0.35%` = `35` centi-pct)**:
   - Reported percentage **never rebounds upward during discharge** and **never ticks downward while `VBUS` is connected**.

### 1.2 Fusing the Three Synchronized Battery Feeds in Companion Apps

On every `1%` change or `VBUS` plug/unplug transition, `s40_battery_feed_adc_sample()` pushes simultaneously to:
1. **Standard BLE Battery Service (`0x180F` / `0x2A19`)**: Powers OS-native Bluetooth battery widgets on Android, iOS/iPadOS, macOS, Windows 11, and GNOME/KDE automatically (even when our companion app is not installed or closed!).
2. **Classic HFP HF Indicator (`AT+BIEV=2,<0..100>`)**: Updates phone status-bar headset battery icons during Classic BT sessions.
3. **Custom GATT `GET_DEVICE_STATE (0x01)` & `0003` `S40_EVT_BATTERY_CHANGED (0x02)`**:
   - Delivers `[0x02, pct:u8, terminal_mv:u16_le, charging_flags:u8]` where:
     - `bit0 (0x01)`: Actively charging (`vbus_present && !full_latched`)
     - `bit1 (0x02)`: USB-C `VBUS` 5V present
     - `bit2 (0x04)`: Charge termination `100%` latched

### 1.3 Client-Side Remaining Runtime & Discharge-Rate Estimator

Because `s40-firmware` reports `1%` granularity plus exact `audio_mode` and `anc_mode`:
1. **Instantaneous Prior Model (0 Seconds After Connect)**:
   - Seed estimated playtime immediately from `battery_pct` using S40's nominal cell capacity (`C_nom ≈ 600 mAh`) divided by active mode current:
     - `AAC / LC3 + ANC Off` (`~16 mA`) → `~37.5 hr` at `100%` (`~22.5 min / 1%`)
     - `AAC / LC3 + Hybrid ANC` (`~26 mA`) → `~23.0 hr` at `100%` (`~13.8 min / 1%`)
     - `96 kHz LDAC + Hybrid ANC` (`~38 mA`) → `~15.8 hr` at `100%` (`~9.5 min / 1%`)
2. **Live Exponential Moving Average (EMA) Refinement**:
   - Once the session observes `>= 2` monotonic `1%` steps in the same `(charging == false)` state, blend (`alpha = 0.35`) the empirical `minutes_per_1pct = Δt_min / Δpct` into the prior model. Display `"78% · ~12h 20m left (LDAC + ANC)"` in `BatteryCluster.kt` / `BatteryStatusRow.swift` (`3.79 V` terminal voltage shown in an expandable diagnostics tooltip).

---

## 2. Smart Lay-Flat Deep Sleep (`P11` + `ICM-42607-P` Hardware `WOM`)

### 2.1 How the 4 Power Tiers Affect BLE Connectivity

`services/src/smart_sleep.c` continuously evaluates `ICM-42607-P` (`WHO_AM_I == 0x60` on `PB03`/`PB02` @ `0x69`, powered by `PC01` `2.8 V`) in S40's earcup frame (`-X = Up`, `-Y = Forward`, `-Z = Right`):
- **Desk Lay-Flat Gate**: $|a_{\text{right}}| > 0.75\,g$ and $|a_{\text{up}}| < 0.35\,g$ (earcups swiveled flat on desk).
- **Headphone Stand Micro-Stillness Gate**: 3-axis acceleration variance $\sigma_x^2 + \sigma_y^2 + \sigma_z^2 < (8\,\text{mg})^2$ over a `2.0 s` (`25`-sample) window (rejects human breathing/pulse sway when worn quietly!).

| `s40_power_tier_t` | Wire ID | Entry Trigger (Defaults) | SoC & IMU Hardware State | Est. Current | BLE GATT Link Status |
| :--- | :---: | :--- | :--- | :---: | :--- |
| **`S40_PWR_ACTIVE`** | `0` | Audio playing, call active, or head motion | `MSYS` active; IMU in `100 Hz` (`Nod`/`Shake`) or `400 Hz` (`Double-Tap`) LN FIFO | `6.5 – 38 mA` | **Connected** (`7.5–45 ms` CI) |
| **`S40_PWR_LIGHT_IDLE`** | `1` | Audio paused & quiet `>= min(10s, idle_sec/4)` | BT Sniff + BLE long CI; IMU drops Gyro OFF -> `12.5 Hz` LP Accel (`~9.5 µA`) | `140 – 260 µA` | **Connected** (`100–400 ms` CI) |
| **`S40_PWR_LAYFLAT_STANDBY`** | `2` | Unworn lay-flat / stand stillness `>= idle_to_standby_sec` (`60 s`) | `MSYS` warm `powerdown`; IMU armed in `12.5 Hz` `MREG1` Hardware `WOM` (`62 mg`) | `45 – 75 µA` | **Connected** (or slow `1.28 s` adv; `< 100 ms` instant RAM resume) |
| **`S40_PWR_P11_DEEP_SLEEP`** | `3` | Still in Tier 2 `>= layflat_to_deep_sec` (`1800 s` = `30 min`) | **`soft_poweroff`** (`MSYS` + `2.4 GHz` BT radio **OFF**!; `lpctmu_is_sf_keep()=1`, `PORT_PROTECT(PC01, PB02, PB03)`):<br>• **3A (`INT1` wired)**: `P33` edge wake (`< 60 ms`)<br>• **3B (`INT1` NC)**: `P11` (`q32s`) in `P11_NVRAM` (`0x00F2165C`) polls `INT_STATUS2 (0x3B)` at `2 Hz` (`<= 500 ms` wake!) | **`16 – 22 µA`**<br>*(>2.5 years standby!)* | **BLE Radio Powered Off!** Reboots & reconnects in `< 500 ms` on physical pickup! |
| *(Manual Hard Power-Off)* | — | `3 s` hold on physical `PB01` Power key (`0 Ω`) | `lpctmu_is_sf_keep()=0`, `PC01` driven `LOW` (`0.0 µA` IMU draw) | **`~3.5 µA`** | **Off** until physical `PB01` button press or USB-C `VBUS` |

### 2.2 Graceful Client UX: Presenting *"Sleeping (Wake on Pickup)"* Instead of Error Banners

> [!IMPORTANT]
> **Why Tier 3 Drops BLE — And Why Apps Must Not Treat It as a Crash**:
> Keeping a connectable BLE slave link or advertising beacon alive continuously draws `~120–250 µA`. Dropping into Tier 3 `soft_poweroff` shuts off the `2.4 GHz` RF synthesizer completely while `P11` watches the `ICM-42607-P` at **`~16–22 µA`** (`10x` lower standby drain!). Consequently, when `S40_A` enters Tier 3 after sitting untouched on a desk for `30` minutes, the host OS reports a BLE disconnect (`GATT_CONN_TIMEOUT 0x08` or `HCI_ERR_REMOTE_USER_TERM 0x13`).

Implement this 3-step UX state machine in `HuyloViewModel.kt`, `HuyloDeviceStore.swift`, and `core_controller.cpp`:

1. **Classify the Disconnect**:
   - Transition UI state to **`ConnectionUiState::SleepingWakeOnPickup`** (instead of `Disconnected / Error`) whenever BLE disconnects *unexpectedly* AND **any** of the following held prior to disconnect:
     - Firmware pushed `S40_EVT_SLEEP_TIER_CHANGED (0x06)` with `tier >= 2`, **OR**
     - Last polled `GET_DEVICE_STATE.sleep_tier` was `S40_PWR_LAYFLAT_STANDBY (2)` (or `LIGHT_IDLE (1)` with `active_codec == S40_CODEC_IDLE (0)` for `>= idle_to_standby_sec`).
2. **Render a Calm, Informative Standby Card (Zero Red Error Banners)**:
   - Hero status badge: **"Sleeping · Wake on Pickup"** (moon/sensor icon, muted accent color).
   - Subtitle: *"Headphones entered ultra-low-power desk standby (~18 µA) at 78% battery. Pick them up to reconnect automatically."*
   - Keep the user's cached EQ curve and settings visible in read-only/staged mode (if the user edits EQ while the headphones are sleeping on the desk, queue the curve locally and flush automatically on pickup reconnect!).
3. **Zero-Battery Background Auto-Reconnect on Physical Pickup (`< 1.5 s` End-to-End)**:
   - **iOS / macOS (`CoreBluetooth`)**: Immediately call `centralManager.connect(peripheral, options: nil)` upon entering `SleepingWakeOnPickup`. In `CoreBluetooth`, a pending `connect()` call **never times out and consumes zero app CPU/radio** — the OS Bluetooth controller wakes the app and fires `didConnect` the instant `S40_A` boots from `P11` `WOM` pickup (`<= 500 ms`) and starts advertising `...0001`!
   - **Android**: Keep a passive `connectGatt(context, /* autoConnect = */ true, gattCallback, TRANSPORT_LE)` request open (alongside the `ACTION_ACL_CONNECTED` BroadcastReceiver already in `BluetoothTransportManager.kt`).
   - Upon reconnect, firmware also fires `S40_EVT_GESTURE_DETECTED` `[0x01, S40_GESTURE_PICKUP (4)]` if pickup reporting is enabled.

### 2.3 Recommended UI Presets for `S40_OP_SLEEP_AND_GESTURE_CFG (0x20)`

Recall that `s40_sleep_set_config()` requires **`idle_to_standby_sec >= 1`, `layflat_to_deep_sec >= 1`, and `wom_threshold_mg >= 1`** (`0` returns `S40_GATT_STATUS_ERR_INVALID_ARG = 0x06`!). Expose friendly presets alongside custom sliders:

| Preset Name | `idle_to_standby_sec` (`u16_le`) | `layflat_to_deep_sec` (`u16_le`) | `wom_threshold_mg` (`u8`) | Target User Scenario |
| :--- | :---: | :---: | :---: | :--- |
| **Balanced Desk (Default)** | `60` (`1 min`) | `1800` (`30 min`) | `62` (`~0.06 g`) | Instant `<100 ms` resume during short desk breaks; deep `~18 µA` sleep overnight |
| **Aggressive Battery Saver** | `30` (`30 s`) | `300` (`5 min`) | `50` (`~0.05 g`) | Enters `P11` deep sleep 5 minutes after taking headphones off |
| **Commute / Backpack Guard** | `120` (`2 min`) | `900` (`15 min`) | **`160` (`~0.16 g`)** | High `WOM` threshold prevents gentle train/bus vibrations from waking the headset in a bag |
| **Always Awake (Studio / Bench)** | `3600` (`60 min`) | **`65535`** (`~18.2 hr`) | `62` | Keeps BLE GATT continuously reachable during long acoustic measurement sessions (never pass `0`!) |

---

## 3. 3D Spatial Head Gestures (`Nod`, `Shake`, `Double-Tap`)

### 3.1 Deterministic Gesture Classifier Physics (`dsp/src/head_gestures.c`)

`s40-firmware` replaces JieLi's closed `SomatosensoryControl.a` with an open C11 classifier operating at `0.5 ms` internal timing precision in S40's earcup frame:

| `s40_gesture_t` | Wire ID | Enable Bit (`gestures_mask`) | Physical Motion & Veto Rules (`600 ms` Refractory Cooldown) | IMU Power Impact |
| :--- | :---: | :---: | :--- | :--- |
| **`S40_GESTURE_NOD`** | `1` | `0x01` (`bit 0`) | Bipolar pitch pulse (`> +90 deg/s` ↔ `< -90 deg/s`) completing within `150..700 ms`, with yaw & roll peaks strictly `< 55%` of pitch peak. | `100 Hz` 6-axis LN (`~0.55 mA` only in Tier 0 Active; `0 mA` extra in Tier 1–3!) |
| **`S40_GESTURE_SHAKE`** | `2` | `0x02` (`bit 1`) | Alternating yaw reversals (`>= 2` sign reversals `> 100 deg/s` = `>= 3` lobes) within `180..850 ms`, pitch & roll `< 55%` of yaw. **Cleanly rejects single one-way head turns!** | Shares `100 Hz` 6-axis LN stream |
| **`S40_GESTURE_DOUBLE_TAP`** | `3` | `0x04` (`bit 2`) | High-pass filtered `-Z` earcup-shell normal jerk pair (`> 1.80 g` peak, `< 35 ms` crisp impulse width rejecting footsteps/shoves, `90..380 ms` inter-tap gap, `< 160 deg/s` gyro veto). | Bumps Tier 0 ODR to `400 Hz` LN |
| **`S40_GESTURE_PICKUP`** | `4` | `0x08` (`bit 3`) | Hardware `WOM` wakeup transition from Tier 2 / Tier 3 standby back to Tier 0 Active. | Zero extra cost (`9.5 µA` LP Accel) |

### 3.2 Interactive Gesture Training UX & Host Action Mapping

1. **Live Gesture Test & Calibration Card (`GestureSettingsView.swift` / `ControlScreen.kt`)**:
   - Include an interactive **"Try Gestures Live"** card that listens to `0003` **`S40_EVT_GESTURE_DETECTED` (`0x01`, payload `[0x01, gesture_id]`)**.
   - When `gesture_id` (`1 = Nod`, `2 = Shake`, `3 = Double-Tap`) arrives:
     - Trigger tactile haptic feedback (`UIImpactFeedbackGenerator(.medium)` on iOS, `HapticFeedbackConstants.CONFIRM` on Android) + a 3D animated head/earcup ring pulse showing the exact recognized gesture!
     - Coaching copy for users:
       - *Nod*: "Tip your chin down and back up briskly (like saying Yes)."
       - *Shake*: "Turn left-right-left smoothly (single look-turns are ignored so you can look around freely)."
       - *Shell Double-Tap*: "Tap the center of the right outer earcup twice crisply with one fingertip."
2. **Action Mapping Architecture**:
   - Because `s40-firmware` emits every detected gesture on `0003` (`S40_EVT_GESTURE_DETECTED`), companion apps can bind user-customizable actions per context:
     - **Incoming Call / Notification Context**: `Nod (1)` → *Answer Call / Read Notification*; `Shake (2)` → *Reject / Dismiss Call* (`TelecomManager.acceptRingingCall()` on Android; HFP `ATA`/`AT+CHUP` on firmware).
     - **Media Playback Context**: `Double-Tap (3)` → *Play / Pause*, *Next Track*, *Cycle ANC Mode* (`SET_ANC_MODE 0x02`), or *Spoken Battery Readout*.
   - When the user disables all three active gestures (`gestures_mask = 0x08` Pickup-only or `0x00`), firmware automatically drops Tier 0 IMU from `100/400 Hz` 6-axis Gyro+Accel (`~0.55 mA`) down to `12.5 Hz` Gyro-OFF LP Accel (`~9.5 µA`), saving `~0.54 mA` continuously during music playback!

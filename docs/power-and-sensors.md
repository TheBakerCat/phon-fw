# Power, Battery & IMU

## 1% battery sensing (`services/src/battery.c`)

Haylou S40 has no external I2C fuel gauge; the SoC reads its ~650 mAh LiPo cell directly through the 10-bit PMU SARADC (`1/4 * VBAT` against the eFuse-trimmed `800 mV` `MBG08` bandgap). Stock firmware quantized that into 10% steps.

`phon-fw` computes smooth 1% (`0..100%`) plus millivolt telemetry in four steps:

1. **Trimmed oversampling:** 8-sample ring sampled every 1 s, dropping min and max samples to reject RF burst voltage droop.
2. **Load IR-sag and charge polarization compensation:**
   - **Discharging:** estimates open-circuit voltage `V_OCV = V_BAT + I_load * R_int`, using active subsystem current (`Idle 8 mA`, `Audio 14 mA`, `LDAC +11 mA`, `HFP 18 mA`, `ANC +10 mA`, `Transparency +8 mA`, `IMU +1 mA`) across a 3-zone internal resistance model (`170 mΩ` high SoC, `195 mΩ` mid, `235 mΩ` low). This avoids fake 3–5% drops when toggling ANC or LDAC.
   - **Charging (`VBUS` present):** subtracts charge polarization (`220 mV` nominal, dynamically calibrated in `100..380 mV` on plug/unplug and tapering above `4125 mV` CV entry, latching 100% full at `>= 4172 mV` and `>= 98.5%`). Slew-rate limiting prevents jumps when plugging or unplugging USB-C.
3. **12-point S40 LiPo curve (`boards/phon_s40/src/phon_s40_board.c`):**

   | SoC | 0% | 5% | 10% | 20% | 30% | 40% | 50% | 60% | 70% | 80% | 90% | 100% |
   | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
   | `V_OCV` (mV) | 3100 | 3200 | 3400 | 3460 | 3540 | 3630 | 3710 | 3770 | 3830 | 3890 | 3940 | 4120 |

4. **Direction-locked hysteresis (`0.35%`):** reported SoC never ticks upward while discharging and never ticks downward while charging.

Every 1% change or VBUS transition updates all three feeds together:
- BLE Battery Service (`0x180F` / `0x2A19`) for OS battery widgets.
- Classic HFP `AT+BIEV=2,<pct>` for phone status bars.
- Custom GATT `GET_DEVICE_STATE` (`0x01`) and `PHON_EVT_BATTERY_CHANGED` (`0x02`, carrying `[pct, terminal_mv:u16, charging_flags]`).

Low-battery cues fire once when crossing 15% and 5%.

## Power tiers and P11 motion wake (`services/src/smart_sleep.c`)

`smart_sleep` tracks audio state and the `ICM-42607-P` IMU (`0x69` on `PB03`/`PB02`, powered by `PC01` 2.8 V) in the S40 earcup frame (`-X = Up`, `-Y = Forward`, `-Z = Right`):

- **Lay-flat check:** `|a_right| > 0.75 g` and `|a_up| < 0.35 g` (cups swiveled flat on a desk).
- **Stand stillness check:** 3-axis acceleration variance `< (8 mg)^2` over a 2 s window (rejects breathing/pulse motion while worn).

| Tier | Wire ID | Trigger (defaults) | Hardware state | BLE status |
| :--- | :---: | :--- | :--- | :--- |
| Active | `0` | Audio, call, or head motion | Normal active clocks; IMU at 100 Hz (or 400 Hz if double-tap enabled) | Connected |
| Light idle | `1` | Audio paused & quiet (`min(10 s, idle_sec/4)`) | 24 MHz HSB governor, WFI idle, BT Sniff, IMU gyro off (12.5 Hz LP accel ~9.5 µA) | Connected (longer CI) |
| Lay-flat standby | `2` | Unworn stillness `>= idle_to_standby_sec` (`60 s`) | IMU armed in 12.5 Hz `MREG1` hardware Wake-on-Motion (`62 mg`) | Connected / slow adv |
| Deep sleep | `3` | Still in Tier 2 `>= layflat_to_deep_sec` (`1800 s`) | `soft_poweroff` (MSYS + BT radio off, `PC01/PB02/PB03` protected); `P11` wakes on `INT1` or 2 Hz I2C `INT_STATUS2` poll (`~16–22 µA`, `< 500 ms` pickup wake) | Radio off; reconnects on pickup |
| Manual power-off | — | 3 s hold on `Power` (`PB01`) | `PC01` low (IMU unpowered, `~3.5 µA`) | Off until button or USB-C |

Note on BR50 hardware `pdown`: dual-core hardware `low_power_system_down` is intentionally disabled in `sdk_sys_cfg.c` (`phon_app_lp_idle_query() -> 0`) because CPU0 holding `lockset` while waiting for CPU1 to enter WFI can AB-BA deadlock into an 8 s watchdog reset. The 24 MHz governor, dual-core WFI idle, BT Sniff, IMU standby, and Tier-3 `soft_poweroff` all remain active.

### Client handling of Tier-3 deep sleep

Entering Tier 3 shuts off the 2.4 GHz radio, so the host OS sees a BLE disconnect. If the last `PHON_EVT_SLEEP_TIER_CHANGED` (`0x06`) or `GET_DEVICE_STATE` reported `tier >= 2`, apps should show a passive *"Sleeping — pick up to wake"* state instead of an error banner and queue a passive reconnect (`centralManager.connect()` on CoreBluetooth, `autoConnect = true` on Android).

When configuring timers via `SLEEP_AND_GESTURE_CFG` (`0x20`), `idle_to_standby_sec`, `layflat_to_deep_sec`, and `wom_threshold_mg` must all be `>= 1` (`0` is rejected with `ERR_INVALID_ARG`). To keep a unit awake on a test bench, set `layflat_to_deep_sec = 65535`.

## Head and shell gestures (`dsp/src/head_gestures.c`)

All gestures have a 600 ms refractory cooldown and emit `PHON_EVT_GESTURE_DETECTED` (`0x01`, payload `[0x01, gesture_id]`) on `TELEM`:

| Gesture | Wire ID | Enable bit | Detection criteria |
| :--- | :---: | :---: | :--- |
| Nod | `1` | `0x01` | Bipolar pitch pulse (`> +90 deg/s` / `< -90 deg/s`) within 150–700 ms; yaw & roll `< 55%` of pitch |
| Shake | `2` | `0x02` | `>= 2` yaw reversals (`> 100 deg/s`) within 180–850 ms; pitch & roll `< 55%` of yaw (ignores single head turns) |
| Shell double-tap | `3` | `0x04` | Two crisp `-Z` normal impulses (`> 1.8 g`, `< 35 ms` width, 90–380 ms apart, `< 160 deg/s` gyro veto); bumps active IMU rate to 400 Hz |
| Pickup | `4` | `0x08` | Hardware WOM wake from Tier 2 / Tier 3 back to Active |

Disabling Nod, Shake, and Double-Tap (`gestures_mask = 0x08` or `0x00`) keeps the gyroscope off even during playback (`~9.5 µA` vs `~0.55 mA`).

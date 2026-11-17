# Haylou S40 Custom Firmware — Host SDK (`huylo::core`) & Companion App Integration Guide

This directory contains the authoritative **Application-Layer & Host SDK Integration Suite** for `s40-firmware` on the **Haylou S40** (`S40_A`, JieLi `JL7083F6` / `JL708N` / `br50`, dual-core `pi32v2` + `P11` coprocessor).

Every UUID, packet header, opcode, byte offset, enum constant, CRC polynomial, and state machine in these guides is verified **100% byte-for-byte** against the firmware headers in [`../include/s40/`](../include/s40/) and C11/Python sources in [`../src/`](../src/) and [`../tools/`](../tools/).

---

## 1. Architectural Shift: Stock Haylou Firmware vs. `s40-firmware`

`huylo::core` ([`../../core/include/huylo/`](../../core/include/huylo/)) and the native companion apps (`apps/android/`, `apps/ios/`, `apps/desktop/`) support **both** stock Haylou devices (20+ models over legacy RFCOMM/RCSP) and `s40-firmware` (clean-slate Zero-RCSP BLE GATT v1):

| Dimension | Legacy Stock S40 (`v1.0.3.0`) | Clean-Slate `s40-firmware` (`v1.0.0-open`) | Client Impact in `huylo::core` & Apps |
| :--- | :--- | :--- | :--- |
| **Control Transport** | Classic RFCOMM SPP `0000FD3D-...` (ch 10) + `AA BB CC ... DD EE FF` framing | **Stateless BLE GATT v1** (`4855594C-4F53-3430-0001..0004-000000000000`), `"S4"` (`0x53 0x34`) binary framing | Works identically on **iOS/iPadOS, macOS, Android, Linux, Windows, and WebBluetooth** without Apple MFi/IAP2 or sticky `_DAT_00441550+0x1b` SPP slot lockups |
| **Authentication** | JieLi `rcsp_stack.a` (`RcspAuth` challenge-response on `00001101` / `AE00`) | **Zero proprietary app-layer auth lockout**; standard Bluetooth 5.4 LE Secure Connections + **CTKD** | Single OS pairing prompt bonds BR/EDR (LDAC/HFP) and BLE (GATT + LE Audio) simultaneously |
| **Parametric EQ** | 10 fixed octave bands, integer `int8_t` dB, overwrote factory driver curve & truncated 24-bit LDAC to 16-bit (`WDRC[12]`) | **64-band IEEE-754 float PEQ per ear (L/R independent)** on `JL_EQ` (`0x00FE0C00`), 8 filter topologies, Stage 1 factory curve preserved, 24-bit (`Q23`) `LIMITER` | Full AutoEQ / Squiglink import, live 20–30 Hz batched slider dragging, independent L/R calibration, and `0.45 * Fs` Nyquist-aware plotting |
| **Audio Modes** | Toggle LDAC forced a full MCU soft-reset; no LE Audio or Auracast | **Zero-reboot runtime switching** across `Classic LDAC (96 kHz)`, `AAC/SBC`, `LE Audio Unicast (2-CIS)`, and `Auracast Sink (2-BIS + BASS 0x184F)` | Instant codec/mode picker + full cross-platform Auracast scanner, QR URI parser, and 16-byte `Broadcast_Code` entry |
| **Battery Telemetry** | Coarse 10% steps (`battery_level.c` gate) | **1% resolution (`0..100%`) + calibrated `VBAT` (`mV`)** with dynamic ANC/LDAC IR-sag compensation | Live `1%` + `mV` telemetry over SIG BAS `0x180F` (`0x2A19`), Custom GATT `0003`, and HFP `AT+BIEV=2` |
| **Standby & IMU** | `ICM-42607-P` locked exclusively to Spatial Audio; manual power-off only | **4-Tier Smart Lay-Flat Deep Sleep** (`~16–22 µA` `P11` + `WOM`, `<500 ms` pickup wake) + **3D Head Gestures** (`Nod`, `Shake`, `Double-Tap`) | Graceful *"Sleeping — Pick Up to Wake"* app state instead of disconnect error banners; live gesture training UI |
| **Firmware OTA** | `3m 45s` (`~4.3 KB/s`) RCSP stop-and-wait over SPP `00001101` (`.ufw`) | **~10–16 second** sliding-window BLE GATT OTA on `0004` (`MTU 517` + `DLE 251 B` + `2M PHY`, `.s40ota` + `SHA-256` + `ECDSA P-256`) + **15 s Tentative Boot Rollback** | Fast `.s40ota` streaming engine, automatic XIP-safe `0x00*32` rollback on boot failure, and `0x1F4000` remote crash symbolication |

---

## 2. How `huylo::core` & Platform Apps Cooperate with `s40-firmware`

```mermaid
flowchart TB
    subgraph Apps["Native Companion Apps (apps/)"]
        AND["Android (Kotlin / Compose)\nBluetoothGatt + BluetoothLeBroadcastAssistant"]
        IOS["iOS & macOS (Swift / SwiftUI)\nCoreBluetooth (CBPeripheral + writeWithoutResponse)"]
        DSK["Desktop (C++20)\nCoreBluetooth / BlueZ D-Bus / WinRT GattSession"]
    end

    subgraph Core["Shared Host SDK — huylo::core (C++20 & C99 ABI)"]
        CAPI["C99 FFI Boundary (core/include/huylo/c_api.h)\nJNI / Swift CHuylo / Desktop Direct Link"]
        CLIENT["HuyloClient & Protocol Session Router"]
        LEG["Legacy Haylou Driver\nRFCOMM FD3D (AA BB CC) + RCSP OTA (00001101)"]
        S40DRV["S40CustomGattDriver (BLE GATT v1)\n'S4' Framing + 64-Band Float PEQ + .s40ota Windowing"]
        ITRANS["ITransport / CallbackTransport\n(core/include/huylo/transport.hpp)"]
    end

    subgraph FW["Haylou S40 Custom Firmware (s40-firmware/)"]
        GATT["s40_gatt_server.c\n0001 Service | 0002 Cmd/Rsp | 0003 Notify | 0004 OTA"]
        SUB["Subsystems\ns40_hw_eq_direct | s40_anc_controller | s40_bt_manager\ns40_le_audio_auracast | s40_smart_sleep | s40_dualbank_ota"]
    end

    AND --> CAPI
    IOS --> CAPI
    DSK --> CLIENT
    CAPI --> CLIENT
    CLIENT --> LEG
    CLIENT --> S40DRV
    LEG --> ITRANS
    S40DRV --> ITRANS
    ITRANS <-->|"BLE 2M PHY / MTU 517 / DLE 251B"| GATT
    GATT --> SUB
```

### Extending `huylo::core` Without Breaking Legacy Haylou Models

1. **Dual-Driver Coexistence in `TransportChannel` ([`../../core/include/huylo/transport.hpp`](../../core/include/huylo/transport.hpp))**:
   - Keep `TransportChannel::HaylouControlRfcomm (0)`, `JieliRcspSpp (1)`, and `JieliRcspBle (2)` intact for stock firmware (`v1.0.3.0` and all 20+ Haylou TWS/Over-Ear models in [`../../core/include/huylo/device_registry.hpp`](../../core/include/huylo/device_registry.hpp)).
   - Add three BLE GATT logical channels for `S40CustomGattDriver`:
     - `S40GattCmdRsp = 3` → Characteristic `4855594C-4F53-3430-0002-000000000000` (`Write` / `Notify` request-response frames)
     - `S40GattTelemetry = 4` → Characteristic `4855594C-4F53-3430-0003-000000000000` (`Notify` unsolicited `0x7F` events)
     - `S40GattOtaStream = 5` → Characteristic `4855594C-4F53-3430-0004-000000000000` (`WriteWithoutResponse` raw `.s40ota` chunks)
   - Note: `CallbackTransport::ch_connected_` in `transport.hpp` currently sizes its boolean array to `3` (`bool ch_connected_[3]`); widen it to `6` when adding channels `3..5` and widen the `C` enum `huylo_channel_t` in [`../../core/include/huylo/c_api.h`](../../core/include/huylo/c_api.h) identically.

2. **Automatic Firmware Dialect Detection at Discovery / Connect Time**:
   - **Running `s40-firmware`**: Advertises 128-bit Service UUID `4855594C-4F53-3430-0001-000000000000` (`"HUYLOS40"`) in BLE advertising data and exposes `0001..0004` in its GATT table (zero Classic SPP `FD3D` or `00001101` SDP records). Route session to **`S40CustomGattDriver`**.
   - **Running Stock S40 (`v1.0.3.0`)**: Advertises Haylou Manufacturer ID `0x534C` (`pType = 0x01`, `pId = 0x22`) and exposes Classic SPP `0000FD3D-...` (plus `00001101-...` for initial `.ufw` cross-flashing into `s40-firmware`). Route session to legacy **`HuyloClient`** RFCOMM + `run_rcsp_ota(s40_custom_ufw)` to cross-flash onto `s40-firmware`!

3. **Platform Transport Touchpoints in `apps/`**:
   - **Android ([`../../apps/android/app/src/main/java/com/huylo/android/bluetooth/BluetoothTransportManager.kt`](../../apps/android/app/src/main/java/com/huylo/android/bluetooth/BluetoothTransportManager.kt))**: Add a `ScanFilter.Builder().setServiceUuid(ParcelUuid.fromString("4855594C-4F53-3430-0001-000000000000")).build()` scan branch alongside the `0x534C` manufacturer filter, open `device.connectGatt(context, false, gattCallback, BluetoothDevice.TRANSPORT_LE)`, call `gatt.requestMtu(517)` + `gatt.requestConnectionPriority(CONNECTION_PRIORITY_HIGH)` during PEQ/OTA bursts, and bridge `0002`/`0003`/`0004` into `HuyloNativeBridge`.
   - **iOS & macOS ([`../../apps/ios/Sources/HuyloKit/Transport/CoreBluetoothTransport.swift`](../../apps/ios/Sources/HuyloKit/Transport/CoreBluetoothTransport.swift))**: Add `CBUUID(string: "4855594C-4F53-3430-0001-000000000000")` to `targetServices` in `didConnect`, bind `0002` (cmd/rsp + `setNotifyValue(true)`), `0003` (telemetry + `setNotifyValue(true)`), and `0004` (`CBCharacteristicWriteType.withoutResponse` paced with `peripheralIsReady(toSendWriteWithoutResponse:)`).
   - **Desktop ([`../../apps/desktop/src/platform/platform_bridge.hpp`](../../apps/desktop/src/platform/platform_bridge.hpp))**: Add a `IGattClientSession` interface implemented via `CoreBluetooth` (`platform_macos.mm`), `BlueZ` `org.bluez.GattCharacteristic1` (`AcquireWrite` / `AcquireNotify` fd fast-path in `platform_linux.cpp`), and `Windows.Devices.Bluetooth.GenericAttributeProfile` (`GattSession.MaxPduSize` in `platform_windows.cpp`).

---

## 3. Recommended Reading Order & Document Map

Read these specifications in order when implementing `S40CustomGattDriver` and companion UI screens:

| # | Document | Primary Firmware Header(s) | What You Will Implement |
| :---: | :--- | :--- | :--- |
| **1** | **[`GATT_PROTOCOL_SPEC.md`](GATT_PROTOCOL_SPEC.md)** | [`s40_gatt_proto.h`](../include/s40/s40_gatt_proto.h) | BLE advertising & discovery, GATT UUIDs & ATT handles (`0001..0004`, `0x180F`, `0x180A`, `0x184F`), `MTU 517` / `DLE 251 B` / `2M PHY` / `CTKD` OS quirks, `"S4"` v1 binary framing (`CRC-16/CCITT-FALSE`), correlation/retry rules, and **complete byte-by-byte tables for every opcode (`0x01..0x35`), status (`0x00..0x09`), and event (`0x01..0x07`)**. |
| **2** | **[`AUDIO_PEQ_AND_ANC_COOPERATION.md`](AUDIO_PEQ_AND_ANC_COOPERATION.md)** | [`s40_audio_eq.h`](../include/s40/s40_audio_eq.h) | Stage 1 (12-band factory acoustic curve) vs. Stage 2 (64-band L/R float PEQ) UI visualization, AutoEQ/Squiglink import, analytical auto-preamp clipping prevention, `20–30 Hz` `PEQ_SET_BANDS_BATCH` + `PEQ_COMMIT` slider throttling, `0.45 * Fs` Nyquist bypass (`96 kHz` vs. `48 kHz`), and optimistic Hybrid ANC (`Off/Mild/Mod/Deep/Transparency/Adaptive` + Wind + `PB01` button sync). |
| **3** | **[`BT_MODES_LDAC_LEAUDIO_AURACAST.md`](BT_MODES_LDAC_LEAUDIO_AURACAST.md)** | [`s40_gatt_proto.h`](../include/s40/s40_gatt_proto.h) | Zero-reboot client state machine for `Classic LDAC`, `Classic AAC/SBC`, `LE Audio Unicast (2-CIS)`, and `Auracast Broadcast Sink (2-BIS)`; cooperating with Android 14+ `BluetoothLeBroadcastAssistant` (`BASS 0x184F`) vs. driving full Auracast scan/join/16-byte `Broadcast_Code` & `BLUETOOTH:UUID:184F;...` QR URI parsing on iOS, macOS, Windows, Linux, and older Android. |
| **4** | **[`IMU_GESTURES_SMART_SLEEP_AND_BATTERY.md`](IMU_GESTURES_SMART_SLEEP_AND_BATTERY.md)** | [`s40_imu_p11.h`](../include/s40/s40_imu_p11.h), [`s40_board.h`](../include/s40/s40_board.h) | `1%` + `mV` battery widget & discharge-rate estimator (`3100..4120 mV` 12-pt curve + IR sag compensation), handling Tier 3 Smart `soft_poweroff` (`~16–22 µA`, `<500 ms` pickup wake) gracefully in UI without error banners, recommended timer/WOM presets, and live 3D Head Gesture (`Nod`, `Shake`, `Double-Tap`) training & host action mapping. |
| **5** | **[`OTA_DFU_AND_DIAGNOSTICS_GUIDE.md`](OTA_DFU_AND_DIAGNOSTICS_GUIDE.md)** | [`s40_ota_rescue.h`](../include/s40/s40_ota_rescue.h), [`s40_config.h`](../include/s40/s40_config.h) | Parsing `.s40ota` (`128 B` signed header + passive-bank ciphertext), `OTA_BEGIN`, 4 KB sliding-window `WriteWithoutResponse` streaming on `0004`, `OTA_FINALIZE`, post-reboot reconnect within the 15-second `tentative_boot` window, XIP-safe `0x00*32` rollback UX, decoding `0x1F4000` `pi32v2` crash dumps (`READ_CRASH_DUMP`), and USB-C `CDC` / `HID` / `[ANC]+VBUS` MaskROM recovery. |

---

## 4. Non-Negotiable Privacy & Engineering Invariants for Client Code

1. **Zero PII Everywhere**: Never log, persist, or render raw Bluetooth MAC addresses (`XX:XX:XX:XX:XX:XX` placeholder only; see `kRedactedMacPlaceholder` in [`../../core/include/huylo/types.hpp`](../../core/include/huylo/types.hpp)), USB serials, phone models, or host filesystem usernames in telemetry, crash reports, or UI labels.
2. **Two Distinct 16-Bit CRCs — Do Not Confuse Them**:
   - **Live GATT Packet Framing (`0002` & `0003`)**: Uses **`CRC-16/CCITT-FALSE`** (`poly = 0x1021`, **`init = 0xFFFF`**, `xorout = 0x0000`, serialized **little-endian**) matching `s40_crc16_ccitt()` in [`../include/s40/s40_gatt_proto.h`](../include/s40/s40_gatt_proto.h).
   - **Flash Containers (`.s40ota`, `OTA_BEGIN.expected_crc16`, `h1000`, `0x1F4000` crash dumps)**: Uses **`CRC-16/XMODEM`** (`poly = 0x1021`, **`init = 0x0000`**, `xorout = 0x0000`, serialized **little-endian**) matching `s40_crc16_xmodem()` in [`../include/s40/s40_ota_rescue.h`](../include/s40/s40_ota_rescue.h).
3. **Little-Endian Wire Discipline**: All multi-byte integers (`u16_le`, `u32_le`, `u64_le`) and IEEE-754 single-precision floats (`f32_le`) in GATT v1 frames and `.s40ota` headers are **little-endian** — with the sole cryptographic standard exception of raw NIST P-256 ECDSA coordinates/signatures (`r || s` and `Qx || Qy`, which are 32-byte big-endian integers per FIPS 186-4 / RFC 6979).

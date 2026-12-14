# Bluetooth, LE Audio & Auracast

`phon-fw` drops JieLi's `rcsp_stack.a` and Classic SPP control (`TCFG_BT_SUPPORT_SPP = 0`). All control and OTA run over BLE GATT (`deps/phon-proto/docs/PROTOCOL.md`), while audio switches at runtime between Classic A2DP, LE Audio Unicast, and Auracast Broadcast.

## BLE advertising, CTKD, and discovery

The custom GATT service (`50484F4E-5334-3000-0001-000000000000`) is advertised at 100 ms intervals alongside LE Audio Extended Advertising (`0x184E` ASCS / `0x184F` BASS).

### Why AD Flags is `0x02`, not `0x06`

`ADV_IND` sets `Flags = 0x02` (LE General Discoverable, Dual-Mode BR/EDR capable) rather than `0x06` (`BR/EDR Not Supported`). Setting `0x06` on a dual-mode headset with Cross-Transport Key Derivation (`CTKD`) causes Android 14–16 to split Classic audio and BLE into two separate Bluetooth entries instead of bonding them under one headset.

With `TCFG_BT_BLE_BREDR_SAME_ADDR = 1` and `SM_AUTHREQ_BONDING | SM_AUTHREQ_SC | SM_AUTHREQ_CT2`, a single OS pairing prompt bonds BR/EDR (A2DP/HFP) and BLE (GATT + LE Audio) together.

### ATT table and client handshake

Always resolve characteristics by UUID rather than hardcoding ATT handles — `le_audio_profile.a` registers dynamic services (`ASCS`, `PACS`, `BASS`, `VCS`, `MICS`) on the same GATT server, shifting handle numbers.

Host stacks only allow one ATT request in flight per connection, so clients should connect in order:

1. Connect BLE GATT (on Android, pass `BluetoothDevice.TRANSPORT_LE` explicitly — `TRANSPORT_AUTO` can attempt GATT over BR/EDR on dual-mode addresses).
2. On Android, call `requestMtu(517)` and wait for `onMtuChanged` *before* calling `discoverServices()`. (iOS, macOS, Linux BlueZ, and Windows WinRT negotiate MTU automatically.)
3. Discover `0001` (`CMD_RSP` `0002`, `TELEM` `0003`, `OTA_DATA` `0004`) and optionally `0x180F` (`0x2A19` Battery).
4. Enable notifications (`01 00` to CCCD `0x2902`) sequentially on `0002`, then `0003`.
5. Send `GET_DEVICE_STATE` (`0x01`) and `GET_CAPABILITIES` (`0x05`) to hydrate session state.

Platform quirks worth knowing:
- **Already-connected devices:** on iOS/macOS, an already-connected peripheral stops advertising to other apps. Call `retrieveConnectedPeripherals(withServices:)` before scanning.
- **Connection priority:** on Android, request `CONNECTION_PRIORITY_HIGH` during live PEQ dragging or OTA, and restore `CONNECTION_PRIORITY_BALANCED` when idle so 990 kbps LDAC gets enough RF airtime.
- **Intentional disconnects:** when the host disconnects with reason `0x13` (Remote User), `0x14`, `0x15`, or `0x16`, the headset stays in passive General Announcement (and removes the MAC from the Classic reconnect queue) instead of forcibly reconnecting. Targeted reconnect advertising is only used on boot, mode switch, or link-loss (`0x08`).
- **Command serialization:** keep at most 1 command in flight on `0002` at a time. Reading `0002` returns the last cached response if a notification was missed right after bonding.

## Audio modes (`SET_AUDIO_MODE` `0x03`)

Because `rcsp_stack.a`, Spatial Audio, and TWS relay are removed, enough SRAM is free to switch between audio modes at runtime without rebooting the headset or dropping BLE GATT:

| Mode | Wire ID | Behavior | Notes |
| :--- | :---: | :--- | :--- |
| Classic LDAC | `0` | Enables LDAC Sink (up to 96 kHz / 24-bit, 50 KB jitter buffer) + PEQ at 96 kHz | On Apple hosts (no LDAC), falls back cleanly to AAC. Existing AAC streams on Android/PipeWire only renegotiate LDAC on codec switch or A2DP reconnect. |
| Classic AAC / SBC | `1` | Disables LDAC SEP, runs PEQ at 48 kHz | Lower power (~11 mA less than 990 kbps LDAC) and better range in congested 2.4 GHz environments. |
| LE Audio Unicast | `2` | Pauses A2DP and activates stereo 2-CIS LC3 sink + bidirectional LC3 call/recording mic (`ASE 3`) | Low-latency LC3 playback and wideband uplink mic without classic A2DP/HFP switching. |
| Auracast Broadcast | `3` | Pauses A2DP, suspends CIS, and dedicates ISO to stereo 2-BIS broadcast reception | Also entered automatically via `AURACAST_CONTROL` (`0x04`) or Android `BASS` (`0x184F`). |

Incoming HFP or CIS voice calls preempt an active Auracast broadcast and automatically re-join the saved `Broadcast_ID` / `Broadcast_Code` once the call ends.

## Auracast scanning and joining

Most operating systems (iOS, macOS, Windows, Linux, and many Android builds) do not expose a native Auracast Broadcast Assistant UI. `phon-fw` handles both:

- **Android 14+ `BASS` (`0x184F`):** if the user joins or leaves a broadcast from Android System Settings, the headset mirrors the state change to companion apps via `PHON_EVT_AURACAST_STATE` (`0x05`).
- **Autonomous headset scanning (`0x04`):** the headset scans Extended and Periodic Advertisements (`0x1852` / `0x1851`) directly on its radio, so any OS can browse and join broadcasts over GATT:
  1. Send `0x04` `[0x01]` (`SCAN_START`).
  2. Poll `0x04` `[0x04]` (`GET_SOURCES`) every ~1 s (returns up to 8 `32 B` entries with `broadcast_id`, `rssi_dbm`, `encrypted`, and `broadcast_name[26]`).
  3. Send `0x04` `[0x03, broadcast_id:u32, encrypted:u8]` (plus 16-byte `broadcast_code` if encrypted).
  4. Send `0x04` `[0x00]` (`STOP`) to leave.

### Formatting `Broadcast_Code`

Per Bluetooth BAP, a UTF-8 passcode of `1..16` bytes is copied from index `0` and zero-padded to 16 bytes (`"MyPass"` -> `4D 79 50 61 73 73 00 ... 00`). Reject passcodes longer than 16 UTF-8 bytes before sending.

### Auracast QR code URIs

Public venues post Bluetooth SIG Broadcast Audio QR codes in this format:

```text
BLUETOOTH:UUID:184F;BN:R2F0ZSAxMiBUVg==;BI:1A2B3C;BC:V2VsY29tZTEyMw==;AS:1;;
```

- Scheme `BLUETOOTH:` (case-insensitive) with `UUID:184F;`, semicolon-delimited `KEY:VALUE` fields, terminated by `;;`.
- `BI:<hex>` — 24-bit `Broadcast_ID` (`0x000001..0xFFFFFF`), used directly in `ACT_JOIN`.
- `BN:<base64>` — optional UTF-8 broadcast name (`R2F0ZSAxMiBUVg==` -> `"Gate 12 TV"`).
- `BC:<base64>` — optional UTF-8 passcode, decoded and zero-padded to 16 bytes for `broadcast_code`.
- `AD:` (advertiser MAC) should not be logged or displayed in client UI.

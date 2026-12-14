# S40 Clean-Slate BLE GATT Protocol v1 Specification

**Authoritative Firmware Sources**:
- [`../deps/phon-proto/include/phon/proto/gatt_wire.h`](../deps/phon-proto/include/phon/proto/gatt_wire.h) *(self-contained C11/C++20 wire header — directly `#include`-able by `phon::core`)*
- [`../proto/include/s40/proto/gatt_router.h`](../proto/include/s40/proto/gatt_router.h)
- [`../proto/src/gatt_codec.c`](../proto/src/gatt_codec.c) & [`../proto/src/gatt_dispatcher.c`](../proto/src/gatt_dispatcher.c)
- [`../services/src/bt_audio_mgr.c`](../services/src/bt_audio_mgr.c), [`../platform/br50/hal_bt_radio.c`](../platform/br50/hal_bt_radio.c) & [`../platform/br50/hal_ble_gatt.c`](../platform/br50/hal_ble_gatt.c)

`phon-fw` completely removes JieLi's proprietary `rcsp_stack.a` (`0 B` linked) and disables all Classic RFCOMM/SPP SDP records (`TCFG_BT_SUPPORT_SPP = 0`), replacing them with a stateless, alignment-safe, single-frame binary protocol (**S40 GATT Protocol v1**) over Bluetooth 5.4 Low Energy.

---

## 1. BLE Advertising, Discovery & Dual-Mode Coexistence

### 1.1 Secondary Custom GATT Advertisement (`platform/br50/hal_ble_gatt.c`)

`phon-fw` advertises its custom GATT service every **`100 ms`** (`160 * 0.625 ms`, `ADV_IND`, channels `37/38/39`) alongside LE Audio Extended Advertising (`0x184E` ASCS / `0x184F` BASS):

| PDU | Total Bytes | Raw On-Air Bytes (Hex) | Decoded AD Structures |
| :--- | :---: | :--- | :--- |
| **`ADV_IND` Payload** (`k_s40_adv_data`) | `27 B` | `02 01 02 05 03 0F 18 4F 18 11 07 00 00 00 00 00 00 01 00 30 34 53 4F 4C 59 55 48` | `02 01 02` (*Flags = `0x02` LE General Discoverable, Dual-Mode BR/EDR Capable*), `05 03 0F 18 4F 18` (*16-Bit Service UUIDs: `0x180F` BAS + `0x184F` BASS*), `11 07 ...` (*128-Bit Service UUID: `50484F4E-5334-3000-0001-000000000000` little-endian*) |
| **`SCAN_RSP` Payload** (`k_s40_scan_rsp`) | `12 B` | `09 09 50 68 6F 6E 2D 53 34 30` | `Len = 0x0B (11)`, `Type = 0x09` (*Complete Local Name*), `"Phon-S40"` (`10 B` UTF-8) |

> [!IMPORTANT]
> **Why AD Type `0x01` Uses `Flags = 0x02` (`LE General Discoverable`) Instead of `0x06` (`BR/EDR Not Supported`)**:
> Setting bit 2 (`0x04 = BR_EDR_NOT_SUPPORTED`, yielding `0x06`) on a Dual-Mode `CTKD` headset causes Android 14–16 Settings to misclassify the BLE advertisement as a standalone LE-only non-audio peripheral rather than binding Classic BR/EDR (`"Phon-S40"`) + LE Audio (`0x184E` ASCS / `0x184F` BASS) + Custom GATT onto one unified Dual-Mode headset entry. **`Flags = 0x02`** keeps the headset standard-discoverable while truthfully signaling Dual-Mode BR/EDR capability. Companion apps should filter by 128-bit Service UUID `50484F4E-5334-3000-0001-000000000000` (and enumerate already-connected/bonded peripherals first).

### 1.2 Client Discovery Rules (`Stock v1.0.3.0` vs. `phon-fw`)

To seamlessly support both stock S40 units (e.g., before first cross-flash) and custom-flashed S40 units in one app:

1. **Connected / System-Paired Enumeration First** (mandatory on iOS/macOS where an already-connected peripheral stops advertising to other apps):
   - **iOS / macOS (`CoreBluetooth`)**: Call `centralManager.retrieveConnectedPeripherals(withServices: [CBUUID(string: "50484F4E-5334-3000-0001-000000000000"), CBUUID(string: "180F")])` before starting an active scan.
   - **Android**: Inspect `bluetoothManager.getConnectedDevices(BluetoothProfile.GATT)` and `adapter.bondedDevices` alongside `BluetoothLeScanner`.
   - **Windows (`WinRT`) / Linux (`BlueZ`)**: Enumerate paired `BluetoothLEDevice` / `org.bluez.Device1` objects exposing UUID `50484f4e-5334-3000-0001-000000000000`.
2. **Active BLE Scan Filters**:
   - Filter 1 (**`phon-fw`**): Service UUID `50484F4E-5334-3000-0001-000000000000` → instantiate `S40CustomGattDriver`.
   - Filter 2 (**Legacy Stock S40**): Manufacturer ID `0x534C` (`pType == 0x01`, `pId == 0x22`) → instantiate legacy RFCOMM/RCSP driver (`PhonClient`).

---

## 2. GATT Services, Characteristic UUIDs & ATT Handle Map

All custom 128-bit UUIDs share the ASCII prefix **`"PHONS40\0"`** (`48 55 59 4C - 4F 53 - 34 30`):

```text
50484F4E-5334-3000-XXXX-000000000000
^^^^^^^^ ^^^^ ^^^^ ^^^^
"PHON"   "S4" "00" 16-bit short ID (0001..0004)
```

On-air little-endian 16-byte encoding (`S40_UUID128_S40_LE(lo, hi)`):
`00 00 00 00 00 00 <lo> <hi> 30 34 53 4F 4C 59 55 48`.

### 2.1 Complete ATT Attribute Table (`k_s40_att_profile_db` in `platform/br50/hal_ble_gatt.c`)

| Service | Characteristic / Descriptor | UUID | ATT Value Handle | CCCD Handle | Properties | Purpose |
| :--- | :--- | :--- | :---: | :---: | :--- | :--- |
| **GAP** (`0x1800`) | Device Name | `0x2A00` | `0x0003` | — | `Read` (`0x02`) | UTF-8 `"Phon-S40"` (`10 B`) |
| **DIS** (`0x180A`) | Firmware Revision | `0x2A26` | `0x0007` | — | `Read` (`0x02`) | UTF-8 `"2.0.0"` (`5 B`) |
| **BAS** (`0x180F`) | Battery Level | `0x2A19` | `0x000A` | `0x000B` | `Read \| Notify` (`0x12`) | `uint8_t` `0..100` (`1%` resolution) |
| **S40 Custom** (`...0001`) | **Command / Response (`CMD_RSP`)** | `50484F4E-5334-3000-0002-000000000000` | `0x000E` | `0x000F` | `Read \| Write \| Notify` (`0x1A`) | Client writes `"PH"` v1 request frames; firmware pushes `"PH"` v1 response frames (`opcode \| 0x80`) via `Notify` (and caches `g_last_rsp` for `Read` fallback) |
| **S40 Custom** (`...0001`) | **Live Telemetry / Events (`TELEM`)** | `50484F4E-5334-3000-0003-000000000000` | `0x0011` | `0x0012` | `Read \| Notify` (`0x12`) | Firmware pushes unsolicited `"PH"` v1 event frames (`opcode = 0x7F`); `Read` returns most recent cached event frame |
| **S40 Custom** (`...0001`) | **Fast OTA Data (`OTA_DATA`)** | `50484F4E-5334-3000-0004-000000000000` | `0x0014` | — | `WriteWithoutResponse \| Write` (`0x0C`) | Raw unframed passive-bank ciphertext chunks (`1..508 B`) with 4 KB window ACKs pushed on `...0003` |
| **LE Audio** *(via `le_audio_profile.a`)* | **BASS**, **ASCS**, **PACS**, **VCS**, **MICS** | `0x184F`, `0x184E`, `0x1850`, `0x1844`, `0x184D` | Managed dynamically | Managed dynamically | Standard Bluetooth 5.4 | Co-hosted alongside `app_ble` (`S40_ATT_HDL_*` static offsets `0x0003..0x0014`) |

> [!TIP]
> Always resolve characteristics by **UUID** rather than hardcoding ATT handles (`0x000E`/`0x0011`/`0x0014`), because when `le_audio_profile.a` grafts services into the unified GATT server on real hardware, ATT handle bases shift dynamically while UUIDs never change.

---

## 3. Link-Layer Negotiation (`MTU 517`, `DLE 251 B`, `2M PHY`) & Cross-Platform `CTKD`

Immediately upon `HCI_LE_Connection_Complete` (`s40_ble_hci_cb` in `platform/br50/hal_ble_gatt.c`), `phon-fw` initiates:
- **ATT MTU Exchange**: `517` bytes (`S40_BLE_DEFAULT_ATT_MTU`, yielding `512 B` max ATT attribute value; `514 B` unsegmented write payload).
- **LE Data Length Extension (`DLE`)**: `251` octets / `2120 µs` (`S40_BLE_DLE_TX_OCTETS`, `config_btctler_le_acl_packet_length = 255` with 4-byte AES-CCM MIC).
- **LE 2M PHY**: `CONN_SET_2M_PHY` (`2 Mbps` symbol rate).
- **Cross-Transport Key Derivation (`CTKD`)**: `TCFG_BT_BLE_BREDR_SAME_ADDR = 1` (shared public `BD_ADDR` across BR/EDR and BLE), `SM_AUTHREQ_BONDING | SM_AUTHREQ_SC | SM_AUTHREQ_CT2`, `CONFIG_AES_CCM_FOR_EDR_ENABLE = 1`, and `config_le_sm_sub_sc_bridge_edr_enable = 1`.

### 3.1 OS-Specific Client Setup Checklist

| Host OS / Stack | MTU & PHY Action Required from App | `CTKD` & Connection Nuances |
| :--- | :--- | :--- |
| **Android (API 26–36+)** | **MUST call `gatt.requestMtu(517)` explicitly** inside `onConnectionStateChange(STATE_CONNECTED)` *before* calling `gatt.discoverServices()` (wait for `onMtuChanged` callback first — Android drops queued GATT ops if `discoverServices()` races `requestMtu()`!). Request `gatt.requestConnectionPriority(CONNECTION_PRIORITY_HIGH)` (`7.5–11.25 ms` CI) during live PEQ dragging or OTA, and restore `CONNECTION_PRIORITY_BALANCED` (`30–45 ms` CI) when idle so 990 kbps LDAC has maximum RF airtime. | Always pass `BluetoothDevice.TRANSPORT_LE` (`2`) to `connectGatt(ctx, false, cb, TRANSPORT_LE)`. Leaving transport `TRANSPORT_AUTO` (`0`) on a Dual-Mode `BD_ADDR` causes older Android stacks to attempt GATT over BR/EDR (`L2CAP CID 0x001F`). With `CTKD` enabled on `phon-fw`, pairing Classic audio in Settings automatically derives the BLE LTK. |
| **iOS / iPadOS (`CoreBluetooth`)** | Automatic: iOS negotiates `MTU 517` (`maximumWriteValueLength(for: .withoutResponse)` typically returns `512` or `509` on modern iPhones), `DLE 251 B`, and `2M PHY` automatically at connect time. Never hardcode chunk sizes; query `peripheral.maximumWriteValueLength(for: .withoutResponse)` dynamically! | `CoreBluetooth` exposes an opaque randomized `CBPeripheral.identifier: UUID` (never a MAC). Because `phon-fw` uses `CTKD` with `IO_CAPABILITY_NO_INPUT_NO_OUTPUT` and does not gate `0002..0004` behind encrypted-read traps when unbonded, `CoreBluetooth` connects cleanly whether the user paired Classic A2DP first or opened the app first. |
| **macOS (`CoreBluetooth`)** | Automatic (`MTU 517`, `15 ms` CI). | Same as iOS. Ensure `NSBluetoothAlwaysUsageDescription` is present in `Info.plist`. When `S40_A` is already connected to macOS for A2DP audio, use `retrieveConnectedPeripherals(withServices:)` so the headphone appears immediately in the picker. |
| **Linux (`BlueZ` 5.64+ D-Bus)** | BlueZ negotiates `Exchange MTU` (`517`) automatically on GATT connect (`Device1.ConnectProfile` or `Connect()`). Read negotiated MTU from `GattCharacteristic1` `AcquireWrite` / `AcquireNotify` options dict (`"MTU": uint16`). | In `/etc/bluetooth/main.conf`, `ControllerMode = dual` (default) supports CTKD over SMP. For high-speed `0004` OTA streaming, **use `AcquireWrite` file-descriptor writing** instead of per-chunk `WriteValue` D-Bus method calls (eliminates D-Bus round-trip serialization overhead). |
| **Windows 10/11 (`WinRT`)** | Create a `GattSession.FromDeviceIdAsync(bleDevice.BluetoothDeviceId)`, set `gattSession.MaintainConnection = true`, read `gattSession.MaxPduSize` (typically `517`), and subscribe to `MaxPduSizeChanged`. | Classic A2DP and BLE appear as distinct PnP `DeviceInformation` nodes sharing the same `BluetoothAddress` (`uint64`). Resolve `BluetoothLEDevice.FromBluetoothAddressAsync(addr)` directly from a paired Classic `BluetoothDevice.BluetoothAddress` for zero-scan instant connection! |

### 3.2 Mandatory GATT Session Handshake Sequence

Every client (`S40CustomGattDriver::connect`) MUST execute these steps strictly sequentially (BLE ATT allows **only one ATT client request in flight at a time** per connection):

1. Open BLE GATT connection (Android: `TRANSPORT_LE`).
2. *(Android only)* `requestMtu(517)` → await `onMtuChanged(gatt, mtu, GATT_SUCCESS)`. Require `mtu >= 64` (`517` expected; fallback batching works down to `mtu >= 27` for 1-band PEQ packets).
3. Discover services & characteristics (`0001` → `0002`, `0003`, `0004`; optionally `0x180F` → `0x2A19` and `0x180A`).
4. **Enable Notifications (`0x01 0x00` to CCCD `0x2902`) sequentially**:
   - Write `01 00` to **`0002` (`CMD_RSP`) CCCD** → await write completion callback!
   - Write `01 00` to **`0003` (`TELEM`) CCCD** → await write completion callback!
   - *(Optional)* Write `01 00` to **`0x2A19` (`BAS`) CCCD** → await write completion callback!
5. Send initial `PHON_OP_GET_DEVICE_STATE` (`0x01`, `seq = 1`, `len = 0`) on `0002` → await `0x81` response (`25 B` payload) to hydrate full `DeviceState`!

---

## 4. Binary Frame Format (`"PH"` v1 + `CRC-16/CCITT-FALSE`)

All frames written to `0002` (`CMD_RSP`), notified from `0002` (`CMD_RSP`), and notified from `0003` (`TELEM`) use the exact 9-byte envelope (`7 B` header + `N B` payload + `2 B` CRC):

```text
 0                   1                   2                   3
 0 1 2 3 4 5 6 7 8 9 0 1 2 3 4 5 6 7 8 9 0 1 2 3 4 5 6 7 8 9 0 1
+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
| magic0 = 0x50 | magic1 = 0x48 | version= 0x01 |      seq      |
+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
|    opcode     |          len_le16             |  payload[0]   |
+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
|                    ... payload[1 .. N-1] ...                  |
+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
|          crc16_le (CRC-16/CCITT-FALSE over [0..7+N-1])        |
+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
```

### 4.1 Envelope Field Table

| Byte Offset | Size | C Type | Name | Constraints & Semantics |
| :---: | :---: | :---: | :--- | :--- |
| `0` | `1 B` | `uint8_t` | `magic0` | `0x53` (`'S'`, `S40_GATT_MAGIC_0`) |
| `1` | `1 B` | `uint8_t` | `magic1` | `0x34` (`'4'`, `S40_GATT_MAGIC_1`) |
| `2` | `1 B` | `uint8_t` | `version` | `0x01` (`PHON_PROTO_VER`) |
| `3` | `1 B` | `uint8_t` | `seq` | Monotonic wrapping `0..255` counter. On `0002`, responses echo the request's `seq` verbatim. On `0003`, firmware increments its own independent `notify_seq`. |
| `4` | `1 B` | `uint8_t` | `opcode` | • **Client Request (`0002`)**: `0x01 .. 0x43`<br>• **Firmware Response (`0002`)**: `req_opcode \| 0x80` (`S40_GATT_OP_RSP_FLAG`)<br>• **Firmware Unsolicited Event (`0003`)**: `0x7F` (`S40_GATT_OP_EVT_NOTIFY`) |
| `5..6` | `2 B` | `uint16_t` | `len_le16` | Little-endian byte length $N$ of `payload` (`0 .. 503`, `S40_GATT_MAX_PAYLOAD`). Total frame length MUST equal `7 + N + 2` (`<= 512`). |
| `7 .. 7+N-1` | `N B` | `uint8_t[N]` | `payload` | • **Request**: Command parameters (`0..503 B`)<br>• **Response (`opcode \| 0x80`)**: `payload[0]` is **always** `phon_gatt_status_t` (`0x00` = OK), followed by `0..502 B` response fields<br>• **Event (`0x7F`)**: `payload[0]` is **always** `phon_gatt_event_id_t` (`0x01..0x07`), followed by event fields |
| `7+N .. 8+N` | `2 B` | `uint16_t` | `crc16_le` | **Little-endian** `CRC-16/CCITT-FALSE` computed over `frame[0 .. 7+N-1]` (`7 + N` bytes). |

> [!NOTE]
> **No Multi-Packet Stream Reassembly Required**: Every `"PH"` v1 frame fits inside a **single** ATT Write / ATT Handle Value Notification (`<= 512 B` at `MTU 517`). Do not concatenate or split `"PH"` frames across multiple GATT writes (exception: iOS `CoreBluetoothTransport.write` in legacy RCSP mode loops by `mtu` — for `S40CustomGattDriver`, assert `frame.size() <= negotiated_att_payload_max` and write in one atomic GATT operation!).

### 4.2 Exact `CRC-16/CCITT-FALSE` Reference Implementation & Test Vector

Parameters: `width = 16`, `poly = 0x1021`, **`init = 0xFFFF`**, `refin = false`, `refout = false`, `xorout = 0x0000`, serialized **little-endian** (`low_byte = crc & 0xFF`, `high_byte = crc >> 8`):

```cpp
[[nodiscard]] constexpr uint16_t s40_crc16_ccitt(std::span<const uint8_t> data) noexcept {
    uint16_t crc = 0xFFFFu;
    for (uint8_t byte : data) {
        crc ^= static_cast<uint16_t>(static_cast<uint16_t>(byte) << 8u);
        for (uint8_t b = 0; b < 8u; ++b) {
            crc = (crc & 0x8000u) ? static_cast<uint16_t>((crc << 1u) ^ 0x1021u)
                                  : static_cast<uint16_t>(crc << 1u);
        }
    }
    return crc;
}
// Standard check: s40_crc16_ccitt("123456789") == 0x29B1 (wire bytes: B1 29)
// GET_DEVICE_STATE (seq=1): header = 53 34 01 01 01 00 00 -> crc = 0x0123 -> full 9B frame:
//   53 34 01 01 01 00 00 23 01
```

---

## 5. Request / Response Correlation, Timeouts & In-Flight Concurrency Rules

1. **Single In-Flight Command Rule on `0002`**:
   - Firmware processes `0002` packets synchronously inside `s40_att_write_cb` (`platform/br50/hal_ble_gatt.c` -> `s40_gatt_handle_packet()`) and overwrites `g_last_rsp` on each command.
   - `S40CustomGattDriver` MUST serialize outbound commands on `0002` through an async mutex / FIFO queue (`max_in_flight = 1`), matching inbound `0002` notifications where `(rx_opcode == (req_opcode | 0x80)) && (rx_seq == req_seq)`.
2. **Write Type Selection on `0002`**:
   - Use **`Write With Response` (`ATT_WRITE_REQ`)** for state-mutating / critical commands (`SET_ANC_MODE`, `SET_AUDIO_MODE`, `AURACAST_CONTROL`, `SLEEP_AND_GESTURE_CFG`, `OTA_BEGIN`, `OTA_FINALIZE`, `OTA_ROLLBACK`, `REBOOT_MASKROM_DFU`, `READ_CRASH_DUMP`).
   - During live 20–30 Hz PEQ slider dragging (`PEQ_SET_PREAMP`, `PEQ_SET_BANDS_BATCH`, `PEQ_COMMIT`), you may still use `Write With Response` (at `7.5–15 ms` CI, a round-trip takes `15–30 ms`) or coalesce updates so only the latest slider state is sent once the prior `0x91`/`0x92` response arrives (**latest-wins coalescing**, zero queue buildup!).
3. **Recommended Client Timeouts & Retries**:
   - Standard commands (`0x01..0x20`, `0x35`, `0x42..0x43`): **`1,500 ms`** timeout; retry at most **once** with a newly incremented `seq` on timeout (commands `0x01..0x20`, `0x35`, `0x42..0x43` are idempotent!).
   - `OTA_BEGIN` (`0x30`, verifies ECDSA P-256 + erases first 4 KB passive sector): **`3,000 ms`** timeout, **0 automatic retries** without resetting OTA session.
   - `OTA_FINALIZE` (`0x32`, streams full passive NOR readback through `CRC16` + `SHA-256` + `ECDSA P-256` + erases/writes `0x1F3000` tentative guard + commits `h1000` without touching `0x1F5000` `VM`): **`5,000 ms`** timeout, **0 retries**.
   - `OTA_ROLLBACK` (`0x33`) & `REBOOT_MASKROM_DFU` (`0x34`): Firmware resets the SoC **inside** the command handler (`cpu_reset()`), so the BLE ACL link may drop *before* the `0xB3`/`0xB4` notification reaches the radio! Treat either `0xB3`/`0xB4` `STATUS_OK` **or** an immediate BLE disconnect within `500 ms` of the write as success.
4. **`Read` Fallback on `0002`**:
   - If a host platform misses a `0002` notification due to OS CCCD race right after bonding, issuing an ATT `Read` on `0002` (`handle 0x000E`) returns `g_last_rsp` (`seq` and `opcode | 0x80` intact).

---

## 6. Status Codes (`phon_gatt_status_t`)

Every response frame (`opcode | 0x80`) on `0002` carries one status byte at `payload[0]`:

| Code | C Enum (`phon/proto/gatt_wire.h`) | Meaning & Recommended `phon::ErrorCode` Mapping |
| :---: | :--- | :--- |
| `0x00` | `PHON_GATT_STATUS_OK` | Command succeeded (`ErrorCode::Ok`). Response fields follow at `payload[1..]`. |
| `0x01` | `PHON_GATT_STATUS_ERR_BAD_MAGIC` | `frame[0..1] != "PH"` (`ErrorCode::ProtocolError`). |
| `0x02` | `PHON_GATT_STATUS_ERR_BAD_VERSION` | `frame[2] != 0x01` (`ErrorCode::UnsupportedFeature`). Prompt app/firmware update. |
| `0x03` | `PHON_GATT_STATUS_ERR_BAD_CRC` | `CRC-16/CCITT-FALSE` mismatch (`ErrorCode::ProtocolError`). Safe to retry once. |
| `0x04` | `PHON_GATT_STATUS_ERR_BAD_LEN` | `rx_len < 9`, `rx_len > 512`, or `7 + len_le16 + 2 != rx_len` (`ErrorCode::ProtocolError`). |
| `0x05` | `PHON_GATT_STATUS_ERR_UNKNOWN_OP` | Unrecognized `opcode` (`ErrorCode::UnsupportedFeature`). |
| `0x06` | `PHON_GATT_STATUS_ERR_INVALID_ARG` | Out-of-range enum/float/NaN, bad magic token, or invalid `.phonota` signature/size (`ErrorCode::InvalidArgument` / `OtaPreconditionFailed`). |
| `0x07` | `PHON_GATT_STATUS_ERR_STATE` | Operation invalid in current state — e.g., `OTA_FINALIZE` before `rx_offset == total_size`, or `OTA_ROLLBACK` when passive bank has no valid fallback image (`ErrorCode::DeviceRejected`). |
| `0x08` | `PHON_GATT_STATUS_ERR_HW_FAIL` | NOR flash erase/write/readback CRC/SHA-256 failure or hardware peripheral error (`ErrorCode::OtaVerificationFailed` / `DeviceRejected`). |
| `0x09` | `PHON_GATT_STATUS_ERR_BUF_TOO_SMALL` | Output TX buffer capacity insufficient (`ErrorCode::TransportError`). |

*(Whenever `status != 0x00`, response `len_le16 == 1` — `payload` contains only the single error status byte).*

---

## 7. Complete Command & Response Reference (`0x01 .. 0x43`)

All offsets below are **within `payload`** (`frame[7 .. 7 + len_le16 - 1]`).

### `0x01` — `PHON_OP_GET_DEVICE_STATE` (Rsp `0x81`)
- **Request Payload (`0 B`)**: Empty (`len_le16 = 0`).
- **Response Payload (`25 B` = `1 B` status + `24 B` packed snapshot)**:

> [!WARNING]
> **Wire Packing Warning (`24 B` on Wire vs. `32 B` C Struct)**: On 32-bit/64-bit hosts, `phon_device_state_snapshot_t` in `phon/proto/gatt_wire.h` is declared *without* `__attribute__((packed))`, so C compiler alignment pads `uint16_t`/`uint32_t` fields to `32` bytes in RAM, whereas `gatt_dispatcher.c` serializes the fields byte-tight into **`PHON_DEVICE_STATE_WIRE_BYTES = 24` bytes** (`len_le16 = 25` including `status`). Always deserialize explicitly from byte offsets `payload[1..24]`!

| `payload` Offset | Size | Type | Field | Wire Values & Bitfields |
| :---: | :---: | :---: | :--- | :--- |
| `+0` | `1 B` | `u8` | `status` | `0x00` (`PHON_GATT_STATUS_OK`) |
| `+1` | `1 B` | `u8` | `fw_ver_major` | `1` (`S40_FW_VER_MAJOR`) |
| `+2` | `1 B` | `u8` | `fw_ver_minor` | `0` (`S40_FW_VER_MINOR`) |
| `+3` | `1 B` | `u8` | `fw_ver_patch` | `0` (`S40_FW_VER_PATCH`) |
| `+4` | `1 B` | `u8` | `active_bank` | `1` = Bank 1 (`0x001000`), `2` = Bank 2 (`0x0FB000`) |
| `+5` | `1 B` | `u8` | `battery_pct` | `0..100` (`1%` resolution) |
| `+6..+7` | `2 B` | `u16_le` | `battery_mv` | Filtered terminal `VBAT` in `mV` (e.g. `3100..4200`) |
| `+8` | `1 B` | `u8` | `charging_flags` | `bit0 (0x01)` = charging, `bit1 (0x02)` = VBUS present, `bit2 (0x04)` = full latched |
| `+9` | `1 B` | `u8` | `audio_mode` | `0` = `CLASSIC_LDAC`, `1` = `CLASSIC_AAC_SBC`, `2` = `LE_UNICAST_CIS`, `3` = `AURACAST_BIS` |
| `+10` | `1 B` | `u8` | `active_codec` | `0` = `IDLE`, `1` = `SBC`, `2` = `AAC`, `3` = `LDAC`, `4` = `LC3_CIS`, `5` = `LC3_BIS`, `6` = `HFP_MSBC`, `7` = `UAC_PCM` |
| `+11..+14` | `4 B` | `u32_le` | `sample_rate_hz` | Active DSP pipeline rate in Hz (e.g. `96000`, `88200`, `48000`, `44100`, `32000`, `16000`) |
| `+15` | `1 B` | `u8` | `anc_mode` | `0` = `OFF`, `1` = `ON`, `2` = `TRANSPARENCY`, `3` = `ADAPTIVE` |
| `+16` | `1 B` | `u8` | `anc_depth` | `1` = `MILD` (`-12 dB` Q14 `0x1000`), `2` = `MODERATE` (`-6 dB` Q14 `0x2000`), `3` = `DEEP` (`0 dB` Q14 `0x4000`) |
| `+17` | `1 B` | `u8` | `wind_noise_cancel` | `0` = disabled, `1` = enabled |
| `+18` | `1 B` | `u8` | `sleep_tier` | `0` = `ACTIVE`, `1` = `LIGHT_IDLE`, `2` = `LAYFLAT_STANDBY`, `3` = `P11_DEEP_SLEEP` |
| `+19` | `1 B` | `u8` | `imu_status` | `bit0 (0x01)` = IMU online, `bit1 (0x02)` = `INT1`/`INT2` GPIO wired on PCB, `bits4..7` = `gestures_mask << 4` |
| `+20` | `1 B` | `u8` | `auracast_state` | `0` = `IDLE`, `1` = `SCANNING`, `2` = `PA_SYNCED`, `3` = `CODE_REQ`, `4` = `BIG_SYNCED` |
| `+21..+24` | `4 B` | `u32_le` | `auracast_broadcast_id` | 24-bit Bluetooth SIG `Broadcast_ID` (`0x000001..0xFFFFFF`) if active/syncing, else `0` |

---

### `0x02` — `PHON_OP_SET_ANC_MODE` (Rsp `0x82`)
- **Request Payload (`3 B`)**:

| Offset | Size | Type | Field | Valid Values |
| :---: | :---: | :---: | :--- | :--- |
| `+0` | `1 B` | `u8` | `mode` | `0` (`S40_ANC_OFF`), `1` (`S40_ANC_ON`), `2` (`S40_ANC_TRANSPARENCY`), `3` (`S40_ANC_ADAPTIVE`) |
| `+1` | `1 B` | `u8` | `depth` | `1` (`S40_ANC_DEPTH_MILD`), `2` (`S40_ANC_DEPTH_MODERATE`), `3` (`S40_ANC_DEPTH_DEEP`) — **must be `1..3` even when `mode != 1`!** |
| `+2` | `1 B` | `u8` | `wind_cancel` | `0` = off, `1` (any non-zero) = wind-noise suppression enabled |

- **Response Payload (`4 B`)**: `[status:u8 (0x00), mode:u8, depth:u8, wind_cancel:u8 (0|1)]`.

---

### `0x03` — `PHON_OP_SET_AUDIO_MODE` (Rsp `0x83`)
- **Request Payload (`1 B`)**: `[mode:u8]` where `0 = CLASSIC_LDAC`, `1 = CLASSIC_AAC_SBC`, `2 = LE_UNICAST_CIS`, `3 = AURACAST_BIS`. Zero reboot required; firmware tears down the old decoder graph, opens the new mode, re-commits PEQ for the new sample rate, and emits `PHON_EVT_AUDIO_MODE_CHANGED` (`0x04`) on `0003`.
- **Response Payload (`6 B`)**: `[status:u8 (0x00), active_audio_mode:u8, active_sample_rate_hz:u32_le]`.

---

### `0x04` — `PHON_OP_AURACAST_CONTROL` (Rsp `0x84`)
Sub-dispatched on `payload[0] = action` (`s40_auracast_action_t`):

| `action` | Sub-Command | Request Payload (`len_le16`) | Response Payload (`len_le16`) |
| :---: | :--- | :--- | :--- |
| `0x00` | `S40_AURACAST_ACT_STOP` | `1 B`: `[0x00]` | `6 B`: `[status:u8, auracast_state:u8, cur_broadcast_id:u32_le]` |
| `0x01` | `S40_AURACAST_ACT_SCAN_START` | `1 B`: `[0x01]` | `6 B`: `[status:u8, auracast_state:u8, cur_broadcast_id:u32_le]` |
| `0x02` | `S40_AURACAST_ACT_SCAN_STOP` | `1 B`: `[0x02]` | `6 B`: `[status:u8, auracast_state:u8, cur_broadcast_id:u32_le]` |
| `0x03` | `S40_AURACAST_ACT_JOIN` (Open) | `6 B`: `[0x03, broadcast_id:u32_le (1..0xFFFFFF), encrypted=0x00]` | `6 B`: `[status:u8, auracast_state:u8, cur_broadcast_id:u32_le]` |
| `0x03` | `S40_AURACAST_ACT_JOIN` (Encrypted) | `22 B`: `[0x03, broadcast_id:u32_le (1..0xFFFFFF), encrypted=0x01, broadcast_code:u8[16]]` | `6 B`: `[status:u8, auracast_state:u8, cur_broadcast_id:u32_le]` |
| `0x04` | `S40_AURACAST_ACT_GET_SOURCES` | `1 B`: `[0x04]` | `2 + count * 32 B` (`count <= 8`):<br>• `+0`: `status:u8`<br>• `+1`: `count:u8`<br>• `+2 + i*32` (`32 B` per source): `broadcast_id:u32_le` (`4 B`), `rssi_dbm:i8` (`1 B`), `encrypted:u8` (`1 B`), `broadcast_name:char[26]` (`26 B`, NUL-padded UTF-8) |

---

### `0x10` — `PHON_OP_PEQ_SET_PREAMP` (Rsp `0x90`)
- **Request Payload (`8 B`)**: `[preamp_l_db:f32_le, preamp_r_db:f32_le]`. Both values must be finite IEEE-754 floats in **`[-36.0f, +18.0f]`** dB (for linked stereo preamp, pass the same float in both slots). Note: Stages into RAM; takes effect on the next `PEQ_COMMIT` (`0x12`).
- **Response Payload (`1 B`)**: `[status:u8 (0x00)]`.

---

### `0x11` — `PHON_OP_PEQ_SET_BANDS_BATCH` (Rsp `0x91`)
Stages **`1 .. 31`** parametric EQ bands in a single MTU-517 frame (`7 + 1 + 31*16 + 2 = 506 B <= 512 B`; full 64-band upload takes just **3 packets**: `31 + 31 + 2` bands!).
- **Request Payload (`1 + count * 16 B`)**:
  - `+0`: `count:u8` (`1 .. 31`, `S40_GATT_PEQ_MAX_BATCH_PER_PACKET`)
  - Repeated `count` times (`16 B` per band, `S40_GATT_PEQ_WIRE_BAND_BYTES`):

| Band Entry Offset | Size | Type | Field | Valid Range & Semantics |
| :---: | :---: | :---: | :--- | :--- |
| `+0` | `1 B` | `u8` | `band_idx` | `0 .. 63` (`S40_PEQ_MAX_BANDS = 64`) |
| `+1` | `1 B` | `u8` | `ch_mask` | `0x01` = Left (`S40_PEQ_CH_LEFT`), `0x02` = Right (`S40_PEQ_CH_RIGHT`), `0x03` = Both (`S40_PEQ_CH_BOTH`) |
| `+2` | `1 B` | `u8` | `enabled` | `0` = unity bypass `[1,0,0,0,0]`, `1` = active |
| `+3` | `1 B` | `u8` | `type` | `0` = `PEAKING`, `1` = `LOW_SHELF` (RBJ Q), `2` = `HIGH_SHELF` (RBJ Q), `3` = `LPF`, `4` = `HPF`, `5` = `NOTCH`, `6` = `BANDPASS`, `7` = `ALLPASS` |
| `+4..+7` | `4 B` | `f32_le` | `freq_hz` | Finite float in **`[5.0f, 48000.0f]`** Hz |
| `+8..+11` | `4 B` | `f32_le` | `q` | Finite float in **`(0.02f, 40.0f]`** (strictly `> 0.02f`) |
| `+12..+15` | `4 B` | `f32_le` | `gain_db` | Finite float in **`[-40.0f, +40.0f]`** dB (ignored by LPF/HPF/Notch/BPF/AllPass, must still be finite in `[-40, +40]`) |

- **Response Payload (`2 B`)**: `[status:u8 (0x00), applied_count:u8]`.

---

### `0x12` — `PHON_OP_PEQ_COMMIT` (Rsp `0x92`)
Synthesizes RBJ → `JL_EQ` factored SOS `[b0/a0, -a2/a0, b2/b0, -a1/a0, b1/b0]` for up to 64 sections per channel (applying `0.45 * Fs` Nyquist auto-bypass and 64-frame raised-cosine crossfade). With factory correction enabled, the firmware reserves ten configured slots per channel. A commit with more than 54 enabled user bands on either channel returns `INVALID_ARG`.
- **Request Payload (`0 B` or `4 B`)**:
  - `0 B`: Uses `s40_bt_get_active_sample_rate_hz()` automatically (**recommended**).
  - `4 B`: `[sample_rate_hz:u32_le]` (`0` also resolves to active BT sample rate).
- **Response Payload (`5 B`)**: `[status:u8 (0x00), committed_sample_rate_hz:u32_le]`.

---

### `0x13` — `PHON_OP_PEQ_DRIVER_COMP_TOGGLE` (Rsp `0x93`)
Enables or bypasses the ten active factory sections and the associated −6 dB gain, default `enabled = 1`. Disabling factory correction frees ten slots per channel. Enabling it while either channel has more than 54 enabled user bands returns `INVALID_ARG` and keeps the previous selection.
- **Request Payload (`1 B`)**: `[enabled:u8 (0 = bypass factory correction, 1 = enable factory correction)]`.
- **Response Payload (`2 B`)**: `[status:u8 (0x00), enabled:u8 (0|1)]`.

---

### `0x20` — `PHON_OP_SLEEP_AND_GESTURE_CFG` (Rsp `0xA0`)
- **Request Payload (`6 B`)**:

| Offset | Size | Type | Field | Constraints & Default |
| :---: | :---: | :---: | :--- | :--- |
| `+0..+1` | `2 B` | `u16_le` | `idle_to_standby_sec` | **`>= 1`** (`0` rejected with `INVALID_ARG`!). Default: `60` s (Tier 1 → Tier 2 lay-flat warm standby). |
| `+2..+3` | `2 B` | `u16_le` | `layflat_to_deep_sec` | **`>= 1`** (`0` rejected!). Default: `1800` s (`30 min`, Tier 2 → Tier 3 `P11` Smart `soft_poweroff`). |
| `+4` | `1 B` | `u8` | `wom_threshold_mg` | **`1 .. 255`** (`0` rejected!). Default: `62` mg (`16 LSB * 3.90625 mg` in `MREG1 0x4B..0x4D`). |
| `+5` | `1 B` | `u8` | `gestures_mask` | Bitmask (`0x00..0x0F`): `0x01` = Nod, `0x02` = Shake, `0x04` = Shell Double-Tap, `0x08` = Pickup Wake. Default: `0x07` (`0x0F` in IMU init). |

- **Response Payload (`1 B`)**: `[status:u8 (0x00)]`.

---

### `0x30` — `PHON_OP_OTA_BEGIN` (Rsp `0xB0`)
Verifies optional NIST P-256 ECDSA signature upfront and erases the first 4 KB sector of the passive NOR bank (`0x0FB000` or `0x001000`).
- **Request Payload (`39 B` unsigned OR `103 B` signed)**:

| Offset | Size | Type | Field | Notes |
| :---: | :---: | :---: | :--- | :--- |
| `+0..+3` | `4 B` | `u32_le` | `image_size` | `.phonota` `el` (`1 .. 1,011,712` = `0x0F7000` max, leaving `0x1F3000` tentative guard, `0x1F4000` crash sector, and `0x1F5000..0x1FCFFF` `VM` untouched). |
| `+4..+5` | `2 B` | `u16_le` | `expected_crc16` | **CRC-16/XMODEM (`init = 0x0000`)** of passive-bank ciphertext (`hdr.ecrc` at `.phonota+0x18`). |
| `+6` | `1 B` | `u8` | `flags` | `0x01` if `ecdsa_sig[64]` is appended (`len_le16 == 103`); `0x00` if unsigned (`len_le16 == 39`). |
| `+7..+38` | `32 B` | `u8[32]` | `sha256` | Expected `SHA-256` digest of passive-bank ciphertext (`.phonota+0x20`). |
| `+39..+102` | `64 B` | `u8[64]` | `ecdsa_sig` *(optional)* | NIST P-256 raw `(r \|\| s)` (`32 B` big-endian `r` + `32 B` big-endian `s`, `.phonota+0x40`). |

- **Response Payload (`5 B`)**: `[status:u8 (0x00), window_bytes:u16_le (4096), max_chunk_bytes:u16_le (508)]`.

---

### `0x31` — `PHON_OP_OTA_DATA` (Rsp `0xB1`, Framed Fallback on `0002`)
*(Primary high-speed path writes raw unframed `1..508 B` chunks directly to characteristic `...0004` via `WriteWithoutResponse`! Use `0x31` on `...0002` only on restricted transports where `0004` `WriteWithoutResponse` is unavailable).*
- **Request Payload (`4 + chunk_len B`, `1 <= chunk_len <= 499`)**: `[offset:u32_le (must equal current ota_rx_offset), chunk:u8[chunk_len]]`.
- **Response Payload (`5 B`)**: `[status:u8 (0x00), next_rx_offset:u32_le]`.

---

### `0x32` — `PHON_OP_OTA_FINALIZE` (Rsp `0xB2`)
Verifies streaming + physical NOR readback `CRC16-XMODEM`, `SHA-256`, and `ECDSA P-256`, writes tentative boot guard metadata (`0x1F3000`, `15,000 ms` window; `0x1F5000..0x1FCFFF` `VM` stays untouched), and commits `jl_crypt(0xFFFF)`-encrypted `h1000` (`seq = active_seq + 1`) to `passive_bank + 0x00`.
- **Request Payload (`0 B`)**: Empty.
- **Response Payload (`5 B`)**: `[status:u8 (0x00), finalized_bytes:u32_le]`. *(Client then triggers reboot or informs user; on next boot into the new bank, `s40_bt_audio_init()` confirms the bank once `s40_hal_bt_init()` brings BT+GATT up cleanly within 15 s).*

---

### `0x33` — `PHON_OP_OTA_ROLLBACK` (Rsp `0xB3`)
Validates that the opposite bank holds a valid `h1000` + payload CRC, zeroes the active bank's 32-byte `h1000` (`0x00 * 32` → `eh = 0xDFFF != 0xAC87`, XIP-safe without 4 KB erase), and resets into the previous bank.
- **Request Payload (`4 B`)**: `52 42 4B 21` (`0x214B4252` little-endian = ASCII `"RBK!"`, `S40_OTA_ROLLBACK_MAGIC_LE`).
- **Response Payload (`1 B`)**: `[status:u8]` (or immediate BLE disconnect on hardware reset).

---

### `0x34` — `PHON_OP_REBOOT_MASKROM_DFU` (Rsp `0xB4`)
Calls `nvram_set_boot_state(2)` (`0x000FFF78`) and `cpu_reset()` to enter JieLi MaskROM USB ISP DFU over USB-C `D+/D-`.
- **Request Payload (`4 B`)**: `44 46 55 21` (`0x21554644` little-endian = ASCII `"DFU!"`, `S40_MASKROM_DFU_MAGIC_LE`).
- **Response Payload (`1 B`)**: `[status:u8]` (or immediate BLE disconnect on hardware reset).

---

### `0x35` — `PHON_OP_READ_CRASH_DUMP` (Rsp `0xB5`)
Reads the most recent valid 128-byte `phon_crash_record_t` from NOR sector `0x1F4000`.
- **Request Payload (`0 B` or `4 B`)**:
  - `0 B`: Reads from `offset = 0`, `max_bytes = 256` (returns all `128 B` in a single MTU-517 response!).
  - `4 B`: `[offset:u16_le, max_bytes:u16_le]` (for low-MTU pagination).
- **Response Payload (`5 + slice_len B`)**:
  - `+0`: `status:u8 (0x00)`
  - `+1..+2`: `total_bytes:u16_le` (`0` if `0x1F4000` is clean, `128` if a crash record exists)
  - `+3..+4`: `slice_len:u16_le` (`0 .. 128`)
  - `+5 .. +5+slice_len-1`: Raw bytes of `phon_crash_record_t` (decoded in [`OTA_DFU_AND_DIAGNOSTICS_GUIDE.md`](OTA_DFU_AND_DIAGNOSTICS_GUIDE.md) §5).

---

### `0x42` — `PHON_OP_SET_CUE_CONFIG` (Rsp `0xC2`)
Configures the 16-event zero-DC polyphonic audio cue player (`s40_cues_set_config()` in `services/src/audio_router.c`).
- **Request Payload (`6 B` = `S40_CUE_CONFIG_WIRE_BYTES`)**:

| Offset | Size | Type | Field | Valid Values & Defaults |
| :---: | :---: | :---: | :--- | :--- |
| `+0` | `1 B` | `u8` | `enabled` | `0` = mute all audio cues globally, `1` (non-zero) = audio cues enabled (default `1`) |
| `+1` | `1 B` | `u8` | `volume_pct` | `0 .. 100` (`> 100` rejected with `PHON_GATT_STATUS_ERR_INVALID_ARG = 0x06`!). Default: `60` (`-12 dBFS`; `100` = `-6 dBFS` ceiling) |
| `+2..+5` | `4 B` | `u32_le` | `enabled_mask` | Per-cue enable bitmask where **`bit (id - 1)`** (`1u << (id - 1)`) gates `s40_cue_id_t` `1..16`. Default: `0x0000FFFF` (`S40_CUE_MASK_ALL`) |

- **Response Payload (`7 B`)**: `[status:u8 (0x00), enabled:u8 (0|1), volume_pct:u8 (0..100), enabled_mask:u32_le]`.

---

### `0x43` — `PHON_OP_GET_CUE_CONFIG` (Rsp `0xC3`)
Reads the active audio cue configuration (`s40_cues_get_config()`).
- **Request Payload (`0 B`)**: Empty (`len_le16 = 0`).
- **Response Payload (`7 B` = `1 B` status + `6 B` `phon_cue_config_wire_t`)**:
  - `+0`: `status:u8 (0x00)`
  - `+1`: `enabled:u8 (0|1)`
  - `+2`: `volume_pct:u8 (0..100)`
  - `+3..+6`: `enabled_mask:u32_le` (little-endian 16-cue bitmask; see [`AUDIO_PEQ_AND_ANC_COOPERATION.md`](AUDIO_PEQ_AND_ANC_COOPERATION.md) §5 for all 16 `cue_id` bit assignments).

---

## 8. Unsolicited Event Multiplexing on `...0003` (`opcode = 0x7F`)

All asynchronous notifications pushed on `50484F4E-5334-3000-0003-000000000000` (`TELEM`) carry `opcode = 0x7F` (`S40_GATT_OP_EVT_NOTIFY`) and dispatch on `payload[0] = event_id`:

| `event_id` | C Enum (`phon/proto/gatt_wire.h`) | Total `len_le16` | Exact `payload` Layout (`payload[0 .. len-1]`) | Trigger Condition |
| :---: | :--- | :---: | :--- | :--- |
| `0x01` | `PHON_EVT_GESTURE_DETECTED` | `2 B` | `[0x01, gesture:u8]`<br>`1` = `NOD`, `2` = `SHAKE`, `3` = `DOUBLE_TAP`, `4` = `PICKUP` | User nods, shakes head, double-taps earcup shell, or wakes headset via desk pickup (`headset_app.c`) |
| `0x02` | `PHON_EVT_BATTERY_CHANGED` | `5 B` | `[0x02, reported_pct:u8 (0..100), terminal_mv:u16_le, flags:u8]`<br>`flags`: `bit0` = charging, `bit1` = VBUS, `bit2` = full latched | Every `1%` SoC step or USB-C VBUS plug/unplug transition (`battery.c`) |
| `0x03` | `PHON_EVT_ANC_MODE_CHANGED` | `4 B` | `[0x03, anc_mode:u8 (0..3), anc_depth:u8 (1..3), wind_cancel:u8 (0\|1)]` | Physical `PB01` `[ANC]` button (`3.0 kΩ`) pressed on earcup (`headset_app.c`) |
| `0x04` | `PHON_EVT_AUDIO_MODE_CHANGED` | `7 B` | `[0x04, audio_mode:u8 (0..3), active_codec:u8 (0..7), sample_rate_hz:u32_le]` | Audio transport mode transitions (`LDAC` ↔ `AAC/SBC` ↔ `CIS` ↔ `Auracast BIS`, `bt_audio_mgr.c`) |
| `0x05` | `PHON_EVT_AURACAST_STATE` | `8 B` | `[0x05, auracast_state:u8 (0..4), broadcast_id:u32_le, encrypted:u8, bass_enc_state:u8]`<br>`bass_enc_state`: `0` = open, `1` = code required, `2` = decrypting | Auracast scan start/stop, BASS `0x184F` write, `BIG` sync locked/lost, or missing `Broadcast_Code` (`bt_audio_mgr.c`) |
| `0x06` | `PHON_EVT_SLEEP_TIER_CHANGED` | `2 B` | `[0x06, sleep_tier:u8 (0..3)]` | Power tier transition notification before deep standby (`smart_sleep.c`) |
| `0x07` | `PHON_EVT_OTA_WINDOW_ACK` | `7 B` | `[0x07, rx_offset:u32_le, status:u8 (0x00), progress_pct:u8 (0..100)]` | Emitted every `4,096 B` (`S40_GATT_OTA_WINDOW_BYTES`) and on final byte of `0004` `WriteWithoutResponse` OTA stream (`gatt_dispatcher.c`) |

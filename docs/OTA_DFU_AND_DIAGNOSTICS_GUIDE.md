# 15-Second Dual-Bank BLE GATT OTA, Crash Dump Decoding & USB-C Rescue Guide

**Authoritative Firmware Sources**:
- [`../services/include/s40/services/ota_dualbank.h`](../services/include/s40/services/ota_dualbank.h) & [`../services/src/ota_dualbank.c`](../services/src/ota_dualbank.c)
- [`../services/include/s40/services/crash_store.h`](../services/include/s40/services/crash_store.h) & [`../services/src/crash_store.c`](../services/src/crash_store.c)
- [`../services/include/s40/services/usb_console.h`](../services/include/s40/services/usb_console.h) & [`../services/src/usb_console.c`](../services/src/usb_console.c)
- [`../deps/phon-proto/include/phon/proto/gatt_wire.h`](../deps/phon-proto/include/phon/proto/gatt_wire.h)
- [`../bsp/include/s40/bsp/board_pins.h`](../bsp/include/s40/bsp/board_pins.h) & [`../bsp/include/s40/bsp/led_probe.h`](../bsp/include/s40/bsp/led_probe.h)
- [`../tools/pack_phon_fw.py`](../tools/pack_phon_fw.py)
- [`../tools/usb_rescue_cli.py`](../tools/usb_rescue_cli.py)

---

## 1. Two Firmware Container Formats & When `phon::core` Uses Each

`tools/pack_phon_fw.py` produces two distinct, cryptographically verified firmware artifacts:

| Artifact | Container Format | Transport Used by `phon::core` | Typical Transfer Time | When to Use |
| :--- | :--- | :--- | :---: | :--- |
| **`phon_s40.ufw`** | 13-entry JieLi `JLUFW` v4 (`flash.bin` + `flash2.bin`, `ANCIF` `type=0x00` preserved) | Legacy `PhonClient::run_rcsp_ota()` over Classic SPP `00001101` (or JieLi MaskROM USB ISP) | `~3m 45s` (wireless) / `~6s` (USB ISP) | **Initial migration** from stock stock S40 `v1.0.3.0` onto `phon-fw`, OR bare-metal MaskROM USB recovery. |
| **`phon_s40.phonota`** | `128-byte` signed manifest + raw passive-bank ciphertext (`raw_flash[0x1020 : 0x1020 + el]`) | **`S40CustomGattDriver::run_gatt_ota()`** over BLE GATT `0002` + `0003` + `0004` (`2M PHY` / `DLE 251` / `MTU 517`) | **`~10 – 16 s`** (`60–95 KB/s`) | **All wireless updates** once running `phon-fw` on Android, iOS, macOS, Linux, Windows, or WebBluetooth! |

---

## 2. Exact `.phonota` Binary Container Specification (`128 B` Header)

Before transmitting a single byte over BLE, `phon::core` MUST parse and validate the `128-byte` `.phonota` header (`PHON_OTA_CONTAINER_HDR_BYTES = 128`, matching `build_phonota_image()` / `verify_phonota_image()` in [`../tools/pack_phon_fw.py`](../tools/pack_phon_fw.py)):

| File Offset | Size | Endianness / Type | Field | Expected Value / Pre-Flight Check |
| :---: | :---: | :---: | :--- | :--- |
| `+0x00..0x07` | `8 B` | Raw bytes | `magic` | Exact bytes: `50 48 4F 4E 4F 54 41 01` (`"PHONOTA\x01"`) |
| `+0x08..0x0F` | `8 B` | `uint64_le` | `hw_id` | `0x00004A4C3730384E` (`"JL708N"`, wire bytes `4E 38 30 37 4C 4A 00 00`) |
| `+0x10..0x13` | `4 B` | `uint32_le` | `fw_version` | `(major << 16) \| (minor << 8) \| patch` (e.g. `0x00010000` = `1.0.0`) |
| `+0x14..0x17` | `4 B` | `uint32_le` | `el` (`image_size`) | `1 .. 1,011,712` (`0x0F7000` max = `988 KB`, leaving `0x1F3000` tentative boot guard, `0x1F4000` crash sector, and `0x1F5000..0x1FCFFF` `VM` untouched). Must equal `file_bytes.size() - 128`! |
| `+0x18..0x19` | `2 B` | `uint16_le` | `ecrc` | **`CRC-16/XMODEM` (`init = 0x0000`)** over `payload = file_bytes[128 .. 128 + el]`. Passed as `expected_crc16` in `OTA_BEGIN (0x30)`! |
| `+0x1A..0x1B` | `2 B` | `uint16_le` | `ed` | `CRC-16/XMODEM` over decrypted `jl_sector_crypt(payload, chip_key, 0)` plaintext bank |
| `+0x1C..0x1D` | `2 B` | `uint16_le` | `chip_key` | `0x3496` (`S40_CHIP_KEY`) |
| `+0x1E..0x1F` | `2 B` | `uint16_le` | `hdr_crc` | **`CRC-16/XMODEM` (`init = 0x0000`)** over `file_bytes[0x00 .. 0x1D]` (`30` bytes) |
| `+0x20..0x3F` | `32 B` | Raw digest | `sha256_digest` | `SHA-256(payload)`. Passed as `sha256[32]` in `OTA_BEGIN (0x30)`! |
| `+0x40..0x7F` | `64 B` | Big-endian `r \|\| s` | `ecdsa_sig` | NIST P-256 (`secp256r1`, RFC 6979 low-S) raw `32 B` `r` + `32 B` `s` over `sha256_digest`. Passed as `ecdsa_sig[64]` in `OTA_BEGIN (0x30)`! |
| `+0x80 ..` | `el B` | Sector ciphertext | `enc_bank` | Raw passive-bank payload written by firmware to `passive_bank + 0x20` (`0x0FB020` or `0x001020`, **no `h1000` prefix!**) |

> [!CAUTION]
> **CRC Reminder**: `OTA_BEGIN.expected_crc16` (`ecrc`) uses **`CRC-16/XMODEM` (`poly=0x1021, init=0x0000`)**, whereas the outer `"PH"` BLE GATT packet frame envelope around `OTA_BEGIN` uses **`CRC-16/CCITT-FALSE` (`poly=0x1021, init=0xFFFF`)**!

---

## 3. Implementing the 15-Second Sliding-Window GATT OTA in `phon::core`

```mermaid
sequenceDiagram
    participant Host as phon::core (S40CustomGattDriver)
    participant Cmd as Char ...0002 (CMD_RSP)
    participant Ota as Char ...0004 (OTA_DATA WriteNoRsp)
    participant Tel as Char ...0003 (TELEM Notify)

    Note over Host: 1. Validate .phonota (hdr_crc, ecrc, SHA-256) & Battery >= 20%
    Note over Host: 2. Request BLE High Priority (7.5-15ms CI) & Pause Audio
    Host->>Cmd: 0x30 OTA_BEGIN [el, ecrc, flags=0x01, sha256[32], sig[64]] (103 B)
    Note over Cmd: Verifies ECDSA P-256 BEFORE erasing passive_bank+0x0000!
    Cmd-->>Host: 0xB0 Rsp [STATUS_OK, window=4096, max_chunk=508]

    loop Every 4,096 B Window until rx_offset == el
        Host->>Ota: WriteWithoutResponse chunk 1 (508 B raw enc_bank)
        Host->>Ota: WriteWithoutResponse chunk 2..8 (up to 4,096 B window)
        Tel-->>Host: 0x7F Notify [EVT_OTA_WINDOW_ACK = 0x07, rx_offset, status=0, pct]
    end

    Host->>Cmd: 0x32 OTA_FINALIZE []
    Note over Cmd: Full NOR Readback CRC16 + SHA-256 + ECDSA -> Write 0x1F3000 S4TB -> Write h1000
    Cmd-->>Host: 0xB2 Rsp [STATUS_OK, finalized_bytes = el]

    Note over Host,Tel: Reboot into New Bank -> Reconnect BLE (< 15s tentative window!)
    Host->>Cmd: 0x01 GET_DEVICE_STATE []
    Cmd-->>Host: 0x81 Rsp [active_bank flipped! fw_ver updated! Bank confirmed!]
```

### 3.1 Step-by-Step Host Implementation Rules

1. **Pre-Flight Safety Gate**:
   - Reject `.phonota` files locally (`ErrorCode::UfwInvalid`) if `magic`, `hw_id`, `hdr_crc`, `ecrc`, or `SHA-256(payload)` fails.
   - Query `GET_DEVICE_STATE (0x01)`: require `battery_pct >= 20` (or `(charging_flags & 0x02) != 0` USB-C `VBUS` connected) and record `pre_ota_bank = active_bank` (`1` or `2`).
   - Pause media playback (`AVCTP` / local player) and on Android call `gatt.requestConnectionPriority(BluetoothGatt.CONNECTION_PRIORITY_HIGH)`.
2. **Send `PHON_OP_OTA_BEGIN (0x30)` on `0002`**:
   - Pack `[el:u32_le, ecrc:u16_le, flags=0x01:u8, sha256:u8[32], ecdsa_sig:u8[64]]` (`103 B` payload → `112 B` frame).
   - Read `window_bytes` (`4096`) and `max_chunk_bytes` (`508`) from the `0xB0` response.
3. **High-Throughput `WriteWithoutResponse` Windowing on `0004`**:
   - Compute chunk size dynamically from the OS negotiated `WriteWithoutResponse` limit:
     ```cpp
     // Keep 4-byte NOR alignment; 508 B at MTU 517, 244 B at MTU 247
     const size_t os_max = platform_max_write_without_response_len(); // e.g. 512 or 509 on iOS
     const size_t chunk_size = std::min<size_t>(max_chunk_bytes, os_max) & ~size_t{3};
     ```
   - **Window Pacing (`4,096 B` per Checkpoint)**:
     - Stream slices of `enc_bank[offset .. offset + n]` directly to `0004` (**raw bytes — NO `"PH"` header or CRC!**) until either `bytes_in_current_window >= 4096` (Note: `s40_gatt_handle_ota_stream` triggers `PHON_EVT_OTA_WINDOW_ACK` whenever `ota_window_accum >= 4096` or `ota_rx_offset == ota_total_size`! With `chunk_size = 508`, `8 * 508 = 4064 < 4096`, so either use **`chunk_size = 512` if allowed? NO — `max_chunk_bytes = 508`, so use `chunk_size = 256` (`16 * 256 == 4096` exact!) or `512 B` split as `8 * 508 + 32 = 4096 B`** so every window lands on an exact `4,096 B` boundary!).
     - **Pro Tip — Exact `4,096 B` Window Slicing**: Slice each `4,096 B` sector into **`8` chunks of `508 B` followed by `1` tail chunk of `32 B`** (or **`9` chunks: `8 × 456 B + 448 B`**, or **`8 × 504 B + 64 B`**, or **`16 × 256 B`**)! Why? Because `g_ota_win_accum` in `proto/src/gatt_ops_peq_ota.c` resets to `0` when `g_ota_win_accum >= 4096`; making every window sum to **exact `4,096 B`** guarantees `rx_offset` in `PHON_EVT_OTA_WINDOW_ACK` is always an exact multiple of `4,096`!
     - **Respect Local OS BLE Buffer Backpressure Inside Each 4 KB Burst**:
       - **iOS / macOS (`CoreBluetooth`)**: Check `peripheral.canSendWriteWithoutResponse`; if `false`, pause chunk loop until `peripheralIsReady(toSendWriteWithoutResponse:)` fires.
       - **Android**: Wait for `onCharacteristicWrite` callback before queuing the next `WRITE_TYPE_NO_RESPONSE` PDU (Android 13+ completes local HCI enqueue in `< 1 ms` without waiting for over-the-air ATT response!).
     - **Await `0x7F` `PHON_EVT_OTA_WINDOW_ACK (0x07)` (`2,500 ms` timeout)**:
       - Verify `ack_rx_offset == local_sent_offset` and `ack_status == 0x00`, and emit `OtaProgress` (`progress_pct = ack[5]`) to the UI!
       - **Packet-Drop Recovery**: Because BLE Link-Layer (`LL`) CRC24 + NESN/SN retransmits every packet until link supervision timeout, `WriteWithoutResponse` only drops if the local OS TX ring overflows (returning false on write). If `PHON_EVT_OTA_WINDOW_ACK` times out (`2.5 s`) because an OS buffer dropped a chunk mid-window (`ota_window_accum < 4096`), either probe current offset via a 1-byte `OTA_DATA (0x31)` or restart cleanly with `OTA_BEGIN (0x30)` using `16 × 256 B` conservative pacing.
4. **Finalize & Arm Tentative Boot (`PHON_OP_OTA_FINALIZE = 0x32`)**:
   - Once `rx_offset == el`, send `0x32` (empty payload) with a **`5,000 ms` timeout**.
   - Firmware verifies streaming + **physical SPI NOR readback** `CRC16-XMODEM`, `SHA-256`, and `ECDSA P-256`, writes `S4TB` tentative metadata (`0x1F3000`, `state_bits = 0xFF`, `timeout_ms = 15000`; leaving `0x1F5000..0x1FCFFF` `VM` untouched), and finally writes `jl_crypt(0xFFFF)`-encrypted `h1000` (`seq = active_seq + 1`) at `passive_bank + 0x00`.

---

## 4. Post-Reboot Tentative Boot (`15 s`) & Safe Rollback UX

```mermaid
stateDiagram-v2
    [*] --> Armed_0xFF : OTA_FINALIZE writes 0x1F3000 (S4TB, state=0xFF) + h1000
    Armed_0xFF --> Booting_0xFE : Next Boot -> s40_tentative_early_boot_guard() clears bit 0 (0xFE)\nP11_WDT hardware reset armed!
    Booting_0xFE --> Confirmed_0x00 : s40_bt_audio_init() succeeds (< 15s)\nWrites state = 0x00 (Permanent!)
    Booting_0xFE --> Auto_Rollback_0xF0 : Crash / P11_WDT Reset / 15,000 ms Timeout\ns40_ota_rollback_active_bank() writes 0x00*32 to h1000 (eh=0xDFFF != 0xAC87)
    Auto_Rollback_0xF0 --> Previous_Bank : uboot.boot rejects zeroed h1000 -> Boots Known-Good Bank!
```

1. **Post-Finalize App Verification Flow**:
   - After `0xB2` `OTA_FINALIZE` returns `STATUS_OK`, display **"Restarting & Verifying Firmware..."** and reconnect over BLE GATT.
   - Upon reconnect, send `GET_DEVICE_STATE (0x01)`:
     - **If `active_bank != pre_ota_bank`**: Update succeeded and `s40_bt_audio_init()` has already permanently confirmed the new bank (`state_bits = 0x00`)! Show **"Update Complete (Bank 2 Active)"**.
     - **If `active_bank == pre_ota_bank`** (after a reboot occurred): The candidate image failed tentative boot (`< 15 s` watchdog or exception) and **automatically rolled back to the safe bank**! Immediately call `READ_CRASH_DUMP (0x35)` to display the exact failure reason (`RETI` fault PC + log tail) to the developer/user!
2. **Manual One-Tap Rollback (`PHON_OP_OTA_ROLLBACK = 0x33`)**:
   - In **Firmware Settings -> Dual-Bank Recovery**, display the running bank (`Bank 1` or `Bank 2`) and a **"Revert to Previous Firmware Bank"** action (sending `0x33` with payload `52 42 4B 21` = `"RBK!"`).
   - If the opposite bank has no valid image, firmware safely rejects with `PHON_GATT_STATUS_ERR_STATE (0x07)` (`S40_ERR_NO_FALLBACK_BANK`) without touching the active bank!

---

## 5. Decoding `0x1F4000` Crash Dumps (`READ_CRASH_DUMP = 0x35`)

Whenever a `pi32v2` CPU fault occurs (`crash_store.c`), firmware appends a `128-byte` `phon_crash_record_t` into NOR sector `0x1F4000..0x1F4FFF` (`32` append-only slots) in SRAM without `malloc`:

### 5.1 Exact `128-Byte` `phon_crash_record_t` Layout (`crash_store.h`)

| Record Offset | Size | Type | Field | Description |
| :---: | :---: | :---: | :--- | :--- |
| `+0x00..0x03` | `4 B` | `u32_le` | `magic` | `0x50484F4E` (`"PHON"`, wire bytes `21 30 34 53`) |
| `+0x04..0x05` | `2 B` | `u16_le` | `version` | `1` (`S40_CRASH_RECORD_VERSION`) |
| `+0x06..0x07` | `2 B` | `u16_le` | `crc16` | **`CRC-16/XMODEM` (`init = 0x0000`)** over `record[0x08 .. 0x7F]` (`120` bytes) |
| `+0x08..0x0B` | `4 B` | `u32_le` | `active_bank_base` | `0x00001000` (Bank 1) or `0x000FB000` (Bank 2) |
| `+0x0C..0x0F` | `4 B` | `u32_le` | `uptime_ms` | Milliseconds since boot at fault instant |
| `+0x10..0x4F` | `64 B` | `16 × u32_le` | `regs[0..15]` | `pi32v2` general-purpose registers `R0..R15` (`R15` = active `SP`) |
| `+0x50..0x53` | `4 B` | `u32_le` | `reti` | **Faulting Program Counter (`PC`)** (XIP code lives at `0x04000100+`; MaskROM at `0x000F0000+`; SRAM at `0x00100000+`) |
| `+0x54..0x57` | `4 B` | `u32_le` | `rets` | **Leaf Return Address (`LR`)** (caller of faulting function) |
| `+0x58..0x5B` | `4 B` | `u32_le` | `psr` | Processor status / `ICFG` interrupt mask register |
| `+0x5C..0x7F` | `36 B` | `char[36]` | `last_log` | NUL-terminated tail of `s40_log()` ring buffer (**sanitize with `redact_mac_address()` before displaying/exporting!**) |

### 5.2 Offline & CLI Symbolication (`tools/usb_rescue_cli.py`)

Companion apps can export the raw `128-byte` crash blob as `s40_crash.bin` (or copy formatted hex/JSON) for instant offline symbolication against `phon-fw-jl708n.elf` or `phon-fw-jl708n.lst`:

```bash
python3 phon-fw/tools/usb_rescue_cli.py crash s40_crash.bin \
    --elf phon-fw/build-br50/phon-fw-jl708n.elf \
    --lst phon-fw/build-br50/phon-fw-jl708n.lst
```

---

## 6. USB-C Developer Console & Unbrickable Hardware Rescue UX

In the Companion App's **"Recovery & Diagnostics"** help sheet (especially on `apps/desktop`), guide users through `phon-fw`'s 4-layer USB-C rescue ladder — **none of which ever require opening the headphone shell**:

| Rescue Layer | How to Trigger | What Happens Under the Hood |
| :--- | :--- | :--- |
| **1. Background USB-C `CDC ACM` Live Console** | Plug in USB-C data cable → run `python3 tools/usb_rescue_cli.py console` (or `led-probe` / `tone`). | `CDC ACM` runs in the background (`hal_usb_composite.c` + `usb_console.c`) **without disconnecting Bluetooth audio**! Interactive commands: `help`, `status`, `crash`, `crash clear`, `rollback`, `dfu`, `dump_maskrom`, `led_probe [pin]`, `tone <1..16\|all>`. |
| **2. Driverless USB Custom Vendor HID Escape (`0xFF02`)** | Run `python3 tools/usb_rescue_cli.py dfu` (or send `[0x53, 0x34, 0x30, 0xDF]` via `hidapi` / WebHID in desktop app). | `s40_usb_custom_hid_rx()` (`usb_console.c`) supports crash readout (`53 34 30 C0 <0\|1>`) and crash clear (`53 34 30 C1`), and `53 34 30 DF` jumps immediately into MaskROM USB DFU (`nvram_set_boot_state(2)` @ `0x000FFF78`). |
| **3. Pre-OS Button Chord B: Hardware Bank Rollback** | **Hold `[ANC] + [Vol-]`** (`PB01` parallel `3.0 kΩ \|\| 9.1 kΩ ≈ 2.26 kΩ`, SARADC `155..210`) while powering on or plugging in USB-C. | Runs inside `s40_early_boot()` at `< 10 ms` (before RTOS, Bluetooth, or Audio starts!), zeroes the broken bank's `h1000` (`0x00*32` → `eh = 0xDFFF != 0xAC87`), and boots the previous working bank! |
| **4. Pre-OS Button Chord A: Bare-Metal MaskROM USB ISP DFU** | **Hold `[ANC]`** (`PB01` `3.0 kΩ`, SARADC `211..310`) **while plugging in a USB-C cable (`VBUS == 1`)**. | Calls MaskROM `nvram_set_boot_state(2)` (`0x000FFF78`) + `cpu_reset()` via `s40_hal_pm_reboot_maskrom_dfu()` at `< 10 ms` pre-OS, enumerating `JL7083F6` directly in MaskROM USB ISP Loader mode to flash a full `phon_s40.ufw` (`chip_key = 0x3496`). |

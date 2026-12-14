# Tri-Mode Audio (`LDAC` / `LE Audio 2-CIS` / `Auracast 2-BIS`) & Cross-OS Cooperation

**Authoritative Firmware Sources**:
- [`../deps/phon-proto/include/phon/proto/gatt_wire.h`](../deps/phon-proto/include/phon/proto/gatt_wire.h)
- [`../services/include/s40/services/bt_audio_mgr.h`](../services/include/s40/services/bt_audio_mgr.h) & [`../services/src/bt_audio_mgr.c`](../services/src/bt_audio_mgr.c)
- [`../platform/br50/hal_bt_radio.c`](../platform/br50/hal_bt_radio.c)

---

## 1. Zero-Reboot Tri-Mode Audio State Machine

In stock S40 firmware (`v1.0.3.0`), Spatial Audio consumed `~55–70 KB` of `JL7083F6`'s `383 KB` usable SRAM, leaving insufficient heap to toggle Sony LDAC (`50 KB` A2DP ring + `~22 KB` decoder) without writing a VM flag and forcing a full MCU reboot (`ldac_reboot_pending = true` in [`../../core/include/phon/types.hpp`](../../core/include/phon/types.hpp)).

By compiling out `rcsp_stack.a`, Spatial Audio, and TWS relay, `phon-fw` recovers **`>134 KB` of free SRAM headroom** and switches between all four audio modes **at runtime in `< 80 ms` with zero MCU reboot and zero BLE GATT disconnect**:

```mermaid
stateDiagram-v2
    [*] --> Classic_LDAC : Boot Default (96 kHz LDAC + 2-CIS Standby)

    Classic_LDAC --> Classic_AAC_SBC : Opcode 0x03 (mode = 1)\nbt_set_support_ldac_flag(false) + PEQ 48k
    Classic_AAC_SBC --> Classic_LDAC : Opcode 0x03 (mode = 0)\nbt_set_support_ldac_flag(true) + PEQ 96k

    Classic_LDAC --> LE_Unicast_CIS : Opcode 0x03 (mode = 2) OR Phone ASCS ASE Enable\nAVCTP Pause + 2-CIS Stereo LC3 (48k)
    Classic_AAC_SBC --> LE_Unicast_CIS : Opcode 0x03 (mode = 2)
    LE_Unicast_CIS --> Classic_LDAC : Opcode 0x03 (mode = 0)

    Classic_LDAC --> Auracast_BIS : Opcode 0x03 (mode = 3) / Opcode 0x04 JOIN / BASS 0x184F\nAVCTP Pause + Disable CIS + 2-BIS Stereo Sync
    LE_Unicast_CIS --> Auracast_BIS : Opcode 0x04 JOIN / BASS Add_Source
    Auracast_BIS --> Classic_LDAC : Opcode 0x04 STOP (0x00) / Opcode 0x03 (mode = 0)

    Auracast_BIS --> Voice_Call_Preempt : Incoming HFP eSCO / CIS Call\ns40_auracast_stop_and_leave(need_recover=true)
    Voice_Call_Preempt --> Auracast_BIS : Call Ended -> s40_auracast_recover_after_call()\nRe-joins saved Broadcast_ID + Broadcast_Code!
```

### 1.1 Client UX & Host Codec Negotiation Nuances

| `s40_bt_audio_mode_t` | Wire ID | Firmware Behavior (`s40_bt_set_audio_mode`) | Companion App UX Best Practices |
| :--- | :---: | :--- | :--- |
| **`S40_AUDIO_MODE_CLASSIC_LDAC`** | `0` | Enables Sony LDAC Sink SEP (`0x0000012D` / `0x00AA`, `44.1..96 kHz`, `50 KB` jitter buffer) + `2-CIS` standby; commits PEQ at `96,000 Hz`. | **No "Headphones will reboot" dialog!** Set `ldac_reboot_pending = false`. Note: If the host phone (`PHONE_A`) already negotiated an active `AAC` AVDTP stream before LDAC was re-enabled, Android/Linux (`PipeWire`) only renegotiates AVDTP SEPs on A2DP profile reconnect or codec switch. On Android/Desktop (`select_host_bluetooth_codec` in [`../../apps/desktop/src/platform/platform_bridge.hpp`](../../apps/desktop/src/platform/platform_bridge.hpp)), trigger host codec selection or display a subtle hint if `active_codec` stays `AAC (2)` while `audio_mode == 0`. On **iOS/macOS**, Apple hosts do not transmit LDAC; firmware cleanly negotiates `AAC` (MaskROM hardware decoder) while keeping `audio_mode == 0` harmlessly. |
| **`S40_AUDIO_MODE_CLASSIC_AAC_SBC`** | `1` | Calls `bt_set_support_ldac_flag(false)` + keeps `2-CIS` standby; commits PEQ at `48,000 Hz`. | Ideal *"Battery Saver / Max RF Range / Multipoint Stability"* preset in crowded 2.4 GHz environments (saves `~12 mA` vs. 990 kbps LDAC). |
| **`S40_AUDIO_MODE_LE_UNICAST_CIS`** | `2` | Sends `AVCTP_PAUSE` to Classic A2DP, enables stereo **`2-CIS` (`FL \| FR`)** Unicast Sink (`30 ms` playout latency, `LC3 16_2..48_6` + super-wideband `32 kHz` bidirectional call mic). | Replaces stock S40's buggy A2DP Game Mode! Present in the app UI as **"LE Audio Low-Latency (LC3 Unicast)"** (`~20–30 ms` gaming & VoIP latency with zero A2DP buffer-starvation dropouts). |
| **`S40_AUDIO_MODE_AURACAST_BIS`** | `3` | Pauses Classic A2DP, suspends CIS (`s40_lea_cis_set_enabled(false)`), and dedicates ISO engine to stereo **`2-BIS` (`BIS[0]=1 FL`, `BIS[1]=2 FR`)** broadcast reception. | Activates automatically when joining a broadcast via `AURACAST_CONTROL (0x04)` or Android `BASS (0x184F)`. Show an active **"Listening to Auracast"** banner with a one-tap **"Leave Broadcast"** button (`AURACAST_CONTROL` `ACT_STOP = 0x00`). |

---

## 2. Cooperating on Auracast Across Every Operating System

A major ecosystem pain point today is that **only Android 14/15/16+ (on select Pixel/Samsung/flagship devices) provides a system-level Auracast Broadcast Assistant UI**, whereas **iOS, iPadOS, macOS, Windows 11, Linux, and older Android phones have zero OS UI to browse or join Auracast transmitters** (airport gates, gym TVs, cinema assistive audio, lecture halls, or friend's shared streams).

`phon-fw` solves this completely by running **both** standard Bluetooth SIG **`BASS 0x184F` (Scan Delegator)** and **autonomous on-headphone EA+PA scanning exposed over Custom GATT `PHON_OP_AURACAST_CONTROL (0x04)`** side-by-side (`services/src/auracast_mgr.c`)!

```mermaid
sequenceDiagram
    participant User as User (Any OS: iOS / macOS / Win / Linux / Android)
    participant App as Companion App (phon::core)
    participant FW as S40 Firmware (0002 / 0003 + BASS 0x184F)
    participant TX as Auracast Transmitter (TV / Airport / Laptop)

    User->>App: Opens "Auracast Broadcasts" (or scans QR code)
    App->>FW: 0x04 AURACAST_CONTROL [ACT_SCAN_START = 0x01]
    FW-->>App: 0x84 Rsp [STATUS_OK, STATE_SCANNING, bid=0]
    FW-->>App: 0x7F Notify (0003) [EVT_AURACAST_STATE = 0x05, SCANNING]
    TX-->>FW: Extended + Periodic Adv (0x1852 Broadcast_ID + Name + Encryption)
    loop Poll every 1.0 s while scanning (max 8s)
        App->>FW: 0x04 AURACAST_CONTROL [ACT_GET_SOURCES = 0x04]
        FW-->>App: 0x84 Rsp [count, (broadcast_id, rssi_dbm, encrypted, name[26])...]
    end
    User->>App: Taps Broadcast (enters password if encrypted == 1)
    App->>FW: 0x04 AURACAST_CONTROL [ACT_JOIN = 0x03, bid, enc, code[16]]
    Note over FW,TX: Stops scan -> Switches to 2-BIS mode -> BIG Create Sync (FL+FR)
    FW-->>App: 0x84 Rsp [STATUS_OK, STATE_BIG_SYNCED, bid]
    FW-->>App: 0x7F Notify (0003) [EVT_AURACAST_STATE = 0x05, BIG_SYNCED, bid]
```

### 2.1 Path A: Cooperating with Android 14+ Native `BluetoothLeBroadcastAssistant` (`BASS 0x184F`)

On Android 14+ (`Build.VERSION.SDK_INT >= 34`) when LE Audio is active:
1. **System Settings Coexistence**: If the user joins or leaves an Auracast stream directly from Android's System Settings QR scanner / Hearing Devices sheet, Android writes to `phon-fw`'s **`0x184F` BASS Control Point** (`s40_auracast_on_bass_write`).
2. **Automatic App UI Mirroring**: `services/src/auracast_mgr.c` and `platform/br50/hal_bt_radio.c` simultaneously update both `BASS` `Broadcast Receive State` **and** our Custom GATT `0003` **`PHON_EVT_AURACAST_STATE` (`0x05`)** notification!
   - If `auracast_state == S40_AURACAST_STATE_CODE_REQ (3)` (`bass_enc_state == 0x01`), either Android's system dialog *or* our companion app can prompt for the password and submit the 16-byte `Broadcast_Code` via `AURACAST_CONTROL` `ACT_JOIN (0x03)`!
   - Even on Android 14+, **still expose our in-app Custom GATT Auracast scanner**, because many Android OEM builds hide the system Broadcast Assistant behind developer flags or restrict it when connected via Classic A2DP!

### 2.2 Path B: Universal Custom GATT Auracast Flow (iOS, macOS, Windows, Linux, All Android)

1. **Start Autonomous Headphone Scan**:
   - Send `0x04` with `[0x01]` (`S40_AURACAST_ACT_SCAN_START`). The `JL7083F6` radio scans Extended + Periodic Advertisements (`0x1852` / `0x1851`) directly on the headphones — **zero host OS Periodic Advertising API support required!**
2. **Fetch Discovered Transmitters (`1.0 s` poll for `5–8 s`)**:
   - Send `0x04` with `[0x04]` (`S40_AURACAST_ACT_GET_SOURCES`).
   - Parse up to `8` `phon_auracast_source_entry_t` records (`32 B` each):
     - `broadcast_id` (`u32_le`, 24-bit `0x000001..0xFFFFFF`)
     - `rssi_dbm` (`int8_t`, e.g. `-48 dBm` — sort strongest RSSI first)
     - `encrypted` (`uint8_t`: `0` = Open Public Stream, `1` = Password / `Broadcast_Code` required, render lock icon)
     - `broadcast_name[26]` (UTF-8, NUL-terminated; fallback to `"Auracast #XXXXXX"` in hex if empty)
3. **Format the 16-Byte `Broadcast_Code` Correctly (Bluetooth SIG BAP §C.1 Rules!)**:
   - When `encrypted == 1`, a human-entered UTF-8 passcode string `S` (`1..16` UTF-8 bytes) is converted into `uint8_t broadcast_code[16]` by **copying the UTF-8 bytes starting at index `0` and padding any remaining bytes `[len..15]` with `0x00`**!
   - *Verify endianness carefully*: Over GATT (`BASS 0x184F` and our `PHON_OP_AURACAST_CONTROL` `ACT_JOIN`), `auracast_sink_set_broadcast_code(code)` expects the 16-byte array in normal string order (`"MyPass"` → `4D 79 50 61 73 73 00 00 00 00 00 00 00 00 00 00`). Reject UTF-8 passcodes longer than `16` bytes before sending.
4. **Join Stream (`ACT_JOIN = 0x03`)**:
   - Open stream (`6 B` payload): `[0x03, bid_b0, bid_b1, bid_b2, 0x00, 0x00]`.
   - Encrypted stream (`22 B` payload): `[0x03, bid_b0, bid_b1, bid_b2, 0x00, 0x01, code[0..15]]`.
5. **Leave Stream (`ACT_STOP = 0x00`)**:
   - Send `0x04` with `[0x00]`, then optionally send `SET_AUDIO_MODE (0x03)` `[0x00]` to return immediately to `Classic LDAC` playback on the user's phone/laptop.

---

## 3. Standard Auracast QR Code URI Parser (`BLUETOOTH:UUID:184F;...`)

Public venues (airports, museums, sports bars, conference stages) post **Bluetooth SIG Broadcast Audio URI** QR codes (`Bluetooth Assigned Numbers` / *Broadcast Audio URI Specification*). Adding camera QR scanning on iOS (`AVCaptureSession` / `DataScannerViewController`) and Android (`ML Kit` / `ZXing`) lets users join encrypted Auracast streams in **one scan** without waiting for discovery!

### 3.1 URI Syntax & Tag Reference

Example Auracast QR URI:
```text
BLUETOOTH:UUID:184F;BN:R2F0ZSAxMiBUVg==;BI:1A2B3C;BC:V2VsY29tZTEyMw==;AS:1;;
```

- Case-insensitive scheme prefix: `BLUETOOTH:` containing `UUID:184F;` (semicolon-delimited `KEY:VALUE` fields, terminated by `;;`).
- Key tags needed by `phon::core`:
  - **`BI:<hex>`** (*Broadcast_ID*, **required for direct join**): Up to 6 hex digits representing the 24-bit `uint32_t` `Broadcast_ID` (e.g. `BI:1A2B3C` → `0x001A2B3C`; `0` is invalid).
  - **`BN:<base64>`** (*Broadcast_Name*, optional): Standard RFC 4648 Base64-encoded UTF-8 name (`R2F0ZSAxMiBUVg==` → `"Gate 12 TV"`).
  - **`BC:<base64>`** (*Broadcast_Code*, optional): Standard Base64-encoded UTF-8 passcode (`V2VsY29tZTEyMw==` → `"Welcome123"` → zero-pad to `16` bytes `uint8_t[16]`, set `encrypted = true`!).
  - `AD:<12-hex>`, `AT:<0|1>`, `AS:<hex>`, `PI:<hex>`, `SM:<base64>` (Advertiser Address — **redact in logs per Zero-PII!** — Address Type, Advertising SID, PA Interval, Standard/Public Metadata).

### 3.2 Reference C++20 Parser for `phon::core`

```cpp
struct AuracastQrPayload {
    uint32_t broadcast_id = 0;          // 24-bit 0x000001..0xFFFFFF
    std::string broadcast_name;         // Decoded UTF-8 name (if BN: present)
    bool has_broadcast_code = false;
    std::array<uint8_t, 16> broadcast_code{}; // Zero-padded 16-byte key
};

[[nodiscard]] Result<AuracastQrPayload> parse_auracast_qr_uri(std::string_view uri) {
    // 1. Validate "BLUETOOTH:" prefix (case-insensitive)
    if (uri.size() < 18) {
        return Result<AuracastQrPayload>::failure(ErrorCode::InvalidArgument, "URI too short");
    }
    std::string upper_prefix(uri.substr(0, 10));
    for (char& c : upper_prefix) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    if (upper_prefix != "BLUETOOTH:") {
        return Result<AuracastQrPayload>::failure(ErrorCode::InvalidArgument, "Not a BLUETOOTH: URI");
    }

    AuracastQrPayload out{};
    bool saw_184f = false;
    std::string_view body = uri.substr(10);

    while (!body.empty()) {
        const size_t semi = body.find(';');
        std::string_view token = (semi == std::string_view::npos) ? body : body.substr(0, semi);
        body = (semi == std::string_view::npos) ? std::string_view{} : body.substr(semi + 1);
        if (token.empty()) continue; // Handles trailing ";;"

        const size_t colon = token.find(':');
        if (colon == std::string_view::npos) continue;
        std::string key(token.substr(0, colon));
        for (char& c : key) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
        std::string_view val = token.substr(colon + 1);

        if (key == "UUID" && (val == "184F" || val == "184f")) {
            saw_184f = true;
        } else if (key == "BI") {
            uint32_t bid = 0;
            auto [ptr, ec] = std::from_chars(val.data(), val.data() + val.size(), bid, 16);
            if (ec != std::errc{} || ptr != val.data() + val.size() || bid == 0 || bid > 0x00FFFFFFu) {
                return Result<AuracastQrPayload>::failure(ErrorCode::InvalidArgument, "Invalid BI Broadcast_ID");
            }
            out.broadcast_id = bid;
        } else if (key == "BN") {
            out.broadcast_name = base64_decode_utf8(val);
        } else if (key == "BC") {
            const std::vector<uint8_t> decoded = base64_decode_bytes(val);
            if (decoded.empty() || decoded.size() > 16u) {
                return Result<AuracastQrPayload>::failure(ErrorCode::InvalidArgument, "BC Broadcast_Code > 16 bytes");
            }
            out.broadcast_code.fill(0);
            std::copy(decoded.begin(), decoded.end(), out.broadcast_code.begin());
            out.has_broadcast_code = true;
        }
        // Intentionally ignore AD: (advertiser MAC) in logs/UI to uphold Zero-PII!
    }

    if (!saw_184f) {
        return Result<AuracastQrPayload>::failure(ErrorCode::InvalidArgument, "Missing UUID:184F tag");
    }
    if (out.broadcast_id == 0) {
        // Rare QR without BI: fall back to ACT_SCAN_START + match by out.broadcast_name!
        return Result<AuracastQrPayload>::failure(ErrorCode::InvalidArgument, "Missing BI tag; use scan fallback");
    }
    return Result<AuracastQrPayload>::success(std::move(out));
}
```

Once parsed, `S40CustomGattDriver` immediately sends a single `PHON_OP_AURACAST_CONTROL` (`0x04`) `ACT_JOIN (0x03)` frame with `out.broadcast_id` and `out.broadcast_code` — joining the encrypted stereo broadcast in `< 300 ms` on **any** phone or desktop OS!

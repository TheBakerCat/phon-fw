# OTA, Crash Dumps & Recovery

## `.ufw` vs. `.phonota`

`tools/pack_phon_fw.py` builds two firmware images from `app.bin`:

- **`phon_s40.ufw`** — JieLi `JLUFW` v4 archive (`ANCIF` marked `type = 0x00` so factory calibration is never overwritten). Used for initial migration from stock firmware over RCSP or for bare-metal MaskROM USB ISP flashing.
- **`phon_s40.phonota`** — `128 B` signed header + encrypted bank ciphertext (no `h1000` prefix; firmware writes `h1000` itself on finalize). Used for all BLE GATT updates once `phon-fw` is running.

Full header and wire layouts are in [`deps/phon-proto/docs/PROTOCOL.md`](../deps/phon-proto/docs/PROTOCOL.md).

## Dual-bank BLE OTA (`services/src/ota_dualbank.c`)

Uploading a ~930 KB `.phonota` over BLE GATT (`ATT MTU 509`) takes roughly 4–5 minutes end-to-end.

1. **Pre-flight checks:** validate `.phonota` locally (`magic`, `hw_id`, `hdr_crc16`, `ecrc`, `SHA-256`) and verify `battery_pct >= 20` (or USB-C VBUS present). Remember `active_bank` (`1` or `2`).
2. **Prepare (`OTA_BEGIN` `0x30`):** send the `103 B` signed manifest (`[image_size, ecrc, flags=0x01, sha256[32], ecdsa_sig[64]]`). The headset replies `0x0A PENDING` while checking the signature and erasing the inactive bank. Poll `0x30` with `0 B` payload until `0x00 OK` returns `[window_bytes=4096, max_chunk=508]`.
3. **Stream (`OTA_DATA` `0x0004`):** write raw ciphertext chunks via `WriteWithoutResponse` (no `"PH"` framing), pausing every `4096 B` for `PHON_EVT_OTA_WINDOW_ACK` (`0x07`) on `TELEM`.
   - Slice each 4096 B window cleanly so the offset lands on an exact 4 KB boundary — for example `8 × 508 B + 32 B` or `16 × 256 B` (clamped to the OS `WriteWithoutResponse` limit and 4-byte aligned).
   - Respect OS BLE backpressure (`canSendWriteWithoutResponse` / `peripheralIsReady` on Apple platforms; wait for `onCharacteristicWrite` on Android).
   - Framed `0x31` on `CMD_RSP` (`<= 499 B` data per frame) works as a slower fallback if raw `0x0004` streaming is unavailable.
4. **Finalize (`OTA_FINALIZE` `0x32`, `0 B`):** replies `0x0A PENDING` while reading back the written bank from NOR flash to verify `CRC-16/XMODEM`, `SHA-256`, and ECDSA P-256. Poll `0x32` until `0x00 OK` (`[total_bytes:u32]`), then power-cycle the headset.

You can also upload directly from macOS using the standalone CLI tool:

```bash
swift tools/ble_ota.swift --upload \
    --public-key build-br50/phon_ota_trusted_key.h \
    build-br50/phon_s40.phonota
```

## Tentative boot, bank switching, and rollback

On `OTA_FINALIZE`, the firmware writes a `32 B` `PHTB` tentative guard at `0x1F3000` (`state_bits = 0xFF`, `timeout_ms = 15000`) and then writes the new bank's `h1000` header with `seq = active_seq + 1`.

```text
0xFF (armed) -> 0xFE (booting, 15 s window) -> 0x00 (confirmed once BT/audio init completes)
                                            -> 0xF0 (crash / WDT / timeout -> auto-rollback)
```

Because `state_bits` only transitions `1 -> 0`, no flash erase is needed during boot. If the new bank crashes or hangs before confirming, the guard invalidates its `h1000` by programming 32 zero bytes in place (`eh = 0xDFFF` vs expected CRC `0xAC87`), and the next reset boots the previous bank.

Two manual bank commands exist over GATT:
- **`SWITCH_BANK` (`0x37`, `[target_bank, "BNK!"]`):** non-destructive. Validates the target bank, promotes its `h1000.seq` to `active_seq + 1` via read-modify-erase-write of only its first 4 KB sector without touching the active bank, and reboots.
- **`OTA_ROLLBACK` (`0x33`, `"RBK!"`):** destructive emergency rollback. Zeroes the active bank's `h1000` (`0x00 * 32`) and reboots (rejected with `ERR_STATE` if the opposite bank has no valid image).

## Crash dumps and device logs

On any CPU exception or watchdog reset, `crash_store.c` appends a `128 B` `phon_crash_record_t` (`magic = "PHON"` = `4E 4F 48 50` LE) to NOR sector `0x1F4000..0x1F4FFF` (32 slots per sector) without calling `malloc`.

- Over BLE GATT: read crash records with `READ_CRASH_DUMP` (`0x35`, `0x01` clears, `0x02` marks read) and read the 4 KB timestamped runtime log ring with `READ_DEVICE_LOGS` (`0x38`).
- Offline symbolication against the matching `.elf` / `.lst`:

```bash
python3 tools/usb_rescue_cli.py crash-decode crash_or_dump.bin \
    --lst build-br50/phon-fw-jl708n.lst
```

Key addresses when reading raw `RETI` / `RETS`: XIP flash code starts at `0x04000100`, SRAM (`data_code` / stacks) at `0x00100000`, MaskROM at `0x000F0000`.

## USB-C rescue ladder

None of these recovery paths require opening the earcups:

1. **USB-C `CDC ACM` console** (runs alongside Bluetooth without dropping audio):
   ```bash
   python3 tools/usb_rescue_cli.py console
   ```
   Supports `help`, `status`, `crash`, `crash clear`, `rollback`, `dfu`, `led_probe [pin]`, `tone <1..16|all>`, and `peq worker <on|off>`.
2. **Custom Vendor HID (`0xFF02`):** `python3 tools/usb_rescue_cli.py dfu` sends `53 34 30 DF` to jump into MaskROM DFU (`53 34 30 C0 <0|1>` reads crash slots, `53 34 30 C1` clears).
3. **Hardware bank rollback chord (`< 10 ms` pre-OS):** hold `ANC` + `Vol-` while powering on to zero the active `h1000` and boot the opposite bank.
4. **Hardware MaskROM USB DFU chord (`< 10 ms` pre-OS):** hold `ANC` while plugging in USB-C (`VBUS = 1`) to enter JieLi MaskROM USB ISP (`VID 0x4C4A`) and re-flash `phon_s40.ufw`.

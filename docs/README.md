# phon-fw Documentation

Technical notes on how `phon-fw` is structured and how it runs on Haylou S40 (`JL7083F6` / `br50`).

- [Architecture & hardware safety](architecture.md) — 7-layer layout, HAL boundary, what SDK blobs are gone vs. still linked, board pinout guards, and bring-up steps.
- [Audio, PEQ, cues & ANC](audio.md) — differential DAC setup, 64-band hardware PEQ, factory driver curve, synthesized audio cues, and Hybrid / Smart ANC.
- [Bluetooth, LE Audio & Auracast](bluetooth.md) — BLE GATT advertising and CTKD quirks, OS-specific client notes, runtime audio mode switching, and Auracast QR URIs.
- [Power, battery & IMU](power-and-sensors.md) — 1% LiPo sensing and load compensation, sleep tiers with P11 motion wake, and head/shell gestures.
- [OTA, crash dumps & recovery](ota-and-recovery.md) — `.ufw` vs. `.phonota`, dual-bank tentative boot and rollback, crash record decoding, and USB-C rescue tools.
- [Porting to new boards & SoCs](porting.md) — adding a board under `boards/`, implementing a `platform/<soc>/` HAL backend, and wiring Auto-OTA.

For the binary BLE GATT framing, opcodes, and container byte layouts, see the wire protocol spec in [`deps/phon-proto/docs/PROTOCOL.md`](../deps/phon-proto/docs/PROTOCOL.md) (or the [phon-proto](https://github.com/TheBakerCat/phon-proto) repository).

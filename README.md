# phon-fw

[![build](https://img.shields.io/github/actions/workflow/status/thebakercat/phon-fw/ci.yml?style=flat-square&label=build)](https://github.com/TheBakerCat/phon-fw/actions/workflows/ci.yml)
[![release](https://img.shields.io/github/v/release/thebakercat/phon-fw?style=flat-square&color=555)](https://github.com/TheBakerCat/phon-fw/releases)
[![license](https://img.shields.io/badge/license-BSD--3--Clause-555?style=flat-square)](LICENSE)
[![Telegram](https://telegram-badge.vercel.app/api/telegram-badge?channelId=@thebakerc_at&style=flat-square)](https://t.me/thebakerc_at)

> [!NOTE]
> Most of this codebase was written with AI. If you find this unacceptable and are experiencing butthurt, feel free to leave this repository and write your own absolutely true implementation.

>[!CAUTION]
> This project is provided "as is". Flashing custom firmware can brick your device — proceed at your own risk.

Open-source firmware for headphones with JL SoCs based on JieLi SDKs.

At this moment, phon primarily supports and is developed for Haylou S40, but can be ported to other platforms.
Check [platform/](platform) and [boards/](boards) (`boards/phon_s40/`, `boards/generic_br28/`) for more info.
See [the porting guide](docs/porting.md) for adding a new board or SoC backend.

Replaces the stock firmware's control protocol, EQ, IMU, and OTA stack while preserving per-unit factory ANC calibration.

## Features

- Audio: LDAC (up to 96 kHz / 24-bit), LE Audio (Unicast & Auracast), 64-band hardware PEQ, optional psychoacoustics, and 48 kHz stereo convolver.
- ANC: Hybrid ANC using factory calibration data, plus adaptive Smart ANC and fit check.
- Control & updates: Binary BLE GATT protocol (`phon-proto`), signed dual-bank `.phonota` updates with automatic rollback, crash logs, and USB-C console / DFU recovery.
- Sensors: ICM-42607-P head/shell gestures and low-power motion wake.

## Build & test

Run the host test suite (macOS / Linux, ASan + UBSan):

```bash
make test
```

Build firmware images for S40 (`phon_s40.ufw` and signed `phon_s40.phonota`):

```bash
./tools/setup_toolchain.sh
make fw
```

Build the `br28` skeleton target:

```bash
make fw-br28
```

Build overrides (`PHON_BOARD`, `JIELI_BR50_SDK_DIR`, `JIELI_BR28_SDK_DIR`, `PHON_TOOLCHAIN_DIR`, `PHON_BASE_UFW`, `PHON_OTA_KEY_FILE`) are documented in [`Makefile`](Makefile).

## Recovery & USB tools

- USB DFU: hold `ANC` while plugging in USB-C.
- Bank rollback: hold `ANC` + `Vol-` on power-on to switch back to the previous bank.
- USB console & diagnostics:

```bash
python3 tools/usb_rescue_cli.py console
python3 tools/usb_rescue_cli.py crash-decode dump.bin --lst build-br50/phon-fw-jl708n.lst
```

## Documentation & related projects

- [Architecture](docs/architecture.md) · [Porting](docs/porting.md) · [Documentation](docs/README.md)
- Wire protocol: [phon-proto](https://github.com/TheBakerCat/phon-proto)
- Client library: [libphon](https://github.com/TheBakerCat/libphon)
- Companion apps: [Android](https://github.com/TheBakerCat/openhaylou-android) · [iOS / macOS](https://github.com/TheBakerCat/openhaylou-ios) · [Desktop](https://github.com/TheBakerCat/openhaylou-desktop)

## License

BSD-3-Clause. See [`LICENSE`](LICENSE).

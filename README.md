# ibScalePhotonFeederV2

**ibScalePhotonFeederV2** is the open-source hardware and MicroPython firmware release of the ibScale RP2354A SMD tape feeder motherboard. It is designed to be compatible with the [LumenPNP V2 8/12/16/24 mm feeders](https://github.com/opulo-inc/feeder).

It uses a **Raspberry Pi RP2354A** to drive the tape feed and cover-film peel motors through dual current-sensing H-bridges with quadrature feedback. The feeder reads its slot address over 1-Wire and communicates on the RS-485 bus using the Photon protocol.

> **Status: untested.** Firmware `2.0.0` has not been tested on real hardware yet. It has only passed the host tests and a full build.

Three names appear in this repository. **`ibScalePhotonFeederV2`** is the project, **`PhotonFeederRP2350`** is its firmware build target, and **`Feeder_RP2350`** is its KiCad project.

![ibScalePhotonFeederV2 Front](FeederFront.png)

---

## Documentation

- **[`docs/user-guide.md`](docs/user-guide.md)** — Flashing, USB console, unloaded calibration, 8-pocket loaded-tape tuning, slot addressing, OpenPnP setup, buttons, and LEDs.
- **[`docs/troubleshooting.md`](docs/troubleshooting.md)** — LED symptom matrix, motion result codes, supervisor faults, shop-floor issues, crash logs, and hardware A/B rollback.
- **[`docs/hardware.md`](docs/hardware.md)** — `Feeder_RP2350` Rev `2.0.0` electrical reference. Covers power rails, `U8` RP2354A pinout, `IPROPI` math, connectors `J1`–`J6`, and test points `TP1`–`TP13`.
- **[`docs/architecture.md`](docs/architecture.md)** — Dual-core design, zero-XIP Core 1 SRAM motion loop, PWM-midpoint DMA sampling, control laws, PIO programs, native RP2350 A/B OTA, and build instructions.
- **[`docs/protocol-and-config.md`](docs/protocol-and-config.md)** — RS-485 Photon protocol, GluonPNP extensions `0xB0`–`0xBC`, `.gpfw` v2 bundle layout, and the complete `SysConfig` dictionary.
- **[`CHANGELOG.md`](CHANGELOG.md)** — What changed in each release.
- **[View Schematic & PCB in Browser (KiCanvas)](https://kicanvas.org/?github=https%3A%2F%2Fgithub.com%2FibScale%2FibScalePhotonFeederV2%2Ftree%2Fmain%2Fpcb)** — Interactive in-browser KiCad schematic and layout viewer.
- **[`pcb/schematic.pdf`](pcb/schematic.pdf)** and **[`pcb/ibom.html`](pcb/ibom.html)** — Exported schematic PDF and interactive HTML BOM.

---

## Hardware Highlights

- **MCU:** Raspberry Pi **RP2354A** QFN-60. Dual Cortex-M33 @ 150 MHz with 2 MB stacked flash and a `12 MHz` crystal.
- **Motors & Current Sense:** Two **DRV8213** H-bridges driven by center-aligned `25 kHz` slow-decay PWM. A `5 kHz` SRAM C engine on Core 1 reads midpoint DMA `IPROPI` samples at `1.05 V/A` with a `~486 mA` hardware trip limit. Drive runs a cascaded trajectory and feedforward PID loop with cycle-by-cycle current limiting. Peel couples drive velocity with a 2-point speed-matched baseline for constant tension.
- **Drive Encoder:** `J2` quadrature A/B inputs decoded at 4× resolution in `PIO0 SM0`.
- **Slot EEPROM:** `PIO1 SM0` 1-Wire master on `J3.5` for the rail's DS28E07 address chip.
- **RS-485:** `THVD1400D` transceiver with `UART0` RX and `PIO1 SM1` auto-`DE`/`~RE` TX. Uses a zero-allocation RX ring buffer with early address filtering.
- **Power & Protection:** `24 V` rail input protected by a `0.75 A` PTC fuse, `SMAJ24A` TVS, and `SS210` reverse-polarity diode. Two `LMR51420` bucks generate `~9.85 V` for motors and `~3.33 V` for logic. A `TLV74311PDBV` LDO supplies `1.1 V` core power. USB-C powers logic for bench flashing while firmware inhibits motors below `7.5 V`.
- **UI & Debug:** RGB status LED, `UP`, `DOWN`, and `BOOT` buttons, USB-C, and Tag-Connect SWD.
- **PCB:** `71.55 × 80.00 mm` 4-layer board with `7628` prepreg under CERN-OHL-S-2.0. Inspect the schematic and layout in your browser with [KiCanvas](https://kicanvas.org/?github=https%3A%2F%2Fgithub.com%2FibScale%2FibScalePhotonFeederV2%2Ftree%2Fmain%2Fpcb), or open [`pcb/ibom.html`](pcb/ibom.html) for interactive assembly placement.

---

## Quick Start

### 1. Build Firmware

```bash
git clone https://github.com/ibScale/ibScalePhotonFeederV2.git
cd ibScalePhotonFeederV2/mpy
./build.sh                 # builds mpy-cross, factory.uf2, firmware.uf2, and firmware.gpfw OTA bundle
./build.sh deploy          # optional: build, then load firmware.uf2 over USB with picotool
```

`vendor/micropython` is pinned to an exact upstream development commit, because the C modules and OTA code are built against that revision. Don't move the submodule to another version without retesting.

`./build.sh` automatically initializes `vendor/micropython` and the required RP2 port submodules: `pico-sdk`, `mbedtls`, `micropython-lib`, and `tinyusb`. Build outputs land in `mpy/build/PhotonFeederRP2350/`. Artifacts include `factory.uf2`, `partition_table.uf2`, `firmware.uf2`, `firmware.gpfw`, `.bin`, `.hex`, and `.elf`. See [`docs/architecture.md`](docs/architecture.md#building-and-testing) for required host build tools. These include picotool `2.x` with USB support, which needs the `libusb` development headers, and its Linux udev rule.

### 2. Flash

- **Initial blank-chip UF2 flash:** Hold **BOOT** button `SW3` while plugging in USB-C. Copy `mpy/build/PhotonFeederRP2350/factory.uf2` to the `RP2350` drive. This writes the partition table and Firmware A without touching LittleFS.
- **Native A/B OTA update:** Updates C `_feeder_motion`, the MicroPython VM, and Python modules together. Validates, streams directly into the inactive partition, verifies flash read-back, reboots into hardware `TBYB` trial mode, and confirms:
  ```bash
  cd mpy
  ./flash_ota.py /dev/ttyACM0 build/PhotonFeederRP2350/firmware.gpfw
  ```

### 3. Bring-Up & Tuning

Connect the 24 V rail. Open the USB serial console by pressing **`ESC` three times** within 1 second:

1. **Initial unloaded calibration — key `5`:** Run with **no tape loaded**. Verifies drive, encoder, and peel directions. Fits the drive friction and velocity model, measures the 2-point peel drag baseline across `25%`, `50%`, and `100%`, and tests buttons and RGB LED wiring.
2. **Optional loaded-tape tuning — key `6`:** Most useful for small components like 0402 and 0603 with tight pick windows or difficult tape. Uses the `4 KB` Core 1 flight recorder to tune and verify loaded feeds in just 8 pockets.
3. **Slot address — key `7`:** Reads or programs the DS28E07 slot EEPROM address from `1` to `239`. Also sets a local `system.slot_id` override if a rail EEPROM fails.

---

## Repository Structure

```
ibScalePhotonFeederV2/
├── .gitmodules                  # Pinned vendor/micropython submodule
├── LICENSE                      # Licensing summary: GPL-3.0-only + CERN-OHL-S-2.0
├── CHANGELOG.md                 # What changed in each release
├── .github/workflows/           # CI (lint, tests, build) and tagged releases
├── docs/
│   ├── user-guide.md            # Flashing, calibration, tuning, addressing & OpenPnP
│   ├── troubleshooting.md       # LEDs, result codes, faults & recovery
│   ├── hardware.md              # Schematic, PCB, power, pinout & connector reference
│   ├── architecture.md          # Core 1 SRAM motion, DMA, PIO, OTA & build guide
│   └── protocol-and-config.md   # RS-485 protocol, .gpfw format & SysConfig reference
├── mpy/
│   ├── LICENSE                  # GPL-3.0-only firmware license
│   ├── LICENSE.BSD-3-Clause.txt # License of the pico-examples PIO programs and board header
│   ├── licenses/                # Third-party license texts missing from the MicroPython tree
│   ├── build.sh                 # Builds factory.uf2, firmware.uf2, and firmware.gpfw
│   ├── partitions.json          # RP2350 2 MB native A/B partition table
│   ├── pack_ota.py              # Native A/B .gpfw v2 packer and factory.uf2 combiner
│   ├── flash_ota.py             # Zero-dependency USB serial OTA uploader & verifier
│   ├── pack_licenses.py         # Collects third-party licenses for binary releases
│   ├── ruff.toml                # Linter settings
│   ├── manifest.py              # Frozen module manifest
│   ├── cmodules/
│   │   ├── feeder_motion/       # SRAM Core 1 5 kHz C motion, PWM-DMA & trace module
│   │   └── feeder_ota/          # Native RP2350 A/B OTA & untranslated LittleFS Flash
│   ├── tests/                   # CPython pytest suite (python3 -m pytest tests)
│   └── firmware/                # Frozen MicroPython firmware: core -> hal -> base -> app
├── pcb/
│   ├── LICENSE                  # CERN-OHL-S-2.0 hardware license
│   ├── Feeder_RP2350.kicad_pro  # KiCad project, schematic & layout
│   ├── schematic.pdf            # Exported schematic PDF
│   ├── ibom.html                # Interactive HTML BOM
│   └── library/                 # Local KiCad symbols, footprints & 3D STEP models
├── references/                  # Component datasheets
└── vendor/
    └── micropython/             # Upstream MicroPython git submodule
```

---

## Contributing

Issues and pull requests are welcome. Before opening a pull request that touches the firmware:

1. From `mpy/`, run the host tests with `python3 -m pytest tests` and the linter with `ruff check`.
2. Run `./build.sh` and check that it completes.
3. Test on a real feeder if you changed motion, PIO, ADC, RS-485, or OTA code, and say what you tested. The host tests cover the C control step but not the hardware setup or drivers. See [`docs/architecture.md`](docs/architecture.md#host-tests) for what they do cover.

New `SysConfig` keys need a default in `mpy/firmware/defaults.py` and a row in [`docs/protocol-and-config.md`](docs/protocol-and-config.md). By contributing, you agree to license your changes under the license of the files you change.

---

## License

- **Firmware in `mpy/`:** Licensed under [GPL-3.0-only](mpy/LICENSE) unless a file's SPDX tag says otherwise. PIO programs in `mpy/firmware/hal/encoder.py` and `mpy/firmware/hal/onewire.py` derive from `pico-examples` under [BSD-3-Clause](mpy/LICENSE.BSD-3-Clause.txt). The board header `mpy/photonfeederrp2350.h` is BSD-3-Clause too.
- **Hardware in `pcb/`:** Licensed under [CERN-OHL-S-2.0](pcb/LICENSE). The `pcb/library/3D/RP2354A.step` model is © Raspberry Pi Ltd under [`pcb/library/3D/RP2354A.LICENSE.txt`](pcb/library/3D/RP2354A.LICENSE.txt).
- **Firmware binaries:** They also contain third-party code such as MicroPython and the Pico SDK. `./build.sh` collects those licenses in `THIRD_PARTY_LICENSES.txt`. Include that file, [`mpy/LICENSE`](mpy/LICENSE), and [`mpy/LICENSE.BSD-3-Clause.txt`](mpy/LICENSE.BSD-3-Clause.txt) whenever you distribute the binaries, along with the source code or a link to it.
- See [`LICENSE`](LICENSE) for the repository licensing summary.

© 2026 ibScale.

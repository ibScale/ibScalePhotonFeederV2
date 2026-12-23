# Hardware Reference — `Feeder_RP2350` Rev 2.0.0

Hardware reference for the **ibScalePhotonFeederV2** controller PCB Rev `2.0.0`. Source files are `pcb/Feeder_RP2350.kicad_sch` and `pcb/Feeder_RP2350.kicad_pcb`. It is an RP2354A drop-in motherboard for the LumenPNP V2 feeder platform. The board outline, connector placements, and mounting holes reference the [Opulo LumenPNP V2 Feeder](https://github.com/opulo-inc/feeder).

See [`pcb/schematic.pdf`](../pcb/schematic.pdf) for the plotted schematic. See [`pcb/ibom.html`](../pcb/ibom.html) for interactive assembly placement. Component datasheets live in [`references/`](../references/). For bring-up and calibration steps see [`user-guide.md`](user-guide.md). For motion control and firmware internals see [`architecture.md`](architecture.md).

---

## Board Overview

| Property | Value |
|:--|:--|
| Schematic / PCB | `Feeder_RP2350` Rev `2.0.0` |
| License | CERN-OHL-S-2.0 |
| Dimensions | `71.55 mm × 80.00 mm` |
| Stackup | 4-layer: `F.Cu`, `In1.Cu`, `In2.Cu`, and `B.Cu` with `7628` prepreg |
| MCU | Raspberry Pi **RP2354A** `U8` QFN-60. Dual Cortex-M33 @ 150 MHz with 2 MB internal flash |
| Mounting Holes | `6× Ø 3.20 mm` NPTH perimeter holes |

---

## Power & Protection

- **24 V rail:** Enters on `J3.1` and `TP10`. Protected by `0.75 A` PTC fuse `F1`, `SMAJ24A` TVS `D4`, and `SS210` reverse-polarity diode `D6` feeding `VDC`.
- **`+10V` motor rail:** `LMR51420` buck `U5` regulates `VDC` to `~9.85 V` nominal for motor H-bridges `U1` and `U2`.
- **USB-C bench power:** `J4` feeds `+10V` at `~4.65 V` through Schottky diode `D5` `B5819W`. This keeps `+3.3V` regulated for flashing and console access. Firmware inhibits motor moves below `7.5 V` via `motion.min_motor_v`.
- **`+3.3V` logic rail:** `LMR51420` buck `U4` regulates to `~3.33 V` for the MCU, RS-485, encoder, and 1-Wire bus.
- **`+1.1V` core rail:** External `TLV74311PDBV` LDO `U7` powers RP2354A `DVDD`. Setting `hardware.vreg.external_dvdd = true` puts the internal buck in Hi-Z.

---

## MCU `U8` `RP2354A` Pinout

The target silicon is the **A4-stepping** RP2354A; the boot banner prints the stepping read from `SYSINFO.CHIP_ID` and warns on anything else. The RP2354A has 2 MB of internal stacked flash partitioned for native hardware A/B updates: `4 KB` partition table, `896 KB` Firmware A, `896 KB` Firmware B, `248 KB` LittleFS data, and `4 KB` reserved top sector. Crystal `Y1` (Abracon `ABM8-272-T3`, with `15 pF` load capacitors `C30` and `C31` and `1 kΩ` series resistor `R35`) provides the `12 MHz` clock.

| Signal | Net | Connected To | Peripheral |
|:--|:--|:--|:--|
| `GP0` | `/RS485_TX` | `U3.4` `DI` | `PIO1 SM1` TX or `UART0` TX fallback |
| `GP1` | `/RS485_RX` | `U3.1` `RO` | `UART0` RX `IRQ_RXIDLE` |
| `GP2` | `/RS485_DE` | `U3.3` `DE` | `PIO1 SM1` side-set bit 0 |
| `GP3` | `/~{RS485_RE}` | `U3.2` `~RE` | `PIO1 SM1` side-set bit 1 |
| `GP4` | `/1WIRE` | `J3.5`, `D7` | `PIO1 SM0` 1-Wire master |
| `GP5` | `/~{I2C_IRQ}` | Unrouted | Reserved for optional `MT6701CT` `~CS` |
| `GP6` | `/I2C_SDA` | Unrouted | Reserved for optional `MT6701CT` `DO` |
| `GP7` | `/I2C_SCL` | Unrouted | Reserved for optional `MT6701CT` `CLK` |
| `GP8` | `/DRIVE_ENC_B` | `J2.4`, `TP12` | `PIO0 SM0` quadrature `in_base = GP8` |
| `GP9` | `/DRIVE_ENC_A` | `J2.3`, `TP13` | `PIO0 SM0` quadrature |
| `GP10` | `/DRIVE2` | `U2.5` `IN2` | `PWM 5A` at 25 kHz |
| `GP11` | `/DRIVE1` | `U2.6` `IN1` | `PWM 5B` at 25 kHz |
| `GP12` | `/PEEL1` | `U1.6` `IN1` | `PWM 6A` at 25 kHz |
| `GP13` | `/PEEL2` | `U1.5` `IN2` | `PWM 6B` at 25 kHz |
| `GP14`–`GP20` | NC | Unconnected | Spare |
| `GP21` | `/SW_UP` | `SW2` `UP` | Active-low GPIO input |
| `GP22` | `/LED_B` | `D8` Blue | `PWM 3A` at 1 kHz active-low |
| `GP23` | `/LED_R` | `D8` Red | `PWM 3B` at 1 kHz active-low |
| `GP24` | `/LED_G` | `D8` Green | `PWM 4A` at 1 kHz active-low |
| `GP25` | `/SW_DOWN` | `SW1` `DOWN` | Active-low GPIO input |
| `GP26` | `/IMON_PEEL` | `U1.8` `IPROPI` | `ADC0` |
| `GP27` | `/IMON_DRIVE` | `U2.8` `IPROPI` | `ADC1` |
| `GP28` | `/VMON_10V` | `+10V` divider | `ADC2` |
| `GP29` | `/VMON_VDC` | `VDC` divider | `ADC3` |
| `SWCLK` / `SWDIO` | `/SWCLK`, `/SWDIO` | `J5`, `J6` | SWD debug |
| `~RESET` | `/~{RESET}` | `J5.3`, `J6.3` | Chip reset |
| `USB_D-` / `USB_D+` | `/USB_Dm-`, `/USB_Dm+` | `U6` → `J4` | USB 2.0 FS |
| `~BOOT` | `/~{BOOT}` | `SW3` `BOOT` | UF2 bootloader select |

`GP5`–`GP7` are not broken out on Rev `2.0.0`. Leave `hardware.output_encoder.enable = false` so they stay Hi-Z.

---

## Subsystems

- **Motors & Current Sensing:** `U1` peel and `U2` drive are `DRV8213DSG` H-bridges powered from `+10V` at `~9.85 V`. Both use center-aligned `25 kHz` slow-decay PWM with midpoint DMA `IPROPI` current sampling. Current sensing scales at `1.05 V/A` using `1050 µA/A` into `1 kΩ` for a hardware trip near `486 mA`. Firmware caps current at `400 mA` with a `380 mA` default stall threshold.
- **Drive Encoder:** `J2` feeds `PIO0 SM0` for 4× hardware quadrature decoding. Default scaling is `22.546 ticks / 0.1 mm`.
- **RS-485:** `THVD1400D` 500 kbps transceiver `U3` with `SM712` TVS `D3`. `UART0` handles RX on `GP1`. `PIO1 SM1` drives TX on `GP0` with cycle-exact `DE`/`~RE` control on `GP2` and `GP3`.
- **1-Wire:** `PIO1 SM0` on `GP4` reads the rail's **DS28E07** slot-address EEPROM on `J3.5`. ESD protection uses `TPD1E01B04DPY` `D7`.
- **USB-C:** Connector `J4` runs through `ECMF02-2AMX6` filter/ESD array `U6` to the MCU. It also supplies `5 V` bench power via `D5`.
- **SWD:** Connectors `J5` and `J6` provide Tag-Connect `TC2030-IDC-NL` and `TC2030-IDC-FP` footprints.
- **UI:** Active-low RGB status LED `D8` plus active-low `UP`, `DOWN`, and `BOOT` buttons `SW2`, `SW1`, and `SW3`.

### Analog Telemetry `ADC0`–`ADC4`

| Channel | Pin | Net | Scaling |
|:--|:--|:--|:--|
| `ADC0` | `GP26` | `/IMON_PEEL` | `1.05 V/A` |
| `ADC1` | `GP27` | `/IMON_DRIVE` | `1.05 V/A` |
| `ADC2` | `GP28` | `/VMON_10V` | `×11.0`: `~9.85 V` → `0.895 V` |
| `ADC3` | `GP29` | `/VMON_VDC` | `×11.0`: `24.0 V` → `2.18 V` |
| `ADC4` | Internal | Die Temp | `27 - (V - 0.706) / 0.001721` °C |

---

## Connector Pinouts

### `J1` — Peel Motor: Molex `53398-0271`, 1.25 mm vertical

| Pin | Net | Connected To |
|:--|:--|:--|
| 1 | `PEEL1` | `U1.2` `OUT1`, `TP1` |
| 2 | `PEEL2` | `U1.3` `OUT2`, `TP2` |
| MP | `GND` | Mounting tabs |

### `J2` — Drive Motor + Encoder: Molex `53261-0671`, 1.25 mm horizontal

| Pin | Net | Connected To |
|:--|:--|:--|
| 1 | `DRIVE1` | `U2.2` `OUT1`, `TP6` |
| 2 | `GND` | Ground |
| 3 | `DRIVE_ENC_A` | `U8` `GP9`, `TP13` |
| 4 | `DRIVE_ENC_B` | `U8` `GP8`, `TP12` |
| 5 | `+3.3V` | Encoder supply |
| 6 | `DRIVE2` | `U2.3` `OUT2`, `TP7` |
| MP | `GND` | Mounting tabs |

### `J3` — Rail Interface: Kyocera/AVX `009155005541006`, 5-pos

| Pin | Net | Function |
|:--|:--|:--|
| 1 | `Net-(J3-Pin_1)` | Pre-fuse `24 V` input, `TP10` |
| 2 | `GND` | Ground |
| 3 | `/RS-485-` | RS-485 B / `-`, `U3.7`, `TP5` |
| 4 | `/RS-485+` | RS-485 A / `+`, `U3.6`, `TP4` |
| 5 | `1WIRE` | DS28E07 slot EEPROM, `TP11` |
| MP | `GND` | Mounting tabs |

### `J4` — USB-C 2.0: GCT `USB4105-xx-A`, 16-pin

| Pins | Net | Function |
|:--|:--|:--|
| `A4, A9, B4, B9` | `VBUS` | Feeds `+10V` via `D5` |
| `A5` / `B5` | `CC1` / `CC2` | `5.1 kΩ` pull-downs |
| `A6, B6` / `A7, B7` | `USB_Dc+` / `USB_Dc-` | To `U6` → `U8` |
| `A1, A12, B1, B12, S1` | `GND` | Ground and shield |

### `J5` / `J6` — SWD Debug: Tag-Connect `TC2030`

| Pin | Net | Function |
|:--|:--|:--|
| 1 | `+3.3V` | Target reference |
| 2 | `/SWDIO` | `U8` pin 25 |
| 3 | `/~{RESET}` | `U8` pin 26 |
| 4 | `/SWCLK` | `U8` pin 24 |
| 5 | `GND` | Ground |
| 6 | NC | Unconnected |

---

## Test Points `TP1`–`TP13`

Thirteen `1.0 mm` SMD pads sit on `F.Cu` above a bare flat `B.Cu` underside and register against the `6× Ø 3.20 mm` mounting holes. Minimum pad pitch is `2.04 mm` between `TP6` and `TP7`. Pitch between `TP12` and `TP13` is `2.37 mm` and all other pads are spaced at least `3.00 mm` apart. All pads work with `P75` 75 mil spring pogo pins.

| Ref | Label | Net / Node |
|:--|:--|:--|
| `TP1` | `PEEL1` | `J1.1` / `U1.2` |
| `TP2` | `PEEL2` | `J1.2` / `U1.3` |
| `TP3` | `GND` | Ground |
| `TP4` | `RS485+` | `J3.4` / `U3.6` |
| `TP5` | `RS485-` | `J3.3` / `U3.7` |
| `TP6` | `DRV1` | `J2.1` / `U2.2` |
| `TP7` | `DRV2` | `J2.6` / `U2.3` |
| `TP8` | `3V3` | `+3.3V` rail |
| `TP9` | `10V` | `+10V` rail |
| `TP10` | `VDC` | Pre-fuse `24 V` input: `J3.1` / `F1.1` |
| `TP11` | `1WIRE` | `J3.5` / `D7` |
| `TP12` | `ENCB` | `J2.4` / `GP8` |
| `TP13` | `ENCA` | `J2.3` / `GP9` |

---

© 2026 ibScale. Hardware design licensed under CERN-OHL-S-2.0.

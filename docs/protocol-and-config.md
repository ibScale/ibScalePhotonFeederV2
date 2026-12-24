# Protocol and Configuration Reference

This document specifies the RS-485 Photon wire protocol, GluonPNP extensions, `.gpfw` OTA container format, USB serial OTA framing, and every `SysConfig` key for **ibScalePhotonFeederV2**.

See [`architecture.md`](architecture.md) for firmware internals. See [`user-guide.md`](user-guide.md) for bring-up and calibration workflows.

---

## 1. RS-485 Bus and Packet Framing

The feeder uses half-duplex RS-485 on `UART0` with `8N1` framing. Default baud rate is `57600`. Supported range is `9600` to `500000` baud, limited by the `THVD1400D` transceiver.

### Packet Layout

```text
[to_addr][from_addr][packet_id][payload_len][crc8][cmd_or_status][data...]
```

| Byte | Field | Notes |
|:--|:--|:--|
| `0` | `to_addr` | Destination node address or `0xFF` broadcast |
| `1` | `from_addr` | Source node address. Host is `0x00` |
| `2` | `packet_id` | Echoed verbatim in replies |
| `3` | `payload_len` | Byte count of `cmd_or_status` plus `data`. Minimum is `1`. Maximum is `255` |
| `4` | `crc8` | CRC-8 over bytes `0–3` and bytes `5..end`. Skips byte `4` |
| `5` | `cmd_or_status` | Command code in requests or response status in replies |
| `6..` | `data` | Optional command or response payload |

CRC-8 uses polynomial `0x07`, MSB first, initial value `0x00`. Maximum frame size is `260` bytes.

### Address Map and UUID

| Address | Role |
|:--|:--|
| `0x00` | Bus host |
| `1` to `239` | Programmed feeder slot address |
| `240` to `254` | Reserved for smart rails and auto-address probes |
| `0xFF` | Broadcast destination or unprogrammed feeder address |

Every feeder exposes a 12-byte Photon UUID. By default it contains the `8-byte` RP2354A unique chip ID followed by its `4-byte` big-endian CRC-32. Setting `system.uuid` to `24` hex characters overrides it.

### Response Status Codes

| Code | Constant | Meaning |
|:--|:--|:--|
| `0x00` | `RESP_OK` | Success |
| `0x01` | `RESP_WRONG_FEEDER_ID` | UUID mismatch on `0x02 INITIALIZE_FEEDER`. Payload carries actual UUID |
| `0x02` | `RESP_COULDNT_REACH` | Last move faulted. Inspect `0xB9` telemetry or console status for exact reason |
| `0x03` | `RESP_UNINITIALIZED_FEEDER` | Move or vendor command received before `0x02`. Payload carries actual UUID |
| `0x04` | `RESP_FEEDING_IN_PROGRESS` | Drive busy, move running, or `MotionLease` held |
| `0x05` | `RESP_FAIL` | Bad arguments, staging active, hardware refusal, or handler error |
| `0xFE` | `RESP_TIMEOUT` | Host-side timeout constant |
| `0xFF` | `RESP_UNKNOWN` | Host-side unknown constant |

---

## 2. Discovery, Addressing, and Feed Sequence

```mermaid
sequenceDiagram
    participant H as Host 0x00
    participant F as Feeder addr 12 or 255

    H->>F: Bcast 0xFF cmd 0xC3 UNINITIALIZED_FEEDERS_RESPOND
    F-->>H: status 0x00 + UUID 12 B

    opt Slot EEPROM blank or wrong
        H->>F: Bcast 0xFF cmd 0xC2 PROGRAM_FEEDER_FLOOR + UUID + slot 12
        F-->>H: status 0x00
    end

    H->>F: Unicast 12 cmd 0x02 INITIALIZE_FEEDER + UUID
    F-->>H: status 0x00 + UUID 12 B

    H->>F: Unicast 12 cmd 0x04 MOVE_FEED_FORWARD + tenths_mm 40
    F-->>H: status 0x00 + expected_ms u16 BE

    loop Poll until done
        H->>F: Unicast 12 cmd 0x06 MOVE_FEED_STATUS
        F-->>H: status 0x04 FEEDING_IN_PROGRESS
    end

    H->>F: Unicast 12 cmd 0x06 MOVE_FEED_STATUS
    F-->>H: status 0x00 OK or 0x02 COULDNT_REACH
```

---

## 3. Standard Photon Commands

Implemented in [`app/photon.py`](../mpy/firmware/app/photon.py). `U` means unicast only and `B` means broadcast allowed.

| Code | Command | Mode | Request Data | Response Status and Data |
|:--|:--|:--|:--|:--|
| `0x01` | `GET_FEEDER_ID` | U / B | None | `0x00` + `uuid[12]` |
| `0x02` | `INITIALIZE_FEEDER` | U | `uuid[12]` | `0x00` + `uuid[12]` on match. Reseeds grid and sets LED green. `0x01` + `uuid[12]` on mismatch |
| `0x03` | `GET_VERSION` | U | None | `0x00` + `0x01` |
| `0x04` | `MOVE_FEED_FORWARD` | U | `tenths_mm` `u8` | `0x00` + `expected_ms` `u16` BE. Returns `0x0000` immediately if `tenths_mm == 0` |
| `0x05` | `MOVE_FEED_BACKWARD` | U | `tenths_mm` `u8` | Same as `0x04`, moving reverse with backlash take-up |
| `0x06` | `MOVE_FEED_STATUS` | U | None | `0x04` while moving. Otherwise latched `0x00` or `0x02` |
| `0xBF` | `VENDOR_OPTIONS` | U | None | `0x00` + `20` zero bytes once initialized |
| `0xC0` | `GET_FEEDER_ADDRESS` | U / B | `uuid[12]` | `0x00` if UUID matches. Silent otherwise |
| `0xC1` | `IDENTIFY_FEEDER` | U / B | `uuid[12]` | `0x00` and blinks blue `5 s` if UUID matches. Silent otherwise |
| `0xC2` | `PROGRAM_FEEDER_FLOOR` | U / B | `uuid[12]` + `slot` `u8` | Writes DS28E07 byte `0` or fixed `system.slot_id`. Returns `0x00` or `0x05`. Silent on mismatch |
| `0xC3` | `UNINITIALIZED_FEEDERS_RESPOND` | U / B | None | `0x00` + `uuid[12]` if not initialized. Silent otherwise |

The feeder silently ignores a broadcast of any command marked only `U`, so one packet can never move or initialize several feeders. The stock Photon firmware has no such check. Every feeder still answers a broadcast `0x01`, and every uninitialized one answers `0xC3`, so those replies can collide.

Move commands return `0x03` with the feeder UUID when uninitialized, `0x05` while OTA staging is active, `0x04` when moving or leased, and `0x02` if Core 1 rejects the start such as undervoltage.

---

## 4. GluonPNP Unicast Extensions

Implemented in [`app/gluon_ext.py`](../mpy/firmware/app/gluon_ext.py). Every `0xB0`–`0xBC` command is **unicast only**. Broadcasts to `0xFF` are ignored. All multi-byte fields are big-endian.

### Command Summary

| Code | Command | Request Payload | Response Data on `0x00` |
|:--|:--|:--|:--|
| `0xB0` | `EXT_GET_INFO` | None | `>BB8sBBHHBBBB` + `ver_bytes` |
| `0xB1` | `EXT_OTA_INFO` | None | `>BBBBBBIIIIIBB` + `active_ver` + `staged_ver` |
| `0xB2` | `EXT_OTA_BEGIN` | `>IIB`: `total_size`, `crc32`, `reserved` (send `0`) | `[target_slot, chunk_max]` where `chunk_max = 240` |
| `0xB3` | `EXT_OTA_WRITE` | `>I` `offset` + `chunk[1..240]` | `>I`: `staged_bytes` |
| `0xB4` | `EXT_OTA_FINISH` | `>IB`: `crc32`, `mark_test` | `EXT_OTA_INFO` payload |
| `0xB5` | `EXT_OTA_ABORT` | None | None |
| `0xB6` | `EXT_OTA_CONFIRM` | None | `EXT_OTA_INFO` payload |
| `0xB7` | `EXT_OTA_REBOOT` | `[mode]`. `0` apply, `1` rollback, `2` BOOTSEL | None |
| `0xB8` | `EXT_OTA_ERASE_STAGED` | None | `EXT_OTA_INFO` payload |
| `0xB9` | `FEEDER_GET_TELEMETRY` | None | `28 B` `>BBBBHHHhHHHHii` |
| `0xBA` | `FEEDER_SET_CONFIG` | `10 B` `>BBBBHHH` | `28 B` `FEEDER_GET_TELEMETRY` payload |
| `0xBB` | `FEEDER_GET_PART_NUMBER` | None | Part number, `0` to `64` ASCII bytes |
| `0xBC` | `FEEDER_SET_PART_NUMBER` | Part number, `0` to `64` ASCII bytes | The stored part number |

`0xB2`, `0xB3`, `0xB4`, `0xB7`, `0xBA`, and `0xBC` return `0x04` if motion is busy or leased. Retrying the exact last `0xB3` chunk returns `staged_bytes` idempotently. If no chunk arrives for `60 s`, the feeder aborts staging, sets `last_error` to `4`, and accepts feeds again.

### `0xB0 EXT_GET_INFO` Fields

| Struct Field | Type | Description |
|:--|:--|:--|
| `board_type` | `u8` | `1` for `ibScalePhotonFeederV2` |
| `ext_ver` | `u8` | Extension protocol version `1` |
| `uid` | `8 B` | RP2354A unique chip ID |
| `active_slot` | `u8` | `0` frozen, `1` `slot_a`, `2` `slot_b` |
| `ota_flags` | `u8` | `0x01` confirmed, `0x02` trial, `0x04` staging, `0x08` pending swap, `0x10` rollback available |
| `free_kb` | `u16` | LittleFS free space in KB |
| `vdc_mv` | `u16` | Rail input voltage in mV |
| `ver_maj`, `ver_min`, `ver_patch` | `u8 × 3` | Numeric version tuple |
| `ver_len` | `u8` | Length of trailing ASCII version string up to `24` bytes |

### `0xB1 EXT_OTA_INFO` Fields

| Struct Field | Type | Description |
|:--|:--|:--|
| `board_type` | `u8` | `1` for feeder |
| `active_slot` | `u8` | `0` frozen, `1` `slot_a`, `2` `slot_b` |
| `staged_slot` | `u8` | Active staging, pending, previous, or valid alternate slot |
| `ota_flags` | `u8` | Same bitmask as `EXT_GET_INFO` |
| `boot_attempts` | `u8` | Trial boot attempt counter |
| `last_error` | `u8` | `0` none, `1` crc, `2` board mismatch, `3` size, `4` io, `5` trial reverted, `6` boot exception |
| `max_bundle_bytes` | `u32` | Maximum accepted bundle size `921584` bytes (full `896 KB` slot image plus header and worst-case deflate overhead) |
| `staged_bytes` | `u32` | Bytes received or stored bundle size |
| `expected_bytes` | `u32` | Expected total bundle size |
| `staged_crc32` | `u32` | Expected or stored staged bundle CRC-32 |
| `active_crc32` | `u32` | Active slot bundle CRC-32. `0` if frozen or not installed by OTA |
| `active_ver_len`, `staged_ver_len` | `u8 × 2` | Lengths of trailing ASCII version strings |

### `0xB9 FEEDER_GET_TELEMETRY` Layout

Total length is `28` bytes encoded as `>BBBBHHHhHHHHii`.

| Offset | Field | Type | Description |
|:--|:--|:--|:--|
| `0` | `state` | `u8` | `0` idle, `1` backoff, `2` approach, `3` settle, `4` freerun |
| `1` | `result` | `u8` | Motion result code `0` to `12` |
| `2` | `flags` | `u8` | `0x01` init, `0x02` moving, `0x04` peel enable, `0x08` peel torque, `0x10` out enc enabled, `0x20` out enc healthy, `0x40` vcomp, `0x80` fault active |
| `3` | `profile_and_err` | `u8` | High nibble: out enc error `0–4`. Low nibble: `0` gentle, `1` normal, `2` fast |
| `4` | `vdc_mv` | `u16` | Rail voltage in mV |
| `6` | `v10_mv` | `u16` | Motor rail voltage in mV |
| `8` | `drive_ma` | `u16` | Drive motor current in mA |
| `10` | `temp_deci_c` | `i16` | Die temperature in tenths of °C |
| `12` | `peel_ma` | `u16` | Peel motor current in mA |
| `14` | `enc_angle` | `u16` | Optional output encoder 14-bit angle |
| `16` | `enc_crc_errs` | `u16` | Output encoder CRC plus timeout errors |
| `18` | `enc_field_errs` | `u16` | Output encoder magnet field errors |
| `20` | `position_um` | `i32` | Current position in µm |
| `24` | `last_err_um` | `i32` | Last move stopping error in µm |

### `0xBA FEEDER_SET_CONFIG` Layout

Total length is `10` bytes encoded as `>BBBBHHH`. Rejected with `0x05` if staging is active or parameters fall out of range.

| Offset | Field | Type | Notes |
|:--|:--|:--|:--|
| `0` | `set_mask` | `u8` | `0x01` out enc enable, `0x02` out enc invert, `0x04` peel enable, `0x08` peel torque, `0x10` vcomp, `0x20` profile, `0x40` max pct, `0x80` creep pct |
| `1` | `flags` | `u8` | Bits `0–4` carry boolean values matching `set_mask`. Bit `7` `0x80` saves to `/sysconfig.json`. If the save fails, the reply is `0x05` and the settings stay active until reboot |
| `2` | `profile_code` | `u8` | `0` gentle, `1` normal, `2` fast |
| `3` | `max_pct` | `u8` | `10` to `100` for `motion.drive.max_duty_pct` |
| `4` | `creep_pct` | `u8` | `3` to `80`. Maps to `v_approach_mm_s = clamp(creep_pct * 0.5, 2.0, 30.0)` |
| `5` | `out_scale_x100` | `u16` | `0` skips. Otherwise `100` to `65000` for `output_ticks_per_010mm * 100` |
| `7` | `max_slip_um` | `u16` | `0xFFFF` skips. Otherwise `max_slip_mm = max_slip_um / 1000.0` |

### `0xBB` / `0xBC` Loaded Part Number

An identifier that external software can use to look up what is loaded in the feeder. The firmware stores it as `app.part_number` and never acts on it.

- The text is the whole payload, with no length byte or terminator. Its length is `payload_len - 1`.
- Allowed characters are printable ASCII, `0x20` to `0x7E`. An empty payload clears the part number.
- `0xBC` saves to `/sysconfig.json` immediately, along with any other unsaved settings. It returns `0x05` and keeps the old part number if the text is not allowed, the save fails, or OTA staging is active.
- Neither command needs the feeder to be initialized. Firmware without these commands does not reply.

### `.gpfw` v2 Native A/B Bundle Container

All `.gpfw` v2 fields are little-endian. Maximum bundle size is `921584` bytes. Raw `firmware.bin` must fit inside an `896 KB` partition from `4096` to `917504` bytes.

Header is `48` bytes using `<4sHHBBHIII20sI`:

- `magic`: `b"GPFW"`
- `hdr_ver`: `2`
- `hdr_size`: `48`
- `board_type`: `1`
- `flags`: bit `0` `0x01` enables raw DEFLATE with `wbits=-10`. Bit `1` `0x02` marks native A/B format
- `block_count`: number of sequential blocks
- `payload_size`: payload length in bytes after the header
- `raw_size`: uncompressed `firmware.bin` length in bytes
- `raw_crc32`: CRC-32 across canonical uncompressed `firmware.bin` with `TBYB` cleared
- `version`: 20-byte NUL-padded ASCII version string
- `hdr_crc32`: CRC-32 over header bytes `0–43`

Each block begins with an `8-byte` prefix `<HHI`: `raw_len` up to `16384`, `stored_len`, and `block_crc32` over uncompressed block bytes, followed by `stored_len` bytes. Block `0` must contain at least `4096` bytes with a valid RP2350 ARM `PICOBIN` `IMAGE_DEF`. Non-final blocks must be `4096-byte` aligned.

The CRCs detect corruption only. Bundles carry no signature, and neither the OTA commands nor the USB console authenticate the sender, so any device on the bus can install firmware.

### USB Serial OTA Line Protocol

Triggered from `ESC x3 → 8 → U`. Device prints `READY OTA chunk=240 max=921584`.

| Command | Device Reply |
|:--|:--|
| `BEGIN <size> <crc32_hex> [trial\|confirm]` | `OK BEGIN slot=<slot> chunk=240` or `ERR <code> <msg>` |
| `DATA <offset> <crc32_hex> <base64>` | `OK DATA <staged_bytes>` or `NAK <offset> <msg>` |
| `FINISH <crc32_hex> [trial\|confirm]` | `OK FINISH slot=... version=... blocks=... size=... crc32=... trial=...` (`blocks` = `.gpfw` block count) |
| `CONFIRM` | `OK CONFIRM` |
| `STATUS` | `OTA_STATUS active=... version=... crc32=... confirmed=... trial=... pending=... rollback=... last_error=... crash_log=... free_kb=...` |
| `ABORT` | `OK ABORT` |
| `REBOOT` | `OK REBOOT` followed by hard reset |
| `QUIT` or `EXIT` | `OK QUIT` |

---

## 5. `SysConfig` Dictionary

`/sysconfig.json` stores **only overrides** relative to [`mpy/firmware/defaults.py`](../mpy/firmware/defaults.py) at `CONFIG_VERSION = 1`.

Invalid persisted keys are dropped on boot with safe fallback to defaults. Calling `config.set()` raises `ValueError` immediately on bad types, ranges, or choices. `config.save()` writes atomically via `.tmp` rename and defers automatically via `save_guard` whenever motors are moving.

On a future `CONFIG_VERSION` bump, these `KEEP_ON_UPGRADE` keys survive:

- `system.device_id`, `system.slot_id`, `system.uuid`, `app.profile`, `app.part_number`
- `motion.ticks_per_010mm`, `motion.output_ticks_per_010mm`, `motion.max_slip_mm`, `motion.voltage_comp`
- `motion.trajectory.v_max_mm_s`, `v_approach_mm_s`, `accel_mm_s2`, `decel_mm_s2`, `tolerance_mm`
- `motion.controller.ff_static_pct`, `ff_coulomb_pct`, `ff_kv`, `ff_ka`, `kp`, `ki`, `kv`
- `motion.drive.max_duty_pct`, `current_limit_ma`, `unloaded_max_ma`
- `motion.peel.mode`, `tension_ma`, `target_ma`, `ff_kv`, `unloaded_min_ma`, `unloaded_max_ma`, `fault_on_missing_film`
- `hardware.motors.drive.invert`, `hardware.motors.peel.invert`, `hardware.encoder.invert`, `hardware.output_encoder.enable`, `hardware.output_encoder.invert`, `hardware.led.channels`

### `system`

| Key | Default | Validator | Description |
|:--|:--|:--|:--|
| `system.device_id` | `"photon-feeder"` | `str` | Device identifier string |
| `system.board_name` | `"PhotonFeederRP2350"` | `str` | Reported board name |
| `system.slot_id` | `"eeprom"` | `"eeprom"` or `1..239` | Photon bus address source |
| `system.uuid` | `None` | `None` or `24` hex chars | Override derived 12-byte UUID |
| `system.heartbeat_interval_ms` | `1000` | `50..60000` | Supervisor check period in ms |
| `system.watchdog_ms` | `8000` | `0..8388` | Hardware WDT timeout in ms. `0` disables |
| `system.temp_max_c` | `70` | `30.0..125.0` | Die temperature fault threshold in °C |

### `app` and `logger`

| Key | Default | Validator | Description |
|:--|:--|:--|:--|
| `app.loop_ms` | `10` | `1..500` | Core 0 fast-tick period in ms |
| `app.autostart` | `true` | `bool` | Start event loop automatically at boot |
| `app.profile` | `"normal"` | `"gentle"`, `"normal"`, `"fast"` | Default feed speed profile |
| `app.part_number` | `""` | Up to `64` printable ASCII characters | Loaded part identifier for external software. Not used by the firmware |
| `app.jog_mm` | `2.0` | `0.1..100.0` | Button short-click jog distance in mm |
| `app.freerun_pct` | `60` | `5..100` | Button hold free-run duty in % |
| `app.console` | `true` | `bool` | Enable `ESC x3` USB service console |
| `logger.level` | `"INFO"` | `DEBUG`, `INFO`, `WARN`, `WARNING`, `ERROR`, `CRITICAL` | Minimum log level |
| `logger.history_size` | `40` | `0..500` | Ring-buffer entry count |
| `logger.max_msg_len` | `128` | `0..1024` | Maximum characters per stored entry |

### `rs485` and `onewire`

| Key | Default | Validator | Description |
|:--|:--|:--|:--|
| `rs485.uart_id` | `0` | `int` | Hardware UART peripheral index |
| `rs485.baudrate` | `57600` | `9600..500000` | RS-485 bus baud rate |
| `rs485.pin_tx` | `0` | `int` | TX GPIO pin |
| `rs485.pin_rx` | `1` | `int` | RX GPIO pin |
| `rs485.pin_de` | `2` | `int` | Active-high TX driver enable pin |
| `rs485.pin_re` | `3` | `int` | Active-low RX enable pin |
| `rs485.pio_tx` | `true` | `bool` | Enable `PIO1 SM1` auto-`DE`/`~RE` TX |
| `rs485.max_chunks` | `16` | `2..64` | Preallocated RX burst ring slots |
| `onewire.type` | `"ds28e07"` | `str` | Slot EEPROM driver type |
| `onewire.ds28e07.pin` | `4` | `int` | 1-Wire GPIO pin on `J3.5` |
| `onewire.ds28e07.pio` | `1` | `int` | PIO block owning 1-Wire master |
| `onewire.ds28e07.byte_gap_us` | `100` | `0..5000` | Pause before reading emulated rail replies |
| `onewire.ds28e07.retries` | `3` | `1..20` | Transaction retry count |

### `motion` Top-Level and `profiles`

| Key | Default | Validator | Description |
|:--|:--|:--|:--|
| `motion.watchdog_ms` | `50` | `10..5000` | Core 1 heartbeat stall cutoff in ms |
| `motion.ticks_per_010mm` | `22.546` | `0.1..10000.0` | `J2` encoder ticks per `0.1 mm` |
| `motion.output_ticks_per_010mm` | `51.2` | `0.1..10000.0` | Optional output encoder ticks per `0.1 mm` |
| `motion.max_slip_mm` | `2.0` | `0.0..100.0` | Max motor-to-output slip before `R_SLIP`. `0` disables |
| `motion.nominal_v` | `9.85` | `3.0..30.0` | Nominal `+10V` rail voltage |
| `motion.min_motor_v` | `7.5` | `0.0..30.0` | Motor undervoltage interlock. `0` disables |
| `motion.voltage_comp` | `true` | `bool` | Scale drive duty by `nominal_v / live_10v` |
| `motion.idle` | `"brake"` | `"brake"`, `"coast"` | Drive bridge state when idle |
| `motion.profiles.gentle.v_pct` | `50` | `int` | Gentle cruise speed multiplier in % |
| `motion.profiles.gentle.accel_pct` | `60` | `int` | Gentle accel/decel multiplier in % |
| `motion.profiles.normal.v_pct` | `100` | `int` | Normal cruise speed multiplier in % |
| `motion.profiles.normal.accel_pct` | `100` | `int` | Normal accel/decel multiplier in % |
| `motion.profiles.fast.v_pct` | `120` | `int` | Fast cruise speed multiplier in % |
| `motion.profiles.fast.accel_pct` | `140` | `int` | Fast accel/decel multiplier in % |

### `motion.trajectory`

| Key | Default | Validator | Description |
|:--|:--|:--|:--|
| `motion.trajectory.v_max_mm_s` | `75.0` | `1.0..500.0` | Cruise speed in mm/s |
| `motion.trajectory.v_approach_mm_s` | `8.0` | `0.5..200.0` | Final landing slope speed in mm/s |
| `motion.trajectory.accel_mm_s2` | `1800.0` | `10.0..50000.0` | Acceleration limit in mm/s² |
| `motion.trajectory.decel_mm_s2` | `1600.0` | `10.0..50000.0` | Deceleration limit in mm/s² |
| `motion.trajectory.tolerance_mm` | `0.065` | `0.005..5.0` | Stop window half-width in mm |
| `motion.trajectory.takeup_mm` | `0.90` | `0.0..20.0` | Reverse backlash take-up distance in mm |
| `motion.trajectory.settle_ms` | `3` | `1..500` | Consecutive in-tolerance settle time in ms |
| `motion.trajectory.settle_vel_mm_s` | `1.5` | `0.1..100.0` | Max velocity allowed to enter `SETTLE` |
| `motion.trajectory.stall_ms` | `300` | `20..10000` | No-progress stall cutoff in ms |
| `motion.trajectory.stall_eps_mm` | `0.015` | `0.001..5.0` | Minimum progress threshold in mm |
| `motion.trajectory.timeout_ms` | `10000` | `100..60000` | Hard per-move timeout in ms |

### `motion.controller` and `motion.drive`

| Key | Default | Validator | Description |
|:--|:--|:--|:--|
| `motion.controller.ff_static_pct` | `15.5` | `0.0..80.0` | Static breakaway feedforward in % |
| `motion.controller.ff_coulomb_pct` | `9.5` | `0.0..80.0` | Running Coulomb feedforward in % |
| `motion.controller.ff_kv` | `27` | `0..500` | Velocity feedforward per 1000 ticks/s |
| `motion.controller.ff_ka` | `16` | `0..500` | Accel feedforward per 100k ticks/s² |
| `motion.controller.kp` | `22` | `0..500` | Position P gain in permille per tick |
| `motion.controller.ki` | `6` | `0..500` | Position I gain scaled `>> 8` per tick |
| `motion.controller.kv` | `25` | `0..500` | Velocity damping per 1000 ticks/s |
| `motion.drive.max_duty_pct` | `85` | `10..100` | Maximum drive duty ceiling in % |
| `motion.drive.current_limit_ma` | `380` | `0..480` | Cycle-by-cycle foldback limit in mA. `0` disables |
| `motion.drive.stall_ma` | `380` | `0..480` | Sustained overcurrent jam cutoff in mA. `0` disables |
| `motion.drive.stall_ma_ms` | `150` | `10..5000` | Overcurrent duration in ms. Tripled while moving |
| `motion.drive.unloaded_max_ma` | `0` | `0..1000` | Calibrated unloaded `100%` baseline in mA |

### `motion.peel`

| Key | Default | Validator | Description |
|:--|:--|:--|:--|
| `motion.peel.enable` | `true` | `bool` | Run peel motor on forward feeds |
| `motion.peel.mode` | `"torque"` | `"speed"`, `"torque"` | Current PI tension mode or fixed duty speed mode |
| `motion.peel.pct` | `100` | `0..100` | Speed mode duty in % |
| `motion.peel.min_pct` | `6` | `1..100` (`<= max_pct`) | Minimum torque-mode duty in % |
| `motion.peel.max_pct` | `100` | `10..100` (`>= min_pct`) | Maximum torque-mode duty in % |
| `motion.peel.tension_ma` | `35` | `0..400` | Net tension above speed-matched baseline in mA |
| `motion.peel.target_ma` | `120` | `0..480` | Fallback torque target in mA |
| `motion.peel.ff_kv` | `24` | `0..200` | Coupled drive-velocity feedforward |
| `motion.peel.kp` | `20` | `0..500` | Peel torque P gain |
| `motion.peel.ki` | `18` | `0..500` | Peel torque I gain with `4×` over-tension unwind |
| `motion.peel.stall_ma` | `380` | `0..480` | Peel jam threshold in mA. `0` disables |
| `motion.peel.stall_ms` | `300` | `10..5000` | Peel jam persistence in ms |
| `motion.peel.post_ms` | `200` | `0..5000` | Tension hold duration after forward feed in ms |
| `motion.peel.unloaded_min_ma` | `0` | `0..1000` | Calibrated low-speed peel baseline in mA |
| `motion.peel.unloaded_max_ma` | `0` | `0..1000` | Calibrated full-speed peel baseline in mA |
| `motion.peel.film_min_tension_ma` | `12` | `0..200` | Net current threshold confirming cover film |
| `motion.peel.film_check_mm` | `2.0` | `0.1..50.0` | Minimum forward feed length to check film |
| `motion.peel.fault_on_missing_film` | `false` | `bool` | Latch `R_PEEL_FILM` on missing film when `true` |

### `hardware`

| Key | Default | Validator | Description |
|:--|:--|:--|:--|
| `hardware.encoder.pin_a` | `9` | `int` | Quadrature channel A pin |
| `hardware.encoder.pin_b` | `8` | `int` | Quadrature channel B pin |
| `hardware.encoder.pio` | `0` | `int` | PIO block for quadrature decode |
| `hardware.encoder.pull` | `"up"` | `"up"`, `"down"`, `"none"` | Input pull resistor mode |
| `hardware.encoder.invert` | `false` | `bool` | Flip drive encoder count direction |
| `hardware.output_encoder.enable` | `false` | `bool` | Keep `false` on Rev `2.0.0` |
| `hardware.output_encoder.pin_cs` | `5` | `int` | Optional SSI `~CS` pin |
| `hardware.output_encoder.pin_do` | `6` | `int` | Optional SSI data pin |
| `hardware.output_encoder.pin_clk` | `7` | `int` | Optional SSI clock pin |
| `hardware.output_encoder.pio` | `2` | `int` | PIO block for optional SSI encoder |
| `hardware.output_encoder.clk_hz` | `2000000` | `100000..4000000` | SSI clock frequency in Hz |
| `hardware.output_encoder.invert` | `false` | `bool` | Flip output encoder direction |
| `hardware.output_encoder.max_bad_frames` | `3` | `1..100` | Bad frame streak before fault |
| `hardware.motors.pwm_hz` | `25000` | `5000..100000`, multiple of `5000` | Motor carrier PWM frequency in Hz. The `5 kHz` control loop runs once every whole number of PWM periods |
| `hardware.motors.drive.pin_in1` | `11` | `int` | Drive H-bridge `IN1` pin |
| `hardware.motors.drive.pin_in2` | `10` | `int` | Drive H-bridge `IN2` pin |
| `hardware.motors.drive.invert` | `false` | `bool` | Flip drive motor direction |
| `hardware.motors.peel.pin_in1` | `12` | `int` | Peel H-bridge `IN1` pin |
| `hardware.motors.peel.pin_in2` | `13` | `int` | Peel H-bridge `IN2` pin |
| `hardware.motors.peel.invert` | `false` | `bool` | Flip peel motor direction |
| `hardware.motors.imon_ohms` | `1000` | `10.0..100000.0` | `IPROPI` sense resistor in Ω |
| `hardware.motors.imon_ua_per_a` | `1050` | `10.0..100000.0` | DRV8213 mirror gain in µA/A |
| `hardware.motors.max_ma` | `400` | `10..480` | Software ceiling below `I_TRIP` |
| `hardware.vreg.external_dvdd` | `true` | `bool` | Disable internal `1.1 V` switcher |
| `hardware.monitoring.vref` | `3.3` | `float` | ADC reference voltage |
| `hardware.monitoring.vdc.pin` | `29` | `26..29` | `VDC` divider ADC pin |
| `hardware.monitoring.vdc.scale` | `11.0` | `float` | `VDC` resistor divider ratio |
| `hardware.monitoring.vdc.min_v` | `20.0` | `float` | Minimum valid rail voltage |
| `hardware.monitoring.vdc.max_v` | `28.0` | `float` | Maximum valid rail voltage |
| `hardware.monitoring.v10.pin` | `28` | `26..29` | `+10V` divider ADC pin |
| `hardware.monitoring.v10.scale` | `11.0` | `float` | `+10V` resistor divider ratio |
| `hardware.monitoring.v10.min_v` | `8.8` | `float` | Minimum valid motor rail voltage |
| `hardware.monitoring.v10.max_v` | `10.8` | `float` | Maximum valid motor rail voltage |
| `hardware.monitoring.imon_drive_pin` | `27` | `26..29` | Drive `IPROPI` ADC pin |
| `hardware.monitoring.imon_peel_pin` | `26` | `26..29` | Peel `IPROPI` ADC pin |
| `hardware.led.pin_r` | `23` | `int` | Red LED GPIO pin |
| `hardware.led.pin_g` | `24` | `int` | Green LED GPIO pin |
| `hardware.led.pin_b` | `22` | `int` | Blue LED GPIO pin |
| `hardware.led.active_low` | `true` | `bool` | Common-anode active-low drive |
| `hardware.led.pwm_hz` | `1000` | `50..20000` | LED PWM frequency in Hz |
| `hardware.led.channels` | `"RGB"` | Permutation of `RGB` | Physical channel mapping |
| `hardware.led.blink_ms` | `250` | `20..5000` | Blink half-period in ms |
| `hardware.led.states.boot` | `"#800080"` | Colour name or `#RRGGBB` | Boot colour |
| `hardware.led.states.waiting` | `"yellow"` | Colour name or `#RRGGBB` | Waiting colour |
| `hardware.led.states.ready` | `"green"` | Colour name or `#RRGGBB` | Ready colour |
| `hardware.led.states.feeding` | `"cyan"` | Colour name or `#RRGGBB` | Feeding colour |
| `hardware.led.states.identify` | `"blue"` | Colour name or `#RRGGBB` | Identify colour |
| `hardware.led.states.fault` | `"red"` | Colour name or `#RRGGBB` | Fault colour |
| `hardware.led.states.console` | `"white"` | Colour name or `#RRGGBB` | Console overlay colour |
| `hardware.buttons.pin_up` | `21` | `int` | `UP` button `SW2` pin |
| `hardware.buttons.pin_down` | `25` | `int` | `DOWN` button `SW1` pin |
| `hardware.buttons.debounce_ms` | `30` | `int` | Button debounce time in ms |
| `hardware.buttons.double_click_ms` | `300` | `int` | Double-click window in ms |
| `hardware.buttons.long_press_ms` | `750` | `int` | Hold threshold in ms |

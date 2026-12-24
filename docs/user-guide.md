# User Guide

This guide covers bench bring-up, firmware flashing, calibration, loaded-tape tuning, slot addressing, and daily operation for **ibScalePhotonFeederV2**.

See [`hardware.md`](hardware.md) for pinouts and electrical specs. See [`troubleshooting.md`](troubleshooting.md) for fault codes and recovery steps. See [`protocol-and-config.md`](protocol-and-config.md) for wire payloads and the full configuration dictionary.

---

## 1. Power Modes

The feeder behaves differently on USB-C bench power compared to the `24 V` rail.

| Power Source | Logic Rail `+3.3V` | Motor Rail `+10V` | Allowed Operations |
|:--|:--|:--|:--|
| USB-C `J4` only | Active at `~3.33 V` | `~4.65 V` through `D5` | Flashing, console access, config edits, OTA updates, and reading logs |
| `24 V` rail `J3.1` | Active at `~3.33 V` | `~9.85 V` nominal | All operations including calibration, tuning, and feeding |

Firmware enforces `motion.min_motor_v = 7.5` V. Any motor move or peel command on USB-C power alone is blocked with `undervoltage`. Connect the `24 V` rail before calibrating or testing motors.

---

## 2. Flashing and Updating Firmware

### Initial Factory UF2 Flash

Use `factory.uf2` once on a blank RP2354A or whenever the partition table changes.

1. Hold **BOOT** button `SW3` while plugging in USB-C.
2. Wait for the `RP2350` mass-storage drive to appear.
3. Copy `mpy/build/PhotonFeederRP2350/factory.uf2` onto the drive.
4. The feeder writes the `4 KB` partition table and Firmware A, clears Slot B sector `0`, leaves LittleFS untouched, and reboots into Firmware A.

Later UF2 updates do not require pressing `SW3`. Open the service console with `ESC x3` and press `U` to reboot straight into UF2 mode. Once the partition table is installed, copying `firmware.uf2` updates only the inactive A/B firmware slot automatically without touching LittleFS or `/sysconfig.json`. From a build host with USB-capable picotool, `./build.sh deploy` in `mpy/` does the same without the drag-and-drop.

### Native A/B OTA Updates

`.gpfw` v2 bundles update the entire firmware image over USB serial or RS-485. Each bundle includes the MicroPython VM, Pico SDK, Core 1 C `_feeder_motion` engine, `_feeder_ota`, and all frozen Python modules. Settings in `/sysconfig.json` live in the dedicated `248 KB` LittleFS partition and stay intact across every update.

Incoming chunks stream straight into the inactive `896 KB` hardware partition while verifying block CRC-32s and full physical flash read-back. Target sector `0` is written last with the RP2350 `TBYB` flag set. The bootrom runs the new image under its hardware Try-Before-You-Buy watchdog. If the new image crashes or fails to confirm within `60 s`, the RP2350 mask ROM reverts to the previous working partition automatically.

> **Updates are not signed.** The checksums catch corrupted uploads, not malicious ones. Anyone who can reach the feeder over USB or the RS-485 bus can replace its firmware. Only install bundles you built yourself or got from a source you trust, and don't bridge the RS-485 bus to an untrusted network.

```bash
cd mpy
./flash_ota.py --verify-only build/PhotonFeederRP2350/firmware.gpfw
./flash_ota.py /dev/ttyACM0 build/PhotonFeederRP2350/firmware.gpfw
```

`flash_ota.py` validates the bundle locally, enters `ota>`, streams compressed blocks over USB serial, verifies full flash read-back, triggers a `FLASH_UPDATE` reboot into hardware `TBYB` trial mode, confirms clean boot, and calls `rom_explicit_buy()`.

Common `flash_ota.py` options:

| Flag | Purpose |
|:--|:--|
| `--status` | Print active, pending, and rollback partition status plus crash-log flag |
| `--confirm` | Manually confirm an active `TBYB` trial partition |
| `--rollback` | Roll back to the previous partition and reboot |
| `--no-reboot` | Stream and verify into the inactive partition without rebooting |
| `--trial-only` | Reboot into `TBYB` trial mode and check boot without auto-confirming |
| `--confirm-immediately` | Clear `TBYB` right away and skip trial auto-rollback protection |
| `--skip-verify-boot` | Reboot without waiting for USB re-enumeration |
| `--baud RATE` | Override serial baud rate. Default is `115200` |
| `--boot-timeout SEC` | Wait time for USB re-enumeration after reboot. Default is `15` |

See [`architecture.md`](architecture.md#building-and-testing) for building `factory.uf2`, `firmware.uf2`, and `firmware.gpfw` from source.

---

## 3. USB Service Console

Connect to the feeder USB serial port such as `/dev/ttyACM0` at `115200` baud. Press **`ESC` three times within 1 second** to open the `feeder>` menu.

The console runs cooperatively inside the Core 0 `uasyncio` event loop. Read-only views keep RS-485 traffic, health checks, and LED updates running live. Interactive motor, calibration, tuning, and serial OTA upload actions take an exclusive `MotionLease("console")`. Host move commands cleanly receive `FEEDING_IN_PROGRESS` while the lease is held.

The console closes automatically after `5 minutes` of inactivity. Press `0` to close it immediately.

Raw USB `Ctrl-C` interrupts are disabled while the console is closed so serial noise cannot halt the feeder. Use `ESC x3 → R` to stop the app and drop to the MicroPython REPL. Pressing `Ctrl-C` inside an open console prompt also exits to the REPL.

### Top-Level `feeder>` Menu

| Key | Action |
|:--|:--|
| `1` | Print OTA state, Photon counters, motion telemetry, sensors, faults, and dropped stdout count |
| `2` | Print the recent compact ring-buffer log |
| `3` | Open `config>` to inspect, edit, reset, or save `SysConfig` overrides |
| `4` | Open `motion>` with a motion lease to feed, jog, test peel, read traces, or zero position |
| `5` | Run initial unloaded calibration with a motion lease |
| `6` | Run 8-pocket loaded-tape repeatability tuning with a motion lease |
| `7` | Open `slot>` to inspect or program the rail DS28E07 EEPROM or set a local `system.slot_id` override |
| `8` | Open `ota>` to inspect slots, upload `.gpfw`, confirm, apply, roll back, erase, or read `/ota/last_crash.txt` |
| `R` | Stop the app and drop to the REPL with `ctx`, `app`, `config`, and `logger` |
| `B` | Soft reboot |
| `H` | Hard reset |
| `U` | Enter UF2 bootloader |
| `F` | Delete `/sysconfig.json` and reboot to factory defaults |
| `0` | Exit console |

### Submenu Commands

| Prompt | Commands |
|:--|:--|
| `config>` | `S [section]` show, `G <key>` get, `E <key>` validated edit, `D <key>` reset default, `W` save and live-reload, `0` back |
| `motion>` | `F` feed mm, `J` jog ticks, `P` manual peel on/off, `T` print flight-recorder trace, `Z` zero position, `S` status, `0` back |
| `slot>` | `P` program rail EEPROM, `O` set local `system.slot_id` override, `E` switch back to `"eeprom"`, `R` refresh, `0` back |
| `ota>` | `S` status, `U` serial `.gpfw` upload, `C` confirm trial, `A` apply pending and reboot, `R` rollback, `L` view or clear crash log, `E` erase staged slot, `0` back |

Saving in `config>` defers automatically if a move is active. Changes apply live after `W` when the drive is idle.

To record which part is loaded, use `E app.part_number` and then `W` in `config>`. `D app.part_number` clears it. The console header shows the current value, and external software can read or set it over [RS-485](protocol-and-config.md#0xbb--0xbc-loaded-part-number). It does not affect feeding.

---

## 4. Initial Unloaded Calibration

Run `ESC x3 → 5` after building a board, swapping a motor, or servicing the gearbox.

**Prerequisites:** Remove all tape and cover film. Connect the `24 V` rail so `+10V` reads at least `7.5 V`.

| Stage | Test Performed | Config Keys Saved |
|:--|:--|:--|
| Drive direction & encoder | Drives at `40%` for `450 ms`. Asks if tape direction is forward. Checks encoder sign and flips if negative. Syncs live to Core 1. | `hardware.motors.drive.invert`, `hardware.encoder.invert` |
| Optional output encoder | Runs only when `hardware.output_encoder.enable` is `true`. Rev `2.0.0` boards omit this header. | `motion.output_ticks_per_010mm` |
| Drive physical model | Ramps `2%` to `60%` for breakaway duty. Sweeps `30%`, `60%`, and `100%` for velocity and current. Holds `100%` for `1.0 s`. | `motion.controller.ff_static_pct`, `motion.controller.ff_coulomb_pct`, `motion.controller.ff_kv`, `motion.drive.unloaded_max_ma` |
| Peel motor direction | Runs peel at `75%` for `500 ms`. Flips direction and repeats if film does not wind IN. | `hardware.motors.peel.invert` |
| Peel 2-point drag baseline | Sweeps peel at `25%`, `50%`, and `100%`. Holds `100%` for `1.0 s`. Fits low-speed Coulomb drag and full-speed current. | `motion.peel.unloaded_min_ma`, `motion.peel.unloaded_max_ma` |
| Buttons | Waits for presses on `UP` button `SW2` and `DOWN` button `SW1`. | None |
| RGB LED wiring | Lights `R`, `G`, and `B` pins in turn and stores the colour permutation. | `hardware.led.channels` |

### Sample Calibration Transcript

```text
--- Initial Unloaded Calibration (motors will run) ---
Drive direction and encoder check? (y/n) [y]: y
Did the tape move FORWARD (towards the pick window)? (y/n) [y]: y
  Encoder counted 2310 ticks
Drive physical model & 100% current calibration? (y/n) [y]: y
  Breakaway duty: 16 %
  Drive  30% (450 ms): v=8840 t/s, max/avg 78/69 mA @ 9.84 V
  Drive  60% (450 ms): v=19820 t/s, max/avg 104/93 mA @ 9.84 V
  Drive 100% (1000 ms): v=34510 t/s, max/avg 146/131 mA @ 9.84 V
  Fitted model: ff_static=16.0% ff_coulomb=6.4% ff_kv=27
  motion.controller.ff_static_pct = 16.0
  motion.controller.ff_coulomb_pct = 6.4
  motion.controller.ff_kv = 27
  motion.drive.unloaded_max_ma = 146
Peel motor direction check? (y/n) [y]: y
Did the peel motor wind the film IN? (y/n) [y]: y
Peel 2-point unloaded drag baseline (25% / 50% / 100%)? (y/n) [y]: y
  Peel  25% (450 ms): max/avg 48/44 mA (peak 62 mA @ 9.84 V)
  Peel  50% (450 ms): max/avg 61/56 mA (peak 74 mA @ 9.84 V)
  Peel 100% (1000 ms): max/avg 92/85 mA (peak 108 mA @ 9.84 V)
  Fitted peel drag baseline: min=28 mA (low speed), max=92 mA (100%)
  motion.peel.unloaded_min_ma = 28
  motion.peel.unloaded_max_ma = 92
Save the changes to sysconfig? (y/n) [y]: y
Saved.
```

If calibration warns that unloaded current is close to `stall_ma`, inspect the gearbox for binding or rubbed wires before loading tape. If peel reads near `0 mA`, check connector `J1`.

---

## 5. Loaded-Tape Repeatability Tuning

Run `ESC x3 → 6` when feeding small parts such as `0402` and `0603` with tight pick windows or difficult carrier tape. It is optional for larger parts that already feed cleanly.

Tuning consumes **8 forward pockets** total and uses the `4 KB` Core 1 flight recorder.

1. **Setup:** Prints calibrated drive and peel drag baselines. Prompts for tape pitch in mm, speed profile, peel enable, peel mode, target tension, and stop tolerance in µm.
2. **Stage 1 — Identification:** Runs `3` forward feeds. Reads the `1 kHz` Core 1 trace. Increases `ff_static_pct` if breakaway lags past `16 ms` or lag exceeds `3×` tolerance. Scales `decel_mm_s2` and `v_approach_mm_s` by `0.8` if overshoot exceeds tolerance. Fits `motion.peel.ff_kv` from cruise peel duty when cover film is taut.
3. **Stage 2 — Verification:** Runs `5` closed-loop feeds using the candidate settings. Reports standard deviation, mean bias, maximum overshoot, feed time, breakaway lag, drive peak current, peel peak current, average net peel tension, and film status.
4. **Save and Rewind:** Restores runtime config first. Prompts before saving recommended updates to `/sysconfig.json`. Offers an optional rewind only if cover film was not peeled.

### Choosing Peel Tension and Speed Profile

Once calibration stores `unloaded_min_ma` and `unloaded_max_ma`, Core 1 controls net tension above the speed-matched unloaded baseline.

| Tape Type | Suggested `motion.peel.tension_ma` | Suggested `app.profile` |
|:--|:--|:--|
| Thin paper tape or fragile film | `20` to `30 mA` | `gentle` or `normal` |
| Standard `8 mm` paper or embossed tape | `35 mA` default | `normal` |
| Wide `12–24 mm` or high-tack cover film | `45` to `65 mA` | `gentle` or `normal` |
| Large robust parts with forgiving pockets | `35 mA` default | `fast` |

Speed profiles scale cruise speed and accel/decel limits while keeping the final landing slope and PID gains shared:

- `gentle` uses `50%` speed and `60%` acceleration.
- `normal` uses `100%` speed and `100%` acceleration.
- `fast` uses `120%` speed and `140%` acceleration.

If `tension_ma` is `0` or no peel baseline has been calibrated yet, Core 1 falls back to the absolute target in `motion.peel.target_ma`.

### Sample Tuning Transcript

```text
--- Loaded-Tape Flight-Recorder Tuning (8 pockets, forward only) ---
Unloaded baselines: drive=146 mA, peel=28-92 mA
Tape pitch (mm) [4.0]: 4.0
Speed profile (fast/gentle/normal) [normal]: normal
Peel cover film during tuning? (y/n) [y]: y
Use constant-tension peel torque mode? (y/n) [y]: y
Peel tension over baseline (mA) [35]: 35
Stop tolerance (um) [65]: 65
Start 8-pocket flight-recorder tuning? (y/n) [y]: y

Stage 1: Identification (3 feeds via 1 kHz Core 1 trace)
  Trace: brk=11.0 ms, max_lag=94 um, max_ov=28 um, film=OK

Stage 2: Verification (5 closed-loop feeds)
  Verified: std 14.2 um, bias +6.0 um, max_ov 26 um, 118 ms/feed, brk 10.6 ms
  Currents: drive peak 182 mA, peel peak 124 mA (net avg 34 mA), film=OK

Recommended tuned settings:
  motion.peel.ff_kv = 21
Apply and save tuned settings to sysconfig? (y/n) [y]: y
Saved.
Tape used: 32.0 mm (8 pockets)
Rewind to starting position (only if cover film was not peeled)? (y/n) [n]: n
```

---

## 6. Slot Addressing

By default `system.slot_id` is `"eeprom"`. At boot the feeder reads byte `0` from the rail's **DS28E07** 1-Wire EEPROM on `J3.5`.

| Byte `0` Value | Active Bus Address | Meaning |
|:--|:--|:--|
| `1` to `239` | Same value | Valid feeder slot address |
| `240` to `254` | `255` | Reserved for smart rails and auto-address probes |
| `0`, `0xFF`, or unreadable | `255` | Unprogrammed feeder answering broadcasts only |

When a feeder boots on USB-C and is later plugged onto a live `24 V` rail while idle, the `1 s` supervisor detects `VDC` entering `20–28 V`. It automatically re-reads the DS28E07 slot EEPROM and updates the RS-485 address filter.

Use `ESC x3 → 7` to manage addressing:

- `P` writes a new floor address from `1` to `239` into the rail DS28E07 EEPROM.
- `O` saves a local `system.slot_id` override from `1` to `239` when a rail EEPROM is missing or faulty.
- `E` switches `system.slot_id` back to `"eeprom"` and reads the rail immediately.
- `R` reloads config and refreshes the EEPROM readout.

You can also program byte `0` over RS-485 with `PROGRAM_FEEDER_FLOOR` `0xC2`. Address changes update the RS-485 early-drop filter immediately without a reboot.

---

## 7. OpenPnP Setup and Daily Controls

### Connecting to OpenPnP

1. Seat the feeder in a powered `24 V` LumenPNP rail slot.
2. Confirm the RGB LED turns solid yellow once booted.
3. Configure OpenPnP `PhotonFeeder` on the RS-485 serial port at `57600` baud `8N1`.
4. Give each slot an address, if it doesn't have one, with OpenPnP's slot programming wizard or `ESC x3 → 7`. **Use `1` to `239`.** OpenPnP offers up to `254`, but this firmware rejects `240` and above. A feeder without an address can't be initialized or fed, and OpenPnP reports a timeout.
5. Run the feeder search. OpenPnP queries each address from `1` up to its maximum feeder address, `50` by default. Raise that setting if you use higher slots.
6. Confirm the RGB LED switches from yellow to solid green.
7. Use OpenPnP identify to blink the blue LED for `5 seconds`.

### Physical Button Gestures

All button gestures are ignored while a `MotionLease` is held or a move is already running.

| Gesture | `UP` — `SW2`, `GP21` | `DOWN` — `SW1`, `GP25` |
|:--|:--|:--|
| Short click | Jog `+2.0 mm` using `app.jog_mm` | Jog `-2.0 mm` using `app.jog_mm` |
| Double-click within `300 ms` | Re-anchor feed grid via `reseed()` and blink blue for `1 s` | Re-anchor feed grid via `reseed()` and blink blue for `1 s` |
| Hold `750 ms` or longer | Free-run forward at `+60%` duty until released | Free-run reverse at `-60%` duty until released |

Use the double-click gesture after manually sliding tape to center a pocket under the pick window. It locks the cumulative feed grid to the current encoder position.

### RGB Status LED `D8`

| State | Appearance | Meaning |
|:--|:--|:--|
| `boot` | Purple `#800080` | Starting subsystems |
| `waiting` | Solid yellow | Idle and waiting for host `INITIALIZE_FEEDER` `0x02` |
| `ready` | Solid green | Initialized and ready for feeds |
| `feeding` | Solid cyan | Drive move active |
| `identify` | Blinking blue | Host `IDENTIFY_FEEDER` `0xC1` for `5 s` or double-click re-anchor for `1 s` |
| `console` | Solid white overlay | USB service console is open |
| `fault` | Solid red | Last move failed |
| `fault` | Blinking red | Supply, thermal, output encoder, or Core 1 supervisor fault |

Default colours live in `hardware.led.states` with a `250 ms` blink period.

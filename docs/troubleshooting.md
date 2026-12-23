# Troubleshooting

Use this guide to diagnose LED faults, motion result codes, RS-485 bus issues, cover-film problems, and failed OTA updates on **ibScalePhotonFeederV2**.

See [`user-guide.md`](user-guide.md) for normal calibration and tuning steps. See [`hardware.md`](hardware.md) for test points `TP1`–`TP13` and connector pinouts.

---

## 1. Quick LED Diagnosis

| LED Appearance | Meaning | First Action |
|:--|:--|:--|
| Off | No `+3.3V` power or LED pins misconfigured | Check `TP8` for `3.3 V`. Verify `J3.1` or USB-C `J4` power |
| Solid purple | Stuck during boot | Connect USB serial at `115200` baud to read boot exception output |
| Solid yellow | Booted and waiting for host initialization | Normal before OpenPnP connects. Check slot address in `ESC x3 → 7` |
| Solid green | Initialized and ready | Normal idle state |
| Solid cyan | Drive move active | Normal during feeds |
| Blinking blue | Identify mode active | Triggered by host `0xC1` for `5 s` or double-click `reseed()` for `1 s` |
| Solid white | USB service console open | Normal overlay. Press `0` in `feeder>` or wait `5 min` to close |
| Solid red | Last move returned a fault result | Run `ESC x3 → 1` and read `motion.result` |
| Blinking red | Active supervisor fault in `app.faults` | Run `ESC x3 → 1` and read the `faults` list |

---

## 2. Motion Result Codes

Core 1 latches the latest move result code until the next command. Run `ESC x3 → 1` or `ctx.motion.get_status()` to inspect it.

| Code | Name | Trigger Condition | Photon Reply | Action |
|:--|:--|:--|:--|:--|
| `0` | `none` | No move completed yet | — | Normal at boot |
| `1` | `reached` | Stopped inside `±tolerance_mm` for `settle_ms` at `<= settle_vel_mm_s` | `RESP_OK` | Normal |
| `2` | `overshot` | Stopped slightly past `+tolerance_mm` | `RESP_OK` | Normal. The cumulative grid absorbs the offset on the next feed. Lower `decel_mm_s2` or run `ESC x3 → 6` if large |
| `3` | `stalled` | Encoder moved less than `0.015 mm` for `300 ms` | `RESP_COULDNT_REACH` | Clear jammed tape. Check `J2` encoder cable and drive direction |
| `4` | `timeout` | Move exceeded `10000 ms` | `RESP_COULDNT_REACH` | Check mechanical binding, encoder scaling, or overly slow profile |
| `5` | `overcurrent` | Drive current at or above `380 mA` for `150 ms` stopped or `450 ms` moving | `RESP_COULDNT_REACH` | Clear jam. Inspect gearbox and tape path. Re-run `ESC x3 → 5` to verify unloaded current |
| `6` | `stopped` | Move aborted by `STOP`, `ALL_OFF`, or console exit | — | Normal when cancelled |
| `7` | `peel jam` | Peel current at or above `380 mA` for `300 ms` | `RESP_COULDNT_REACH` | Clear tangled cover film. Check reel spooling and `J1` wiring |
| `8` | `fault` | Reserved generic fault | `RESP_COULDNT_REACH` | Check logs via `ESC x3 → 2` |
| `9` | `encoder fault` | Optional output encoder failed `3` consecutive frames | `RESP_COULDNT_REACH` | Rev `2.0.0` has no output encoder header. Set `hardware.output_encoder.enable = false` |
| `10` | `slip` | Motor travel exceeded optional output shaft travel by `max_slip_mm` | `RESP_COULDNT_REACH` | Inspect clutch, sprocket, or coupler slip |
| `11` | `undervoltage` | `+10V` rail below `7.5 V` for `20 ms`, or blocked at move start | `RESP_COULDNT_REACH` | Connect `24 V` rail on `J3.1`. Check `TP10` and `TP9` |
| `12` | `peel film` | Fewer than `15 ms` of net peel tension above `12 mA` after `30 ms` spin-up with `fault_on_missing_film = true` | `RESP_COULDNT_REACH` | Thread or tension cover film. Re-check peel baseline and `motion.peel.tension_ma` |

Any non-success move result causes `app/photon.py` to call `motion.reseed()`, set the LED solid red, and return `RESP_COULDNT_REACH` on `MOVE_FEED_STATUS` `0x06`.

---

## 3. Blinking Red Supervisor Faults

The `1 s` supervisor in `app/app.py` sets the LED to blinking red whenever `app.faults` is non-empty. Run `ESC x3 → 1` to read the exact message.

| Fault Message | Valid Window | Probable Cause and Fix |
|:--|:--|:--|
| `VDC <x>V` | `20.0` to `28.0 V` | Feeder running on USB-C alone, rail supply off, blown PTC fuse `F1`, or bad contact on `J3.1` and `TP10` |
| `10V <x>V` | `8.8` to `10.8 V` | Expected near `4.65 V` on USB-C bench power. Check `U5` buck output at `TP9` when `24 V` is applied |
| `temperature <x>C` | Below `70.0 °C` | High ambient heat, sustained stall, or shorted bridge. Remove power and check `U1`, `U2`, and `U5` |
| `output encoder (...)` | Disabled on Rev `2.0.0` | Set `hardware.output_encoder.enable = false` in `ESC x3 → 3` and save with `W` |
| `motion engine down` | Core 1 heartbeat live | Core 1 stopped or hung. Inspect `ESC x3 → 2` logs and run a hard reset with `ESC x3 → H` |

---

## 4. Common Shop-Floor Issues

### Motors Do Not Move on USB-C

USB-C supplies logic power through Schottky diode `D5` so `+10V` sits near `4.65 V`. The firmware blocks drive and peel moves below `7.5 V`. Connect the `24 V` rail on `J3.1` and verify `TP9` measures near `9.85 V`.

### Feeder Stuck at Address `255`

When `system.slot_id` is `"eeprom"`, byte `0` of the rail DS28E07 EEPROM must be between `1` and `239`. Until it is, the feeder ignores initialize and feed commands, and OpenPnP reports a timeout.

- Open `ESC x3 → 7` to read the 1-Wire ROM and bytes `0–15`.
- If the ROM reads cleanly and byte `0` is `0x00` or `0xFF`, press `P` to program a slot address from `1` to `239`.
- If the rail EEPROM is missing or broken, press `O` to save a local `system.slot_id` override from `1` to `239`.
- Check `TP11` and `J3.5` contact tension if `Slot EEPROM:` reports read errors.
- If the feeder booted on USB-C before mounting to the rail, wait `1 s` after `24 V` arrives. The supervisor refreshes the DS28E07 automatically while idle.

### RS-485 Discovery Fails or Counters Show Errors

Open `ESC x3 → 1` and inspect the `photon` counters:

- `rx_ok` stays `0` while `rx_noise` or `rx_errors` grows: swap check `RS485+` on `J3.4` and `RS485-` on `J3.3`. Verify shared `GND` on `J3.2`.
- Confirm both host and feeder use `57600` baud `8N1`. Maximum transceiver rate is `500000` baud.
- Confirm the RS-485 bus has proper differential termination at the bus ends.
- `rx_ok` stays `0` and `rx_other` grows: the feeder has a different address than the host is polling. Check `ESC x3 → 7`.
- `FEEDING_IN_PROGRESS` returned continuously: check whether the USB console holds `MotionLease("console")` in `motion>`, calibration, tuning, or OTA upload. Close the console with `0`.

### Tape Feeds Backward or Runs Away

Motor leads or encoder channels may be inverted relative to config. Run `ESC x3 → 5` and confirm the tape advances forward and encoder counts increase positively. Core 1 updates polarity flags atomically via `FM_CMD_SET_FLAGS`.

### Cover Film Slack, Lifted Tape, or Torn Film

Run `ESC x3 → 4 → T` right after a test feed to inspect the flight-recorder summary:

- `film=WARN` with `peel_net_avg_ma` near `0–10 mA`: cover film is unthreaded, broken, or slipping on the take-up reel. Re-thread film and check `J1` peel motor wiring.
- Cover film stays slack during fast feeds: raise `motion.peel.tension_ma` by `5–10 mA` or run `ESC x3 → 6` to re-fit `motion.peel.ff_kv`.
- Thin film snaps or carrier tape lifts upward: lower `motion.peel.tension_ma` to `20–30 mA` and test `app.profile = "gentle"`.
- Erratic tension readings: remove all tape and re-run the peel 2-point unloaded drag baseline in `ESC x3 → 5`.

### Pocket Center Drifts After Manual Tape Handling

If someone pulls tape manually without resetting the grid, double-click `UP` or `DOWN` to run `reseed()`. You can also run `INITIALIZE_FEEDER` `0x02` from the host. Both anchor the feed grid to the current encoder tick without moving the motor.

---

## 5. Logs, OTA Rollback, and Recovery

### Reading a Crash Log

Unhandled exceptions write up to `1024 B` of traceback to `/ota/last_crash.txt`.

- **Normal boot, after running for `60 s` or more:** `main.py` turns the motors off and restarts the feeder. The host must initialize it again.
- **Normal boot, earlier crash:** `main.py` turns the motors off and drops to the REPL, because the crash would probably repeat. If the hardware watchdog is armed, a soft timer keeps feeding it, so the board stays at the REPL instead of resetting every `~8 s`. The banner reads `Dropped to REPL (watchdog fed by timer)` and prints the crash-log path. Reset or power-cycle the feeder to resume.
- **`TBYB` trial boot:** `main.py` resets so the mask ROM reverts to the previous partition. See [Rolling Back a Bad OTA Update](#rolling-back-a-bad-ota-update).
- If the crash happens during startup, after the watchdog is armed but before startup finishes, the watchdog cannot be kept fed and the board resets repeatedly. Enter UF2 mode by holding `SW3` while plugging in USB-C, then copy a known-good `firmware.uf2`. LittleFS is untouched, so `/ota/last_crash.txt` is still readable once the board boots.

To read or clear a saved crash log:

- Open `ESC x3 → 8 → L` to read the traceback and optionally clear the file.
- From the REPL, call `ctx.ota.read_last_crash()` and `ctx.ota.clear_last_crash()`.

### Rolling Back a Bad OTA Update

A `TBYB` trial partition that crashes, hits the `8 s` import watchdog, or goes unconfirmed past `60 s` reverts automatically in RP2350 mask ROM hardware. Even after confirmation, sector `0` of the previous slot is saved at `/ota/prev_s0.bin` for manual rollback. You can roll back once per update: afterwards the newer image is no longer bootable, so upload it again if you want it back.

To roll back manually:

- From the console: open `ESC x3 → 8 → R` and confirm.
- From USB host: run `./flash_ota.py /dev/ttyACM0 --rollback` from `mpy/`.
- If Python imports crash completely during a `TBYB` trial boot, `main.py` logs `/ota/last_crash.txt` and triggers a normal reset so the mask ROM reverts to the previous partition.

### Failed OTA Uploads

The serial `ota>` session answers each `DATA` chunk with one of three replies:

| Reply | Meaning | `flash_ota.py` behavior |
|---|---|---|
| `OK DATA <staged>` | Chunk accepted | Sends the next chunk |
| `NAK <offset> <reason>` | Chunk rejected, for example a transport CRC mismatch. Staging is still active | Resends the chunk, up to 5 attempts |
| `ERR <code> Staging aborted: <reason>` | The chunk passed its CRC, but decompression, a block CRC check, or the flash write failed. The device discarded the staged image | Stops immediately and sends `ABORT` |

An `ERR ... Staging aborted` reply means the bundle is corrupt or the flash write failed. Retrying the same chunk cannot help. Rerun `./flash_ota.py --verify-only <bundle>`, rebuild the bundle if it fails, and restart the upload.

### Resetting Configuration

- Reset one key: open `ESC x3 → 3`, type `D <key>`, then type `W`.
- Reset all overrides: open `ESC x3 → F` and confirm. This deletes `/sysconfig.json` and reboots on [`defaults.py`](../mpy/firmware/defaults.py).
- Overwrite a partition or fix a blank table: enter UF2 mode with `ESC x3 → U` or hold `SW3` while plugging in USB-C. Copy `factory.uf2` for a full table rewrite or `firmware.uf2` for an inactive-slot rewrite without touching LittleFS.

# Architecture and Motion Control

This document describes the dual-core RP2354A software architecture, real-time SRAM motion engine, PWM-midpoint DMA sampling, control loops, PIO programs, OTA bootloader, and build process for **ibScalePhotonFeederV2**.

See [`hardware.md`](hardware.md) for schematic pinouts and analog scaling. See [`protocol-and-config.md`](protocol-and-config.md) for wire framing and `SysConfig` keys.

---

## 1. Dual-Core System Overview

Firmware splits cleanly between MicroPython on Core 0 and deterministic C on Core 1. Core 0 never steps motor PWM directly during normal operation.

```mermaid
flowchart LR
    subgraph C0["Core 0 — MicroPython uasyncio"]
        PH["photon.py / gluon_ext.py"]
        FT["10 ms fast tick and 1 s supervisor"]
        CO["console.py / calibrate.py / tuning.py"]
        OTA["ota.py / sysconfig.py / LittleFS"]
    end

    subgraph MEM["Shared SRAM — g_fm"]
        CFG["54-int config block"]
        MBX["cmd_seq / ack_seq mailbox"]
        PUB["26-int status snapshot and 4 KB trace"]
    end

    subgraph C1["Core 1 — SRAM C Engine"]
        WFE["core1_main 25 kHz __wfe loop"]
        STEP["fm_step_5khz drive and peel control"]
    end

    subgraph HW["RP2354A Peripherals"]
        RS["UART0 RX and PIO1 SM1 TX"]
        OW["PIO1 SM0 1-Wire DS28E07"]
        QENC["PIO0 SM0 4x Quadrature"]
        PWM["PWM Slices 5 and 6 at 25 kHz"]
        TRIG["PWM Slice 7 180 deg trigger"]
        DMA["DMA ring pair and ADC0-ADC4"]
    end

    PH --> RS
    FT --> OW
    C0 --> CFG
    C0 --> MBX
    PUB --> C0
    CFG --> C1
    MBX --> C1
    C1 --> PUB
    QENC --> WFE
    PWM --> WFE
    STEP --> PWM
    TRIG --> DMA
    DMA --> STEP
```

### Hardware Resource Allocation

The RP2354A provides `520 KB` of SRAM and `2 MB` of stacked flash managed by a singleton `PICOBIN` partition table.

| Flash Range | Size | Partition | Purpose |
|:--|:--|:--|:--|
| `0x000000`–`0x000FFF` | `4 KB` | Slot `0` | Singleton `PICOBIN` partition table |
| `0x001000`–`0x0E0FFF` | `896 KB` | Partition `0` | Firmware A: RP2350 Arm image (`rp2350-arm-s`, runs in the CPU's Secure state; not signed) |
| `0x0E1000`–`0x1C0FFF` | `896 KB` | Partition `1` | Firmware B linked A/B partner |
| `0x1C1000`–`0x1FEFFF` | `248 KB` | Partition `2` | LittleFS data for `/sysconfig.json` and `/ota/*` |
| `0x1FF000`–`0x1FFFFF` | `4 KB` | Unpartitioned | Unused on the A4-stepping RP2354A this board targets. Kept free for the RP2350-E10 UF2 workaround block, which only A2 silicon writes |

| Resource | Owner | Configuration |
|:--|:--|:--|
| Core 0 | `app/app.py` `uasyncio` | Runs `_photon_task`, `10 ms` `_fast_tick_task`, `1 s` `_heartbeat_task`, and `console.run_task` |
| Core 1 | `_feeder_motion` SRAM C | Runs `core1_main` at `25 kHz` and `fm_step_5khz` at `5 kHz` with `4 KB` stack |
| `PWM 5` | `_feeder_motion` | Drive H-bridge `U2` on `GP10` and `GP11`. Center-aligned `25 kHz` |
| `PWM 6` | `_feeder_motion` | Peel H-bridge `U1` on `GP12` and `GP13`. Center-aligned `25 kHz` |
| `PWM 7` | `_feeder_motion` | Unused trigger slice shifted `180°` to pace `DREQ_PWM_WRAP7` |
| `PWM 3` / `PWM 4` | `hal/rgbled.py` | Active-low RGB status LED `D8` at `1 kHz` on `GP22`, `GP23`, and `GP24` |
| `DMA` × 2 | `_feeder_motion` | Endless ring pair writing `adc_hw->cs` and storing 8 results in SRAM |
| `ADC0`–`ADC4` | `_feeder_motion` | Peel `IPROPI`, drive `IPROPI`, `+10V`, `VDC`, and die temperature |
| `PIO0 SM0` | `hal/encoder.py` | `32 / 32` instructions pinned at offset `0` for `4×` quadrature decode |
| `PIO1 SM0` | `hal/onewire.py` | `17 / 32` instructions for 1-Wire DS28E07 master on `GP4` |
| `PIO1 SM1` | `hal/rs485.py` | `11 / 32` instructions for auto-`DE`/`~RE` TX on `GP0`, `GP2`, and `GP3` |
| `PIO2 SM0` | `hal/mt6701.py` | Unused when `hardware.output_encoder.enable` is `false` |
| `UART0` | `hal/rs485.py` | RX `IRQ_RXIDLE` on `GP1`. Fallback TX on `GP0` if `rs485.pio_tx` is `false` |
| Hardware WDT | `core/system.py` | `8000 ms` timeout by default. RP2350 hardware max is `8388 ms` |

---

## 2. Zero-XIP Real-Time Execution on Core 1

Flash erase and write operations for LittleFS suspend Flash XIP reads on `0x10xxxxxx`. If Core 1 fetched instructions or constants from flash during `SysConfig.save()` or OTA staging, motion would stall or fault.

[`feeder_motion.c`](../mpy/cmodules/feeder_motion/feeder_motion.c) guarantees zero XIP traffic on Core 1:

- `core1_main` and `fm_step_5khz` use `__no_inline_not_in_flash_func` to execute from SRAM.
- Helpers use `static __force_inline` so the entire engine compiles into two auditable SRAM symbols.
- Constant lookup table `g_crc6_tab` uses `__not_in_flash`.
- Core 1 executes `cpsid i` to keep `PRIMASK=1` and sets `SEVONPEND` in `SCB->SCR`. `__wfe()` wakes directly on the pending `PWM_IRQ_WRAP_1` bit every `40 µs` with no ISR vectoring latency.
- Core 1 avoids floating point, 64-bit division, `switch` statements, and large struct copies so GCC emits zero calls to flash runtime helpers or `.rodata` jump tables.
- Core 1 never registers `multicore_lockout_victim_init()`. Core 0 flash I/O never needs to pause Core 1.

Core 1 checks `g_fm.wrap_cnt` on every `25 kHz` PWM wrap. It drains the `PIO0` quadrature FIFO on every `40 µs` edge for clean velocity timing. It runs `fm_step_5khz()` every `wrap_div` wraps, which equals `5` wraps or `200 µs` at `5 kHz`.

---

## 3. Core 0 to Core 1 Synchronization

Core 0 and Core 1 share a single SRAM structure `g_fm` across four `DMB`-ordered paths.

1. **`configure(ctrl_tuple_54, ...)`:** Core 0 converts user units into fixed-point ticks, ticks per second, mV, mA, and permille duty. It writes the 54-int block and executes `dmb`. `fm_init()` preserves this block across `memset(&g_fm, 0, sizeof(g_fm))` so configuration can precede launch.
2. **`init(hw_tuple_20)`:** Core 0 sets up PWM slices, DMA channels, ADC sequence, and initial encoder offset. It launches `core1_main` on a `4 KB` aligned SRAM stack. It waits until `core1_active` is set and `heart >= 2`, around `400 µs`, so every DMA ADC slot contains live data before returning.
3. **Lock-free mailbox:** Core 0 writes `cmd_arg0`, `cmd_arg1`, and `cmd_code`, issues `dmb`, and increments `cmd_seq`. Core 1 processes the command on the next `5 kHz` tick, updates published fields, issues `dmb`, and echoes `cmd_seq` into `ack_seq`. Timeout is `20 ms` for normal commands and `2 ms` for `ALL_OFF`.
4. **Snapshot and trace reads:** `read_status()` copies `26` `int32_t` values after a `dmb`. `read_adc()` copies `5` values. `read_out_enc()` copies `9` values. `get_trace()` copies up to `256` flight-recorder samples.

### Mailbox Commands

| Code | Name | Behavior on Core 1 |
|:--|:--|:--|
| `1` | `FM_CMD_FEED` | Adds `a0` ticks to cumulative `commanded` grid using profile `a1`. Starts `BACKOFF` or `APPROACH` |
| `2` | `FM_CMD_STOP` | Sets `FM_ST_IDLE`, brakes drive, stops peel, clears `coast_hold` |
| `3` | `FM_CMD_FREERUN` | Runs open-loop voltage-compensated duty `a0` permille with current foldback |
| `4` | `FM_CMD_RESEED` | Anchors `commanded` and `target` to current `pos` |
| `5` | `FM_CMD_ZERO` | Shifts encoder offsets so current `pos` and `mot_pos` become `0` |
| `6` | `FM_CMD_PEEL` | Starts or stops manual peel duty `a1` permille |
| `7` | `FM_CMD_SET_FLAGS` | Updates drive invert, peel invert, and encoder signs atomically while re-anchoring offsets to prevent position jumps or velocity spikes |
| `8` | `FM_CMD_ALL_OFF` | Sets `coast_hold = 1` and coasts both bridges. Falls back to direct PWM shutdown on Core 0 if Core 1 is unresponsive |

`Motion.acquire_lease(owner)` coordinates ownership on Core 0. While the console holds `"console"`, Photon move commands return `RESP_FEEDING_IN_PROGRESS`.

---

## 4. Center-Aligned PWM and Midpoint DMA Sampling

Both **DRV8213** H-bridges run in slow-decay drive/brake mode at `25 kHz`.

- **Coast:** `IN1=0`, `IN2=0`. Outputs float Hi-Z.
- **Brake:** `IN1=1`, `IN2=1`. Both low-side FETs conduct to damp the motor.
- **Drive:** One input stays at `top + 1`. The opposite input switches at `cc_sw`.

Slow decay keeps winding current circulating through the low-side FETs during the off-time. That preserves continuous current flow through the internal `IPROPI` mirror so average motor current remains observable.

PWM Slices `5` and `6` start at counter `0` in phase-correct mode. Trigger Slice `7` starts at `half_top`, exactly `180°` out of phase. All three slices enable simultaneously in one register write. Slice `7` fires `DREQ_PWM_WRAP7` at the center of the active motor pulse where switching ringing has settled.

Two endless DMA channels form a zero-CPU ring:

1. `dma_trig` writes `g_adc_cs_cmds[8]` into `adc_hw->cs` on each Slice `7` wrap.
2. `dma_recv` writes 12-bit conversions from `adc_hw->fifo` into `g_adc_dma_buf[8]`.

The 8-slot sampling schedule runs `[PEEL, DRV, 10V, PEEL, DRV, VDC, PEEL, TEMP]`. Peel current refreshes `3×` per ring and drive current refreshes `2×` per ring. `fm_step_5khz()` averages the current slots directly in integer math and applies an IIR shift filter `>> 2` to `10V`, `VDC`, and die temperature. Teardown clears `CTRL.EN` before `dma_channel_abort()` to handle RP2350-E5.

---

## 5. Cascaded Drive Control and Anti-Backlash

The drive axis runs a unidirectional forward-finishing position servo inside `fm_step_5khz()`.

### Trajectory Profiler

Each segment tracks remaining distance in sub-ticks equal to `dist * loop_hz`. Distance is clamped to `0x70000000 / loop_hz` to keep all math inside signed 32-bit integers.

On every `5 kHz` tick, Core 1 computes the kinematic braking ceiling:

```text
v_brk = isqrt32(2 * decel_tps2 * rem_ticks)
```

`fm_isqrt32()` uses Newton-Raphson with a power-of-two seed and converges in at most `5` integer divides. Inside `2 * tol_ticks`, a linear velocity floor prevents premature stalling before entering `SETTLE`. The floor is `v_land` scaled by a Q12 ratio capped at `1.0`, which keeps every product inside 32 bits without 64-bit division.

### Forward-Only Anti-Backlash Design

Gearboxes introduce deadband when torque reverses direction. Three rules keep every pocket stop loaded against the same forward gear tooth flank:

- **Backoff on reverse moves:** Moves targeting below `pos - tol_ticks` run `BACKOFF` past target by `takeup_mm = 0.90 mm`, brake briefly, and finish with a forward `APPROACH`.
- **No reverse torque during approach:** Control output clamps to `u >= 0` in `APPROACH` and `BACKOFF`. Overspeed deceleration uses slow-decay electric braking instead of reversing into gear lash.
- **Grid absorption on minor overshoot:** Small `R_OVERSHOT` stops stay at the resting position and return `RESP_OK`. Because `commanded` tracks the cumulative grid, the next feed travels slightly less to recover exact pocket spacing without backing up.

### Velocity Estimation and Control Law

`fm_sample_encoder_25khz()` checks the encoder count every `40 µs`. Once the count has changed and at least `180 µs` (`VEL_WINDOW_US`) have passed since the last estimate, it filters `dp * 1e6 / dt_us` with `>> 2`. Edges are timed when Core 1 notices them, up to `40 µs` late, so timing single edges at cruise speed would read high. If no edge arrives for over `1.5 ms`, `fm_step_5khz()` clamps `|vel_tps|` to `1e6 / idle_us` so deceleration tracks toward zero between ticks.

Motor command `u` in permille combines four terms:

- **Friction feedforward:** `ff_static_d` below `120 ticks/s`, switching to `ff_coulomb_d` once moving.
- **Dynamic feedforward:** `ff_kv * v_ref / 1000 + ff_ka * a_ref / 100000`.
- **PID feedback:** `kp * pos_err + (i_acc >> 8) + kv * vel_err / 1000`.
- **Voltage compensation:** Scales `u` by `nom_mv / v10_mv` when `+10V` is between `3.5 V` and `15.0 V`.

When `drive_ma` exceeds `current_limit_ma`, `i_acc` freezes and `duty_cap` cuts by `3 * excess_ma` permille per tick. Once under the limit, `duty_cap` recovers at `+25` permille per tick.

---

## 6. Coupled Constant-Tension Peel Controller

In `"torque"` mode, the peel motor tracks constant cover-film tension at `5 kHz` using midpoint DMA current readings.

### Speed-Matched Baseline

Unloaded peel motor current rises with duty due to brush and gear drag. Calibration measures `unloaded_min_ma` and `unloaded_max_ma` across speed. On each tick, Core 1 computes:

```text
i_base = bmin + (unloaded_max_ma - bmin) * peel_duty / 1000
p_target = clamp(i_base + tension_ma, 20, safe_ceiling)
```

If `unloaded_max_ma` or `tension_ma` is `0`, `p_target` falls back to `motion.peel.target_ma`. `safe_ceiling` stays at least `25 mA` below `peel.stall_ma` and below `hardware.motors.max_ma`.

### Feedforward, Asymmetric PI, and Lifecycle

- **Coupled velocity feedforward:** Live drive speed `v_couple` feeds into `d_ff = peel_min_d + peel_ff_kv * v_couple / 1000` so peel ramps in sync with the drive sprocket.
- **Asymmetric integrator:** Under-tension errors integrate at `peel_ki * err_p`. Over-tension errors unwind `4×` faster to keep cover film from yanking carrier tape forward out of the pick window.
- **Anti-windup and warm start:** `peel_acc` clamps dynamically relative to `d_ff`. At the end of each clean feed, `peel_warm_acc` updates with a 50/50 running average for instant tension on the next feed.
- **Post-feed hold:** Peel holds tension for `post_ms = 200 ms` after a reached forward move. Reverse moves and faults coast the peel motor off.
- **Broken-film detection:** Forward moves at least `film_check_mm = 2.0 mm` count ticks after `30 ms` spin-up where `peel_ma - i_base >= film_min_tension_ma`. Fewer than `15 ms` of taut samples clears `film_ok` and increments `film_warn_count`. If `fault_on_missing_film` is `true`, result becomes `R_PEEL_FILM` immediately inside `fm_move_done()` when enough ticks have elapsed.

---

## 7. Flight Recorder, PIO, Layers, and OTA Bootloader

### 4 KB Flight Recorder

`g_trace` holds `256` aligned `16-byte` samples matching `<HhhhhhHH`:

| Field | Type | Meaning |
|:--|:--|:--|
| `t_ms` | `u16` | Elapsed ms since feed start |
| `pos_rel` | `i16` | Position relative to move start in ticks |
| `ref_rel` | `i16` | Reference position relative to move start in ticks |
| `vel_tps` | `i16` | Hybrid `1/dt` velocity estimate in ticks/s |
| `drive_duty` | `i16` | Drive duty in permille |
| `peel_duty` | `i16` | Peel duty in permille |
| `drive_ma` | `u16` | Drive current in mA |
| `peel_ma` | `u16` | Peel current in mA |

Initial capture runs at `1 kHz`. If a move fills all `256` slots, an explicit 4-word SRAM loop compacts even samples `2:1` in place and doubles `trace_stride`. This keeps the full move captured without calling `memcpy` in flash.

### PIO State Machines and RS-485 Buffering

- **`PIO0 SM0`:** 4× quadrature decoder table occupying all `32` instructions at offset `0`.
- **`PIO1 SM0`:** 1-Wire master using `17` instructions for the DS28E07 slot EEPROM.
- **`PIO1 SM1`:** Half-duplex TX using `11` instructions at `8×` baud. Sideset bits control `DE` and `~RE`, dropping the driver on the exact final stop-bit edge. Short replies fit inside the 8-deep `JOIN_TX` FIFO with zero CPU wait.
- **`UART0` RX:** `IRQ_RXIDLE` reads directly into a preallocated scratch buffer. `burst_relevant()` drops cleanly framed packets belonging to other nodes before copying into a fixed `16 × 520 B` slab ring buffer. `ThreadSafeFlag` wakes `_photon_task()` immediately.

### Layered Python Modules

Dependencies flow strictly downward from `app` to `base` to `hal` to `core`. [`bootstrap.py`](../mpy/firmware/bootstrap.py) sits above `core`, `hal`, and `base`: it creates their objects and connects them in a `BoardContext` named `ctx`, which `app` then uses.

```text
vendor/micropython/          # Unmodified upstream MicroPython git submodule
mpy/
├── build.sh                 # Builds factory.uf2, firmware.uf2, and firmware.gpfw
├── partitions.json          # RP2350 2 MB native A/B partition table
├── pack_ota.py              # Native A/B .gpfw v2 packer and factory.uf2 combiner
├── flash_ota.py             # Zero-dependency USB serial OTA uploader and verifier
├── pack_licenses.py         # Collects third-party licenses into THIRD_PARTY_LICENSES.txt
├── licenses/                # License texts missing from the MicroPython tree
├── ruff.toml                # Linter settings
├── manifest.py              # Frozen module manifest
├── cmodules/
│   ├── feeder_motion/       # SRAM Core 1 5 kHz C engine, PWM-DMA, and trace ring
│   └── feeder_ota/          # Native RP2350 A/B OTA and untranslated LittleFS Flash
├── tests/                   # CPython pytest suite (see Host Tests)
└── firmware/
    ├── _boot.py             # Mounts Partition 2 via _feeder_ota.Flash()
    ├── main.py              # Frozen A/B boot entry point and crash-log writer
    ├── defaults.py          # Single source of default values: CONFIG_VERSION = 1
    ├── bootstrap.py         # Creates and connects the core, hal, and base objects
    ├── core/                # async_compat, logger, mp_compat, ota, sysconfig, system
    ├── hal/                 # buttons, ds28e07, encoder, motors, mt6701, onewire, rgbled, rs485, sensors, vreg
    ├── base/                # feeder_id, motion, motion_defs, motion_sim, status_led
    └── app/                 # app, calibrate, console, controls, gluon_ext, packetizer, photon, serial_ota, tuning
```

### Native RP2350 Hardware A/B OTA

When the RP2350 mask ROM boots Firmware A or Firmware B, it configures `QMI_ATRANS0` to map the chosen `896 KB` partition to `0x10000000`. One compiled `firmware.bin` runs unmodified from either slot.

Because `QMI_ATRANS0` stops at `896 KB`, upstream `rp2_flash.c` cannot read LittleFS at `0x1C1000` through `XIP_BASE`. [`feeder_ota.c`](../mpy/cmodules/feeder_ota/feeder_ota.c) provides `_feeder_ota.Flash` instead, reading Partition `2` via `XIP_NOCACHE_NOALLOC_NOTRANSLATE_BASE` at `0x1C000000` and writing through `rom_flash_op()`. This keeps `vendor/micropython` completely unmodified.

`PICO_FLASH_ASSUME_CORE1_SAFE` is enabled because Core 1 executes solely from SRAM with zero XIP traffic. Core 0 writes new `.gpfw` v2 blocks directly into the inactive partition without pausing motion.

1. **Stream and verify:** `OtaManager` checks the `48-byte` header, erases inactive sector `0` immediately, inflates each `16 KB` raw-DEFLATE block, writes sectors `>= 4096` with read-back verification, and checks the full partition CRC-32.
2. **Arm hardware trial:** Sector `0` of the running slot is saved to `/ota/prev_s0.bin`. Target sector `0` is written last with the `PICOBIN` `TBYB` flag `0x8000` set.
3. **Boot and watchdog:** `rom_reboot()` issues `REBOOT2_FLAG_REBOOT_TYPE_FLASH_UPDATE` pointing at the target partition. The mask ROM starts its `16.7 s` buy timer. Frozen [`main.py`](../mpy/firmware/main.py) shortens this to an `8 s` watchdog during Python startup.
4. **Confirm or revert:** Calling `confirm()` runs `rom_explicit_buy()`, clearing `TBYB` and erasing the opposite slot's sector `0`. Unconfirmed boots time out after `60 s` in `OtaManager.update()` and reset normally so the mask ROM reverts automatically. Post-confirm rollback restores `/ota/prev_s0.bin` after verifying the old slot CRC-32. `prev_s0_slot` in `/ota/state.json` records which slot that file belongs to, so it is never written to the other one.

A staged image that was never applied survives a power cycle and can still be applied. An upload with no new chunk for `60 s` is aborted.

`ota.trial_hold` pauses the `60 s` timer while `ota>` is open in the USB console.

---

## Building and Testing

### Host Build Prerequisites

Install these packages:

| Distro | Packages |
|---|---|
| Debian / Ubuntu | `git` `python3` `cmake` `build-essential` `pkg-config` `libusb-1.0-0-dev` `gcc-arm-none-eabi` `libnewlib-arm-none-eabi` |
| openSUSE | `git` `python3` `cmake` `gcc-c++` `pkgconf` `libusb-1_0-devel` `cross-arm-none-gcc13` (or newer) `cross-arm-none-newlib-devel` |

`libusb` development headers are needed for **picotool**. The build uses picotool `2.x` to generate `partition_table.uf2` and `factory.uf2`, and `./build.sh deploy` uses it to load firmware over USB.

#### picotool

If no installed picotool matching the vendored Pico SDK (`2.3.x`) is found, the SDK downloads and builds one into `mpy/build/PhotonFeederRP2350/_deps/picotool/`, and `build.sh` uses that copy. If the `libusb` headers were missing at that point, the result is built **without USB support**. It still generates the partition table and factory UF2, but it cannot talk to a board, so `./build.sh deploy` fails. Install `libusb`, then run `./build.sh clean && ./build.sh` to rebuild it.

`build.sh` looks for picotool in this order:

1. `$PICOTOOL`
2. `mpy/build/PhotonFeederRP2350/_deps/picotool/picotool`
3. `$CMAKE_PREFIX_PATH/picotool`
4. `picotool` on `PATH`

If none is found, the build still succeeds but skips `partition_table.uf2` and `factory.uf2` with a warning.

To install a standalone copy, build it from source against the vendored SDK:

```bash
git clone -b 2.3.1 https://github.com/raspberrypi/picotool.git
cd picotool && mkdir build && cd build
cmake .. -DPICO_SDK_PATH=<repo>/vendor/micropython/lib/pico-sdk
make -j$(nproc) && sudo make install
```

Without a udev rule, picotool needs `sudo` to reach a board on Linux. Install the rule from the picotool sources:

```bash
sudo cp picotool/udev/60-picotool.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger
```

#### Build Commands

```bash
cd mpy
./build.sh                 # builds factory.uf2, partition_table.uf2, firmware.uf2, and firmware.gpfw
SKIP_OTA=1 ./build.sh      # skips .gpfw generation
./build.sh deploy          # builds, then loads firmware.uf2 with picotool (board in UF2 mode)
./build.sh clean           # deletes mpy/build/PhotonFeederRP2350/
./pack_ota.py              # repacks build/PhotonFeederRP2350/firmware.bin into firmware.gpfw
```

`./build.sh deploy` runs `picotool load -v -x firmware.uf2 -f`. The UF2 family ID routes the image into the inactive A/B slot, leaving the partition table and LittleFS untouched. A blank board still needs `factory.uf2` first; see the [user guide](user-guide.md#initial-factory-uf2-flash). Put the board in UF2 mode first with `ESC x3 → U`, or hold `SW3` while plugging in USB-C.

Set `MICROPYTHON_DIR` to build against an alternate MicroPython checkout. Set `PICOTOOL` to use a specific picotool binary. Build outputs land in `mpy/build/PhotonFeederRP2350/`.

The CMake cache in `mpy/build/` records absolute paths, including the location of picotool. After moving or copying the repository, run `./build.sh clean` before building.

### Host Tests

`mpy/tests/` is a pytest suite that runs the firmware package on CPython. It needs no hardware or MicroPython build:

```bash
cd mpy
python3 -m pytest tests
```

`tests/conftest.py` supplies MicroPython's `time.ticks_*` API, with the same `2^30` wrap, plus a `clock` fixture that only advances when the test moves it. That keeps the motion tests deterministic.

| File | Covers |
|---|---|
| `test_sysconfig.py` | Validation, save/reload, dropping unknown or invalid persisted keys, deferred and failed saves |
| `test_packetizer.py` | CRC-8 against a reference implementation, router accept/reject codes, broadcast rules, burst splitting |
| `test_photon.py` | Unicast-only commands, the loaded part number, and the error replies when a setting or slot address can't be saved |
| `test_controls.py` | Button holds: free-run start and stop, and leaving host feeds alone |
| `test_app.py` | Heartbeat exceptions, restarting after a crash, and the console's `W` save |
| `test_mt6701.py` | MT6701 frame encode/decode, angle unwrapping, and CRC, field, and timeout error handling |
| `test_ota.py` | A `.gpfw` built by `pack_ota.py`, streamed into `FakeOtaBackend`, then the TBYB trial, confirm, unconfirmed-trial revert, rollback, resent and corrupted chunks, abandoned uploads, bundle size limits, and slot records after power cycles and USB updates |
| `test_serial_ota.py` | The USB OTA line protocol: uploads, resent chunks, lost connections, and error replies |
| `test_pack_licenses.py` | Third-party license collection. Partly skipped without the MicroPython submodules |
| `test_pack_ota.py` | Bundle header, board names, version detection and the `main.py` version copy, `factory.uf2` layout |
| `test_engine_parity.py` | The real C control step against `SimEngine`, tick by tick. Skipped without a host C compiler |
| `test_motion_contract.py` | Config order, codes, and status layout shared by `feeder_motion.c` and `motion_defs.py` |
| `test_motion_sim.py` | `Motion` with `SimEngine` at the app tick rate on a simulated first-order motor and encoder: a feed reaching its target, an undervoltage result that persists, `ki` scaling |

The suite does not cover the rest of the C modules (PWM, DMA, and ADC setup, the Core 1 launch, `_feeder_ota`), the PIO programs, or the async console menus. Those still need bench testing.

### Continuous Integration and Releases

`.github/workflows/ci.yml` runs the linter, the host tests, and a full firmware build on every push to `main` and every pull request. The built files are attached to the run. Pushing a tag starting with `v` runs the same checks and then creates a **draft** GitHub release with the binaries and license texts.

To publish a release:

1. Set `__version__` in `mpy/firmware/__init__.py` and `FROZEN_VERSION` in `mpy/firmware/main.py`. They must match.
2. Bench-test the build on a real feeder.
3. In `CHANGELOG.md`, replace `Untested` with the date and remove the warning below it. Remove the matching warning from `README.md`.
4. Tag it with the same version, for example `git tag v2.0.0`, and push the tag. A tag that doesn't match `__version__` fails.
5. Check the draft release on GitHub, then publish it.

### Host Simulation Engine

[`motion_sim.py`](../mpy/firmware/base/motion_sim.py) contains `SimEngine`, a Python mirror of `feeder_motion.c`. `Motion` uses it when `_feeder_motion` is absent, as in the host tests. It never drives real motors: on the board, `Motion` refuses to start if the C module is missing.

At `5 kHz` it matches the C engine exactly. `test_engine_parity.py` compiles the real `fm_step_5khz()` with the host C compiler, drives both engines with the same simulated motor, and compares their state after every tick. **If you change control behavior in `feeder_motion.c`, change `motion_sim.py` to match**, or that test fails. Constants and the order of the config block live in [`motion_defs.py`](../mpy/firmware/base/motion_defs.py) and are checked against the C source by `test_motion_contract.py`.

Core 0 cannot step Python at `5 kHz`, so in normal use `SimEngine` runs at the app tick rate (`1000 / app.loop_ms`, `100 Hz` by default). Tick-based times are recalculated for that rate, and the drive and peel `ki` gains are scaled by `LOOP_HZ / sim_hz`. Control at `100 Hz` is coarse and moves often end `overshot`.

### REPL Quick Examples

Stop the app with `ESC x3 → R`. `main.py` exposes `ctx`, `app`, `config`, and `logger`.

```python
ctx.motion.feed_mm(4); ctx.motion.wait(); ctx.motion.get_status()
ctx.motion.analyze_last_move()
ctx.motion.peel(True, 50); ctx.motion.peel(False)
ctx.sensors.get_telemetry()
ctx.feeder_id.program(12)
ctx.ota.get_status()
ctx.ota.read_last_crash()
config.motion.nominal_v
logger.show(20)
app.get_summary()
```

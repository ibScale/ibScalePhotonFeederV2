# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# defaults.py - Complete default system configuration and hardware parameter registry for PhotonFeederRP2350.
#
# Hardware: RP2354A (QFN-60, GPIO0-29) on a LumenPNP Photon feeder (Feeder_RP2350). Two DRV8213
# H-bridges (drive and peel motors, IPROPI current sense), a quadrature encoder on the drive motor
# (decoded in PIO0), an optional MT6701CT SSI absolute encoder on the output shaft (PIO2,
# disabled and Hi-Z by default; no header on Rev 2.0.0 PCBs), a 1-Wire DS28E07 slot EEPROM on the
# rail connector (J3.5), RS-485 on UART0, an RGB status LED, and two buttons.

# sysconfig.json holds only a board's overrides of these defaults (see core/sysconfig.py), so a
# changed default reaches every board that hasn't overridden it, with no version bump.
#
# Bump CONFIG_VERSION only when the meaning of an existing key changes, so that old overrides
# would be wrong (e.g. pin assignments after a board respin). A board with an older file then
# drops its overrides except the per-board identity and calibration below.
CONFIG_VERSION = 1
KEEP_ON_UPGRADE = (
    "system.device_id",
    "system.slot_id",               # Fixed bus address override (normally "eeprom")
    "system.uuid",                  # Photon feeder UUID override
    "app.profile",                  # Tuned loaded-tape speed profile
    "app.part_number",              # Loaded part identifier
    "motion.ticks_per_010mm",       # Drive motor encoder scale (calibration)
    "motion.output_ticks_per_010mm", # Optional output-shaft encoder scale (calibration)
    "motion.max_slip_mm",           # Motor-vs-output slip limit
    "motion.trajectory.v_max_mm_s",
    "motion.trajectory.v_approach_mm_s",
    "motion.trajectory.accel_mm_s2",
    "motion.trajectory.decel_mm_s2",
    "motion.trajectory.tolerance_mm",
    "motion.controller.ff_static_pct",
    "motion.controller.ff_coulomb_pct",
    "motion.controller.ff_kv",
    "motion.controller.ff_ka",
    "motion.controller.kp",
    "motion.controller.ki",
    "motion.controller.kv",
    "motion.drive.max_duty_pct",
    "motion.drive.current_limit_ma",
    "motion.drive.unloaded_max_ma",  # Measured unloaded 100% drivetrain current
    "motion.peel.mode",             # Tuned peel mode (torque/speed)
    "motion.peel.tension_ma",       # Tuned net peel tension current above speed-matched baseline
    "motion.peel.target_ma",        # Fallback/override peel torque target
    "motion.peel.ff_kv",            # Coupled drive-velocity feedforward into peel duty
    "motion.peel.unloaded_min_ma",  # Low-speed unloaded peel Coulomb drag baseline
    "motion.peel.unloaded_max_ma",  # Full-speed unloaded peel drag baseline
    "motion.peel.fault_on_missing_film",
    "motion.voltage_comp",
    "hardware.motors.drive.invert",
    "hardware.motors.peel.invert",
    "hardware.encoder.invert",
    "hardware.output_encoder.enable",
    "hardware.output_encoder.invert",
    "hardware.led.channels",
)

DEFAULT_SYSCONFIG = {
    "system": {
        "device_id": "photon-feeder",
        "board_name": "PhotonFeederRP2350",
        "slot_id": "eeprom",    # Photon bus address: "eeprom" = byte 0 of the slot EEPROM on the
                                # rail (LumenPNP behaviour), or a fixed 1-239 that ignores it
        "uuid": None,           # 24 hex digits to override the Photon UUID; None = derived from
                                # the RP2354A unique ID (stable for the life of the chip)
        "heartbeat_interval_ms": 1000,
        "watchdog_ms": 8000,    # RP2350 hardware WDT timeout (<= 8388 ms; 0 = disabled)
        "temp_max_c": 70,       # Die temperature that raises a fault
    },
    "app": {
        "loop_ms": 10,          # Core 0 tick: every service's update(). Sets Photon reply latency
        "autostart": True,      # main.py runs the loop at boot; False = stop at the REPL
        "profile": "normal",    # Speed profile for this slot's parts (motion.profiles key)
        "part_number": "",      # Loaded part, for external software to look up. The firmware only
                                # stores it: up to 64 printable ASCII characters, "" = not set
        "jog_mm": 2.0,          # Button short click (2 mm, as the Photon reference firmware)
        "freerun_pct": 60,      # Button long press: free-run drive duty while held
        "console": True,        # ESC x3 on the USB serial port opens the console
    },
    "logger": {
        "level": "INFO",
        "history_size": 40,
        "max_msg_len": 128,
    },
    "rs485": {
        "uart_id": 0,
        "baudrate": 57600,      # LumenPNP Photon bus; THVD1400D max is 500000
        "pin_tx": 0,            # GP0 / UART0 TX
        "pin_rx": 1,            # GP1 / UART0 RX
        "pin_de": 2,            # GP2 / RS485_DE (active-high TX driver enable)
        "pin_re": 3,            # GP3 / ~RS485_RE (active-low RX enable)
        "pio_tx": True,         # Use PIO1 SM1 hardware auto-DE/~RE TX when pin_re == pin_de + 1
        "max_chunks": 16,       # RX burst queue depth (oldest dropped when full)
    },
    "onewire": {
        "type": "ds28e07",
        "ds28e07": {
            "pin": 4,           # GP4 / 1WIRE (J3.5)
            "pio": 1,           # PIO1 SM0 (PIO0=J2, PIO1 SM1=RS-485 TX, PIO2=optional output encoder)
            "byte_gap_us": 100, # Pause after a command's last byte before reading the reply,
                                # so an emulated EEPROM (PhotonRailsRP2350, ~40 us) can keep up
            "retries": 3,       # Attempts per transaction (reset, CRC or verify failures)
        },
    },
    "motion": {
        "watchdog_ms": 50,      # Core 1 heartbeat stalled this long: motors off, fault
        "ticks_per_010mm": 22.546,  # J2 motor encoder ticks per 0.1 mm of tape (4x decoding)
        "output_ticks_per_010mm": 51.2,  # Optional MT6701CT ticks per 0.1 mm (16384 / 32.0 mm/rev)
        "max_slip_mm": 2.0,     # Max excess J2 motor travel over output shaft travel (0 = off)
        "nominal_v": 9.85,      # Nominal +10V buck rail that feedforward duties reference
        "min_motor_v": 7.5,     # Minimum 10V motor rail voltage to allow motor moves (0 = off)
        "voltage_comp": True,   # Scale drive duty by nominal_v / live_10v
        "idle": "brake",        # Motor state when stopped: "brake" or "coast"
        "trajectory": {
            "v_max_mm_s": 75.0,       # Cruise speed (mm/s)
            "v_approach_mm_s": 8.0,   # Final landing slope speed (mm/s)
            "accel_mm_s2": 1800.0,    # Acceleration limit (mm/s^2)
            "decel_mm_s2": 1600.0,    # Deceleration limit (mm/s^2)
            "tolerance_mm": 0.065,    # Stop window half-width (+/- 65 um)
            "takeup_mm": 0.90,        # Reverse backlash take-up past target (mm)
            "settle_ms": 3,           # Consecutive in-tolerance settle time (ms)
            "settle_vel_mm_s": 1.5,   # Maximum residual velocity to enter SETTLE (mm/s)
            "stall_ms": 300,          # No encoder progress for this long -> stalled
            "stall_eps_mm": 0.015,    # Progress threshold (mm)
            "timeout_ms": 10000,      # Hard per-move time cap (ms)
        },
        "controller": {
            "ff_static_pct": 15.5,    # Breakaway static friction feedforward (%)
            "ff_coulomb_pct": 9.5,    # Running Coulomb friction feedforward (%)
            "ff_kv": 27,              # Velocity feedforward: permille duty per 1000 ticks/s
            "ff_ka": 16,              # Accel feedforward: permille duty per 100k ticks/s^2
            "kp": 22,                 # Position P gain: permille duty per tick of error
            "ki": 6,                  # Position I gain: scaled >> 8 per 5 kHz step
            "kv": 25,                 # Velocity D/damping gain: permille per 1000 ticks/s
        },
        "drive": {
            "max_duty_pct": 85,       # Maximum drive duty ceiling (%)
            "current_limit_ma": 380,  # Cycle-by-cycle current foldback limit (0 = off)
            "stall_ma": 380,          # Sustained overcurrent jam threshold (0 = off)
            "stall_ma_ms": 150,
            "unloaded_max_ma": 0,     # Measured unloaded max current at 100% duty
        },
        "peel": {
            "enable": True,           # Run the peel motor on every forward feed
            "mode": "torque",         # "torque" = constant-tension current PI, "speed" = fixed duty
            "pct": 100,               # Speed mode duty (%)
            "min_pct": 6,             # Minimum torque-mode duty (%) when film is taut/stopped
            "max_pct": 100,           # Maximum torque-mode duty (%) during slack take-up
            "tension_ma": 35,         # Net tension current above speed-matched baseline (0 = target_ma)
            "target_ma": 120,         # Fallback torque target (mA) when uncalibrated or tension_ma == 0
            "ff_kv": 24,              # Coupled drive-velocity feedforward: permille per 1000 ticks/s
            "kp": 20,                 # Torque PI: 0.2 % duty per mA of error
            "ki": 18,                 # Torque PI at 5 kHz: 0.001 % duty per mA per 200 us (4x unwind)
            "stall_ma": 380,          # Peel jam current threshold (0 = off)
            "stall_ms": 300,
            "post_ms": 200,           # Hold tension this long after a reached forward feed
            "unloaded_min_ma": 0,     # Low-speed unloaded peel Coulomb drag baseline (mA)
            "unloaded_max_ma": 0,     # Full-speed unloaded peel drag baseline (mA)
            "film_min_tension_ma": 12, # Minimum sustained net mA to confirm intact cover film
            "film_check_mm": 2.0,     # Minimum forward feed distance to check film presence (mm)
            "fault_on_missing_film": False, # True latches R_PEEL_FILM; False logs warning flag only
        },
        # Speed profiles scale trajectory v_max and accel/decel; final landing and PID stay shared.
        "profiles": {
            "gentle": {"v_pct": 50, "accel_pct": 60},
            "normal": {"v_pct": 100, "accel_pct": 100},
            "fast": {"v_pct": 120, "accel_pct": 140},
        },
    },
    "hardware": {
        "encoder": {
            "pin_a": 9,         # GP9 / DRIVE_ENC_A (J2 pin 3)
            "pin_b": 8,         # GP8 / DRIVE_ENC_B (J2 pin 4; adjacent to pin_a)
            "pio": 0,           # Owns PIO0 (32-instruction table at offset 0)
            "pull": "up",       # Input pulls: "up" (open-collector encoders), "down" or "none"
            "invert": False,    # Swap the count direction (feed must count up)
        },
        "output_encoder": {
            "enable": False,        # False = GP5/GP6/GP7 left completely untouched (Hi-Z)
            "pin_cs": 5,            # GP5 (~CS, active low)
            "pin_do": 6,            # GP6 (DO, 24-bit SSI data)
            "pin_clk": 7,           # GP7 (CLK, idles high)
            "pio": 2,               # PIO2 SM0 (PIO0 = J2 quadrature, PIO1 = 1-Wire / RS-485 TX)
            "clk_hz": 2000000,      # 2 MHz SSI clock (500 ns period >= 64 ns min; PIO runs at 2x)
            "invert": False,        # Swap unwrapped count direction (feed must count up)
            "max_bad_frames": 3,    # Consecutive CRC/field failures before encoder fault
        },
        "motors": {
            "pwm_hz": 25000,    # Multiple of the 5 kHz control rate. Shared: drive uses PWM slice 5 (GP10/11), peel uses slice 6 (GP12/13)
            "drive": {"pin_in1": 11, "pin_in2": 10, "invert": False},   # U2: GP11 /DRIVE1, GP10 /DRIVE2
            "peel": {"pin_in1": 12, "pin_in2": 13, "invert": False},    # U1: GP12 /PEEL1, GP13 /PEEL2
            "imon_ohms": 1000,          # R14/R15; I_TRIP = 0.51 V / (R x 1050 uA/A) = 486 mA
            "imon_ua_per_a": 1050,      # DRV8213, GAINSEL open (Hi-Z): accurate 60-350 mA
            "max_ma": 400,              # Highest stall/target current accepted (below I_TRIP, min ~418 mA)
        },
        # RP2350 core supply. True: DVDD (1.1 V) comes from the external TLV74311P LDO (VREG_FB
        # grounded, no inductor), so the on-chip regulator is put in high-impedance mode at boot.
        # It is left on whenever it is in regulation, i.e. powering DVDD itself.
        "vreg": {
            "external_dvdd": True,
        },
        "monitoring": {
            "vref": 3.3,
            "vdc": {"pin": 29, "scale": 11.0, "min_v": 20.0, "max_v": 28.0},   # GP29/ADC3, R2 100k / R3 10k
            "v10": {"pin": 28, "scale": 11.0, "min_v": 8.8, "max_v": 10.8},    # GP28/ADC2, R12 100k / R13 10k (~9.85 V)
            "imon_drive_pin": 27,       # GP27 / ADC1, U2 IPROPI (R15 1k)
            "imon_peel_pin": 26,        # GP26 / ADC0, U1 IPROPI (R14 1k)
        },
        "led": {
            "pin_r": 23,        # GP23 / LED_R (PWM slice 3B)
            "pin_g": 24,        # GP24 / LED_G (PWM slice 4A)
            "pin_b": 22,        # GP22 / LED_B (PWM slice 3A)
            "active_low": True, # Common-anode LED: cathodes on the GPIOs
            "pwm_hz": 1000,
            "channels": "RGB",  # Colour actually lit by the R, G, B pins (LED wiring calibration)
            "blink_ms": 250,
            "states": {         # Status -> colour (names from base/status_led.py or "#RRGGBB")
                "boot": "#800080",
                "waiting": "yellow",
                "ready": "green",
                "feeding": "cyan",
                "identify": "blue",
                "fault": "red",
                "console": "white",
            },
        },
        "buttons": {
            "pin_up": 21,       # GP21 / SW_UP (SW2, pressed = low)
            "pin_down": 25,     # GP25 / SW_DOWN (SW1, pressed = low)
            "debounce_ms": 30,
            "double_click_ms": 300,
            "long_press_ms": 750,
        },
    },
}

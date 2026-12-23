# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# bootstrap.py - Creates every core, hal and base object, connects them, and starts them in order.
# The result is one BoardContext (ctx), which the app layer and the REPL use.

try:
    from machine import Pin
except ImportError:
    Pin = None

try:
    import rp2
except ImportError:
    rp2 = None

from .base import FeederId, Motion, StatusLed
from .core.logger import (
    get_logger,
    logger as logger_service,
    set_default_level,
    set_history_size,
    set_max_msg_len,
)
from .core.ota import BOARD_FEEDER, OtaManager
from .core.sysconfig import SysConfig
from .core.system import EXPECTED_STEPPING, SystemInfo
from .defaults import CONFIG_VERSION, KEEP_ON_UPGRADE
from .hal import (
    Buttons,
    DS28E07Master,
    Encoder,
    Motors,
    OutputEncoder,
    RGBLed,
    RS485,
    SensorController,
    disable_onchip_regulator,
)


class BoardContext:
    """Typed container owning all initialized hardware and core subsystems (exposed as `ctx`)."""

    def __init__(self, logger, config, system, ota):
        self.logger = logger
        self.config = config
        self.system = system
        self.ota = ota
        self.sensors = None
        self.motors = None
        self.encoder = None
        self.output_encoder = None
        self.rs485 = None
        self.rgbled = None
        self.buttons = None
        self.eeprom = None
        self.status_led = None
        self.feeder_id = None
        self.motion = None
        self.controls = None
        self.photon = None
        self.gluon_ext = None
        self.console = None
        self.app = None
        self.failed = []
        self._started_order = []

    def record_started(self, name, obj):
        self._started_order.append((name, obj))

    def active_names(self):
        return [name for name, _ in self._started_order]

    def shutdown(self):
        """Shut down every started subsystem in reverse bring-up order."""
        if self.motors is not None:
            try:
                self.motors.all_off()
            except Exception:
                pass
        log = get_logger("boot")
        for name, obj in reversed(self._started_order):
            if obj is not None and hasattr(obj, "shutdown"):
                try:
                    obj.shutdown()
                except Exception as e:
                    log.error("Error shutting down '%s': %s", name, e)
        self._started_order = []

    def __repr__(self):
        return "<BoardContext: {}>".format(", ".join(self.active_names()))


def safe_hardware_preinit(config):
    """
    Enforce safety-critical GPIO states before any subsystem starts: hold all four DRV8213 inputs
    low, hold RS-485 DE low / ~RE low, and reset shared PIO1/PIO2 instruction memory once so soft
    re-initialisations never leak instruction slots.
    """
    if Pin is not None:
        for motor in ("drive", "peel"):
            for pin in ("pin_in1", "pin_in2"):
                try:
                    Pin(config.require("hardware.motors.{}.{}".format(motor, pin)), Pin.OUT, value=0)
                except Exception as e:
                    get_logger("boot").error("Could not hold the %s motor off: %s", motor, e)
        try:
            Pin(config.require("rs485.pin_de"), Pin.OUT, value=0)
            Pin(config.require("rs485.pin_re"), Pin.OUT, value=0)
        except Exception:
            pass

    if rp2 is not None and hasattr(rp2, "PIO"):
        for pio_id in (1, 2):
            try:
                rp2.PIO(pio_id).remove_program()
            except Exception:
                pass

    return True


def _try_start(ctx, log, name, obj):
    """Start obj; on failure call shutdown() and return None (prevents stale peer references)."""
    try:
        obj.start()
        ctx.record_started(name, obj)
        return obj
    except Exception as e:
        log.error("Failed to start '%s': %s", name, e)
        ctx.failed.append(name)
        try:
            obj.shutdown()
        except Exception:
            pass
        return None


def _load_config(log):
    """SysConfig with this board's saved overrides, reset if they are from another version."""
    config = SysConfig()
    loaded = config.load()

    if config.dropped:
        log.warning("SysConfig: ignored %d invalid/stale setting(s): %s",
                    len(config.dropped), ", ".join(config.dropped))
    if loaded and config.file_version != CONFIG_VERSION:
        kept = config.reset_to_defaults(keep=KEEP_ON_UPGRADE, autosave=True)
        log.warning("SysConfig %s is version %d (current %d): overrides reset to defaults, kept %s",
                    config.config_path, config.file_version, CONFIG_VERSION, ", ".join(kept) or "none")
    elif loaded:
        log.info("SysConfig: defaults plus %r", config)
        if config.dropped:
            config.save()
    else:
        log.info("SysConfig: defaults (no %s)", config.config_path)
    return config


def _apply_log_settings(config, log):
    level = config.require("logger.level")
    set_default_level(level)
    log.set_level(level)
    set_history_size(config.require("logger.history_size"))
    set_max_msg_len(config.require("logger.max_msg_len"))


def _start_hal(ctx, log):
    """Hardware drivers. One that fails is left as None in ctx and the rest carry on."""
    ctx.sensors = _try_start(ctx, log, "sensors", SensorController(ctx.config))
    ctx.motors = _try_start(ctx, log, "motors", Motors(ctx.config))
    ctx.encoder = _try_start(ctx, log, "encoder", Encoder(ctx.config))
    ctx.output_encoder = _try_start(ctx, log, "output_encoder", OutputEncoder(ctx.config))
    ctx.rs485 = _try_start(ctx, log, "rs485", RS485(ctx.config))
    ctx.rgbled = _try_start(ctx, log, "rgbled", RGBLed(ctx.config))
    ctx.buttons = _try_start(ctx, log, "buttons", Buttons(ctx.config))

    onewire_type = ctx.config.require("onewire.type")
    if onewire_type == "ds28e07":
        ctx.eeprom = _try_start(ctx, log, "eeprom", DS28E07Master(ctx.config))
    else:
        log.error("Unsupported onewire.type '%s'; no slot EEPROM", onewire_type)


def _start_base(ctx, log):
    """Feeder services, wired to the HAL objects that started."""
    config = ctx.config
    if ctx.rgbled is not None:
        ctx.status_led = _try_start(ctx, log, "status_led", StatusLed(config, ctx.rgbled))

    on_addr = ctx.rs485.set_address_filter if ctx.rs485 is not None else None
    ctx.feeder_id = _try_start(
        ctx, log, "feeder_id",
        FeederId(config, eeprom=ctx.eeprom, system=ctx.system, on_address_change=on_addr),
    )

    if ctx.motors is not None and ctx.encoder is not None:
        ctx.motion = _try_start(
            ctx, log, "motion",
            Motion(
                config,
                motors=ctx.motors,
                encoder=ctx.encoder,
                sensors=ctx.sensors,
                output_encoder=ctx.output_encoder,
                system=ctx.system,
            ),
        )
        if ctx.motion is not None:
            config.save_guard = lambda: not ctx.motion.moving()
    else:
        log.error("Motion disabled: requires started motors and encoder")
        ctx.failed.append("motion")


def _log_banner(ctx, log):
    system = ctx.system
    hw_info = system.hardware_info()
    flash_info = hw_info["flash"]
    log.info("=========================================")
    log.info("  PhotonFeederRP2350 Firmware v%s", system.version)
    log.info("  Device ID : %s", system.device_id)
    log.info("  Board     : %s", system.board_name)
    log.info("  MCU       : %s @ %d MHz", hw_info["mcu"], hw_info["cpu_freq_mhz"])
    log.info("  MCU UID   : %s", hw_info["uid"])
    stepping = system.chip_stepping()
    if stepping is not None:
        log.info("  Stepping  : %s", stepping)
        if stepping != EXPECTED_STEPPING:
            log.warning("Silicon stepping %s, but this board targets RP2354A %s (A2 parts need the "
                        "RP2350-E10 UF2 workaround and have other errata)", stepping, EXPECTED_STEPPING)
    if ctx.feeder_id is not None:
        log.info("  Photon    : address %d (%s), UUID %s",
                 ctx.feeder_id.address, ctx.feeder_id.source, ctx.feeder_id.uuid.hex())
    if ctx.rs485 is not None:
        log.info("  RS-485    : UART%d @ %d baud (tx=%s)",
                 ctx.rs485.uart_id, ctx.rs485.baudrate, ctx.rs485.tx_mode)
    if ctx.motion is not None:
        log.info("  Motion    : Core %d @ %d Hz, %.3f ticks/0.1mm (%s)",
                 1 if ctx.motion.use_core1 else 0, ctx.motion.loop_hz,
                 ctx.motion.ticks_per_010mm,
                 "output encoder" if ctx.motion.use_output_encoder else "drive encoder (J2)")
    if ctx.output_encoder is not None:
        if ctx.output_encoder.enabled:
            log.info("  Out Enc   : enabled, angle=%d (%.1f deg), healthy=%s",
                     ctx.output_encoder.angle(), ctx.output_encoder.angle_deg(),
                     ctx.output_encoder.is_healthy())
        else:
            log.info("  Out Enc   : disabled (GP%d/GP%d/GP%d Hi-Z)",
                     ctx.output_encoder.pin_cs, ctx.output_encoder.pin_do,
                     ctx.output_encoder.pin_clk)
    if ctx.ota is not None and ctx.ota.has_crash_log():
        log.warning("  Crash Log : /ota/last_crash.txt present (console -> 8 -> L)")
    log.info("  RAM Heap  : %d KB total (%d KB free, %d KB used)",
             hw_info["ram_total_kb"], hw_info["ram_free_kb"], hw_info["ram_alloc_kb"])
    log.info("  Storage   : %s (%s total, %s free)",
             flash_info["type"], flash_info["total_str"], flash_info["free_str"])
    if ctx.sensors is not None:
        log.info("  Telemetry : VDC=%.2fV 10V=%.2fV %.1fC",
                 ctx.sensors.read_vdc(), ctx.sensors.read_10v(), ctx.sensors.read_temp())
    log.info("  Active    : %s", ", ".join(ctx.active_names()))
    log.info("  Log Level : %s (Buffer: %d, Max Len: %d)",
             ctx.config.require("logger.level"), ctx.config.require("logger.history_size"),
             ctx.config.require("logger.max_msg_len"))
    log.info("=========================================")


def bootstrap(version=None, wdt=None):
    """
    Bring the board up and return its BoardContext. Subsystems that fail to start are listed in
    ctx.failed and left as None.

    wdt is the hardware watchdog when main.py already armed one for an OTA trial boot.
    """
    if version is None:
        from . import __version__ as version    # firmware/__init__.py is the single source

    log = get_logger("boot")
    log.info("Logging subsystem initialized")
    config = _load_config(log)
    _apply_log_settings(config, log)

    safe_hardware_preinit(config)
    log.info("Hardware safety asserted (motor inputs low, RS-485 driver off)")
    if config.require("hardware.vreg.external_dvdd"):
        disable_onchip_regulator(log)

    system = SystemInfo(config, version=version, wdt=wdt)
    ota = OtaManager(config, BOARD_FEEDER, system=system)
    ctx = BoardContext(logger=logger_service, config=config, system=system, ota=ota)
    _try_start(ctx, log, "system", system)
    ctx.ota = _try_start(ctx, log, "ota", ota)
    _start_hal(ctx, log)
    _start_base(ctx, log)

    if ctx.failed:
        log.error("Subsystems failed to start: %s", ", ".join(ctx.failed))
    _log_banner(ctx, log)
    return ctx

# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# app.py - Event-driven asyncio FeederApp running concurrent Core 0 tasks:
#   - _photon_task()     wakes immediately on RS-485 RXIDLE ThreadSafeFlag (< 0.4 ms reply)
#   - _fast_tick_task()  10 ms: WDT, motion heartbeat, move completion, buttons, LED, OTA, config flush
#   - _heartbeat_task()  1 s: VDC, 10V, thermal, output encoder, and Core 1 liveness fault checks
#   - console.run_task() non-blocking ESC x3 USB service console

import time

try:
    import micropython
except ImportError:
    micropython = None

from ..core.async_compat import asyncio, sleep_ms
from ..core.logger import get_logger
from .console import Console, ConsoleExit
from .controls import Controls
from .gluon_ext import GluonExtensions
from . import packetizer as pkt
from .photon import Photon


def _set_kbd_intr(ch):
    if micropython is not None and hasattr(micropython, "kbd_intr"):
        try:
            micropython.kbd_intr(ch)
        except Exception:
            pass


class FeederApp:
    """Owns the Core 0 asyncio event loop and feeder-level health supervision."""

    name = "app"

    def __init__(self, ctx):
        self.ctx = ctx
        self.config = ctx.config
        self._log = get_logger("app")
        self.loop_ms = self.config.require("app.loop_ms")
        self.heartbeat_ms = self.config.require("system.heartbeat_interval_ms")
        self.temp_max = self.config.require("system.temp_max_c")
        self.system = ctx.system
        self.ota = ctx.ota
        self.sensors = ctx.sensors
        self.motors = ctx.motors
        self.motion = ctx.motion
        self.output_encoder = ctx.output_encoder
        self.led = ctx.status_led
        self.photon = ctx.photon
        self.buttons = ctx.buttons
        self.controls = ctx.controls
        self.console = ctx.console
        self.feeder_id = getattr(ctx, "feeder_id", None)
        self._vdc_was_valid = bool(self.sensors.is_vdc_valid()) if self.sensors is not None else False
        self.device_id = self.system.device_id if self.system is not None else None

        self._err_at = {}
        self._running = False
        self._stopped = False
        self.faults = []

        self.ticks = 0
        self.overruns = 0
        self.max_tick_us = 0

        if self.ota is not None:
            self.ota.shutdown_hook = self.stop

    def start(self):
        self._log.info("Application ready: asyncio event loop (%d ms tick, %d ms heartbeat)",
                       self.loop_ms, self.heartbeat_ms)

    def _safe_update(self, name, fn):
        try:
            fn()
        except Exception as e:
            now = time.ticks_ms()
            last = self._err_at.get(name)
            if last is None or time.ticks_diff(now, last) >= 1000:
                self._err_at[name] = now
                self._log.error("%s failed: %s", name, e)

    def _fast_tick(self):
        if self.system is not None:
            self.system.feed_watchdog()
        if self.sensors is not None:
            self._safe_update("sensors", self.sensors.update)
        if self.buttons is not None:
            self._safe_update("buttons", self.buttons.update)
        if self.motion is not None:
            self._safe_update("motion", self.motion.update)
        if self.controls is not None:
            self._safe_update("controls", self.controls.update)
        if self.photon is not None:
            self._safe_update("photon", self.photon.update)
        if self.ota is not None:
            self._safe_update("ota", self.ota.update)
        if self.led is not None:
            self._safe_update("status_led", self.led.update)
        if self.config.save_pending and self.config.flush_pending():
            self._log.info("Deferred config save written")

    def is_overtemp(self):
        return self.sensors is not None and self.sensors.read_temp() >= self.temp_max

    def _on_heartbeat(self):
        """Supply, temperature, output encoder, and Core 1 liveness checks."""
        faults = []
        if self.sensors is not None:
            vdc_ok = self.sensors.is_vdc_valid()
            if vdc_ok and not self._vdc_was_valid:
                if (self.feeder_id is not None and self.feeder_id.fixed is None
                        and (self.motion is None or not self.motion.moving())):
                    prev_addr = self.feeder_id.address
                    new_addr = self.feeder_id.refresh()
                    if new_addr != prev_addr:
                        self._log.info("24V rail active: slot address updated %d -> %d (%s)",
                                       prev_addr, new_addr, self.feeder_id.source)
            self._vdc_was_valid = vdc_ok
            if not vdc_ok:
                faults.append("VDC {}V".format(self.sensors.read_vdc()))
            if not self.sensors.is_10v_valid():
                faults.append("10V {}V".format(self.sensors.read_10v()))
            t = self.sensors.read_temp()
            if t >= self.temp_max:
                faults.append("temperature {}C".format(t))
        if (self.output_encoder is not None and self.output_encoder.enabled
                and not self.output_encoder.is_healthy()):
            faults.append("output encoder ({})".format(self.output_encoder.fault_reason()))
        if self.motion is not None and not self.motion.alive():
            faults.append("motion engine down")
        if faults != self.faults:
            if faults:
                self._log.warning("Faults: %s", ", ".join(faults))
            elif self.faults:
                self._log.info("Faults cleared")
            self.faults = faults
            if self.led is not None:
                if faults:
                    self.led.set_state("fault", blink=True)
                elif self.led.state == "fault":
                    if self.photon is not None and self.photon.last_status == pkt.RESP_COULDNT_REACH:
                        self.led.set_state("fault", blink=False)
                    else:
                        ready = self.photon is not None and self.photon.initialized
                        self.led.set_state("ready" if ready else "waiting")
        elif faults and self.led is not None and (self.led.state != "fault" or not self.led.blinking):
            self.led.set_state("fault", blink=True)

    # ------------------------------------------------------------------ asyncio tasks

    async def _photon_task(self):
        if self.photon is not None:
            await self.photon.run_task()

    async def _fast_tick_task(self):
        next_tick = time.ticks_ms()
        while self._running:
            t0 = time.ticks_us()
            self._fast_tick()
            elapsed = time.ticks_diff(time.ticks_us(), t0)
            self.ticks += 1
            if elapsed > self.max_tick_us:
                self.max_tick_us = elapsed
            next_tick = time.ticks_add(next_tick, self.loop_ms)
            wait = time.ticks_diff(next_tick, time.ticks_ms())
            if wait > 0:
                await sleep_ms(wait)
            else:
                self.overruns += 1
                next_tick = time.ticks_ms()
                await sleep_ms(0)

    async def _heartbeat_task(self):
        while self._running:
            await sleep_ms(self.heartbeat_ms)
            if self._running:
                self._safe_update("heartbeat", self._on_heartbeat)

    async def _console_task(self):
        if self.console is not None:
            await self.console.run_task()

    async def run_async(self):
        """Run all Core 0 tasks concurrently until stop() or ConsoleExit/KeyboardInterrupt."""
        if self._stopped:
            raise RuntimeError("application was stopped; reset the board to restart it")
        self._running = True
        _set_kbd_intr(-1)
        self._log.info("Starting asyncio loop (%d ms tick, event-driven RS-485)", self.loop_ms)
        tasks = [
            asyncio.create_task(self._fast_tick_task()),
            asyncio.create_task(self._heartbeat_task()),
        ]
        if self.photon is not None:
            tasks.append(asyncio.create_task(self._photon_task()))
        if self.console is not None:
            tasks.append(asyncio.create_task(self._console_task()))
        try:
            await asyncio.gather(*tasks)
        finally:
            self._running = False
            for task in tasks:
                task.cancel()
            _set_kbd_intr(3)

    def run_forever(self):
        """Blocking entry point for main.py."""
        try:
            asyncio.run(self.run_async())
        except (KeyboardInterrupt, ConsoleExit):
            self._log.info("Interrupted by user, stopping application.")
            if (self.system is not None
                    and not (self.ota is not None and self.ota.state.get("trial"))):
                self.system.keep_watchdog_alive_in_repl()
        finally:
            self.stop()

    def stop(self):
        """Motors off first, then shut down every subsystem in reverse bring-up order."""
        self._running = False
        if self._stopped:
            return
        self._stopped = True
        _set_kbd_intr(3)
        if self.motors is not None:
            self.motors.all_off()
        self.ctx.shutdown()
        self._log.info("Application stopped (all subsystems shut down).")

    # ------------------------------------------------------------------ status

    @property
    def uptime_ms(self):
        """Time spent running (at least), counted in loop ticks so it never wraps like ticks_ms."""
        return self.ticks * self.loop_ms

    def get_summary(self):
        return {
            "device_id": self.device_id,
            "ota": self.ota.get_status() if self.ota else None,
            "photon": self.photon.get_stats() if self.photon else None,
            "motion": self.motion.get_status() if self.motion else None,
            "output_encoder": self.output_encoder.get_status() if self.output_encoder else None,
            "telemetry": self.sensors.get_telemetry() if self.sensors else None,
            "faults": self.faults,
            "ticks": self.ticks,
            "overruns": self.overruns,
            "max_tick_us": self.max_tick_us,
            "stdout_dropped": self.ctx.logger.dropped_stdout,
        }


def create_app(ctx):
    """Wire app-layer objects onto BoardContext, start them, and return FeederApp."""
    if ctx.buttons is not None and ctx.motion is not None:
        controls = Controls(ctx.config, ctx.buttons, ctx.motion, status_led=ctx.status_led)
        controls.start()
        ctx.controls = controls
        ctx.record_started("controls", controls)

    if ctx.rs485 is not None and ctx.motion is not None and ctx.feeder_id is not None:
        photon = Photon(
            ctx.config, ctx.rs485, ctx.motion, ctx.feeder_id, status_led=ctx.status_led
        )
        photon.start()
        ctx.photon = photon
        ctx.record_started("photon", photon)

    if ctx.config.require("app.console"):
        console = Console(ctx)
        console.start()
        ctx.console = console
        ctx.record_started("console", console)

    app = FeederApp(ctx)
    if ctx.photon is not None:
        ctx.photon.overtemp_check = app.is_overtemp
    if ctx.photon is not None and ctx.motion is not None:
        ctx.gluon_ext = GluonExtensions(
            ctx.config,
            ctx.photon,
            ctx.motion,
            ota=ctx.ota,
            sensors=ctx.sensors,
            output_encoder=ctx.output_encoder,
            fault_check=lambda: bool(app.faults),
        )
    app.start()
    ctx.app = app
    return app

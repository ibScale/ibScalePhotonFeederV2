# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# console.py - Non-blocking async USB serial service console (opened by ESC x3).
#
# Runs cooperatively inside the Core 0 asyncio loop: read-only pages (Status, Log, SysConfig,
# OTA status, Crash log) leave RS-485, LED blinking, WDT, and supply/thermal monitoring live.
# Interactive actions that touch motors, live output-encoder pins, or OTA staging acquire an
# explicit MotionLease ("console") so the host gets FEEDING_IN_PROGRESS instead of silence.

import sys
import time

try:
    import select
except ImportError:
    select = None

from ..core import async_compat as _ac
from ..core.logger import get_logger
from .serial_ota import SerialOtaReceiver, status_line

ESC = "\x1b"
_ESC_COUNT = 3
_ESC_WINDOW_MS = 1000
_IDLE_TIMEOUT_MS = 300000
SAVE_FAILED = "SAVE FAILED: settings are active now but will be lost at reboot (see the log)."


class ConsoleExit(KeyboardInterrupt):
    """Raised to leave the application loop for the REPL."""


class ConsoleSession:
    """Shared async console wizard base for calibration and loaded-tape tuning."""

    def __init__(self, ctx, console):
        self.ctx = ctx
        self.ui = console
        self.config = ctx.config
        self.motion = ctx.motion
        self.sensors = ctx.sensors
        self.system = ctx.system
        self.changed = False

    def _feed_wdt(self):
        if self.system is not None:
            self.system.feed_watchdog()

    async def _sleep_ms(self, ms):
        deadline = time.ticks_add(time.ticks_ms(), ms)
        while True:
            self._feed_wdt()
            rem = time.ticks_diff(deadline, time.ticks_ms())
            if rem <= 0:
                break
            await _ac.sleep_ms(100 if rem > 100 else rem)

    def say(self, text):
        self.ui.write(text + "\n")

    def _set(self, key, value):
        self.config.set(key, value)
        self.changed = True
        self.say("  {} = {!r}".format(key, value))

    async def _finish(self):
        if not self.changed:
            return
        if await self.ui.confirm("Save the changes to sysconfig?", True):
            self.say("Saved." if self.config.save() else SAVE_FAILED)
        else:
            self.config.load()
            _apply_invert_flags(self.ctx, self.config, out_enc=True)
            if self.motion is not None:
                self.motion.sync_hw_flags()
            if self.ctx.rgbled is not None:
                self.ctx.rgbled.set_channels(self.config.require("hardware.led.channels"))
            self.say("Discarded (config reloaded).")
        if self.motion is not None:
            self.motion.load_config()


def _apply_invert_flags(ctx, cfg, out_enc):
    """Copy the motor/encoder invert settings from cfg onto the live HAL objects."""
    if ctx.motors is not None:
        ctx.motors.drive.invert = bool(cfg.require("hardware.motors.drive.invert"))
        ctx.motors.peel.invert = bool(cfg.require("hardware.motors.peel.invert"))
    if ctx.encoder is not None:
        ctx.encoder.sign = -1 if cfg.require("hardware.encoder.invert") else 1
    if out_enc and ctx.output_encoder is not None:
        ctx.output_encoder.sign = -1 if cfg.require("hardware.output_encoder.invert") else 1


class Console:
    """Async ESC x3 menu: status, log, config, motion tests, calibration, auto-tune, EEPROM, OTA."""

    name = "console"

    def __init__(self, ctx):
        self.ctx = ctx
        self.config = ctx.config
        self.system = ctx.system
        self._log = get_logger("console")
        self.started = False
        self._poll = None
        self._escs = 0
        self._esc_at = 0
        self.active = False

    def start(self):
        self.started = True
        if select is None or not hasattr(sys.stdin, "read"):
            self._log.warning("No pollable stdin: console disabled")
            return
        self._poll = select.poll()
        self._poll.register(sys.stdin, select.POLLIN)
        self._log.info("Console: press ESC 3 times on the USB serial port (non-blocking)")

    def shutdown(self):
        self.started = False

    # ------------------------------------------------------------------ I/O helpers

    def _feed_wdt(self):
        if self.system is not None:
            self.system.feed_watchdog()

    def _ready(self):
        return self._poll is not None and bool(self._poll.poll(0))

    def write(self, text):
        sys.stdout.write(text.replace("\n", "\r\n"))

    async def readline(self, prompt="", timeout_ms=_IDLE_TIMEOUT_MS):
        """Non-blocking line input with echo & backspace; yields to asyncio while waiting."""
        self.write(prompt)
        buf = ""
        deadline = time.ticks_add(time.ticks_ms(), timeout_ms)
        while True:
            self._feed_wdt()
            if time.ticks_diff(deadline, time.ticks_ms()) < 0:
                return None
            if not self._ready():
                await _ac.sleep_ms(12)
                continue
            c = sys.stdin.read(1)
            if not c:
                return None
            if c in ("\r", "\n"):
                self.write("\n")
                return buf.strip()
            if c in ("\x08", "\x7f"):
                if buf:
                    buf = buf[:-1]
                    sys.stdout.write("\x08 \x08")
            elif c == "\x03":
                raise ConsoleExit()
            elif c >= " ":
                buf += c
                sys.stdout.write(c)

    async def read_raw_line(self, timeout_ms=30000, max_len=1024):
        """Non-echoing async line reader for serial OTA uploads; returns str, '\\x03', or None."""
        chars = []
        esc_run = 0
        deadline = time.ticks_add(time.ticks_ms(), timeout_ms)
        while True:
            self._feed_wdt()
            if time.ticks_diff(deadline, time.ticks_ms()) < 0:
                return None
            if not self._ready():
                await _ac.sleep_ms(1)
                continue
            burst = 0
            while burst < 128 and self._ready():
                c = sys.stdin.read(1)
                if not c:
                    return None
                if c == "\x03":
                    return "\x03"
                if c == ESC:
                    esc_run += 1
                    if esc_run >= _ESC_COUNT:
                        return "\x03"
                    continue
                esc_run = 0
                if c in ("\r", "\n"):
                    if chars:
                        return "".join(chars).strip()
                    continue
                if len(chars) < max_len:
                    chars.append(c)
                burst += 1

    async def ask(self, prompt, default=None):
        hint = " [{}]".format(default) if default is not None else ""
        line = await self.readline("{}{}: ".format(prompt, hint))
        if not line:
            return default
        return line

    async def confirm(self, prompt, default=False):
        ans = await self.ask(prompt + " (y/n)", "y" if default else "n")
        return str(ans).lower() in ("y", "yes")

    async def ask_number(self, prompt, default, cast=float):
        while True:
            ans = await self.ask(prompt, default)
            try:
                return cast(ans)
            except (TypeError, ValueError):
                self.write("Not a number.\n")

    # ------------------------------------------------------------------ async trigger

    async def run_task(self):
        """Background task watching USB stdin for ESC x3 without blocking RS-485."""
        if self._poll is None:
            return
        while self.started:
            if not self._ready():
                await _ac.sleep_ms(20)
                continue
            c = sys.stdin.read(1)
            if not c:
                self._poll = None
                return
            now = time.ticks_ms()
            if c == ESC:
                if self._escs and time.ticks_diff(now, self._esc_at) > _ESC_WINDOW_MS:
                    self._escs = 0
                if self._escs == 0:
                    self._esc_at = now
                self._escs += 1
                if self._escs >= _ESC_COUNT:
                    self._escs = 0
                    await self.run_async()
            else:
                self._escs = 0

    def _acquire_motion_lease(self):
        motion = self.ctx.motion
        if motion is None:
            return True
        if motion.acquire_lease("console"):
            return True
        self.write("Motion busy (active host move or lease '{}'); try again when idle.\n".format(
            motion.lease_owner or "moving"))
        return False

    def _release_motion_lease(self):
        motion = self.ctx.motion
        if motion is not None:
            motion.release_lease("console")

    # ------------------------------------------------------------------ menu

    async def run_async(self):
        if self.active:
            return
        self.active = True
        led = self.ctx.status_led
        if led is not None:
            led.overlay("console")
            led.update()
        try:
            await self._menu_loop()
        finally:
            self._release_motion_lease()
            self.active = False
            if led is not None:
                led.overlay(None)

    def _banner(self):
        ident = self.ctx.feeder_id
        system = self.ctx.system
        ota = self.ctx.ota
        self.write("\n\n=== PhotonFeederRP2350 Console ===\n")
        if system is not None:
            self.write("Firmware v{}  Device {}\n".format(system.version, system.device_id))
        if ota is not None:
            st = ota.get_status()
            mode = "trial" if st["trial"] else ("confirmed" if st["confirmed"] else "unconfirmed")
            crash = "  [CRASH LOG]" if st.get("has_crash_log") else ""
            self.write("OTA Slot {} ({})  Pending {}{}\n".format(
                st["active_slot"], mode, st["pending_slot"], crash))
        if ident is not None:
            self.write("UUID {}  Address {} ({})\n".format(
                ident.uuid.hex(), ident.address, ident.source))
        self.write("Loaded part {}\n".format(self.config.require("app.part_number") or "(not set)"))
        self.write("(RS-485 & health checks stay live while browsing)\n")

    async def _menu_loop(self):
        self._banner()
        while True:
            self.write("\n"
                       "  1) Status\n"
                       "  2) Log\n"
                       "  3) SysConfig\n"
                       "  4) Motion test (feed / jog / peel / trace)  [lease]\n"
                       "  5) Initial calibration (unloaded: direction, drive/peel models, IO)  [lease]\n"
                       "  6) Loaded tape tuning (8-pocket flight-recorder auto-tune)  [lease]\n"
                       "  7) Slot address (rail EEPROM / local slot_id override)\n"
                       "  8) OTA firmware (status / serial upload / confirm / rollback / crash log)\n"
                       "  R) Drop to REPL (stops the application)\n"
                       "  B) Soft reboot   H) Hard reset   U) UF2 bootloader\n"
                       "  F) Factory defaults\n"
                       "  0) Exit console\n")
            choice = await self.readline("feeder> ")
            if choice is None:
                self.write("\nIdle timeout: closing the console.\n")
                return
            choice = choice.lower()
            try:
                if choice == "1":
                    self._status()
                elif choice == "2":
                    self.ctx.logger.show()
                elif choice == "3":
                    await self._config_menu()
                elif choice == "4":
                    await self._motion_menu()
                elif choice == "5":
                    if self.ctx.motion is None:
                        self.write("No motion engine.\n")
                    elif self._acquire_motion_lease():
                        try:
                            from .calibrate import Calibrator
                            await Calibrator(self.ctx, self).run_calibration()
                        finally:
                            self._release_motion_lease()
                elif choice == "6":
                    if self.ctx.motion is None:
                        self.write("No motion engine.\n")
                    elif self._acquire_motion_lease():
                        try:
                            from .tuning import TapeTuner
                            await TapeTuner(self.ctx, self).run_tuning()
                        finally:
                            self._release_motion_lease()
                elif choice == "7":
                    await self._eeprom_menu()
                elif choice == "8":
                    await self._ota_menu()
                elif choice == "r":
                    self.write("Stopping the application; REPL follows (ctx, app, config, logger).\n")
                    raise ConsoleExit()
                elif choice in ("b", "h", "u"):
                    await self._reset(choice)
                elif choice == "f":
                    if await self.confirm("Remove every config override and reboot?"):
                        self.config.factory_reset()
                elif choice in ("0", "q", "exit"):
                    self.write("Console closed.\n")
                    return
                elif choice:
                    self.write("Unknown option.\n")
            except ConsoleExit:
                raise
            except Exception as e:
                self.write("Error: {}\n".format(e))

    async def _reset(self, kind):
        motion = self.ctx.motion
        if motion is not None:
            motion.shutdown()
        self.write("Resetting...\n")
        await _ac.sleep_ms(100)
        if self.ctx.system is not None:
            self.ctx.system.reset({"b": "soft", "h": "hard", "u": "bootloader"}[kind])

    # ------------------------------------------------------------------ pages

    def _status(self):
        app = self.ctx.app
        summary = app.get_summary() if app is not None else {}
        for section, data in summary.items():
            if isinstance(data, dict):
                self.write("{}:\n".format(section))
                for k, v in data.items():
                    self.write("    {}: {}\n".format(k, v))
            else:
                self.write("{}: {}\n".format(section, data))

    async def _config_menu(self):
        cfg = self.config
        while True:
            self.write("\nSysConfig: S) show [section]  G) get key  E) edit key  D) default key  "
                       "W) save  0) back\n")
            line = await self.readline("config> ")
            if line is None or line in ("0", "q"):
                return
            cmd, _, arg = line.partition(" ")
            cmd = cmd.lower()
            arg = arg.strip()
            if cmd == "s":
                cfg.show(arg or None)
            elif cmd == "g" and arg:
                self.write("{} = {!r} (default {!r})\n".format(arg, cfg.get(arg), cfg.default(arg)))
            elif cmd == "e" and arg:
                cur = cfg.require(arg)
                raw = await self.ask("New value for {} (now {!r})".format(arg, cur))
                if raw is not None:
                    cfg.set(arg, self._coerce(raw, cfg.default(arg), arg))
                    self.write("{} = {!r} (W saves)\n".format(arg, cfg.get(arg)))
            elif cmd == "d" and arg:
                cfg.reset(arg)
                self.write("{} back to {!r} (W saves)\n".format(arg, cfg.get(arg)))
            elif cmd == "w":
                if cfg.save():
                    self.write("Saved{}.\n".format(
                        " (deferred until the motors stop)" if cfg.save_pending else ""))
                else:
                    self.write(SAVE_FAILED + "\n")
                if not self._apply_motion_config():
                    self.write("Motion settings are NOT active yet: motion is in use. "
                               "Press W again once it is idle.\n")
                self._apply_service_config()
            else:
                self.write("?\n")

    def _apply_motion_config(self):
        """Push saved motion, motor and encoder settings to the engine. False if motion is in use."""
        cfg = self.config
        motion = self.ctx.motion
        if motion is None:
            return True
        if motion.busy() or not motion.acquire_lease("console"):
            return False
        try:
            if self._output_encoder_changed():
                motion.reconfigure_output_encoder()
            else:
                motion.load_config()
            _apply_invert_flags(self.ctx, cfg, out_enc=False)
            motion.sync_hw_flags()
        finally:
            motion.release_lease("console")
        return True

    def _output_encoder_changed(self):
        cfg = self.config
        out_enc = self.ctx.output_encoder
        if out_enc is None:
            return False
        sign = -1 if cfg.get("hardware.output_encoder.invert") else 1
        return (out_enc.enabled != bool(cfg.get("hardware.output_encoder.enable"))
                or out_enc.sign != sign
                or out_enc.max_bad_frames != max(1, int(cfg.get("hardware.output_encoder.max_bad_frames"))))

    def _apply_service_config(self):
        cfg = self.config
        if self.ctx.feeder_id is not None:
            self.ctx.feeder_id.reload_config()
        if self.ctx.controls is not None:
            self.ctx.controls.reload_config()
        if self.ctx.rgbled is not None:
            self.ctx.rgbled.set_channels(cfg.require("hardware.led.channels"))
        if self.ctx.logger is not None:
            self.ctx.logger.set_level(cfg.require("logger.level"))

    @staticmethod
    def _coerce(raw, default_val=None, key=""):
        text = str(raw).strip()
        if key == "system.slot_id":
            if text.lower() == "eeprom":
                return "eeprom"
            return int(text)
        if default_val is None:
            if text.lower() in ("", "none", "null"):
                return None
            return text
        if isinstance(default_val, bool):
            low = text.lower()
            if low in ("1", "true", "yes", "on", "y"):
                return True
            if low in ("0", "false", "no", "off", "n"):
                return False
            raise ValueError("expected true/false")
        if isinstance(default_val, int):
            return int(text)
        if isinstance(default_val, float):
            return float(text)
        return text if isinstance(raw, str) else str(raw)

    async def _motion_menu(self):
        motion = self.ctx.motion
        if motion is None:
            self.write("No motion engine.\n")
            return
        if not self._acquire_motion_lease():
            return
        try:
            while True:
                self.write("\nMotion: F) feed mm  J) jog ticks  P) peel on/off  T) trace  Z) zero  S) status  0) back\n")
                line = await self.readline("motion> ")
                if line is None or line in ("0", "q"):
                    motion.stop()
                    motion.peel(False)
                    return
                cmd = line[:1].lower()
                if cmd == "f":
                    mm = await self.ask_number("Distance (mm, negative = back)", 4.0)
                    if motion.feed_mm(mm):
                        from ..base.motion_defs import RESULT_NAMES
                        r = await motion.wait_async()
                        s = motion.get_status()
                        an = motion.analyze_last_move()
                        extra = ""
                        if an is not None:
                            extra = ", {} ms, brk {} ms, drv {} mA, peel {} mA, film={}".format(
                                an["duration_ms"], an["breakaway_ms"],
                                an["drive_peak_ma"], an["peel_peak_ma"],
                                "OK" if an["film_ok"] else "WARN")
                        self.write("{}: err {:+.1f} um ({:+d} t){}\n".format(
                            RESULT_NAMES[r], s["last_error_um"], s["last_error_ticks"], extra))
                    else:
                        self.write("Busy or undervoltage.\n")
                elif cmd == "j":
                    ticks = await self.ask_number("Ticks (negative = back)", 225, int)
                    if motion.feed(ticks):
                        await motion.wait_async()
                    self.write("{}\n".format(motion.get_status()))
                elif cmd == "p":
                    on = await self.confirm("Peel motor on?", True)
                    pct = await self.ask_number("Duty % (0 = configured mode)", 0) if on else 0
                    motion.peel(on, pct)
                elif cmd == "t":
                    an = motion.analyze_last_move()
                    if an is None:
                        self.write("No trace captured yet.\n")
                    else:
                        self.write("Trace: {} samples @ {} us, dur {} ms, brk {} ms, lag {:.0f} um, ov {:.0f} um, err {:+.0f} um\n".format(
                            an["samples"], an["period_us"], an["duration_ms"], an["breakaway_ms"],
                            an["max_lag_um"], an["overshoot_um"], an["final_err_um"]))
                        self.write("       drv pk/avg {}/{} mA, peel pk/avg {}/{} mA (net {} mA), cruise {:.1f} mm/s @ {:.1f}% peel, film={}\n".format(
                            an["drive_peak_ma"], an["drive_avg_ma"], an["peel_peak_ma"], an["peel_avg_ma"],
                            an["peel_net_avg_ma"], an["cruise_vel_mm_s"], an["cruise_peel_duty_pct"],
                            "OK" if an["film_ok"] else "WARN"))
                        samples = motion.get_trace()["samples"]
                        step = max(1, len(samples) // 16)
                        self.write("  t_ms   pos   ref  v_mm/s  drv%  dmA  peel%  pmA\n")
                        for smp in samples[::step]:
                            self.write("  {:4d} {:5d} {:5d} {:6.1f} {:5.1f} {:4d} {:5.1f} {:4d}\n".format(
                                smp["t_ms"], smp["pos"], smp["ref"], smp["vel_mm_s"],
                                smp["drive_duty_pct"], smp["drive_ma"],
                                smp["peel_duty_pct"], smp["peel_ma"]))
                elif cmd == "z":
                    motion.zero()
                elif cmd == "s":
                    self.write("{}\n".format(motion.get_status()))
        finally:
            self._release_motion_lease()

    def _print_slot_info(self):
        ident = self.ctx.feeder_id
        eeprom = self.ctx.eeprom
        if eeprom is not None:
            try:
                self.write("ROM {}\n".format(eeprom.read_rom().hex()))
                data = eeprom.read_memory(0, 16)
                self.write("Bytes 0-15: {}\n".format(data.hex()))
            except Exception as e:
                self.write("Slot EEPROM: {}\n".format(e))
        if ident is not None:
            self.write("Address {} ({})  system.slot_id = {!r}\n".format(
                ident.address, ident.source, self.config.require("system.slot_id")))

    def _set_slot_override(self, ident, slot_id):
        saved = ident.set_override(slot_id)
        self.write("OK: address {} ({})\n".format(ident.address, ident.source))
        if not saved:
            self.write(SAVE_FAILED + "\n")

    async def _eeprom_menu(self):
        ident = self.ctx.feeder_id
        self._print_slot_info()
        if ident is None:
            return
        while True:
            self.write("\nSlot: P) program rail EEPROM  O) set local slot_id override  "
                       "E) use rail EEPROM  R) refresh  0) back\n")
            line = await self.readline("slot> ")
            if line is None or line in ("0", "q", "back"):
                return
            cmd = line[:1].lower()
            if cmd == "p":
                addr = await self.ask_number("Rail EEPROM address (1-239)", ident.address if ident.address <= 239 else 1, int)
                self.write("OK\n" if ident.program(addr) else "Failed\n")
            elif cmd == "o":
                addr = await self.ask_number("Local slot_id override (1-239)", ident.address if ident.address <= 239 else 1, int)
                self._set_slot_override(ident, addr)
            elif cmd == "e":
                self._set_slot_override(ident, "eeprom")
            elif cmd == "r":
                ident.reload_config()
                self._print_slot_info()
            else:
                self.write("?\n")

    # ------------------------------------------------------------------ OTA over USB serial

    def _ota_print_status(self, ota):
        st = ota.get_status()
        self.write("\nOTA Status:\n")
        self.write("  Active slot  : {} (v{}, crc32=0x{})\n".format(
            st["active_slot"], st["active_version"], st["active_crc32"]))
        self.write("  State        : {} (trial={}, boot_attempts={})\n".format(
            "confirmed" if st["confirmed"] else "unconfirmed",
            st["trial"], st["boot_attempts"]))
        self.write("  Pending slot : {} (trial={})\n".format(
            st["pending_slot"], st["pending_trial"]))
        self.write("  Rollback     : {}\n".format(st["rollback_target"]))
        self.write("  Last error   : {} ({})\n".format(st["last_error"], st["last_error_name"]))
        if st.get("has_crash_log"):
            self.write("  Crash log    : [CRASH LOG PRESENT] (/ota/last_crash.txt — press L)\n")
        self.write("  LittleFS free: {} KB (max bundle {} B)\n".format(
            st["free_kb"], st["max_bundle_bytes"]))
        slots = st.get("slots") or {}
        for sname in ("slot_a", "slot_b"):
            meta = slots.get(sname) or {}
            self.write("  {}       : valid={} v={} size={} crc32=0x{:08x}\n".format(
                sname,
                bool(meta.get("valid", False)),
                meta.get("version") or "-",
                int(meta.get("bundle_size", 0)),
                int(meta.get("crc32", 0)) & 0xFFFFFFFF,
            ))
        self.write(status_line(ota) + "\n")

    async def _ota_menu(self):
        ota = self.ctx.ota
        if ota is None:
            self.write("OTA service is not available.\n")
            return
        ota.trial_hold = True
        try:
            self._ota_print_status(ota)
            while True:
                self.write("\nOTA: S) status  U) upload .gpfw  C) confirm  A) apply & reboot  "
                           "R) rollback  L) crash log  E) erase staged  0) back\n")
                line = await self.readline("ota> ")
                if line is None or line in ("0", "q", "back"):
                    return
                cmd = line[:1].lower()
                if cmd == "s":
                    self._ota_print_status(ota)
                elif cmd == "u":
                    await self._ota_serial_upload(ota)
                elif cmd == "c":
                    ota.confirm()
                    self.write("OK CONFIRM\n")
                    self._ota_print_status(ota)
                elif cmd == "l":
                    text = ota.read_last_crash()
                    if not text:
                        self.write("No crash log stored (/ota/last_crash.txt absent).\n")
                    else:
                        self.write("\n--- /ota/last_crash.txt ---\n" + text + "\n--- end ---\n")
                        if await self.confirm("Clear /ota/last_crash.txt?", False):
                            ota.clear_last_crash()
                            self.write("Crash log cleared.\n")
                elif cmd == "a":
                    st = ota.get_status()
                    if st["pending_slot"] == "none":
                        self.write("No pending OTA slot staged.\n")
                    elif await self.confirm("Reboot now to apply {}?".format(st["pending_slot"]), True):
                        self.write("OK REBOOT\n")
                        await _ac.sleep_ms(120)
                        if ota.schedule_reboot(ota.REBOOT_APPLY, delay_ms=0):
                            ota.update()
                            await _ac.sleep_ms(400)
                        else:
                            self.write("ERR Apply reboot failed.\n")
                elif cmd == "r":
                    st = ota.get_status()
                    if st["rollback_target"] == "none":
                        self.write("No rollback target available.\n")
                    elif await self.confirm("Roll back to {} and reboot?".format(st["rollback_target"]), False):
                        self.write("OK ROLLBACK\n")
                        await _ac.sleep_ms(120)
                        if ota.schedule_reboot(ota.REBOOT_ROLLBACK, delay_ms=0):
                            ota.update()
                            await _ac.sleep_ms(400)
                        else:
                            self.write("ERR Rollback failed.\n")
                elif cmd == "e":
                    if await self.confirm("Erase inactive / staged OTA slot?", False):
                        ota.erase_staged()
                        self.write("OK ERASE\n")
                        self._ota_print_status(ota)
                else:
                    self.write("?\n")
        finally:
            ota.trial_hold = False

    async def _ota_serial_upload(self, ota):
        if not self._acquire_motion_lease():
            self.write("ERR BUSY Motion active; wait for moves to finish.\n")
            return
        try:
            await SerialOtaReceiver(self, ota).run()
        finally:
            self._release_motion_lease()

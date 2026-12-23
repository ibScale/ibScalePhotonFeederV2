# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# calibrate.py - Async initial unloaded calibration & physical motor model identification.
#
# Measures:
#   - Drive and encoder directions (syncing polarity live into _feeder_motion on Core 1)
#   - Optional MT6701CT output encoder scale
#   - Drive breakaway static friction (ff_static_pct), Coulomb drag (ff_coulomb_pct),
#     velocity feedforward (ff_kv), and 100% unloaded current baseline (unloaded_max_ma)
#   - Peel direction and 2-point unloaded drag curve (unloaded_min_ma, unloaded_max_ma)
#   - Buttons and RGB LED channel wiring

import time

from ..base.motion_defs import RESULT_NAMES
from ..core import async_compat as _ac
from .console import ConsoleSession

_SAMPLE_MS = 5
_SPINUP_MS = 100


class Calibrator(ConsoleSession):
    """Async initial unloaded calibration and physical model fitter driven via console."""

    def __init__(self, ctx, console):
        super().__init__(ctx, console)
        self.motors = ctx.motors
        self.encoder = ctx.encoder
        self.output_encoder = ctx.output_encoder
        self.buttons = ctx.buttons
        self.rgbled = ctx.rgbled

    async def _run_drive_for(self, pct, ms):
        """Free-run drive at pct for ms; returns (moved_ticks, steady_vel_tps, run_max_ma, avg_ma)."""
        m = self.motion
        m.stop()
        start_pos = m.position
        start_ms = time.ticks_ms()
        deadline = time.ticks_add(start_ms, ms)
        if not m.free_run(pct):
            return 0, 0, 0, 0
        run_max = 0
        run_sum = 0
        run_cnt = 0
        vel_sum = 0
        vel_cnt = 0
        while True:
            self._feed_wdt()
            if m._sim is not None:
                m.update()
            elapsed = time.ticks_diff(time.ticks_ms(), start_ms)
            if elapsed >= _SPINUP_MS:
                ma = int(self.sensors.drive_ma()) if self.sensors is not None else int(m.drive_ma)
                if ma > run_max:
                    run_max = ma
                run_sum += ma
                run_cnt += 1
                v = abs(int(m.vel_tps))
                if v > 0:
                    vel_sum += v
                    vel_cnt += 1
            rem = time.ticks_diff(deadline, time.ticks_ms())
            if rem <= 0:
                break
            await _ac.sleep_ms(_SAMPLE_MS if rem > _SAMPLE_MS else rem)
        moved = m.position - start_pos
        m.stop()
        await self._sleep_ms(120)
        avg_v = (vel_sum // vel_cnt) if vel_cnt > 0 else 0
        avg_ma = (run_sum // run_cnt) if run_cnt > 0 else 0
        return moved, avg_v, run_max, avg_ma

    async def _sample_peel(self, pct, ms):
        """Run peel motor open-loop at pct for ms; returns (run_max_ma, run_avg_ma, peak_ma, aborted)."""
        m = self.motion
        if not m.peel(True, pct):
            return 0, 0, 0, True
        start_ms = time.ticks_ms()
        deadline = time.ticks_add(start_ms, ms)
        peak = 0
        run_max = 0
        run_sum = 0
        run_cnt = 0
        aborted = False
        while True:
            self._feed_wdt()
            if m._sim is not None:
                m.update()
            if m.get_status()["peel"] != "manual":
                aborted = True
                break
            ma = int(self.sensors.peel_ma()) if self.sensors is not None else int(m.peel_ma)
            elapsed = time.ticks_diff(time.ticks_ms(), start_ms)
            if ma > peak:
                peak = ma
            if elapsed >= _SPINUP_MS:
                if ma > run_max:
                    run_max = ma
                run_sum += ma
                run_cnt += 1
            rem = time.ticks_diff(deadline, time.ticks_ms())
            if rem <= 0:
                break
            await _ac.sleep_ms(_SAMPLE_MS if rem > _SAMPLE_MS else rem)
        m.peel(False)
        await self._sleep_ms(120)
        avg_ma = (run_sum // run_cnt) if run_cnt > 0 else peak
        return (run_max if run_cnt > 0 else peak), avg_ma, peak, aborted

    async def run_calibration(self):
        self.say("\n--- Initial Unloaded Calibration (motors will run) ---")
        motor_ok = self.motion.supply_ok()
        if not motor_ok:
            self.say("10V motor rail below minimum; connect 24V rail for motor steps.")
        try:
            if motor_ok and await self.ui.confirm("Drive direction and encoder check?", True):
                await self._drive_direction()
            if self.output_encoder is not None and await self.ui.confirm("Optional output encoder check / scale?", False):
                await self._output_encoder_check()
            if motor_ok and await self.ui.confirm("Drive physical model & 100% current calibration?", True):
                await self._drive_model()
            if motor_ok and await self.ui.confirm("Peel motor direction check?", True):
                await self._peel()
            if motor_ok and self.sensors is not None and await self.ui.confirm(
                "Peel 2-point unloaded drag baseline (25% / 50% / 100%)?", True
            ):
                await self._peel_model()
            if self.buttons is not None and await self.ui.confirm("Button check?", False):
                await self._buttons()
            if self.rgbled is not None and await self.ui.confirm("LED wiring check?", False):
                await self._led()
        finally:
            self.motion.stop()
            self.motion.peel(False)
            self.motion.reseed()
            if self.rgbled is not None:
                self.rgbled.off()
        await self._finish()

    async def _drive_direction(self):
        mot_start = self.motion.get_status()["motor_position"]
        moved, _, _, _ = await self._run_drive_for(40, 450)
        if not await self.ui.confirm("Did the tape move FORWARD (towards the pick window)?", True):
            inv = not self.config.require("hardware.motors.drive.invert")
            self.motors.drive.invert = inv
            self.motion.sync_hw_flags()
            self._set("hardware.motors.drive.invert", inv)
            mot_start = self.motion.get_status()["motor_position"]
            moved, _, _, _ = await self._run_drive_for(40, 450)
        mot_moved = self.motion.get_status()["motor_position"] - mot_start
        if self.motion.use_output_encoder and self.output_encoder is not None:
            self.say("  Output encoder counted {} ticks (J2 motor: {})".format(moved, mot_moved))
            if not self.output_encoder.is_healthy():
                self.say("  Output encoder unhealthy ({}): check cable and magnet.".format(
                    self.output_encoder.fault_reason()))
            elif moved < 0:
                inv = not self.config.require("hardware.output_encoder.invert")
                self.output_encoder.sign = -self.output_encoder.sign
                self.motion.sync_hw_flags()
                self._set("hardware.output_encoder.invert", inv)
            if mot_moved < 0 and self.encoder is not None:
                inv = not self.config.require("hardware.encoder.invert")
                self.encoder.sign = -self.encoder.sign
                self.motion.sync_hw_flags()
                self._set("hardware.encoder.invert", inv)
            return
        self.say("  Encoder counted {} ticks".format(moved))
        if moved == 0:
            self.say("  No encoder movement: check J2 pins 3/4 and encoder supply.")
        elif moved < 0:
            inv = not self.config.require("hardware.encoder.invert")
            self.encoder.sign = -self.encoder.sign
            self.motion.sync_hw_flags()
            self._set("hardware.encoder.invert", inv)

    async def _output_encoder_check(self):
        st = self.output_encoder.get_status()
        if not st["enabled"]:
            self.say("  Output encoder (MT6701CT) is disabled (Hi-Z).")
            return
        self.say("  MT6701CT: healthy={} fault={} angle={} ({:.2f} deg) crc_err={} field_err={}".format(
            st["healthy"], st["fault"], st["angle"], st["angle_deg"],
            st["crc_errors"], st["field_errors"]))
        cur_mm_rev = round(16384.0 / (self.motion.output_ticks_per_010mm * 10.0), 3)
        mm_rev = await self.ui.ask_number("Sprocket circumference (mm/rev)", cur_mm_rev)
        if mm_rev > 0:
            scale = round(16384.0 / (mm_rev * 10.0), 3)
            if scale != self.config.require("motion.output_ticks_per_010mm"):
                self._set("motion.output_ticks_per_010mm", scale)

    async def _drive_model(self):
        """Measure breakaway ff_static_pct, steady ff_coulomb_pct, ff_kv, and 100% unloaded current."""
        m = self.motion
        saved_vcomp = self.config.require("motion.voltage_comp")
        saved_peel = self.config.require("motion.peel.enable")
        saved_clim = self.config.require("motion.drive.current_limit_ma")
        saved_stall = self.config.require("motion.drive.stall_ma")
        try:
            self.config.set("motion.voltage_comp", False, autosave=False)
            self.config.set("motion.peel.enable", False, autosave=False)
            if 0 < saved_clim < m.max_ma:
                self.config.set("motion.drive.current_limit_ma", m.max_ma, autosave=False)
            if 0 < saved_stall < m.max_ma:
                self.config.set("motion.drive.stall_ma", m.max_ma, autosave=False)
            m.load_config()

            # 1. Static breakaway ramp (2%..60%)
            brk_pct = 0
            for pct in range(2, 62, 2):
                moved, _, _, _ = await self._run_drive_for(pct, 160)
                if moved >= 4:
                    brk_pct = pct
                    break
            if brk_pct == 0:
                self.say("  Drive did not break away by 60%: check direction check and J2.")
                return
            self.say("  Breakaway duty: {} %".format(brk_pct))

            # 2. Multi-point velocity & current sweep (30%, 60%, 100% for 1.0 s)
            pts = []
            d_max_100 = 0
            for pct, dur in ((30, 450), (60, 450), (100, 1000)):
                moved, avg_v, rmax, ravg = await self._run_drive_for(pct, dur)
                v10 = self.sensors.read_10v() if self.sensors is not None else 9.85
                nom_v = float(self.config.require("motion.nominal_v"))
                eff_permille = int(round(pct * 10.0 * v10 / nom_v)) if nom_v > 0 else pct * 10
                self.say("  Drive {:3d}% ({} ms): v={} t/s, max/avg {}/{} mA @ {:.2f} V".format(
                    pct, dur, avg_v, rmax, ravg, v10))
                if moved <= 0:
                    self.say("  Warning: encoder did not advance at {}%.".format(pct))
                if avg_v > 0:
                    pts.append((eff_permille, avg_v))
                if pct == 100:
                    d_max_100 = rmax

            if len(pts) >= 2:
                d1, v1 = pts[0]
                d2, v2 = pts[-1]
                if v2 > v1 + 200:
                    ff_kv = int(round((d2 - d1) * 1000.0 / (v2 - v1)))
                    ff_kv = max(5, min(120, ff_kv))
                    coul_d = d1 - (ff_kv * v1) // 1000
                    ff_coulomb_pct = round(max(3.0, min(40.0, coul_d / 10.0)), 1)
                    ff_static_pct = round(max(ff_coulomb_pct + 2.0, min(60.0, float(brk_pct))), 1)
                    self.say("  Fitted model: ff_static={:.1f}% ff_coulomb={:.1f}% ff_kv={}".format(
                        ff_static_pct, ff_coulomb_pct, ff_kv))
                    self._set("motion.controller.ff_static_pct", ff_static_pct)
                    self._set("motion.controller.ff_coulomb_pct", ff_coulomb_pct)
                    self._set("motion.controller.ff_kv", ff_kv)
            if d_max_100 > 0:
                if saved_stall > 0 and d_max_100 >= saved_stall - 50:
                    self.say("  Warning: drive unloaded max ({} mA) is close to stall_ma ({} mA).".format(
                        d_max_100, saved_stall))
                self._set("motion.drive.unloaded_max_ma", min(1000, d_max_100))
        finally:
            m.stop()
            self.config.set("motion.voltage_comp", saved_vcomp, autosave=False)
            self.config.set("motion.peel.enable", saved_peel, autosave=False)
            self.config.set("motion.drive.current_limit_ma", saved_clim, autosave=False)
            self.config.set("motion.drive.stall_ma", saved_stall, autosave=False)
            m.load_config()

    async def _peel(self):
        self.motion.peel(True, 75)
        await self._sleep_ms(500)
        self.motion.peel(False)
        if not await self.ui.confirm("Did the peel motor wind the film IN?", True):
            inv = not self.config.require("hardware.motors.peel.invert")
            self.motors.peel.invert = inv
            self.motion.sync_hw_flags()
            self._set("hardware.motors.peel.invert", inv)
            self.motion.peel(True, 75)
            await self._sleep_ms(500)
            self.motion.peel(False)

    async def _peel_model(self):
        """Measure 2-point unloaded peel drag curve at 25%, 50%, and 100% duty."""
        m = self.motion
        saved_stall = self.config.require("motion.peel.stall_ma")
        try:
            if 0 < saved_stall < m.max_ma:
                self.config.set("motion.peel.stall_ma", m.max_ma, autosave=False)
                m.load_config()
            samples = []
            for pct, dur in ((25, 450), (50, 450), (100, 1000)):
                rmax, ravg, peak, aborted = await self._sample_peel(pct, dur)
                if aborted:
                    self.say("  Peel {}% aborted ({}): baseline unchanged.".format(
                        pct, RESULT_NAMES[m.result]))
                    return
                v10 = self.sensors.read_10v() if self.sensors is not None else 9.85
                self.say("  Peel {:3d}% ({} ms): max/avg {}/{} mA (peak {} mA @ {:.2f} V)".format(
                    pct, dur, rmax, ravg, peak, v10))
                samples.append((pct, rmax, ravg, peak))
            p25_avg = samples[0][2]
            p50_avg = samples[1][2]
            p100_avg = samples[2][2]
            p100_max = samples[-1][1]
            p100_peak = samples[-1][3]
            if p100_peak < 5:
                self.say("  Warning: peel current near 0 mA; check J1 motor connection.")
            # Unloaded drag current should rise with duty; a drop points at binding or a bad connection.
            elif p50_avg + 10 < p25_avg or p100_avg + 10 < p50_avg:
                self.say("  Warning: peel current not rising with duty (avg {}/{}/{} mA at 25/50/100%);"
                         " check the peel drive for binding and J1 wiring.".format(p25_avg, p50_avg, p100_avg))
            if saved_stall > 0 and p100_max >= saved_stall - 50:
                self.say("  Warning: peel unloaded max ({} mA) is close to stall_ma ({} mA).".format(
                    p100_max, saved_stall))
            # Extrapolate low-speed Coulomb drag intercept safely
            slope = (p100_max - p25_avg) / 0.75
            u_min = int(round(max(10.0, min(float(p100_max), p25_avg - slope * 0.25))))
            self.say("  Fitted peel drag baseline: min={} mA (low speed), max={} mA (100%)".format(
                u_min, p100_max))
            self._set("motion.peel.unloaded_min_ma", min(1000, u_min))
            self._set("motion.peel.unloaded_max_ma", min(1000, p100_max))
        finally:
            m.peel(False)
            self.config.set("motion.peel.stall_ma", saved_stall, autosave=False)
            m.load_config()

    async def _buttons(self):
        for b, name in ((0, "UP"), (1, "DOWN")):
            self.say("  Press and hold {} (10 s)...".format(name))
            deadline = time.ticks_add(time.ticks_ms(), 10000)
            ok = False
            while time.ticks_diff(deadline, time.ticks_ms()) > 0:
                self._feed_wdt()
                self.buttons.update()
                if self.buttons.is_pressed(b):
                    ok = True
                    break
                await _ac.sleep_ms(10)
            self.say("  {}: {}".format(name, "OK" if ok else "not seen"))
            while self.buttons.is_pressed(b):
                self._feed_wdt()
                self.buttons.update()
                await _ac.sleep_ms(10)

    async def _led(self):
        seen = ""
        for i, pin in enumerate(("R", "G", "B")):
            self.rgbled.off()
            self.rgbled.set_raw(i, 255)
            c = (await self.ui.ask("  The {} pin lights which colour? (R/G/B)".format(pin), pin) or pin).upper()[:1]
            seen += c
        self.rgbled.off()
        if sorted(seen) != ["B", "G", "R"]:
            self.say("  Not a permutation of RGB: unchanged.")
            return
        self.rgbled.set_channels(seen)
        if seen != self.config.require("hardware.led.channels"):
            self._set("hardware.led.channels", seen)

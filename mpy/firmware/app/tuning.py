# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# tuning.py - Fast 8-pocket loaded-tape auto-tuner powered by the 4 KB Core 1 flight recorder.
#
# Consumes only 8 pockets total:
#   Stage 1 (3 feeds): captures 1 kHz Core 1 traces to refine ff_static_pct, decel_mm_s2,
#                      v_approach_mm_s, and coupled peel velocity feedforward ff_kv.
#   Stage 2 (5 feeds): verifies closed-loop repeatability, overshoot, currents, net peel tension,
#                      and intact cover-film detection before prompting to save.

from ..base.motion_defs import RESULT_NAMES, is_success
from .console import SAVE_FAILED, ConsoleSession

_ID_TRIALS = 3
_VERIFY_TRIALS = 5
_DWELL_MS = 100

# Every setting tuning may change, in the order they are shown. Restored if it is cancelled.
_TUNED_KEYS = (
    "app.profile",
    "motion.trajectory.tolerance_mm",
    "motion.trajectory.decel_mm_s2",
    "motion.trajectory.v_approach_mm_s",
    "motion.controller.ff_static_pct",
    "motion.peel.enable",
    "motion.peel.mode",
    "motion.peel.tension_ma",
    "motion.peel.target_ma",
    "motion.peel.ff_kv",
)


def _mean(traces, key):
    return sum(a[key] for a in traces) / len(traces)


def _stats(vals):
    n = len(vals)
    mean = sum(vals) / n
    var = sum((v - mean) ** 2 for v in vals) / n
    return mean, var ** 0.5


class TapeTuner(ConsoleSession):
    """Async 8-pocket flight-recorder loaded-tape auto-tuner."""

    async def _run_batch(self, n_trials, ticks, profile):
        m = self.motion
        analyses = []
        errs_um = []
        faulted = False
        fault_res = 0
        for _ in range(n_trials):
            if not m.feed(ticks, profile):
                faulted = True
                fault_res = m.result
                break
            res = await m.wait_async(15000)
            an = m.analyze_last_move()
            if an is not None:
                analyses.append(an)
            if not is_success(res):
                faulted = True
                fault_res = res
                self.say("    {}".format(RESULT_NAMES[res]))
                m.reseed()
                break
            errs_um.append(m.get_status()["last_error_um"])
            await self._sleep_ms(_DWELL_MS)
        for _ in range(50):
            if not m.busy():
                break
            await self._sleep_ms(10)
        return analyses, errs_um, faulted, fault_res

    async def run_tuning(self):
        self.say("\n--- Loaded-Tape Flight-Recorder Tuning (8 pockets, forward only) ---")
        m = self.motion
        if not m.supply_ok():
            self.say("10V motor rail below minimum; connect 24V rail.")
            return
        self._say_baselines()
        pitch = await self.ui.ask_number("Tape pitch (mm)", 4.0)
        if pitch <= 0.5:
            self.say("Tape pitch must be > 0.5 mm.")
            return
        ticks = m.mm_to_ticks(pitch)
        chosen = await self._ask_settings()
        if not await self.ui.confirm("Start 8-pocket flight-recorder tuning?", True):
            return

        start_pos = m.position
        original = {key: self.config.require(key) for key in _TUNED_KEYS}
        try:
            tuned = await self._tune(chosen, ticks)
        finally:
            m.stop()
            m.peel(False)
            m.reseed()
            self._apply(original)
        if tuned is None:
            return

        await self._offer_save({k: v for k, v in tuned.items() if v != original[k]})
        await self._offer_rewind(m.position - start_pos, ticks, chosen["app.profile"])

    def _say_baselines(self):
        m = self.motion
        if m.drive_unloaded_max_ma > 0 or m.peel_unloaded_max_ma > 0:
            self.say("Unloaded baselines: drive={} mA, peel={}-{} mA".format(
                m.drive_unloaded_max_ma, m.peel_unloaded_min_ma, m.peel_unloaded_max_ma))
        else:
            self.say("Note: run 5) Initial calibration first for best feedforward accuracy.")

    async def _ask_settings(self):
        """Ask for everything the operator decides. Returns {config key: value}."""
        chosen = {"app.profile": await self._ask_profile()}
        chosen.update(await self._ask_peel())
        cur_um = int(round(float(self.config.require("motion.trajectory.tolerance_mm")) * 1000.0))
        tol_um = max(15, await self.ui.ask_number("Stop tolerance (um)", cur_um, int))
        chosen["motion.trajectory.tolerance_mm"] = round(tol_um / 1000.0, 3)
        return chosen

    async def _ask_profile(self):
        names = self.motion.profile_names
        current = self.config.require("app.profile")
        while True:
            answer = await self.ui.ask("Speed profile ({})".format("/".join(names)), current)
            name = (answer or current).strip().lower()
            if name in names:
                return name
            self.say("Choose one of: {}.".format(", ".join(names)))

    async def _ask_peel(self):
        enable = await self.ui.confirm(
            "Peel cover film during tuning?", bool(self.config.require("motion.peel.enable")))
        mode = self.config.require("motion.peel.mode")
        tension_ma = int(self.config.require("motion.peel.tension_ma"))
        target_ma = int(self.config.require("motion.peel.target_ma"))
        if enable:
            torque = await self.ui.confirm("Use constant-tension peel torque mode?", mode == "torque")
            mode = "torque" if torque else "speed"
            if torque and self.motion.peel_unloaded_max_ma > 0:
                tension_ma = await self.ui.ask_number(
                    "Peel tension over baseline (mA)", tension_ma if tension_ma > 0 else 35, int)
                tension_ma = max(5, min(250, tension_ma))
            elif torque:
                target_ma = await self.ui.ask_number("Fallback peel torque target (mA)", target_ma, int)
                target_ma = max(20, min(self.motion.max_ma, target_ma))
        return {
            "motion.peel.enable": enable,
            "motion.peel.mode": mode,
            "motion.peel.tension_ma": tension_ma,
            "motion.peel.target_ma": target_ma,
        }

    def _apply(self, settings):
        """Put settings live without saving them."""
        for key, value in settings.items():
            self.config.set(key, value, autosave=False)
        self.motion.load_config()

    async def _tune(self, chosen, ticks):
        """Run both stages. Returns every tuned {config key: value}, or None if a stage faulted."""
        profile = chosen["app.profile"]
        self._apply(chosen)
        self.motion.reseed()

        self.say("\nStage 1: Identification ({} feeds via 1 kHz Core 1 trace)".format(_ID_TRIALS))
        traces, _, faulted, _ = await self._run_batch(_ID_TRIALS, ticks, profile)
        if faulted or not traces:
            self.say("  Identification faulted; check tape threading and motor polarity.")
            return None
        refined = self._refine(chosen, traces)
        self._apply(refined)

        self.say("\nStage 2: Verification ({} closed-loop feeds)".format(_VERIFY_TRIALS))
        traces, errors_um, faulted, _ = await self._run_batch(_VERIFY_TRIALS, ticks, profile)
        if faulted or not errors_um:
            self.say("  Verification faulted; inspect tape/peel tension before saving.")
            return None
        self._say_verification(traces, errors_um)

        tuned = dict(chosen)
        tuned.update(refined)
        return tuned

    def _refine(self, chosen, traces):
        """Adjust feedforward, braking and peel coupling from the Stage 1 traces."""
        breakaway_ms = _mean(traces, "breakaway_ms")
        overshoot_um = max(a["overshoot_um"] for a in traces)
        lag_um = max(a["max_lag_um"] for a in traces)
        film_ok = all(a["film_ok"] for a in traces)
        self.say("  Trace: brk={:.1f} ms, max_lag={:.0f} um, max_ov={:.0f} um, film={}".format(
            breakaway_ms, lag_um, overshoot_um, "OK" if film_ok else "WARN"))

        tol_um = chosen["motion.trajectory.tolerance_mm"] * 1000.0
        ff_static = float(self.config.require("motion.controller.ff_static_pct"))
        decel = float(self.config.require("motion.trajectory.decel_mm_s2"))
        v_approach = float(self.config.require("motion.trajectory.v_approach_mm_s"))
        peel_kv = int(self.config.require("motion.peel.ff_kv"))

        if breakaway_ms > 16.0:
            ff_static = round(min(50.0, ff_static + 4.0), 1)
        elif lag_um > tol_um * 3.0 and ff_static < 45.0:
            ff_static = round(min(50.0, ff_static + 2.0), 1)
        if overshoot_um > tol_um:
            decel = round(max(600.0, decel * 0.8), 1)
            v_approach = round(max(3.0, v_approach * 0.8), 1)

        if chosen["motion.peel.enable"]:
            cruise_tps = _mean(traces, "cruise_vel_tps")
            if not film_ok:
                self.say("  Warning: cover film tension stayed near baseline (slack or unthreaded film?).")
            elif chosen["motion.peel.mode"] == "torque" and cruise_tps > 2000:
                min_pct = float(self.config.require("motion.peel.min_pct"))
                extra_permille = max(0.0, (_mean(traces, "cruise_peel_duty_pct") - min_pct) * 10.0)
                peel_kv = max(5, min(80, int(round(extra_permille * 1000.0 / cruise_tps))))

        return {
            "motion.controller.ff_static_pct": ff_static,
            "motion.trajectory.decel_mm_s2": decel,
            "motion.trajectory.v_approach_mm_s": v_approach,
            "motion.peel.ff_kv": peel_kv,
        }

    def _say_verification(self, traces, errors_um):
        mean_um, std_um = _stats(errors_um)
        n = len(traces)
        self.say("  Verified: std {:.1f} um, bias {:+.1f} um, max_ov {:.0f} um, {} ms/feed, brk {:.1f} ms".format(
            std_um, mean_um, max(a["overshoot_um"] for a in traces),
            sum(a["duration_ms"] for a in traces) // n, _mean(traces, "breakaway_ms")))
        self.say("  Currents: drive peak {} mA, peel peak {} mA (net avg {} mA), film={}".format(
            max(a["drive_peak_ma"] for a in traces), max(a["peel_peak_ma"] for a in traces),
            sum(a["peel_net_avg_ma"] for a in traces) // n,
            "OK" if all(a["film_ok"] for a in traces) else "WARN"))

    async def _offer_save(self, changes):
        if not changes:
            self.say("\nCurrent settings already matched the recorded traces.")
            return
        self.say("\nRecommended tuned settings:")
        for key in _TUNED_KEYS:
            if key in changes:
                self.say("  {} = {!r}".format(key, changes[key]))
        if not await self.ui.confirm("Apply and save tuned settings to sysconfig?", True):
            self.say("Discarded.")
            return
        for key in _TUNED_KEYS:
            if key in changes:
                self._set(key, changes[key])
        saved = self.config.save()
        self.motion.load_config()
        self.say("Saved." if saved else SAVE_FAILED)

    async def _offer_rewind(self, used_ticks, pocket_ticks, profile):
        m = self.motion
        self.say("Tape used: {:.1f} mm ({} pockets)".format(
            used_ticks / (m.ticks_per_010mm * 10.0),
            int(round(used_ticks / pocket_ticks)) if pocket_ticks > 0 else 0))
        if used_ticks > 0 and await self.ui.confirm(
            "Rewind to starting position (only if cover film was not peeled)?", False
        ):
            m.feed(-used_ticks, profile)
            self.say("Rewind: {}".format(RESULT_NAMES[await m.wait_async(30000)]))

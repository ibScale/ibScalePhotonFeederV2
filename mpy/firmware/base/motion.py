# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# motion.py - Motion policy on Core 0: turns SysConfig into engine units, issues commands,
# arbitrates ownership (leases), watches the engine's heartbeat, and interprets its results.
#
# The control loop itself runs in one of two interchangeable engines:
#   - _feeder_motion (cmodules/feeder_motion): C on Core 1 at 5 kHz, entirely from SRAM, so flash
#     writes on Core 0 never delay it. Used on the board.
#   - SimEngine (motion_sim.py): the same engine in Python, for host tests. It never
#     drives real motors.

import struct
import sys
import time
from array import array

try:
    import _feeder_motion as _c_fm
except ImportError:
    _c_fm = None

from ..core.async_compat import sleep_ms
from ..core.logger import get_logger
from .motion_defs import (
    CMD_FEED, CMD_FREERUN, CMD_PEEL, CMD_RESEED, CMD_STOP, CMD_ZERO, IDLE, LOOP_HZ,
    MAX_PROFILES,
    PEEL_MANUAL, PEEL_NAMES, PEEL_POST, PEEL_RUN, R_TIMEOUT, R_UNDERVOLTAGE, RESULT_NAMES,
    S_DRV_DUTY, S_DRV_MA, S_ENC_OK, S_FILM_OK, S_FILM_WARNS, S_HEART, S_LAST_ERR, S_MAX_LOOP_US,
    S_MOT_POS, S_MOVES, S_OVERRUNS, S_PEEL_DUTY, S_PEEL_MA, S_PEEL_STATE, S_POS, S_RESULT,
    S_RUNNING, S_STATE, S_TARGET, S_TRACE_CNT, S_VEL_TPS, S_X_REF, STATE_NAMES, STATUS_LEN,
    TRACE_FMT, TRACE_SIZE, EngineConfig, clamp, peel_baseline_ma, peel_target_ma,
)
from .motion_sim import SimEngine


class Motion:
    """High-level motion policy wrapping _feeder_motion (Core 1 SRAM) or SimEngine (host/sim)."""

    name = "motion"

    def __init__(self, config, motors, encoder, sensors=None, output_encoder=None,
                 system=None):
        self.config = config
        self._log = get_logger("motion")
        self.started = False
        self.motors = motors
        self.encoder = encoder
        self.output_encoder = output_encoder
        self.sensors = sensors
        self.system = system
        self._c_mod = _c_fm
        self.use_core1 = self._c_mod is not None
        self._sim = None
        self._status_buf = array("i", [0] * STATUS_LEN)
        self._status_buf[S_ENC_OK] = 1
        self._status_buf[S_FILM_OK] = 1

        self.max_ma = int(config.require("hardware.motors.max_ma"))
        self.drive_unloaded_max_ma = 0
        self.profile_names = ()
        self._lease_owner = None
        self._hb_seen = 0
        self._hb_ms = 0
        # Core 0-side refusal result (e.g. R_UNDERVOLTAGE). The engine never saw the command,
        # so _poll() re-applies it over the engine's result until the next command is sent.
        self._result_override = 0
        # Fallback sim step rate (0 = not in sim). Core 0 cannot step Python at 5 kHz, so the sim
        # runs at the app tick rate with rate-dependent constants rebuilt to match.
        self._sim_hz = 0
        self._sim_last_us = 0
        self.watchdog_ms = int(config.require("motion.watchdog_ms"))
        self.faults = 0
        self.engine_config = None
        self._build_engine_config()

    # ------------------------------------------------------------------ configuration

    def _build_engine_config(self):
        """Convert the motion settings into engine units (self.engine_config)."""
        self._resolve_scale()
        self.loop_hz = self._sim_hz or LOOP_HZ
        fields = {}
        fields.update(self._trajectory_fields())
        fields.update(self._controller_fields())
        fields.update(self._drive_fields())
        fields.update(self._peel_fields())
        fields.update(self._slip_fields())
        fields.update(self._profile_fields())
        self.engine_config = EngineConfig(**fields)

    def _resolve_scale(self):
        """Pick the position feedback source and its scale."""
        c = self.config
        self.motor_ticks_per_010mm = float(c.require("motion.ticks_per_010mm"))
        out_scale = c.get("motion.output_ticks_per_010mm")
        self.output_ticks_per_010mm = float(out_scale) if out_scale else self.motor_ticks_per_010mm
        self.use_output_encoder = (
            bool(c.get("hardware.output_encoder.enable"))
            and self.output_encoder is not None
            and self.output_encoder.enabled
        )
        self.ticks_per_010mm = (
            self.output_ticks_per_010mm if self.use_output_encoder else self.motor_ticks_per_010mm
        )

    def _ticks(self, mm, minimum=1):
        """mm (or mm/s, mm/s^2) in feedback ticks, rounded, at least minimum."""
        return max(minimum, int(float(mm) * (self.ticks_per_010mm * 10.0) + 0.5))

    def _ki(self, gain):
        """Integral gains are per control tick at LOOP_HZ: rescale them for a slower sim."""
        if not self._sim_hz:
            return int(gain)
        return int(gain) * max(1, LOOP_HZ // self._sim_hz)

    def _limit_ma(self, ma, key):
        ma = int(ma)
        if ma > self.max_ma:
            self._log.warning("%s = %d mA exceeds %d mA limit; clamping", key, ma, self.max_ma)
            return self.max_ma
        return ma

    def _trajectory_fields(self):
        traj = self.config.require("motion.trajectory")
        return {
            "v_max_tps": self._ticks(traj["v_max_mm_s"], 100),
            "v_land_tps": self._ticks(traj["v_approach_mm_s"], 50),
            "a_tps2": self._ticks(traj["accel_mm_s2"], 1000),
            "d_tps2": self._ticks(traj["decel_mm_s2"], 1000),
            "tol_ticks": self._ticks(traj["tolerance_mm"]),
            "takeup_ticks": self._ticks(traj["takeup_mm"]),
            "settle_ticks": max(1, int(round(int(traj["settle_ms"]) * self.loop_hz / 1000.0))),
            "settle_vel_tps": self._ticks(traj["settle_vel_mm_s"], 50),
            "stall_ms": int(traj["stall_ms"]),
            "stall_eps": self._ticks(traj["stall_eps_mm"]),
            "timeout_ms": int(traj["timeout_ms"]),
        }

    def _controller_fields(self):
        ctrl = self.config.require("motion.controller")
        return {
            "ff_static_d": int(round(float(ctrl["ff_static_pct"]) * 10.0)),
            "ff_coulomb_d": int(round(float(ctrl["ff_coulomb_pct"]) * 10.0)),
            "ff_kv": int(ctrl["ff_kv"]),
            "ff_ka": int(ctrl["ff_ka"]),
            "kp": int(ctrl["kp"]),
            "ki": self._ki(ctrl["ki"]),
            "kv": int(ctrl["kv"]),
        }

    def _drive_fields(self):
        c = self.config
        drv = c.require("motion.drive")
        self.drive_unloaded_max_ma = int(drv.get("unloaded_max_ma", 0) or 0)
        return {
            "max_duty_d": clamp(int(drv["max_duty_pct"]) * 10, 100, 1000),
            "current_limit_ma": self._limit_ma(drv["current_limit_ma"], "motion.drive.current_limit_ma"),
            "drive_stall_ma": self._limit_ma(drv["stall_ma"], "motion.drive.stall_ma"),
            "drive_stall_ms": int(drv["stall_ma_ms"]),
            "nom_mv": int(float(c.get("motion.nominal_v") or 9.85) * 1000 + 0.5),
            "min_motor_mv": int(float(c.get("motion.min_motor_v") or 0) * 1000 + 0.5),
            "vcomp_en": 1 if c.get("motion.voltage_comp") else 0,
            "idle_brake": 0 if c.require("motion.idle") == "coast" else 1,
        }

    def _peel_fields(self):
        p = self.config.require("motion.peel")
        if p["mode"] not in ("speed", "torque"):
            raise ValueError("motion.peel.mode must be 'speed' or 'torque'")
        has_current_sense = self.sensors is not None or self._c_mod is not None
        min_d = clamp(int(p["min_pct"]) * 10, 10, 1000)
        return {
            "peel_en": 1 if p["enable"] else 0,
            "peel_torque": 1 if p["mode"] == "torque" and has_current_sense else 0,
            "peel_duty_d": clamp(int(p["pct"]) * 10, 0, 1000),
            "peel_min_d": min_d,
            "peel_max_d": clamp(int(p["max_pct"]) * 10, min_d, 1000),
            "peel_tension_ma": max(0, int(p.get("tension_ma", 35) or 0)),
            "peel_fallback_ma": self._limit_ma(p["target_ma"], "motion.peel.target_ma"),
            "peel_unloaded_min_ma": int(p.get("unloaded_min_ma", 0) or 0),
            "peel_unloaded_max_ma": int(p.get("unloaded_max_ma", 0) or 0),
            "peel_ff_kv": int(p.get("ff_kv", 24)),
            "peel_kp": int(p["kp"]),
            "peel_ki": self._ki(p["ki"]),
            "peel_stall_ma": self._limit_ma(p["stall_ma"], "motion.peel.stall_ma"),
            "peel_stall_ms": int(p["stall_ms"]),
            "peel_post_ms": int(p["post_ms"]),
            "film_min_tension_ma": int(p.get("film_min_tension_ma", 12)),
            "film_check_ticks": self._ticks(p.get("film_check_mm", 2.0)),
            "fault_on_missing_film": 1 if p.get("fault_on_missing_film", False) else 0,
        }

    def _slip_fields(self):
        """Output-encoder slip check: both 0 (off) without an output encoder."""
        if not self.use_output_encoder or self.motor_ticks_per_010mm <= 0:
            return {"mot_to_out_q10": 0, "max_slip_ticks": 0}
        max_slip_mm = float(self.config.get("motion.max_slip_mm") or 0.0)
        return {
            "mot_to_out_q10": int(self.output_ticks_per_010mm * 1024.0 / self.motor_ticks_per_010mm + 0.5),
            "max_slip_ticks": self._ticks(max_slip_mm) if max_slip_mm > 0 else 0,
        }

    def _profile_fields(self):
        profiles = self.config.require("motion.profiles")
        self.profile_names = tuple(sorted(profiles))
        fields = {}
        for i in range(MAX_PROFILES):
            v_pct = a_pct = 100
            if i < len(self.profile_names):
                profile = profiles[self.profile_names[i]]
                v_pct = int(profile["v_pct"])
                a_pct = int(profile["accel_pct"])
            fields["prof_v{}".format(i)] = v_pct * 10
            fields["prof_a{}".format(i)] = a_pct * 10
        return fields

    def _peel_baseline(self, duty_permille):
        cfg = self.engine_config
        return peel_baseline_ma(cfg.peel_unloaded_min_ma, cfg.peel_unloaded_max_ma,
                                clamp(int(duty_permille), 0, 1000))

    # Settings other modules read back, as the engine is using them.

    @property
    def peel_unloaded_min_ma(self):
        return self.engine_config.peel_unloaded_min_ma

    @property
    def peel_unloaded_max_ma(self):
        return self.engine_config.peel_unloaded_max_ma

    def _push_config(self):
        if self._sim is not None:
            self._sim.configure(self.engine_config, self.max_ma)
        elif self._c_mod is not None:
            self._c_mod.configure(tuple(self.engine_config))

    def load_config(self):
        """Reload motion config from SysConfig while drive and peel are idle."""
        if self.busy():
            raise RuntimeError("motion is busy")
        self._build_engine_config()
        if self.started:
            self._push_config()

    def reconfigure_output_encoder(self):
        """Apply changed hardware.output_encoder settings, restarting Core 1 if it is running."""
        restart = self.use_core1 and self.alive()
        if restart:
            self.shutdown()
        self.output_encoder.reconfigure()
        self.load_config()
        if restart:
            self.start()

    def sync_hw_flags(self):
        """Push updated motor/encoder invert flags live into Core 1."""
        if self._c_mod is not None and self.started:
            out_sign = self.output_encoder.sign if self.output_encoder is not None else 1
            self._c_mod.set_hw_flags(
                1 if self.motors.drive.invert else 0,
                1 if self.motors.peel.invert else 0,
                self.encoder.sign,
                out_sign,
            )
        elif self._sim is not None:
            self._sim.sync_signs()

    def profile_index(self, name):
        try:
            return self.profile_names.index(name)
        except ValueError:
            return self.profile_names.index("normal") if "normal" in self.profile_names else 0

    # ------------------------------------------------------------------ lifecycle

    def start(self):
        if self._c_mod is not None:
            self._start_core1()
        else:
            self._start_sim()
        self.started = True

    def _start_core1(self):
        self._build_engine_config()
        self.motors.bind_c_engine(self._c_mod)
        if self.sensors is not None:
            self.sensors.bind_c_engine(self._c_mod)
        self.encoder.core1_owner = True
        if self.output_encoder is not None:
            self.output_encoder.bind_c_engine(self._c_mod)
        self._push_config()
        self._c_mod.init(self._hardware_config())
        self._hb_ms = time.ticks_ms()
        self._log.info("Motion engine active: Core 1 SRAM @ %d Hz (PWM-DMA current sense)", self.loop_hz)

    def _hardware_config(self):
        """Pin, scale and limit tuple in the order _feeder_motion.init() reads it."""
        c = self.config
        drive = self.motors.drive
        peel = self.motors.peel
        out = self.output_encoder
        vref = c.require("hardware.monitoring.vref")
        uv_per_a = c.require("hardware.motors.imon_ohms") * c.require("hardware.motors.imon_ua_per_a")
        return (
            int(c.require("hardware.motors.pwm_hz")),
            self.loop_hz,
            int(drive.pin_in1),
            int(drive.pin_in2),
            1 if drive.invert else 0,
            int(peel.pin_in1),
            int(peel.pin_in2),
            1 if peel.invert else 0,
            int(self.encoder.pio),
            0,                                                          # drive encoder state machine
            int(self.encoder.sign),
            1 if self.use_output_encoder else 0,
            int(out.pio) if out is not None else 2,
            0,                                                          # output encoder state machine
            int(out.sign) if out is not None else 1,
            int(out.max_bad_frames) if out is not None else 3,
            int(vref * 1e9 / uv_per_a * 10 + 0.5),                     # full-scale motor current, 0.1 mA
            int(vref * c.require("hardware.monitoring.v10.scale") * 1000 + 0.5),    # full-scale mV
            int(vref * c.require("hardware.monitoring.vdc.scale") * 1000 + 0.5),    # full-scale mV
            self.max_ma,
            int(c.require("hardware.monitoring.imon_peel_pin")),
            int(c.require("hardware.monitoring.imon_drive_pin")),
            int(c.require("hardware.monitoring.v10.pin")),
            int(c.require("hardware.monitoring.vdc.pin")),
        )

    def _start_sim(self):
        if sys.platform == "rp2":
            raise RuntimeError("firmware built without the _feeder_motion module")
        # Python can't step at LOOP_HZ: run at the app tick rate.
        self._sim_hz = max(1, 1000 // max(1, int(self.config.get("app.loop_ms", 10) or 10)))
        self._build_engine_config()
        self._sim = SimEngine(self.motors, self.encoder, self.sensors, self.output_encoder, self.loop_hz)
        self._sim_last_us = time.ticks_us()
        self._push_config()
        self._log.warning("Motion engine running in host simulation mode @ %d Hz", self.loop_hz)

    def shutdown(self):
        if self._c_mod is not None:
            self._c_mod.deinit()
            self.motors.unbind_c_engine()
            if self.sensors is not None:
                self.sensors.unbind_c_engine()
            self.encoder.core1_owner = False
            if self.output_encoder is not None:
                self.output_encoder.unbind_c_engine()
        elif self._sim is not None:
            self.motors.all_off()
        self.started = False

    # ------------------------------------------------------------------ snapshot & loop

    def _poll(self):
        if self._c_mod is not None and self.started:
            self._c_mod.read_status(self._status_buf)
            if hasattr(self.encoder, "_cache"):
                self.encoder._cache[0] = self._status_buf[S_MOT_POS] * self.encoder.sign
        elif self._sim is not None:
            self._sim.fill_status(self._status_buf)
        if self._result_override:
            self._status_buf[S_RESULT] = self._result_override
        return self._status_buf

    def update(self):
        """Core 0 supervision: check Core 1 heartbeat, or step host simulator."""
        if self._sim is not None:
            # Gate to the sim rate: wait() and calibration call update() far more often than
            # the app tick, and every step advances the trajectory by one 1/loop_hz period.
            now_us = time.ticks_us()
            if time.ticks_diff(now_us, self._sim_last_us) < self._sim.period_us:
                return
            self._sim_last_us = now_us
            self._sim.step()
            self._poll()
            return
        if self._c_mod is None or not self.started:
            return
        buf = self._poll()
        if not buf[S_RUNNING]:
            return
        now = time.ticks_ms()
        hb = buf[S_HEART]
        if hb != self._hb_seen:
            self._hb_seen = hb
            self._hb_ms = now
        elif time.ticks_diff(now, self._hb_ms) >= self.watchdog_ms:
            # all_off() resets a hung Core 1 and clears S_RUNNING, so this fires once per loss.
            self._log.error("Core 1 motion heartbeat lost for %d ms", time.ticks_diff(now, self._hb_ms))
            self._c_mod.all_off()
            self.faults += 1
            self._hb_ms = now

    # ------------------------------------------------------------------ leases & commands

    def acquire_lease(self, owner):
        if self._lease_owner is not None and self._lease_owner != owner:
            return False
        if self.moving():
            return False
        self._lease_owner = owner
        return True

    def release_lease(self, owner=None):
        if owner is None or self._lease_owner == owner:
            self._lease_owner = None

    @property
    def lease_owner(self):
        return self._lease_owner

    def _send(self, cmd, a0=0, a1=0):
        self._result_override = 0
        if self._c_mod is not None and self.started:
            ok = bool(self._c_mod.command(cmd, int(a0), int(a1)))
            self._poll()
            return ok
        if self._sim is not None:
            ok = bool(self._sim.command(cmd, int(a0), int(a1)))
            self._sim.fill_status(self._status_buf)
            return ok
        return False

    def supply_ok(self):
        min_mv = self.engine_config.min_motor_mv
        return min_mv <= 0 or self.sensors is None or self.sensors.v10_mv() >= min_mv

    def _refuse_undervoltage(self):
        """True (and latch the result) when the motor rail is too low to start anything."""
        if self.supply_ok():
            return False
        self._result_override = R_UNDERVOLTAGE
        self._status_buf[S_RESULT] = R_UNDERVOLTAGE
        return True

    def feed(self, ticks, profile=None):
        buf = self._poll()
        if buf[S_STATE] != IDLE or not self.alive():
            return False
        if self._refuse_undervoltage():
            return False
        idx = self.profile_index(profile if profile is not None else self.config.require("app.profile"))
        return self._send(CMD_FEED, int(ticks), idx)

    def feed_mm(self, mm, profile=None):
        return self.feed(self.mm_to_ticks(mm), profile)

    def free_run(self, pct):
        if not self.alive():
            return False
        if self._refuse_undervoltage():
            return False
        return self._send(CMD_FREERUN, int(pct * 10), 0)

    def stop(self):
        return self._send(CMD_STOP, 0, 0)

    def reseed(self):
        return self._send(CMD_RESEED, 0, 0)

    def zero(self):
        return self._send(CMD_ZERO, 0, 0)

    def peel(self, on, pct=0):
        if on and self._refuse_undervoltage():
            return False
        return self._send(CMD_PEEL, 1 if on else 0, int(pct * 10))

    def wait(self, timeout_ms=15000):
        deadline = time.ticks_add(time.ticks_ms(), timeout_ms)
        while self.moving():
            if self.system is not None:
                self.system.feed_watchdog()
            if self._sim is not None:
                self.update()
            if time.ticks_diff(deadline, time.ticks_ms()) < 0:
                self.stop()
                return R_TIMEOUT
            time.sleep_ms(1)
        return self.result

    async def wait_async(self, timeout_ms=15000):
        deadline = time.ticks_add(time.ticks_ms(), timeout_ms)
        while self.moving():
            if self.system is not None:
                self.system.feed_watchdog()
            if self._sim is not None:
                self.update()
            if time.ticks_diff(deadline, time.ticks_ms()) < 0:
                self.stop()
                return R_TIMEOUT
            await sleep_ms(2)
        return self.result

    # ------------------------------------------------------------------ flight recorder

    def get_trace(self):
        """Return dict with period_us and unpacked list of flight-recorder samples."""
        if self._c_mod is not None and self.started:
            period_us, raw = self._c_mod.get_trace()
        elif self._sim is not None:
            period_us, raw = self._sim.get_trace()
        else:
            return {"period_us": 1000, "samples": []}
        scale = self.ticks_per_010mm * 10.0 if self.ticks_per_010mm > 0 else 1.0
        samples = []
        n = len(raw) // TRACE_SIZE
        for i in range(n):
            t_ms, pos_rel, ref_rel, vel_tps, d_duty, p_duty, d_ma, p_ma = struct.unpack_from(
                TRACE_FMT, raw, i * TRACE_SIZE
            )
            samples.append({
                "t_ms": t_ms,
                "pos": pos_rel,
                "ref": ref_rel,
                "vel_tps": vel_tps,
                "vel_mm_s": round(vel_tps / scale, 2),
                "drive_duty_pct": d_duty / 10.0,
                "peel_duty_pct": p_duty / 10.0,
                "drive_ma": d_ma,
                "peel_ma": p_ma,
            })
        return {"period_us": int(period_us), "samples": samples}

    def analyze_last_move(self):
        """Summarize breakaway, tracking lag, overshoot, currents, and peel tension from trace."""
        tr = self.get_trace()
        samples = tr["samples"]
        if not samples:
            return None
        scale = self.ticks_per_010mm * 10.0 if self.ticks_per_010mm > 0 else 1.0
        um_per_tick = 1000.0 / scale
        t0 = samples[0]["t_ms"]
        breakaway_ms = 0
        max_lag = 0
        final_ref = samples[-1]["ref"]
        max_pos = 0
        d_peak = 0
        d_sum = 0
        p_peak = 0
        p_sum = 0
        p_net_sum = 0
        p_net_cnt = 0
        cruise_v = []
        cruise_pd = []
        for s in samples:
            if breakaway_ms == 0 and abs(s["pos"]) >= 5:
                breakaway_ms = s["t_ms"] - t0
            lag = abs(s["ref"] - s["pos"])
            if lag > max_lag:
                max_lag = lag
            if s["pos"] > max_pos:
                max_pos = s["pos"]
            if s["drive_ma"] > d_peak:
                d_peak = s["drive_ma"]
            d_sum += s["drive_ma"]
            if s["peel_ma"] > p_peak:
                p_peak = s["peel_ma"]
            p_sum += s["peel_ma"]
            if s["peel_duty_pct"] > 0:
                p_net_sum += max(0, s["peel_ma"] - self._peel_baseline(s["peel_duty_pct"] * 10))
                p_net_cnt += 1
            if s["vel_tps"] >= 2000:
                cruise_v.append(s["vel_tps"])
                cruise_pd.append(s["peel_duty_pct"])
        n = len(samples)
        buf = self._poll()
        ov_ticks = max(0, max_pos - final_ref) if final_ref > 0 else 0
        cruise_tps = (sum(cruise_v) // len(cruise_v)) if cruise_v else 0
        cruise_p_pct = round(sum(cruise_pd) / len(cruise_pd), 1) if cruise_pd else 0.0
        return {
            "samples": n,
            "period_us": tr["period_us"],
            "duration_ms": samples[-1]["t_ms"] - t0,
            "breakaway_ms": breakaway_ms,
            "max_lag_um": round(max_lag * um_per_tick, 1),
            "overshoot_um": round(ov_ticks * um_per_tick, 1),
            "final_err_um": round(buf[S_LAST_ERR] * um_per_tick, 1),
            "drive_peak_ma": d_peak,
            "drive_avg_ma": d_sum // n,
            "peel_peak_ma": p_peak,
            "peel_avg_ma": p_sum // n,
            "peel_net_avg_ma": (p_net_sum // p_net_cnt) if p_net_cnt > 0 else 0,
            "cruise_vel_tps": cruise_tps,
            "cruise_vel_mm_s": round(cruise_tps / scale, 2),
            "cruise_peel_duty_pct": cruise_p_pct,
            "film_ok": bool(buf[S_FILM_OK]),
        }

    # ------------------------------------------------------------------ status properties

    def alive(self):
        if self._sim is not None:
            return self.started
        return bool(self._poll()[S_RUNNING])

    def busy(self):
        buf = self._poll()
        return buf[S_STATE] != IDLE or buf[S_PEEL_STATE] in (PEEL_RUN, PEEL_POST, PEEL_MANUAL)

    def moving(self):
        return self._poll()[S_STATE] != IDLE

    @property
    def state_code(self):
        return self._poll()[S_STATE]

    @property
    def result(self):
        return self._poll()[S_RESULT]

    @property
    def position(self):
        return self._poll()[S_POS]

    @property
    def target(self):
        return self._poll()[S_TARGET]

    @property
    def last_error_ticks(self):
        return self._poll()[S_LAST_ERR]

    @property
    def vel_tps(self):
        return self._poll()[S_VEL_TPS]

    @property
    def drive_ma(self):
        return self._poll()[S_DRV_MA]

    @property
    def peel_ma(self):
        return self._poll()[S_PEEL_MA]

    @property
    def film_ok(self):
        return bool(self._poll()[S_FILM_OK])

    def mm_to_ticks(self, mm):
        return int(round(mm * 10 * self.ticks_per_010mm))

    def expected_time_ms(self, ticks):
        dist = abs(ticks)
        if self.use_output_encoder and self.ticks_per_010mm > 0:
            dist = int(dist * 22.546 / self.ticks_per_010mm)
        return min(65535, 200 + dist // 2 + self.engine_config.peel_post_ms)

    def get_status(self):
        buf = self._poll()
        scale = self.ticks_per_010mm * 10.0 if self.ticks_per_010mm > 0 else 1.0
        p_duty = buf[S_PEEL_DUTY]
        cfg = self.engine_config
        baseline = self._peel_baseline(p_duty)
        return {
            "state": STATE_NAMES[buf[S_STATE]],
            "result": RESULT_NAMES[buf[S_RESULT]],
            "position": buf[S_POS],
            "motor_position": buf[S_MOT_POS],
            "target": buf[S_TARGET],
            "x_ref": buf[S_X_REF],
            "vel_tps": buf[S_VEL_TPS],
            "vel_mm_s": round(buf[S_VEL_TPS] / scale, 2),
            "last_error_ticks": buf[S_LAST_ERR],
            "last_error_um": round(buf[S_LAST_ERR] * 1000.0 / scale, 1),
            "voltage_comp": bool(cfg.vcomp_en),
            "supply_ok": self.supply_ok(),
            "feedback": "output_encoder" if self.use_output_encoder else "motor_encoder",
            "encoder_ok": bool(buf[S_ENC_OK]),
            "drive_duty_pct": buf[S_DRV_DUTY] / 10.0,
            "peel_duty_pct": p_duty / 10.0,
            "drive_ma": buf[S_DRV_MA],
            "drive_unloaded_max_ma": self.drive_unloaded_max_ma,
            "peel_ma": buf[S_PEEL_MA],
            "peel_unloaded_min_ma": self.peel_unloaded_min_ma,
            "peel_unloaded_max_ma": self.peel_unloaded_max_ma,
            "peel_tension_ma": max(0, buf[S_PEEL_MA] - (baseline if p_duty > 0 else 0)),
            "peel_target_ma": peel_target_ma(cfg, baseline, self.max_ma) if cfg.peel_torque else 0,
            "peel_mode": "torque" if cfg.peel_torque else "speed",
            "peel": PEEL_NAMES[buf[S_PEEL_STATE]],
            "film_ok": bool(buf[S_FILM_OK]),
            "film_warnings": buf[S_FILM_WARNS],
            "trace_samples": buf[S_TRACE_CNT],
            "moves": buf[S_MOVES],
            "core": 1 if (self._c_mod is not None and buf[S_RUNNING]) else 0,
            "engine": "sram_c" if self._c_mod is not None else "sim",
            "loop_hz": self.loop_hz,
            "lease": self._lease_owner or "none",
            "overruns": buf[S_OVERRUNS],
            "max_loop_us": buf[S_MAX_LOOP_US],
            "faults": self.faults,
        }

    def __repr__(self):
        s = self.get_status()
        return "<Motion: {} ({}) pos={} target={} peel={} {}@{}Hz>".format(
            s["state"], s["result"], s["position"], s["target"], s["peel"],
            s["engine"], s["loop_hz"])

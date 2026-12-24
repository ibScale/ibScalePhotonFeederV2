# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# motion_sim.py - Python mirror of the Core 1 engine in cmodules/feeder_motion/feeder_motion.c.
#
# Motion uses it when _feeder_motion is absent (host tests, desktop MicroPython), never on the board.
# Names, order and integer math follow the C, so the two can be read side by side. At 5 kHz it
# produces the same state as the C on every tick; tests/test_engine_parity.py checks that. Change
# both together.
#
# Under Motion it runs at the app tick rate instead of 5 kHz, so times counted in control ticks
# are derived from loop_hz here where the C uses constants.

import struct
import time

from .motion_defs import (
    APPROACH, BACKOFF, CMD_ALL_OFF, CMD_FEED, CMD_FREERUN, CMD_PEEL, CMD_RESEED, CMD_SET_FLAGS,
    CMD_STOP, CMD_ZERO, FREERUN, IDLE, MAX_PROFILES, PEEL_JAMMED, PEEL_MANUAL, PEEL_OFF, PEEL_POST,
    PEEL_RUN, R_ENCODER_FAULT, R_NONE, R_OVERCURRENT, R_OVERSHOT, R_PEEL_FILM, R_PEEL_JAM,
    R_REACHED, R_SLIP, R_STALLED, R_STOPPED, R_TIMEOUT, R_UNDERVOLTAGE, S_DRV_DUTY, S_DRV_MA,
    S_ENC_OK, S_FILM_OK, S_FILM_WARNS, S_HEART, S_LAST_ERR, S_MAX_LOOP_US, S_MOT_POS, S_MOVES,
    S_OVERRUNS, S_PEEL_DUTY, S_PEEL_MA, S_PEEL_STATE, S_POS, S_RESULT, S_RUNNING, S_STATE,
    S_TARGET, S_TEMP_Q4, S_TRACE_CNT, S_V10_MV, S_V_REF, S_VDC_MV, S_VEL_TPS, S_X_REF, SETTLE,
    TRACE_CAP, TRACE_FMT, TRACE_SIZE, cdiv, clamp, is_success, peel_baseline_ma, peel_target_ma,
)

_VEL_WINDOW_US = 180            # Shortest time a speed estimate may span
_UV_DEBOUNCE_MS = 20
_FILM_SPINUP_MS = 30
_FILM_MIN_MS = 15
_CAP_RECOVERY_PER_S = 125000    # Current-foldback recovery: 25 permille per tick at 5 kHz
_I_ACC_LIMIT = 250 << 8


def _isqrt(n):
    """floor(sqrt(n)) in integer math, as fm_isqrt32() does (MicroPython has no math.isqrt)."""
    if n == 0:
        return 0
    x = 2
    t = n
    while t > 3:
        t >>= 2
        x <<= 1
    y = (x + n // x) >> 1
    while y < x:
        x = y
        y = (x + n // x) >> 1
    return x


class SimEngine:
    """Same commands, state machine and control laws as the C engine, on the HAL objects."""

    def __init__(self, motors, encoder, sensors=None, output_encoder=None, loop_hz=5000):
        self.motors = motors
        self.encoder = encoder
        self.sensors = sensors
        self.output_encoder = output_encoder
        self.cfg = None
        self.prof_v = ()
        self.prof_a = ()
        self.max_ma = 400
        self.loop_hz = loop_hz
        self.period_us = max(100, 1_000_000 // max(1, loop_hz))
        self._film_spinup_ticks = max(1, _FILM_SPINUP_MS * loop_hz // 1000)
        self._film_min_ticks = max(1, _FILM_MIN_MS * loop_hz // 1000)
        self._cap_step = max(1, _CAP_RECOVERY_PER_S // loop_hz)

        # Encoder and velocity
        self.pos = 0
        self.mot_pos = 0
        self.mot_offset = 0
        self.out_offset = 0
        self.enc_ok = 1
        self.vel_tps = 0
        self.last_edge_pos = 0
        self.last_edge_us = 0
        self._enc_sign = encoder.sign
        self._out_sign = output_encoder.sign if output_encoder is not None else 1

        # Sensors
        self.drive_ma = 0
        self.peel_ma = 0
        self.v10_mv = 9850
        self.vdc_mv = 24000

        # Drive servo and trajectory
        self.state = IDLE
        self.result = R_NONE
        self.target = 0
        self.commanded = 0
        self.last_err = 0
        self.moves = 0
        self.move_start_ms = 0
        self.move_dist_ticks = 0
        self.last_move_fwd = False
        self.seg_start_pos = 0
        self.seg_start_mot = 0
        self.seg_target = 0
        self.seg_vmax_tps = 0
        self.seg_a_tps2 = 0
        self.seg_d_tps2 = 0
        self.seg_dv_acc = 1
        self.seg_dv_dec = 1
        self.total_sub = 0          # Segment length in sub-ticks (ticks * loop_hz)
        self.dx_ref_sub = 0         # Integrated reference distance in sub-ticks
        self.x_ref = 0
        self.v_ref = 0
        self.a_ref = 0
        self.i_acc = 0
        self.duty_cap = 0
        self.drive_duty = 0
        self.freerun_duty = 0
        self.settled_cnt = 0
        self.progress_pos = 0
        self.progress_ms = 0
        self.drive_over = False
        self.drive_over_ms = 0
        self.uv_active = False
        self.uv_ms = 0
        self.coast_hold = False

        # Peel
        self.peel_state = PEEL_OFF
        self.peel_duty = 0
        self.peel_until_ms = 0
        self.peel_acc = 0
        self.peel_warm_acc = 180000
        self.peel_manual_d = 0
        self.peel_over = False
        self.peel_over_ms = 0
        self.peel_run_ticks = 0
        self.peel_taut_ticks = 0
        self.peel_check_armed = False
        self.last_film_ok = 1
        self.film_warn_count = 0

        # Heartbeat and flight recorder
        self.heart = 0
        self.trace_buf = bytearray()
        self.trace_count = 0
        self.trace_stride = 0
        self.trace_tick = 0
        self.trace_origin_pos = 0
        self.trace_start_ms = 0

        # Start at position 0 wherever the encoders are now.
        self.mot_offset = encoder.sample()
        self.last_edge_pos = self.mot_offset
        if self._output_enabled():
            self.out_offset = output_encoder.sample()

    # ------------------------------------------------------------------ interface used by Motion

    def configure(self, cfg, max_ma):
        """Apply an EngineConfig."""
        self.cfg = cfg
        self.max_ma = int(max_ma)
        self.prof_v = (cfg.prof_v0, cfg.prof_v1, cfg.prof_v2, cfg.prof_v3)
        self.prof_a = (cfg.prof_a0, cfg.prof_a1, cfg.prof_a2, cfg.prof_a3)

    def command(self, cmd, a0=0, a1=0, now_us=None, now_ms=None):
        """Run one CMD_* immediately (the C engine picks it up on its next tick)."""
        now_us, now_ms = self._now(now_us, now_ms)
        self._sample_position(now_us)
        if cmd == CMD_FEED:
            self._cmd_feed(a0, a1, now_ms)
        elif cmd == CMD_STOP:
            self._cmd_stop()
        elif cmd == CMD_FREERUN:
            self._cmd_freerun(a0, now_ms)
        elif cmd == CMD_RESEED:
            self.commanded = self.pos
            self.target = self.pos
        elif cmd == CMD_ZERO:
            self._zero_position()
        elif cmd == CMD_PEEL:
            self._cmd_peel(a0, a1, now_ms)
        elif cmd == CMD_SET_FLAGS:
            self.sync_signs()
        elif cmd == CMD_ALL_OFF:
            self._cmd_all_off()
        return True

    def step(self, now_us=None, now_ms=None):
        """One control tick, in the order of fm_step_5khz()."""
        now_us, now_ms = self._now(now_us, now_ms)
        self.heart = (self.heart + 1) & 0x0FFFFFFF
        self._sample_sensors()
        self._sample_position(now_us)
        if self._undervoltage_trip(now_ms):
            return
        if not (self._output_encoder_trip(now_ms) or self._drive_trip(now_ms)):
            self._drive_step(now_ms)
        self._peel_step(now_ms)
        self._trace_record(now_ms)

    def sync_signs(self):
        """Re-anchor offsets after an encoder sign change so the reported position doesn't jump."""
        sign = 1 if self.encoder.sign >= 0 else -1
        if sign != self._enc_sign:
            self._enc_sign = sign
            raw = self.encoder.sample()
            self.mot_offset = raw - self.mot_pos
            self.last_edge_pos = raw
            self.vel_tps = 0
        if self.output_encoder is not None:
            sign = 1 if self.output_encoder.sign >= 0 else -1
            if sign != self._out_sign:
                self._out_sign = sign
                if self.output_encoder.enabled:
                    self.out_offset = self.output_encoder.sample() - self.pos

    def fill_status(self, buf):
        buf[S_STATE] = self.state
        buf[S_RESULT] = self.result
        buf[S_POS] = self.pos
        buf[S_TARGET] = self.commanded
        buf[S_MOT_POS] = self.mot_pos
        buf[S_ENC_OK] = self.enc_ok
        buf[S_LAST_ERR] = self.last_err
        buf[S_VEL_TPS] = self.vel_tps
        buf[S_X_REF] = self.x_ref
        buf[S_V_REF] = self.v_ref
        buf[S_DRV_DUTY] = self.drive_duty
        buf[S_PEEL_DUTY] = self.peel_duty
        buf[S_PEEL_STATE] = self.peel_state
        buf[S_DRV_MA] = self.drive_ma
        buf[S_PEEL_MA] = self.peel_ma
        buf[S_V10_MV] = self.v10_mv
        buf[S_VDC_MV] = self.vdc_mv
        buf[S_TEMP_Q4] = 0
        buf[S_MOVES] = self.moves
        buf[S_MAX_LOOP_US] = 0
        buf[S_OVERRUNS] = 0
        buf[S_HEART] = self.heart
        buf[S_FILM_OK] = self.last_film_ok
        buf[S_FILM_WARNS] = self.film_warn_count
        buf[S_RUNNING] = 1
        buf[S_TRACE_CNT] = self.trace_count

    def get_trace(self):
        return self.trace_stride * self.period_us, bytes(self.trace_buf)

    # ------------------------------------------------------------------ inputs

    @staticmethod
    def _now(now_us, now_ms):
        return (time.ticks_us() if now_us is None else now_us,
                time.ticks_ms() if now_ms is None else now_ms)

    def _output_enabled(self):
        return self.output_encoder is not None and self.output_encoder.enabled

    def _sample_sensors(self):
        if self.sensors is not None:
            self.drive_ma = int(self.sensors.current_ma(2))
            self.peel_ma = int(self.sensors.current_ma(3))
            self.v10_mv = int(self.sensors.v10_mv())
            self.vdc_mv = int(round(self.sensors.read_vdc() * 1000))

    def _sample_position(self, now_us):
        raw = self.encoder.sample()
        dp = raw - self.last_edge_pos
        dt_us = time.ticks_diff(now_us, self.last_edge_us)
        if dp != 0 and dt_us >= _VEL_WINDOW_US:
            if dt_us < 250000 and -1000 < dp < 1000:
                self.vel_tps += (cdiv(dp * 1_000_000, dt_us) - self.vel_tps) >> 2
            self.last_edge_pos = raw
            self.last_edge_us = now_us
        # With no edge for a while, the speed can't be more than one tick per idle time.
        idle_us = time.ticks_diff(now_us, self.last_edge_us)
        if idle_us > 1500 and self.vel_tps != 0:
            bound = 0 if idle_us > 250000 else 1_000_000 // idle_us
            if abs(self.vel_tps) > bound:
                if bound <= 35:
                    bound = 0
                self.vel_tps = bound if self.vel_tps > 0 else -bound
        self.mot_pos = raw - self.mot_offset
        if self._output_enabled():
            self.pos = self.output_encoder.sample() - self.out_offset
            self.enc_ok = 1 if self.output_encoder.is_healthy() else 0
        else:
            self.pos = self.mot_pos
            self.enc_ok = 1

    def _zero_position(self):
        self.mot_offset += self.mot_pos
        self.out_offset += self.pos
        self.pos = 0
        self.mot_pos = 0
        self.commanded = 0
        self.target = 0
        self.x_ref = 0

    # ------------------------------------------------------------------ commands

    def _cmd_feed(self, ticks, profile, now_ms):
        cfg = self.cfg
        pos = self.pos
        self.coast_hold = False
        if not 0 <= profile < MAX_PROFILES:
            profile = 0
        vmax = max(cfg.v_land_tps, cfg.v_max_tps * self.prof_v[profile] // 1000)
        atps = max(1000, cfg.a_tps2 * self.prof_a[profile] // 1000)
        dtps = max(1000, cfg.d_tps2 * self.prof_a[profile] // 1000)
        self.commanded += ticks
        self.target = self.commanded
        self.result = R_NONE
        self.move_start_ms = now_ms
        self.move_dist_ticks = abs(ticks)
        self.progress_pos = pos
        self.progress_ms = now_ms
        self.drive_over = False
        self.last_move_fwd = ticks > 0 and self.target > pos
        self.moves += 1
        self._trace_reset(now_ms, pos)
        if self.target < pos - cfg.tol_ticks:
            self.state = BACKOFF
            self._begin_segment(self.target - cfg.takeup_ticks, vmax, atps, dtps)
        else:
            self.state = APPROACH
            self._begin_segment(self.target, vmax, atps, dtps)
        if self.last_move_fwd and cfg.peel_en and self.peel_state != PEEL_MANUAL:
            self.peel_check_armed = self.move_dist_ticks >= cfg.film_check_ticks
            self._peel_start(now_ms, PEEL_RUN)
        elif self.peel_state in (PEEL_RUN, PEEL_POST):
            self.peel_check_armed = False
            self._peel_stop()

    def _cmd_stop(self):
        self.coast_hold = False
        if self.state != IDLE:
            self.result = R_STOPPED
        self.state = IDLE
        self.peel_check_armed = False
        self._peel_stop()
        self._drive_brake()

    def _cmd_freerun(self, duty, now_ms):
        self.coast_hold = False
        self.result = R_NONE
        self.freerun_duty = clamp(duty, -1000, 1000)
        self.move_start_ms = now_ms
        self.progress_pos = self.pos
        self.progress_ms = now_ms
        self.drive_over = False
        self.state = FREERUN
        self.peel_check_armed = False
        if duty > 0 and self.cfg.peel_en and self.peel_state != PEEL_MANUAL:
            self._peel_start(now_ms, PEEL_RUN)
        elif self.peel_state in (PEEL_RUN, PEEL_POST):
            self._peel_stop()

    def _cmd_peel(self, on, duty, now_ms):
        self.coast_hold = False
        self.peel_check_armed = False
        if on:
            self.peel_manual_d = clamp(duty, -1000, 1000)
            self._peel_start(now_ms, PEEL_MANUAL)
        else:
            self._peel_stop()

    def _cmd_all_off(self):
        if self.state != IDLE:
            self.result = R_STOPPED
        self.state = IDLE
        self.coast_hold = True
        self.peel_check_armed = False
        self.peel_state = PEEL_OFF
        self._coast_both()

    # ------------------------------------------------------------------ outputs

    def _drive_set(self, duty):
        self.drive_duty = clamp(duty, -1000, 1000)
        if self.drive_duty == 0:
            self.motors.drive.brake()
        else:
            self.motors.drive.set(self.drive_duty)

    def _drive_brake(self):
        self.drive_duty = 0
        self.motors.drive.brake()

    def _drive_coast(self):
        self.drive_duty = 0
        self.motors.drive.coast()

    def _peel_set(self, duty):
        self.peel_duty = clamp(duty, -1000, 1000)
        if self.peel_duty == 0:
            self.motors.peel.coast()
        else:
            self.motors.peel.set(self.peel_duty)

    def _peel_coast(self):
        self.peel_duty = 0
        self.motors.peel.coast()

    def _coast_both(self):
        self.drive_duty = 0
        self.peel_duty = 0
        self.motors.all_off()

    def _scale_vcomp(self, duty):
        """Scale duty for the measured +10V rail; implausible readings leave it unchanged."""
        if duty == 0 or not self.cfg.vcomp_en or not 3500 <= self.v10_mv <= 15000:
            return duty
        return clamp(cdiv(duty * self.cfg.nom_mv, self.v10_mv), -1000, 1000)

    def _update_duty_cap(self, ceiling):
        """Current foldback: cut the cap in proportion to the excess, recover gradually."""
        excess = self.drive_ma - self.cfg.current_limit_ma
        if excess > 0:
            self.duty_cap = max(0, self.duty_cap - excess * 3)
        elif self.duty_cap < ceiling:
            self.duty_cap = min(ceiling, self.duty_cap + self._cap_step)

    # ------------------------------------------------------------------ safety checks

    def _end_move(self, result, now_ms):
        """Stop the move with result, latch its position error, and settle the peel motor."""
        self.last_err = self.pos - self.target
        self.state = IDLE
        self.result = result
        self._move_done(now_ms)

    def _undervoltage_trip(self, now_ms):
        min_mv = self.cfg.min_motor_mv
        running = self.state != IDLE or self.peel_state in (PEEL_RUN, PEEL_POST, PEEL_MANUAL)
        if min_mv <= 0 or not running or self.v10_mv >= min_mv:
            self.uv_active = False
            return False
        if not self.uv_active:
            self.uv_active = True
            self.uv_ms = now_ms
            return False
        if time.ticks_diff(now_ms, self.uv_ms) < _UV_DEBOUNCE_MS:
            return False
        if self.state not in (IDLE, FREERUN):
            self.last_err = self.pos - self.target
        self.state = IDLE
        self.result = R_UNDERVOLTAGE
        self.peel_check_armed = False
        self.uv_active = False
        self._peel_stop()
        self._coast_both()
        return True

    def _output_encoder_trip(self, now_ms):
        if not self._output_enabled():
            return False
        if not self.enc_ok and self.state != IDLE:
            self._end_move(R_ENCODER_FAULT, now_ms)
            return True
        if self.cfg.max_slip_ticks > 0 and self.state in (APPROACH, BACKOFF):
            expected = (abs(self.mot_pos - self.seg_start_mot) * self.cfg.mot_to_out_q10) >> 10
            if expected - abs(self.pos - self.seg_start_pos) > self.cfg.max_slip_ticks:
                self._end_move(R_SLIP, now_ms)
                return True
        return False

    def _drive_trip(self, now_ms):
        """Timeout, stall and sustained overcurrent."""
        cfg = self.cfg
        if self.state == IDLE:
            return False
        if self.state != FREERUN and time.ticks_diff(now_ms, self.move_start_ms) >= cfg.timeout_ms:
            self._end_move(R_TIMEOUT, now_ms)
            return True
        if self.state == SETTLE:
            return False
        if abs(self.pos - self.progress_pos) >= cfg.stall_eps:
            self.progress_pos = self.pos
            self.progress_ms = now_ms
        elif time.ticks_diff(now_ms, self.progress_ms) >= cfg.stall_ms:
            self._end_move(R_STALLED, now_ms)
            return True
        if cfg.drive_stall_ma <= 0:
            return False
        if self.drive_ma < cfg.drive_stall_ma:
            self.drive_over = False
        elif not self.drive_over:
            self.drive_over = True
            self.drive_over_ms = now_ms
        else:
            still_moving = time.ticks_diff(now_ms, self.progress_ms) < 25
            limit_ms = cfg.drive_stall_ms * (3 if still_moving else 1)
            if time.ticks_diff(now_ms, self.drive_over_ms) >= limit_ms:
                self._end_move(R_OVERCURRENT, now_ms)
                return True
        return False

    # ------------------------------------------------------------------ drive

    def _begin_segment(self, target, vmax, atps, dtps):
        self.seg_start_pos = self.pos
        self.seg_start_mot = self.mot_pos
        self.seg_target = target
        dist = min(abs(target - self.pos), 0x70000000 // self.loop_hz)
        self.total_sub = dist * self.loop_hz
        self.dx_ref_sub = 0
        self.x_ref = self.pos
        self.v_ref = 0
        self.a_ref = 0
        self.seg_vmax_tps = vmax
        self.seg_a_tps2 = atps
        self.seg_d_tps2 = dtps
        self.seg_dv_acc = max(1, atps // self.loop_hz)
        self.seg_dv_dec = max(1, dtps // self.loop_hz)
        self.i_acc = 0
        self.duty_cap = self.cfg.max_duty_d
        self.settled_cnt = 0

    def _drive_step(self, now_ms):
        if self.state == IDLE:
            if self.cfg.idle_brake and not self.coast_hold:
                self._drive_brake()
            else:
                self._drive_coast()
        elif self.state == FREERUN:
            self._freerun_step()
        elif self.state == SETTLE:
            self._settle_step(now_ms)
        else:
            self._advance_trajectory()
            if not self._segment_finished(now_ms):
                self._servo_step()

    def _freerun_step(self):
        u = self._scale_vcomp(self.freerun_duty)
        if self.cfg.current_limit_ma > 0:
            self._update_duty_cap(1000)
            u = clamp(u, -self.duty_cap, self.duty_cap)
        self._drive_set(u)

    def _braking_speed(self, rem_sub):
        """Highest speed that can still stop in rem_sub, with a floor that prevents stalling short."""
        cfg = self.cfg
        decel = self.seg_d_tps2
        rem_ticks = rem_sub // self.loop_hz
        if decel > 0 and rem_ticks > 0x7FFFFFFF // decel:
            v = self.seg_vmax_tps
        else:
            v = _isqrt(2 * decel * rem_ticks)
        land_zone = cfg.tol_ticks * 2
        if 0 < land_zone and rem_ticks <= land_zone:
            denom = land_zone * self.loop_hz
            ratio_q12 = rem_sub // (denom >> 12) if denom >= 4096 else (rem_sub << 12) // denom
            ratio_q12 = min(ratio_q12, 4096)
            if cfg.v_land_tps <= 0x7FFFF:
                floor = (cfg.v_land_tps * ratio_q12) >> 12
            else:
                floor = (cfg.v_land_tps >> 12) * ratio_q12
            v = max(v, floor, 250)
        return min(v, self.seg_vmax_tps)

    def _advance_trajectory(self):
        rem_sub = self.total_sub - self.dx_ref_sub
        if rem_sub <= 0:
            self.v_ref = 0
            self.a_ref = 0
        else:
            v_cmd = self._braking_speed(rem_sub)
            if self.v_ref < v_cmd:
                self.v_ref = min(v_cmd, self.v_ref + self.seg_dv_acc)
                self.a_ref = self.seg_a_tps2
            elif self.v_ref > v_cmd:
                self.v_ref = max(v_cmd, self.v_ref - self.seg_dv_dec)
                self.a_ref = -self.seg_d_tps2
            else:
                self.a_ref = 0
            self.dx_ref_sub += self.v_ref
            if self.dx_ref_sub >= self.total_sub:
                self.dx_ref_sub = self.total_sub
                self.v_ref = 0
                self.a_ref = 0
        dx = self.dx_ref_sub // self.loop_hz
        self.x_ref = self.seg_start_pos + (dx if self.state == APPROACH else -dx)

    def _segment_finished(self, now_ms):
        """Handle the end of a BACKOFF or APPROACH segment. True if this tick needs no servo."""
        cfg = self.cfg
        if self.dx_ref_sub < self.total_sub:
            return False
        if self.state == BACKOFF:
            if self.pos > self.seg_target + cfg.tol_ticks:
                return False
            self.state = APPROACH
            self._begin_segment(self.target, self.seg_vmax_tps, self.seg_a_tps2, self.seg_d_tps2)
            self._drive_brake()
            return True
        err = self.pos - self.target
        if err > cfg.tol_ticks:
            self._end_move(R_OVERSHOT, now_ms)
            return True
        if abs(err) <= cfg.tol_ticks and abs(self.vel_tps) <= cfg.settle_vel_tps:
            self.state = SETTLE
            self.settled_cnt = 1
            self._drive_brake()
            return True
        return False

    def _servo_step(self):
        """Feedforward plus PID, computed positive in the direction of the segment."""
        cfg = self.cfg
        direction = 1 if self.state == APPROACH else -1
        pos_err = (self.x_ref - self.pos) * direction
        vel_err = self.v_ref - self.vel_tps * direction
        u = 0
        if self.v_ref > 0 or pos_err > 2:
            u = cfg.ff_static_d if abs(self.vel_tps) < 120 else cfg.ff_coulomb_d
            u += cfg.ff_kv * self.v_ref // 1000
            u += cdiv(cfg.ff_ka * cdiv(self.a_ref, 1000), 100)
        limit_ma = cfg.current_limit_ma
        if limit_ma == 0 or self.drive_ma < limit_ma:
            self.i_acc = clamp(self.i_acc + cfg.ki * pos_err, -_I_ACC_LIMIT, _I_ACC_LIMIT)
        u += cfg.kp * pos_err + (self.i_acc >> 8) + cdiv(cfg.kv * vel_err, 1000)
        u = self._scale_vcomp(max(0, u))        # never reverse into the gear lash
        if limit_ma > 0:
            self._update_duty_cap(cfg.max_duty_d)
            u = min(u, self.duty_cap)
        else:
            u = min(u, cfg.max_duty_d)
        self._drive_set(direction * u)

    def _settle_step(self, now_ms):
        self._drive_brake()
        cfg = self.cfg
        err = self.pos - self.target
        if err > cfg.tol_ticks:
            self._end_move(R_OVERSHOT, now_ms)
        elif err < -cfg.tol_ticks:
            # Drifted back short: approach again at landing speed.
            self.state = APPROACH
            self._begin_segment(self.target, cfg.v_land_tps, self.seg_a_tps2, self.seg_d_tps2)
        else:
            self.settled_cnt += 1
            if self.settled_cnt >= cfg.settle_ticks:
                self._end_move(R_REACHED, now_ms)

    def _move_done(self, now_ms):
        """Brake, update the peel warm start, and hold film tension after a good forward feed."""
        self._drive_brake()
        if self.peel_state != PEEL_RUN:
            return
        cfg = self.cfg
        ok = is_success(self.result)
        if ok and cfg.peel_torque:
            limit = min(350000, (cfg.peel_max_d - cfg.peel_min_d) * 1000)
            self.peel_warm_acc = (self.peel_warm_acc + clamp(self.peel_acc, 0, limit)) >> 1
        if not ok or cfg.peel_post_ms <= 0:
            self._finish_film_check()
            self._peel_stop()
            return
        # Judge the film now if there is enough data, so the result is ready when state goes idle.
        if (self.peel_taut_ticks >= self._film_min_ticks
                or self.peel_run_ticks >= self._film_spinup_ticks + self._film_min_ticks):
            self._finish_film_check()
        if is_success(self.result):
            self.peel_state = PEEL_POST
            self.peel_until_ms = time.ticks_add(now_ms, cfg.peel_post_ms)
        else:
            self._peel_stop()

    # ------------------------------------------------------------------ peel

    def _peel_start(self, now_ms, state):
        self.peel_state = state
        self.peel_over = False
        self.peel_over_ms = now_ms
        self.peel_run_ticks = 0
        self.peel_taut_ticks = 0
        if self.cfg.peel_torque:
            limit = (self.cfg.peel_max_d - self.cfg.peel_min_d) * 1000
            self.peel_acc = clamp(self.peel_warm_acc, -200000, limit)
        else:
            self.peel_acc = 0

    def _peel_stop(self):
        if self.peel_state != PEEL_JAMMED:
            self.peel_state = PEEL_OFF
        self._peel_coast()

    def _finish_film_check(self):
        if not self.peel_check_armed:
            return
        self.peel_check_armed = False
        self.last_film_ok = 1
        if (self.cfg.peel_unloaded_max_ma > 0 and self.cfg.peel_torque
                and self.peel_taut_ticks < self._film_min_ticks):
            self.last_film_ok = 0
            self.film_warn_count += 1
            if self.cfg.fault_on_missing_film and is_success(self.result):
                self.result = R_PEEL_FILM

    def _peel_step(self, now_ms):
        if self.peel_state in (PEEL_OFF, PEEL_JAMMED):
            if self.peel_duty != 0:
                self._peel_coast()
        elif self.peel_state == PEEL_POST and time.ticks_diff(now_ms, self.peel_until_ms) >= 0:
            self._finish_film_check()
            self._peel_stop()
        elif self._peel_jam_trip(now_ms):
            pass
        elif self.peel_state == PEEL_MANUAL and self.peel_manual_d != 0:
            self._peel_set(self.peel_manual_d)
        elif not self.cfg.peel_torque:
            self._peel_set(self._scale_vcomp(self.cfg.peel_duty_d))
        else:
            self._peel_tension_step()

    def _peel_jam_trip(self, now_ms):
        cfg = self.cfg
        if cfg.peel_stall_ma <= 0:
            return False
        if self.peel_ma < cfg.peel_stall_ma:
            self.peel_over = False
            return False
        if not self.peel_over:
            self.peel_over = True
            self.peel_over_ms = now_ms
            return False
        if time.ticks_diff(now_ms, self.peel_over_ms) < cfg.peel_stall_ms:
            return False
        self.peel_state = PEEL_JAMMED
        self.peel_check_armed = False
        self.result = R_PEEL_JAM
        self._peel_coast()
        if self.state != IDLE:
            self.last_err = self.pos - self.target
            self.state = IDLE
            self._drive_brake()
        return True

    def _peel_tension_step(self):
        """Constant-tension PI on peel current, with drive speed fed forward."""
        cfg = self.cfg
        baseline = peel_baseline_ma(cfg.peel_unloaded_min_ma, cfg.peel_unloaded_max_ma, self.peel_duty)
        err = peel_target_ma(cfg, baseline, self.max_ma) - self.peel_ma
        v_couple = 0
        if self.peel_state == PEEL_RUN:
            if self.state == APPROACH:
                v_couple = max(0, self.v_ref)
            elif self.state == FREERUN:
                v_couple = max(0, self.vel_tps)
        lo = cfg.peel_min_d
        hi = cfg.peel_max_d
        d_ff = clamp(lo + cfg.peel_ff_kv * v_couple // 1000, lo, hi)
        # Over-tension unwinds 4x faster than slack is taken up, so the tape is never yanked.
        ki = cfg.peel_ki if err >= 0 else cfg.peel_ki * 4
        self.peel_acc = clamp(self.peel_acc + ki * err, (lo - d_ff) * 1000, (hi - d_ff) * 1000)
        self._peel_set(clamp(d_ff + cdiv(self.peel_acc, 1000) + cdiv(cfg.peel_kp * err, 10), lo, hi))
        if self.peel_check_armed:
            self.peel_run_ticks += 1
            if (self.peel_run_ticks >= self._film_spinup_ticks
                    and self.peel_ma - baseline >= cfg.film_min_tension_ma):
                self.peel_taut_ticks += 1

    # ------------------------------------------------------------------ flight recorder

    def _trace_reset(self, now_ms, origin):
        self.trace_buf = bytearray()
        self.trace_count = 0
        self.trace_stride = max(1, self.loop_hz // 1000)
        self.trace_tick = self.trace_stride - 1
        self.trace_origin_pos = origin
        self.trace_start_ms = now_ms

    def _trace_record(self, now_ms):
        if self.state == IDLE and self.peel_state not in (PEEL_RUN, PEEL_POST):
            return
        self.trace_tick += 1
        if self.trace_tick < self.trace_stride:
            return
        self.trace_tick = 0
        if self.trace_count >= TRACE_CAP:
            # Full: keep every other sample and record half as often from here on.
            kept = bytearray()
            for i in range(0, TRACE_CAP, 2):
                kept.extend(self.trace_buf[i * TRACE_SIZE:(i + 1) * TRACE_SIZE])
            self.trace_buf = kept
            self.trace_count = TRACE_CAP // 2
            self.trace_stride *= 2
        self.trace_buf.extend(struct.pack(
            TRACE_FMT,
            clamp(time.ticks_diff(now_ms, self.trace_start_ms), 0, 65535),
            clamp(self.pos - self.trace_origin_pos, -32768, 32767),
            clamp(self.x_ref - self.trace_origin_pos, -32768, 32767),
            clamp(self.vel_tps, -32768, 32767),
            self.drive_duty,
            self.peel_duty,
            clamp(self.drive_ma, 0, 65535),
            clamp(self.peel_ma, 0, 65535),
        ))
        self.trace_count += 1

# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# Motion policy on the host/Core 0 simulation engine (SimEngine), driven by a FakeClock and a
# first-order motor plant, so runs are deterministic.

import sys

import pytest

from firmware.base.motion import Motion
from firmware.base.motion_defs import LOOP_HZ, R_REACHED, R_UNDERVOLTAGE, RESULT_NAMES


class _Bridge:
    def __init__(self):
        self.duty = 0
        self.invert = False

    def set(self, duty):
        self.duty = duty

    def brake(self):
        self.duty = 0

    def coast(self):
        self.duty = 0


class FakeMotors:
    def __init__(self):
        self.drive = _Bridge()
        self.peel = _Bridge()

    def all_off(self):
        self.drive.duty = self.peel.duty = 0


class FakeEncoder:
    """Position integrates drive duty: full duty = full_tps ticks/s, with a first-order lag.

    lag_s = 5 ms approximates a small braked gearmotor. A much slower plant (20 ms) coasts past
    the target and reports "overshot" at any sim rate, so it's a plant limit, not a rate one.
    """

    def __init__(self, motors, clock, full_tps=30000.0, lag_s=0.005):
        self.motors, self.clock, self.full_tps, self.lag_s = motors, clock, full_tps, lag_s
        self.sign = 1
        self.pos = 0.0
        self.vel = 0.0
        self._last_us = clock.us

    def sample(self):
        dt = (self.clock.us - self._last_us) / 1e6
        self._last_us = self.clock.us
        target = self.motors.drive.duty / 1000.0 * self.full_tps
        self.vel += (target - self.vel) * min(1.0, dt / self.lag_s)
        self.pos += self.vel * dt
        return int(self.pos) * self.sign

    count = sample


class FakeSensors:
    def __init__(self, v10_mv=9850):
        self.v10 = v10_mv

    def current_ma(self, _ch):
        return 50

    def v10_mv(self):
        return self.v10

    def read_vdc(self):
        return 24.0


@pytest.fixture
def rig(config, clock):
    motors = FakeMotors()
    enc = FakeEncoder(motors, clock)
    sensors = FakeSensors()
    m = Motion(config, motors, enc, sensors)
    m.start()
    assert m._sim is not None
    return m, enc, sensors, clock


def _run(m, clock, ms, until=None):
    for _ in range(int(ms)):
        clock.advance_ms(1)
        m.update()
        if until is not None and until():
            return True
    return False


def test_sim_runs_at_app_tick_rate(rig):
    m, _enc, _s, clock = rig
    assert m.loop_hz == 1000 // m.config.require("app.loop_ms")
    heart0 = m._sim.heart
    for _ in range(9):                    # 9 ms of 1 ms update() calls: under one 10 ms period
        clock.advance_ms(1)
        m.update()
    assert m._sim.heart == heart0
    clock.advance_ms(1)
    m.update()
    assert m._sim.heart == heart0 + 1


def test_feed_reaches_target(rig):
    m, enc, _s, clock = rig
    ticks = m.mm_to_ticks(4.0)
    assert m.feed(ticks)
    assert _run(m, clock, 5000, until=lambda: not m.moving()), "feed never finished"
    assert m.result == R_REACHED, RESULT_NAMES[m.result]
    tol = m.mm_to_ticks(m.config.require("motion.trajectory.tolerance_mm"))
    assert abs(m.position - ticks) <= max(1, tol)


def test_undervoltage_refusal_sticks_until_next_command(rig):
    m, _enc, sensors, clock = rig
    sensors.v10 = 5000                                   # below motion.min_motor_v (7.5 V)
    assert m.feed(m.mm_to_ticks(4.0)) is False
    assert m.result == R_UNDERVOLTAGE
    _run(m, clock, 100)                                  # status polls must not overwrite it
    assert m.result == R_UNDERVOLTAGE
    assert m.get_status()["result"] == "undervoltage"

    sensors.v10 = 9850
    assert m.feed(m.mm_to_ticks(1.0))
    assert m.result != R_UNDERVOLTAGE


def test_sim_integral_gain_scaled_for_rate(config, clock):
    motors = FakeMotors()
    m = Motion(config, motors, FakeEncoder(motors, clock), FakeSensors())
    ki_hw = m.engine_config.ki
    m.start()
    scale = LOOP_HZ // m.loop_hz
    assert m.engine_config.ki == ki_hw * scale


def test_board_never_runs_the_simulator(config, clock, monkeypatch):
    motors = FakeMotors()
    m = Motion(config, motors, FakeEncoder(motors, clock), FakeSensors())
    monkeypatch.setattr(sys, "platform", "rp2")
    with pytest.raises(RuntimeError):
        m.start()
    assert not m.started


def test_trace_stops_at_idle_and_load_config_refuses_peel_post(rig):
    m, _enc, _s, clock = rig
    ticks = m.mm_to_ticks(4.0)
    assert m.feed(ticks)
    assert _run(m, clock, 5000, until=lambda: not m.moving()), "feed never finished"
    assert m.result == R_REACHED
    assert m.busy()                                       # PEEL_POST is active
    trace_at_idle = m.get_trace()
    assert len(trace_at_idle["samples"]) > 0
    with pytest.raises(RuntimeError, match="busy"):
        m.load_config()
    _run(m, clock, 300)                                   # run through PEEL_POST to PEEL_OFF
    assert not m.busy()
    trace_after_post = m.get_trace()
    assert trace_after_post == trace_at_idle
    m.load_config()                                       # allowed once peel finishes

    # Manual peel also blocks load_config()
    assert m.peel(True, 50)
    clock.advance_ms(10)
    m.update()
    assert m.busy()
    with pytest.raises(RuntimeError, match="busy"):
        m.load_config()
    assert m.peel(False)
    clock.advance_ms(10)
    m.update()
    m.load_config()

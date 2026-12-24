# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# Runs SimEngine and the real C engine side by side at 5 kHz on the same simulated motor, and
# requires identical state after every tick. Needs a C compiler (skipped without one).

import ctypes
import random
import shutil

import c_engine
import pytest

from firmware.base import motion_defs as md
from firmware.base.motion import Motion
from firmware.base.motion_sim import SimEngine

LOOP_HZ = 5000
TICK_US = 200
MOVE_TICKS = 2500           # half a second per command
MAX_MA = 450

_COMPILER = shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
pytestmark = pytest.mark.skipif(_COMPILER is None, reason="needs a C compiler")


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    return c_engine.build(tmp_path_factory.mktemp("engine"), _COMPILER)


class Motor:
    invert = False

    def set(self, duty):
        pass

    def brake(self):
        pass

    coast = brake


class Motors:
    def __init__(self):
        self.drive = Motor()
        self.peel = Motor()

    def all_off(self):
        pass


class Encoder:
    sign = 1
    position = 0

    def sample(self):
        return self.position


class Sensors:
    drive_ma = peel_ma = 0
    rail_mv = 0

    def current_ma(self, channel):
        return self.drive_ma if channel == 2 else self.peel_ma

    def v10_mv(self):
        return self.rail_mv

    def read_vdc(self):
        return 24.0


class Rig:
    """Both engines on one motor, which follows the C engine's duty."""

    def __init__(self, lib, config, **overrides):
        self.lib = lib
        self.encoder = Encoder()
        self.sensors = Sensors()
        motors = Motors()
        base = Motion(config, motors, self.encoder, self.sensors).engine_config._asdict()
        self.cfg = md.EngineConfig(**dict(base, **overrides))
        lib.host_init(LOOP_HZ, MAX_MA)
        lib.host_configure((ctypes.c_int32 * len(self.cfg))(*self.cfg))
        self.sim = SimEngine(motors, self.encoder, self.sensors, loop_hz=LOOP_HZ)
        self.sim.configure(self.cfg, MAX_MA)
        self.now_us = 1_000_000
        self.speed = 0.0
        self.position = 0.0
        self.friction = 0           # duty lost before the motor turns
        self.jammed = False
        self.drive_ma = None        # None: proportional to duty
        self.peel_ma = 45
        self.rail_mv = 9848
        self.results = set()

    def run(self, ticks, command=None):
        for i in range(ticks):
            self.now_us += TICK_US
            self._move_motor()
            if i == 0 and command is not None:
                self.lib.host_command(*command)
            self.lib.host_step(self.now_us, self.encoder.position, self.sensors.drive_ma,
                               self.sensors.peel_ma, self.rail_mv)
            self.sensors.rail_mv = self.lib.host_v10_mv()
            now_ms = self.now_us // 1000 - 1000     # the C clock starts at 0
            if i == 0 and command is not None:
                self.sim.command(*command, now_us=self.now_us, now_ms=now_ms)
            self.sim.step(now_us=self.now_us, now_ms=now_ms)
            self._compare(i, command)
        self.results.add(self.sim.result)

    def _move_motor(self):
        duty = self.lib.get_drive_duty()
        drive = max(0, abs(duty) - self.friction) * (1 if duty > 0 else -1)
        self.speed = 0.0 if self.jammed else self.speed + (drive * 30 - self.speed) * 0.04
        self.position += self.speed * TICK_US / 1e6
        self.encoder.position = int(self.position)
        self.sensors.drive_ma = abs(duty) // 4 if self.drive_ma is None else self.drive_ma
        self.sensors.peel_ma = self.peel_ma() if callable(self.peel_ma) else self.peel_ma

    def _compare(self, tick, command):
        for field in c_engine.STATE_FIELDS:
            c_value = getattr(self.lib, "get_" + field)()
            py_value = int(getattr(self.sim, field))
            assert py_value == c_value, "{} differs on tick {} of {}".format(field, tick, command)


@pytest.mark.parametrize("seed", range(12))
def test_random_moves_match(lib, config, seed):
    rnd = random.Random(seed)
    rig = Rig(
        lib, config,
        peel_unloaded_min_ma=rnd.choice([0, 25]),
        peel_unloaded_max_ma=rnd.choice([0, 60]),
        peel_torque=rnd.choice([0, 1, 1]),
        current_limit_ma=rnd.choice([0, 90, 300]),
        fault_on_missing_film=rnd.choice([0, 1]),
        idle_brake=rnd.choice([0, 1]),
        vcomp_en=rnd.choice([0, 1]),
    )
    rig.friction = rnd.choice([0, 40, 120])
    rig.rail_mv = rnd.choice([9000, 9848, 10800])
    rig.peel_ma = lambda: rnd.randint(10, 160)
    for _ in range(8):
        rig.run(MOVE_TICKS, rnd.choice([
            (md.CMD_FEED, rnd.randint(100, 1500), rnd.randint(0, 3)),
            (md.CMD_FEED, -rnd.randint(100, 900), rnd.randint(0, 3)),
            (md.CMD_FREERUN, rnd.randint(-600, 600), 0),
            (md.CMD_PEEL, 1, rnd.randint(-300, 500)),
            (md.CMD_PEEL, 0, 0),
            (md.CMD_STOP, 0, 0),
            (md.CMD_RESEED, 0, 0),
            (md.CMD_ZERO, 0, 0),
            (md.CMD_ALL_OFF, 0, 0),
        ]))


def _feed(ticks=900):
    return (md.CMD_FEED, ticks, 0)


def test_stall_matches(lib, config):
    rig = Rig(lib, config)
    rig.jammed = True
    rig.run(MOVE_TICKS, _feed())
    assert rig.results == {md.R_STALLED}


def test_overcurrent_while_still_moving_matches(lib, config):
    rig = Rig(lib, config, current_limit_ma=0, drive_stall_ma=200, drive_stall_ms=20)
    rig.drive_ma = 250
    rig.run(MOVE_TICKS, _feed(5000))
    assert rig.results == {md.R_OVERCURRENT}


def test_peel_jam_matches(lib, config):
    rig = Rig(lib, config, peel_stall_ma=200, peel_stall_ms=30)
    rig.peel_ma = 250
    rig.run(MOVE_TICKS, _feed())
    assert rig.results == {md.R_PEEL_JAM}


def test_undervoltage_matches(lib, config):
    rig = Rig(lib, config)
    rig.run(100, _feed(5000))
    rig.rail_mv = 6000
    rig.run(MOVE_TICKS)
    assert rig.results == {md.R_NONE, md.R_UNDERVOLTAGE}


def test_missing_film_matches(lib, config):
    rig = Rig(lib, config, peel_unloaded_max_ma=60, fault_on_missing_film=1, peel_torque=1)
    rig.peel_ma = 20
    rig.run(MOVE_TICKS, _feed())
    assert rig.results == {md.R_PEEL_FILM}


def test_barely_enough_film_tension_matches(lib, config):
    """Film counts as present after 15 ms (75 ticks) of tension; stop just past that."""
    rig = Rig(lib, config, peel_unloaded_max_ma=60, fault_on_missing_film=1, peel_torque=1)
    rig.peel_ma = lambda: 150 if rig.sim.peel_taut_ticks < 76 else 20
    rig.run(MOVE_TICKS, _feed())
    assert rig.results == {md.R_REACHED}


def test_push_back_during_settle_matches(lib, config):
    """Tape pushed back while settling: both must approach again with the same profile limits."""
    rig = Rig(lib, config, settle_ticks=400)
    command = (md.CMD_FEED, 900, 0)
    for _ in range(MOVE_TICKS):
        rig.run(1, command)
        command = None
        if rig.sim.state == md.SETTLE:
            break
    assert rig.sim.state == md.SETTLE
    rig.position -= rig.cfg.tol_ticks * 4
    rig.run(1)
    assert rig.sim.state == md.APPROACH
    assert rig.lib.get_state() == md.APPROACH
    rig.run(MOVE_TICKS)


def test_c_engine_seeds_adc_channels_independently(lib):
    """Slots 5 (VDC) and 7 (TEMP) populate after slot 2 (10V) on real hardware DMA startup."""
    lib.host_init(LOOP_HZ, MAX_MA)
    lib.host_step_raw_adc(200, 2700, 0, 0)
    assert lib.host_v10_q4() == 2700 << 4
    assert lib.host_vdc_q4() == 0
    assert lib.host_temp_q4() == 0
    lib.host_step_raw_adc(400, 2700, 2700, 880)
    assert lib.host_v10_q4() == 2700 << 4
    assert lib.host_vdc_q4() == 2700 << 4
    assert lib.host_temp_q4() == 880 << 4

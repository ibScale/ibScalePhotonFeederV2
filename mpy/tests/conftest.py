# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# Host (CPython) test harness for the firmware package. Run from mpy/:  python3 -m pytest tests
#
# The firmware calls MicroPython's time.ticks_* API directly. CPython's time module lacks it, so
# this installs equivalents (same 2^30 wrap as MicroPython) before any firmware import.

import sys
import time
from pathlib import Path

import pytest

MPY_DIR = Path(__file__).resolve().parent.parent
if str(MPY_DIR) not in sys.path:
    sys.path.insert(0, str(MPY_DIR))

_TICKS_PERIOD = 1 << 30
_TICKS_MAX = _TICKS_PERIOD - 1
_TICKS_HALF = _TICKS_PERIOD // 2


def _ticks_add(t, delta):
    return (t + delta) & _TICKS_MAX


def _ticks_diff(a, b):
    return ((a - b + _TICKS_HALF) & _TICKS_MAX) - _TICKS_HALF


class _RealClock:
    def ticks_us(self):
        return int(time.monotonic() * 1_000_000) & _TICKS_MAX

    def ticks_ms(self):
        return int(time.monotonic() * 1000) & _TICKS_MAX

    def sleep_ms(self, ms):
        time.sleep(ms / 1000.0)

    def sleep_us(self, us):
        time.sleep(us / 1_000_000.0)


class FakeClock:
    """Manually advanced clock: time only moves when a test (or a sleep call) advances it."""

    def __init__(self):
        self.us = 0

    def ticks_us(self):
        return self.us & _TICKS_MAX

    def ticks_ms(self):
        return (self.us // 1000) & _TICKS_MAX

    def advance_ms(self, ms):
        self.us += int(ms * 1000)

    def sleep_ms(self, ms):
        self.advance_ms(ms)

    def sleep_us(self, us):
        self.us += int(us)


_clock = _RealClock()


def _install(clock):
    global _clock
    _clock = clock


time.ticks_ms = lambda: _clock.ticks_ms()
time.ticks_us = lambda: _clock.ticks_us()
time.ticks_add = _ticks_add
time.ticks_diff = _ticks_diff
time.sleep_ms = lambda ms: _clock.sleep_ms(ms)
time.sleep_us = lambda us: _clock.sleep_us(us)


@pytest.fixture
def clock():
    """Replace the real clock with a FakeClock for the duration of one test."""
    fake = FakeClock()
    _install(fake)
    yield fake
    _install(_RealClock())


@pytest.fixture
def config(tmp_path):
    """A SysConfig on defaults, persisting into the test's temp directory."""
    from firmware.core.sysconfig import SysConfig
    return SysConfig(config_path=str(tmp_path / "sysconfig.json"))

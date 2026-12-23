# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# What the application does when something in it raises.

import asyncio
import sys
from types import SimpleNamespace

import pytest

import firmware
import firmware.app
from firmware import main as main_mod
from firmware.app.app import FeederApp
from firmware.app.console import Console


class FakeContext:
    """A BoardContext with nothing started."""

    def __init__(self, config, **services):
        self.config = config
        self.__dict__.update(services)

    def __getattr__(self, name):
        return None

    def shutdown(self):
        pass


def test_heartbeat_exception_does_not_stop_the_app(config):
    config.set("system.heartbeat_interval_ms", 100)
    app = FeederApp(FakeContext(config))
    beats = []

    def heartbeat():
        beats.append(1)
        if len(beats) == 2:
            app._running = False
        raise RuntimeError("sensor glitch")

    app._on_heartbeat = heartbeat
    asyncio.run(asyncio.wait_for(app.run_async(), 5))
    assert len(beats) == 2


@pytest.mark.parametrize("uptime_ms, resets", [(5_000, 0), (3_600_000, 1)])
def test_crash_restarts_only_after_a_long_run(monkeypatch, tmp_path, uptime_ms, resets):
    calls = []

    def crash():
        raise RuntimeError("boom")

    app = SimpleNamespace(uptime_ms=uptime_ms, run_forever=crash)
    ctx = SimpleNamespace(config=SimpleNamespace(require=lambda key: True), system=None, motors=None)
    monkeypatch.setattr(firmware, "bootstrap", lambda **kw: ctx)
    monkeypatch.setattr(firmware.app, "create_app", lambda ctx: app)
    monkeypatch.setattr(main_mod, "OTA_ROOT", str(tmp_path / "ota"))
    monkeypatch.setattr(main_mod, "machine", SimpleNamespace(reset=lambda: calls.append("reset")))
    monkeypatch.setattr(sys, "print_exception", lambda *a: None, raising=False)

    main_mod.main()
    assert len(calls) == resets
    assert "boom" in (tmp_path / "ota" / "last_crash.txt").read_text()


class FakeMotion:
    def __init__(self, busy):
        self._busy = busy
        self.lease = None
        self.loads = 0

    def busy(self):
        return self._busy

    def acquire_lease(self, owner):
        self.lease = owner
        return True

    def release_lease(self, owner):
        self.lease = None

    def load_config(self):
        self.loads += 1

    def sync_hw_flags(self):
        pass


@pytest.mark.parametrize("busy", [False, True])
def test_console_save_says_when_motion_settings_are_not_applied(config, busy, monkeypatch):
    motion = FakeMotion(busy)
    console = Console(FakeContext(config, motion=motion))
    lines = ["w", "0"]
    output = []

    async def readline(prompt="", timeout_ms=0):
        return lines.pop(0)

    monkeypatch.setattr(console, "readline", readline)
    monkeypatch.setattr(console, "write", output.append)
    asyncio.run(console._config_menu())

    assert ("NOT active" in "".join(output)) is busy
    assert motion.loads == (0 if busy else 1)
    assert motion.lease is None

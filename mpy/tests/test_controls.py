# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale

import pytest

from firmware.app.controls import DOWN, UP, Controls
from firmware.base.motion_defs import APPROACH, FREERUN, IDLE

HOLD_MS = 800


class FakeButtons:
    def __init__(self):
        self.pressed = [False, False]

    def is_pressed(self, button):
        return self.pressed[button]


class FakeMotion:
    lease_owner = None

    def __init__(self):
        self.state_code = IDLE
        self.calls = []

    def moving(self):
        return self.state_code != IDLE

    def free_run(self, pct):
        self.calls.append("free_run")
        self.state_code = FREERUN
        return True

    def stop(self):
        self.calls.append("stop")
        self.state_code = IDLE

    def reseed(self):
        self.calls.append("reseed")


class Panel:
    def __init__(self, config, clock):
        self.clock = clock
        self.buttons = FakeButtons()
        self.motion = FakeMotion()
        self.controls = Controls(config, self.buttons, self.motion)

    def hold(self, button):
        self.buttons.pressed[button] = True
        self.controls.update()
        self.clock.advance_ms(HOLD_MS)
        self.controls.update()

    def release(self, button):
        self.buttons.pressed[button] = False
        self.controls.update()


@pytest.fixture
def panel(config, clock):
    return Panel(config, clock)


def test_hold_free_runs_until_release(panel):
    panel.hold(UP)
    assert panel.motion.state_code == FREERUN
    panel.release(UP)
    assert panel.motion.calls == ["free_run", "stop", "reseed"]


def test_hold_during_a_host_feed_leaves_it_alone(panel):
    panel.motion.state_code = APPROACH
    panel.hold(UP)
    panel.release(UP)
    assert panel.motion.calls == []


def test_host_feed_after_a_faulted_free_run_is_left_alone(panel):
    panel.hold(UP)
    panel.motion.state_code = APPROACH          # free-run faulted, then the host started a feed
    panel.release(UP)
    assert panel.motion.calls == ["free_run"]


def test_other_button_does_not_end_the_free_run(panel):
    panel.hold(UP)
    panel.hold(DOWN)
    panel.release(DOWN)
    assert panel.motion.calls == ["free_run"]
    panel.release(UP)
    assert panel.motion.state_code == IDLE

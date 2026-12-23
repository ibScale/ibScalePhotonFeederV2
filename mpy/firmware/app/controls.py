# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# controls.py - Button gestures: what UP and DOWN do.
#
#   click         jog app.jog_mm along the feed grid (UP forward, DOWN back)
#   double-click  re-anchor the feed grid to where the tape is now
#   hold          free-run at app.freerun_pct (UP forward, DOWN back) until released

import time

from ..base.motion_defs import FREERUN
from ..core.logger import get_logger

UP = 0
DOWN = 1

_IDLE = 0
_PRESSED = 1
_HOLDING = 2


class Controls:
    """Turns hal/buttons levels into jog / re-anchor / free-run commands for the motion engine."""

    name = "controls"

    def __init__(self, config, buttons, motion, status_led=None):
        self.config = config
        self._log = get_logger("controls")
        self.started = False
        self.buttons = buttons
        self.motion = motion
        self.led = status_led
        self.jog_mm = config.require("app.jog_mm")
        self.freerun_pct = config.require("app.freerun_pct")
        self.double_ms = config.require("hardware.buttons.double_click_ms")
        self.long_ms = config.require("hardware.buttons.long_press_ms")
        self._mode = [_IDLE, _IDLE]
        self._down_at = [0, 0]
        self._clicks = [0, 0]
        self._click_at = [0, 0]
        self._was = [False, False]
        self._freerun_by = None         # button whose hold started the current free-run
        self.enabled = True

    def start(self):
        self.started = True

    def reload_config(self):
        """Refresh button gesture parameters from config."""
        self.jog_mm = self.config.require("app.jog_mm")
        self.freerun_pct = self.config.require("app.freerun_pct")
        self.double_ms = self.config.require("hardware.buttons.double_click_ms")
        self.long_ms = self.config.require("hardware.buttons.long_press_ms")

    def shutdown(self):
        self.started = False

    def update(self):
        now = time.ticks_ms()
        for b in (UP, DOWN):
            pressed = self.buttons.is_pressed(b)
            if pressed != self._was[b]:
                self._was[b] = pressed
                if pressed:
                    self._mode[b] = _PRESSED
                    self._down_at[b] = now
                else:
                    self._released(b, now)
            elif pressed and self._mode[b] == _PRESSED and \
                    time.ticks_diff(now, self._down_at[b]) >= self.long_ms:
                self._mode[b] = _HOLDING
                self._clicks[b] = 0
                if self.enabled and self.motion.lease_owner is None and not self.motion.moving():
                    pct = self.freerun_pct if b == UP else -self.freerun_pct
                    if self.motion.free_run(pct):
                        self._freerun_by = b
                        self._log.info("Free-run %s", "forward" if b == UP else "back")
            if self._clicks[b] and not pressed and \
                    time.ticks_diff(now, self._click_at[b]) >= self.double_ms:
                n = self._clicks[b]
                self._clicks[b] = 0
                self._gesture(b, n)

    def _released(self, b, now):
        if self._mode[b] == _HOLDING:
            self._end_free_run(b)
        elif self._mode[b] == _PRESSED:
            self._clicks[b] += 1
            self._click_at[b] = now
        self._mode[b] = _IDLE

    def _end_free_run(self, b):
        """Stop only the free-run this button started, never a host feed that is running instead."""
        if self._freerun_by != b:
            return
        self._freerun_by = None
        if self.motion.state_code == FREERUN:
            self.motion.stop()
        if self.motion.lease_owner is None and not self.motion.moving():
            self.motion.reseed()

    def _gesture(self, b, clicks):
        if not self.enabled or self.motion.lease_owner is not None or self.motion.moving():
            return
        if clicks >= 2:
            self.motion.reseed()
            self._log.info("Feed grid re-anchored (double-click)")
            if self.led is not None:
                self.led.identify(1)
        else:
            mm = self.jog_mm if b == UP else -self.jog_mm
            if self.motion.feed_mm(mm):
                self._log.info("Jog %+.1f mm", mm)

    def __repr__(self):
        return "<Controls: enabled={} jog={} mm>".format(self.enabled, self.jog_mm)

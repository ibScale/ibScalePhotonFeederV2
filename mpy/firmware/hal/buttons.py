# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# buttons.py - The UP and DOWN buttons (SW2 on GP21, SW1 on GP25): debounced levels.
#
# Each button pulls its line to GND through 1k against a 10k pull-up (R30/R29) with a
# 1 uF filter cap, so pressed = low. A level change is accepted once it has been
# stable for debounce_ms. What a press means (jog, zero, free-run) is app/controls.py.

import time

try:
    from machine import Pin
except ImportError:
    Pin = None

from ..core.logger import get_logger

UP = 0
DOWN = 1


class Buttons:
    """is_pressed(UP / DOWN), sampled every update()."""

    name = "buttons"

    def __init__(self, config):
        self.config = config
        self._log = get_logger("buttons")
        self.started = False
        self.pin_nums = (config.require("hardware.buttons.pin_up"),
                         config.require("hardware.buttons.pin_down"))
        self.debounce_ms = config.require("hardware.buttons.debounce_ms")
        self._pins = None
        self._state = [False, False]        # debounced: True = pressed
        self._raw = [False, False]
        self._raw_since = [0, 0]

    def start(self):
        self.started = True
        if Pin is None:
            self._log.warning("GPIO not available (host/mock mode)")
            return
        self._pins = tuple(Pin(n, Pin.IN) for n in self.pin_nums)   # external pull-ups
        self._log.info("Buttons: UP GP%d, DOWN GP%d", self.pin_nums[0], self.pin_nums[1])

    def shutdown(self):
        self.started = False

    def update(self):
        if self._pins is None:
            return
        now = time.ticks_ms()
        for i in (UP, DOWN):
            raw = self._pins[i].value() == 0
            if raw != self._raw[i]:
                self._raw[i] = raw
                self._raw_since[i] = now
            elif raw != self._state[i] and time.ticks_diff(now, self._raw_since[i]) >= self.debounce_ms:
                self._state[i] = raw

    def is_pressed(self, button):
        return self._state[button]

    def __repr__(self):
        return "<Buttons: up={} down={}>".format(self._state[UP], self._state[DOWN])

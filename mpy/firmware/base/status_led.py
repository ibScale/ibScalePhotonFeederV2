# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# status_led.py - What the RGB LED shows: a state, an optional blink, and identify.
#
# Code sets a state by name (set_state("ready")); hardware.led.states maps each state to a colour
# name or "#RRGGBB", so the LED is re-themed in config. identify(seconds) blinks the identify
# colour on top of whatever the state is, then returns to it. An overlay (the console) can be
# shown on top of everything.

import time

from ..core.logger import get_logger

COLOURS = {
    "off": (0, 0, 0),
    "red": (255, 0, 0),
    "green": (0, 255, 0),
    "blue": (0, 0, 255),
    "yellow": (255, 160, 0),
    "cyan": (0, 255, 255),
    "magenta": (255, 0, 255),
    "white": (255, 255, 255),
    "orange": (255, 64, 0),
    "purple": (128, 0, 128),
}


def parse_colour(c):
    """Colour name or "#RRGGBB" to (r, g, b)."""
    if isinstance(c, (tuple, list)) and len(c) == 3:
        return tuple(int(v) for v in c)
    c = str(c).strip().lower()
    if c.startswith("#") and len(c) == 7:
        return (int(c[1:3], 16), int(c[3:5], 16), int(c[5:7], 16))
    if c in COLOURS:
        return COLOURS[c]
    raise ValueError("unknown colour {!r}".format(c))


class StatusLed:
    """set_state(name), blink(on), identify(seconds), overlay(state or None)."""

    name = "status_led"

    def __init__(self, config, rgbled):
        self.config = config
        self._log = get_logger("status_led")
        self.started = False
        self.led = rgbled
        self.blink_ms = config.require("hardware.led.blink_ms")
        self.states = {k: parse_colour(v) for k, v in config.require("hardware.led.states").items()}
        self.state = "boot"
        self.blinking = False
        self._overlay = None
        self._identify_until = None
        self._shown = None

    def start(self):
        self.started = True
        self._show()

    def set_state(self, state, blink=False):
        if state not in self.states:
            raise ValueError("unknown LED state {!r}".format(state))
        self.state = state
        self.blinking = blink

    def identify(self, seconds=5):
        """Blink the identify colour for seconds (0 stops it)."""
        self._identify_until = time.ticks_add(time.ticks_ms(), int(seconds * 1000)) if seconds else None

    def is_identifying(self):
        return self._identify_until is not None

    def overlay(self, state):
        """Show state over everything (None to remove)."""
        self._overlay = state

    def _show(self):
        now = time.ticks_ms()
        phase_on = (now // self.blink_ms) % 2 == 0
        if self._identify_until is not None and time.ticks_diff(now, self._identify_until) >= 0:
            self._identify_until = None
        if self._overlay is not None:
            rgb = self.states.get(self._overlay, COLOURS["white"])
        elif self._identify_until is not None:
            rgb = self.states["identify"] if phase_on else COLOURS["off"]
        else:
            rgb = self.states[self.state]
            if self.blinking and not phase_on:
                rgb = COLOURS["off"]
        if rgb != self._shown:
            self._shown = rgb
            self.led.set(*rgb)

    def update(self):
        self._show()

    def shutdown(self):
        self.led.off()
        self.started = False

    def __repr__(self):
        return "<StatusLed: {}{}{}>".format(self.state, " (blink)" if self.blinking else "",
                                           " identify" if self.is_identifying() else "")

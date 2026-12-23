# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# rgbled.py - The RGB status LED (D8, LTST-S33FBEGW): three PWM outputs.
#
# D8 is common-anode: each cathode goes through its resistor to a GPIO (R=GP23, G=GP24, B=GP22),
# so a channel lights when its pin is low (active_low). hardware.led.channels says which
# colour each of the R, G, B pins actually lights ("RGB" when wired as the schematic says; the
# console's LED calibration finds it on a board where the dice are swapped).
#
# Hardware only: which colour means what is base/status_led.py.

try:
    from machine import PWM, Pin
except ImportError:
    PWM = None
    Pin = None

from ..core.logger import get_logger


class RGBLed:
    """set(r, g, b) with 0-255 per colour."""

    name = "rgbled"

    def __init__(self, config):
        self.config = config
        self._log = get_logger("rgbled")
        self.started = False
        self.pins = (config.require("hardware.led.pin_r"),
                     config.require("hardware.led.pin_g"),
                     config.require("hardware.led.pin_b"))
        self.active_low = config.require("hardware.led.active_low")
        self.freq = config.require("hardware.led.pwm_hz")
        self.set_channels(config.require("hardware.led.channels"))
        self._pwm = None
        self.rgb = (0, 0, 0)

    def set_channels(self, channels):
        """channels: the colour lit by the R, G, B pins in turn, e.g. "RGB" or "GRB"."""
        channels = str(channels).upper()
        if sorted(channels) != ["B", "G", "R"]:
            raise ValueError("hardware.led.channels must be a permutation of RGB")
        self.channels = channels
        self._map = tuple("RGB".index(c) for c in channels)    # pin index -> colour index

    def start(self):
        self.started = True
        if PWM is None:
            self._log.warning("PWM not available (host/mock mode)")
            return
        off = 65535 if self.active_low else 0
        self._pwm = [PWM(Pin(p), freq=self.freq, duty_u16=off) for p in self.pins]
        self._log.info("RGB LED on GP%d/GP%d/GP%d (%s, active %s)", self.pins[0], self.pins[1],
                       self.pins[2], self.channels, "low" if self.active_low else "high")

    def set(self, r, g, b):
        self.rgb = (r, g, b)
        if self._pwm is None:
            return
        colour = (r, g, b)
        for i in range(3):
            v = min(255, max(0, int(colour[self._map[i]]))) * 257
            self._pwm[i].duty_u16(65535 - v if self.active_low else v)

    def set_raw(self, pin_index, level):
        """Drive one pin's channel directly, 0-255 (LED wiring calibration)."""
        if self._pwm is not None:
            v = min(255, max(0, int(level))) * 257
            self._pwm[pin_index].duty_u16(65535 - v if self.active_low else v)

    def off(self):
        self.set(0, 0, 0)

    def shutdown(self):
        if self._pwm is not None:
            self.off()
        self.started = False

    def __repr__(self):
        return "<RGBLed: {} ({})>".format(self.rgb, self.channels)

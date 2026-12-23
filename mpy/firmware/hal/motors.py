# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# motors.py - Drive and peel motors: two DRV8213 H-bridges on IN1/IN2.
#
# _feeder_motion owns the PWM: Motion.start() binds it here, and until then the pins are held low
# (bridges off). On a host there is no hardware, and SimEngine drives the HBridge objects, which
# only record the duty.
#
# DRV8213 inputs: IN1 IN2 = 0 0 coast (sleep after ~1 ms, 250 us to wake), 1 0 forward,
# 0 1 reverse, 1 1 brake. Speed uses drive/brake (slow decay) PWM: one input held high, the other
# switching, so in the off part of each period both low-side FETs conduct. That keeps the current
# flowing through the low side the whole time, which is what the IPROPI current mirror measures,
# so the current reading stays continuous (drive/coast PWM would gap it).
#
#   forward, duty d: IN1 = 100 %, IN2 = 100 % - d
#   reverse, duty d: IN2 = 100 %, IN1 = 100 % - d
#
# PWM slices: DRIVE IN1 GP11 (5B), IN2 GP10 (5A); PEEL IN1 GP12 (6A), IN2 GP13 (6B). The two
# motors share one frequency (hardware.motors.pwm_hz).

try:
    from machine import Pin
except ImportError:
    Pin = None

from ..core.logger import get_logger


class HBridge:
    """One DRV8213: its pins and direction, plus the duty SimEngine last commanded (permille)."""

    def __init__(self, config, name):
        section = "hardware.motors." + name
        self.pin_in1 = config.require(section + ".pin_in1")
        self.pin_in2 = config.require(section + ".pin_in2")
        self.invert = config.require(section + ".invert")
        self.duty = 0

    def set(self, duty):
        self.duty = duty

    def brake(self):
        self.duty = 0

    def coast(self):
        self.duty = 0

    def pins_low(self):
        """Take the pins back from the PWM and turn the bridge off."""
        if Pin is not None:
            Pin(self.pin_in1, Pin.OUT, value=0)
            Pin(self.pin_in2, Pin.OUT, value=0)


class Motors:
    """The drive and peel H-bridges (attributes .drive and .peel)."""

    name = "motors"

    def __init__(self, config):
        self._log = get_logger("motors")
        self.started = False
        self._c_mod = None
        self.freq = config.require("hardware.motors.pwm_hz")
        self.drive = HBridge(config, "drive")
        self.peel = HBridge(config, "peel")

    def bind_c_engine(self, c_mod):
        self._c_mod = c_mod

    def unbind_c_engine(self):
        self._c_mod = None

    def start(self):
        self.started = True
        self.drive.pins_low()
        self.peel.pins_low()
        self._log.info("Motors: drive GP%d/GP%d, peel GP%d/GP%d, %d Hz",
                       self.drive.pin_in1, self.drive.pin_in2,
                       self.peel.pin_in1, self.peel.pin_in2, self.freq)

    def all_off(self):
        """Both bridges coasting (DRV8213 asleep)."""
        if self._c_mod is not None:
            self._c_mod.all_off()
        self.drive.coast()
        self.peel.coast()

    def shutdown(self):
        self.all_off()
        self._c_mod = None
        self.drive.pins_low()
        self.peel.pins_low()
        self.started = False

    def __repr__(self):
        return "<Motors: drive={} peel={} (permille)>".format(self.drive.duty, self.peel.duty)

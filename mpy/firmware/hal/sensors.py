# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# sensors.py - ADC telemetry: supply voltages, motor currents (DRV8213 IPROPI), die temperature.
#
#   IMON_PEEL  GP26 / ADC0  U1 IPROPI into R14 (1k): 1.05 V/A, I_TRIP (486 mA) = 0.51 V
#   IMON_DRIVE GP27 / ADC1  U2 IPROPI into R15 (1k)
#   VMON_10V   GP28 / ADC2  R12 100k / R13 10k, x11 (~9.85 V nominal from U5 LMR51420)
#   VMON_VDC   GP29 / ADC3  R2 100k / R3 10k, x11
#   TEMP       ADC4         RP2354A die temperature sensor
#
# The RP2354A has one ADC, so only one core may use it. While the C motion engine (_feeder_motion)
# runs on Core 1 it owns the ADC: DMA samples every channel at the PWM midpoint, and Core 0 reads
# the converted values through read_adc() (bind_c_engine). Without it (host/Core 0 sim or
# bring-up), update() samples on Core 0 through sample().
# Values are kept as smoothed raw counts in an array, read and written without allocation.
#
# IPROPI only reports current while a low-side FET conducts; with drive/brake PWM (hal/motors.py)
# that is the whole period.

from array import array

try:
    from machine import ADC, Pin
except ImportError:
    ADC = None
    Pin = None

from ..core.logger import get_logger
from ..core.mp_compat import const, micropython

CH_VDC = const(0)
CH_V10 = const(1)
CH_IMON_DRIVE = const(2)
CH_IMON_PEEL = const(3)
CH_TEMP = const(4)
NUM_CH = const(5)

_SHIFT = const(2)       # IIR smoothing: value += (raw - value) >> _SHIFT


class SensorController:
    """Supply voltages, motor currents and temperature. sample()/current_ma() are allocation-free."""

    name = "sensors"

    def __init__(self, config):
        self.config = config
        self._log = get_logger("sensors")
        self.started = False
        self.vref = config.require("hardware.monitoring.vref")
        self.vdc_pin = config.require("hardware.monitoring.vdc.pin")
        self.vdc_scale = config.require("hardware.monitoring.vdc.scale")
        self.vdc_min = config.require("hardware.monitoring.vdc.min_v")
        self.vdc_max = config.require("hardware.monitoring.vdc.max_v")
        self.v10_pin = config.require("hardware.monitoring.v10.pin")
        self.v10_scale = config.require("hardware.monitoring.v10.scale")
        self.v10_min = config.require("hardware.monitoring.v10.min_v")
        self.v10_max = config.require("hardware.monitoring.v10.max_v")
        self.imon_drive_pin = config.require("hardware.monitoring.imon_drive_pin")
        self.imon_peel_pin = config.require("hardware.monitoring.imon_peel_pin")
        ohms = config.require("hardware.motors.imon_ohms")
        gain = config.require("hardware.motors.imon_ua_per_a")
        # mA = raw12 * k10 / 40950, with k10 = 10 x (full-scale mV / mV per mA): keeps the
        # product inside a small int for any sensible resistor
        self.full_scale_ma = self.vref * 1e9 / (ohms * gain)
        self._k10 = int(self.full_scale_ma * 10 + 0.5)
        self._v10_mv_k = int(self.vref * self.v10_scale * 1000 + 0.5)
        self._nom_v10_mv = 9850
        self._vdc_mv_k = int(self.vref * self.vdc_scale * 1000 + 0.5)
        self._nom_vdc_mv = 24000
        self.values = array("i", [0] * NUM_CH)      # smoothed raw counts (0-65535)
        self.core1_owner = False                    # set by the motion engine while it runs
        self._c_mod = None
        self._c_buf = array("i", [0] * 5)           # vdc_mv, v10_mv, drive_ma, peel_ma, temp_q4
        self._adc = [None] * NUM_CH

    def bind_c_engine(self, c_mod):
        """Serve telemetry directly from _feeder_motion's PWM-midpoint DMA ring buffer."""
        self._c_mod = c_mod
        self.core1_owner = True

    def unbind_c_engine(self):
        self._c_mod = None
        self.core1_owner = False

    def _sync_c(self):
        if self._c_mod is not None:
            self._c_mod.read_adc(self._c_buf)
            self.values[CH_TEMP] = self._c_buf[4]
            return True
        return False

    def start(self):
        self.started = True
        if ADC is None or Pin is None:
            self._log.warning("ADC not available (host/mock mode)")
            return
        pins = (self.vdc_pin, self.v10_pin, self.imon_drive_pin, self.imon_peel_pin)
        for ch, pin in enumerate(pins):
            self._adc[ch] = ADC(Pin(pin))
        self._adc[CH_TEMP] = ADC(4)
        for ch in range(NUM_CH):
            self.values[ch] = self._adc[ch].read_u16()
        self._log.info("Sensors: VDC GP%d, 10V GP%d, IMON drive GP%d / peel GP%d (full scale %d mA)",
                       self.vdc_pin, self.v10_pin, self.imon_drive_pin, self.imon_peel_pin,
                       int(self.full_scale_ma))

    @micropython.native
    def sample(self, ch):
        """Read one channel into the smoothed store and return its raw value. One core only."""
        adc = self._adc[ch]
        if adc is None:
            return 0
        raw = adc.read_u16()
        v = self.values[ch]
        self.values[ch] = v + ((raw - v) >> _SHIFT)
        return raw

    @micropython.native
    def current_ma(self, ch):
        if self._sync_c():
            return self._c_buf[2] if ch == CH_IMON_DRIVE else self._c_buf[3]
        return (self.values[ch] >> 4) * self._k10 // 40950

    @micropython.native
    def vdc_mv(self):
        """Smoothed VDC rail in mV, integer (allocation-free)."""
        if self._sync_c():
            return self._c_buf[0]
        if self._adc[CH_VDC] is None:
            return self._nom_vdc_mv
        return ((self.values[CH_VDC] >> 4) * self._vdc_mv_k) // 4095

    @micropython.native
    def v10_mv(self):
        """Smoothed 10V rail in mV, integer (allocation-free for Core 1)."""
        if self._sync_c():
            return self._c_buf[1]
        if self._adc[CH_V10] is None:
            return self._nom_v10_mv
        return ((self.values[CH_V10] >> 4) * self._v10_mv_k) // 4095

    def update(self):
        """Core 0 sampling, only while neither Core 1 nor _feeder_motion owns the ADC."""
        if not self.core1_owner and self._c_mod is None:
            for ch in range(NUM_CH):
                self.sample(ch)

    # ------------------------------------------------------------------ Core 0 readings

    def _volts(self, ch):
        return self.values[ch] / 65535.0 * self.vref

    def read_vdc(self):
        if self._sync_c():
            return round(self._c_buf[0] / 1000.0, 2)
        if self._adc[CH_VDC] is None:
            return 24.0  # nominal fallback for testing
        return round(self._volts(CH_VDC) * self.vdc_scale, 2)

    def read_10v(self):
        if self._sync_c():
            return round(self._c_buf[1] / 1000.0, 2)
        if self._adc[CH_V10] is None:
            return 9.85
        return round(self._volts(CH_V10) * self.v10_scale, 2)

    def read_temp(self):
        """Die temperature, deg C (RP2350 datasheet: 27 - (V - 0.706) / 0.001721)."""
        if self._sync_c():
            return round(27 - (self._volts(CH_TEMP) - 0.706) / 0.001721, 1)
        if self._adc[CH_TEMP] is None:
            return 25.0
        return round(27 - (self._volts(CH_TEMP) - 0.706) / 0.001721, 1)

    def drive_ma(self):
        return self.current_ma(CH_IMON_DRIVE)

    def peel_ma(self):
        return self.current_ma(CH_IMON_PEEL)

    def is_vdc_valid(self):
        return self.vdc_min <= self.read_vdc() <= self.vdc_max

    def is_10v_valid(self):
        return self.v10_min <= self.read_10v() <= self.v10_max

    def get_telemetry(self):
        vdc = self.read_vdc()
        v10 = self.read_10v()
        return {
            "vdc": vdc,
            "vdc_valid": self.vdc_min <= vdc <= self.vdc_max,
            "v10": v10,
            "v10_valid": self.v10_min <= v10 <= self.v10_max,
            "drive_ma": self.drive_ma(),
            "peel_ma": self.peel_ma(),
            "temp_c": self.read_temp(),
            "sampler": "pwm_dma_c" if self._c_mod is not None else ("core1" if self.core1_owner else "core0"),
        }

    def shutdown(self):
        self._c_mod = None
        self.core1_owner = False
        self.started = False

    def __repr__(self):
        return "<SensorController: VDC={}V 10V={}V drive={}mA peel={}mA {}C>".format(
            self.read_vdc(), self.read_10v(), self.drive_ma(), self.peel_ma(), self.read_temp())

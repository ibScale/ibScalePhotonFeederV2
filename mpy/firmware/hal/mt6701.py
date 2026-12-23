# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# mt6701.py - Optional MT6701CT magnetic angle encoder over 3-wire SSI (PIO2 SM0).
#
# Not populated on Rev 2.0.0 PCBs (GP5/GP6/GP7 are not routed to a header on the board).
# When hardware.output_encoder.enable is False (default), start() never touches GP5/GP6/GP7 or
# PIO2 so the connector stays in its hardware-reset Hi-Z state. When enabled, a PIO state machine
# clocks 24-bit SSI frames (SPI mode 2: CLK idles high, MT6701 shifts on rising edge, master
# samples on falling edge): D[13:0] angle | Mg[3:0] field status | CRC[5:0] (x^6 + x + 1).
#
# Core 1 safety: sample(), count(), and is_healthy() use integer math only (guaranteed 30-bit
# small ints), a preallocated bytes CRC-6 table, and an array('i') state store with zero heap
# allocation.

from array import array

try:
    from machine import Pin
except ImportError:
    Pin = None

try:
    import rp2
except ImportError:
    rp2 = None

from ..core.logger import get_logger
from ..core.mp_compat import const, micropython

_SM_PER_PIO = const(4)

ENC_COUNTS = const(16384)       # 14 bits per output-shaft revolution
HALF_TURN = const(8192)
MG_STRONG = const(1)
MG_WEAK = const(2)
MG_PUSH = const(4)
MG_LOSS = const(8)

# 6-bit remainder table for generator x^6 + x + 1 (0x03)
_CRC6_TAB = bytes((
    0x00, 0x03, 0x06, 0x05, 0x0C, 0x0F, 0x0A, 0x09,
    0x18, 0x1B, 0x1E, 0x1D, 0x14, 0x17, 0x12, 0x11,
    0x30, 0x33, 0x36, 0x35, 0x3C, 0x3F, 0x3A, 0x39,
    0x28, 0x2B, 0x2E, 0x2D, 0x24, 0x27, 0x22, 0x21,
    0x23, 0x20, 0x25, 0x26, 0x2F, 0x2C, 0x29, 0x2A,
    0x3B, 0x38, 0x3D, 0x3E, 0x37, 0x34, 0x31, 0x32,
    0x13, 0x10, 0x15, 0x16, 0x1F, 0x1C, 0x19, 0x1A,
    0x0B, 0x08, 0x0D, 0x0E, 0x07, 0x04, 0x01, 0x02,
))

# State slots in array("i") (single-word atomic reads/writes on Cortex-M33)
_ST_ACCUM = const(0)
_ST_RAW_ANGLE = const(1)
_ST_LAST_MG = const(2)
_ST_SEEDED = const(3)
_ST_HEALTHY = const(4)
_ST_BAD_STREAK = const(5)
_ST_READS = const(6)
_ST_CRC_ERRS = const(7)
_ST_FIELD_ERRS = const(8)
_ST_TIMEOUTS = const(9)
_ST_LAST_ERR = const(10)
_ST_SIZE = const(11)

_ERR_NONE = const(0)
_ERR_CRC = const(1)
_ERR_FIELD = const(2)
_ERR_TIMEOUT = const(3)
_ERR_NAMES = ("none", "crc", "field", "timeout")


@micropython.native
def crc6(data18):
    """CRC-6 (x^6 + x + 1, init 0) over the 18 data bits D[13:0] | Mg[3:0]."""
    tab = _CRC6_TAB
    c = tab[(data18 >> 12) & 0x3F]
    c = tab[c ^ ((data18 >> 6) & 0x3F)]
    return tab[c ^ (data18 & 0x3F)]


def encode_frame(angle, mg=0):
    """Build a valid 24-bit MT6701CT SSI frame."""
    d18 = ((int(angle) & 0x3FFF) << 4) | (int(mg) & 0x0F)
    return (d18 << 6) | crc6(d18)


def decode_frame(frame24):
    """Decode a 24-bit SSI frame into (angle, mg, crc_ok, field_ok)."""
    d18 = (int(frame24) >> 6) & 0x3FFFF
    angle = d18 >> 4
    mg = d18 & 0x0F
    crc_ok = crc6(d18) == (int(frame24) & 0x3F)
    field_ok = ((mg & 3) == 0) and ((mg & MG_LOSS) == 0)
    return angle, mg, crc_ok, field_ok


if rp2 is not None and hasattr(rp2, "asm_pio"):
    @rp2.asm_pio(
        set_init=rp2.PIO.OUT_HIGH,
        sideset_init=rp2.PIO.OUT_HIGH,
        in_shiftdir=rp2.PIO.SHIFT_LEFT,
    )
    def mt6701_ssi_pio():
        wrap_target()
        pull(block).side(1)             # Idle: ~CS=1, CLK=1 until triggered via TX FIFO
        mov(isr, null).side(1)          # Clear ISR (~CS=1, CLK=1)
        set(pins, 0).side(1)            # Assert ~CS=0 while CLK=1 (250 ns @ 4 MHz)
        set(x, 23).side(1)              # 24 bits; +250 ns -> 500 ns CS setup (>= 100 ns t_L)
        label("bitloop")
        in_(pins, 1).side(0)            # Falling edge CLK=0 and sample DO
        jmp(x_dec, "bitloop").side(1)   # Rising edge CLK=1 (MT6701 shifts next bit)
        set(pins, 1).side(1)            # Deassert ~CS=1 while CLK=1
        push(block).side(1)[1]          # Push 24-bit frame; >= 500 ns ~CS high before next pull
        wrap()
else:
    mt6701_ssi_pio = None


if rp2 is not None:
    @micropython.viper
    def _pio_xfer24(pio: int, sm: int) -> int:
        """Trigger one 24-bit SSI transfer on PIO/SM; returns raw 24 bits or -1 on timeout."""
        base = int(0x50200000) + pio * 0x100000
        fstat = ptr32(base + 0x004)
        txf = ptr32(base + 0x010 + sm * 4)
        rxf = ptr32(base + 0x020 + sm * 4)
        rx_empty = 0x100 << sm
        while not (int(fstat[0]) & rx_empty):
            _ = int(rxf[0])
        txf[0] = 1
        spins = 4000
        while (int(fstat[0]) & rx_empty) and spins > 0:
            spins -= 1
        if int(fstat[0]) & rx_empty:
            return -1
        return int(rxf[0]) & 0xFFFFFF
else:
    def _pio_xfer24(pio, sm):
        return -1


class OutputEncoder:
    """Optional MT6701CT SSI absolute output-shaft encoder. Hi-Z when disabled."""

    name = "output_encoder"

    def __init__(self, config):
        self.config = config
        self._log = get_logger("output_encoder")
        self.started = False
        c = self.config
        self.enabled = bool(c.require("hardware.output_encoder.enable"))
        self.pin_cs = int(c.require("hardware.output_encoder.pin_cs"))
        self.pin_do = int(c.require("hardware.output_encoder.pin_do"))
        self.pin_clk = int(c.require("hardware.output_encoder.pin_clk"))
        self.pio = int(c.require("hardware.output_encoder.pio"))
        self.clk_hz = int(c.require("hardware.output_encoder.clk_hz"))
        self.sign = -1 if c.require("hardware.output_encoder.invert") else 1
        self.max_bad_frames = max(1, int(c.require("hardware.output_encoder.max_bad_frames")))
        if not 0 <= self.pio <= 2:
            raise ValueError("hardware.output_encoder.pio must be 0-2")
        self.sm_index = 0
        self.sm_id = self.pio * _SM_PER_PIO + self.sm_index
        self.sm = None
        self.pins_hiz = True
        self.core1_owner = False
        self._c_mod = None
        self._c_buf = array("i", [0] * 9)
        self._frame_provider = None
        self._st = array("i", [0] * _ST_SIZE)

    def bind_c_engine(self, c_mod):
        self._c_mod = c_mod
        self.core1_owner = True

    def unbind_c_engine(self):
        self._c_mod = None
        self.core1_owner = False

    def _sync_c(self):
        if self._c_mod is not None and self.enabled:
            self._c_mod.read_out_enc(self._c_buf)
            st = self._st
            st[_ST_RAW_ANGLE] = self._c_buf[0]
            st[_ST_LAST_MG] = self._c_buf[1]
            st[_ST_HEALTHY] = self._c_buf[2]
            st[_ST_READS] = self._c_buf[3]
            st[_ST_CRC_ERRS] = self._c_buf[4]
            st[_ST_FIELD_ERRS] = self._c_buf[5]
            st[_ST_LAST_ERR] = self._c_buf[6]
            st[_ST_ACCUM] = self._c_buf[7]
            st[_ST_TIMEOUTS] = self._c_buf[8]
            return True
        return False

    def set_frame_provider(self, fn):
        """Attach a host-test callable returning a raw 24-bit frame (or -1 on timeout)."""
        self._frame_provider = fn

    def start(self):
        self.started = True
        c = self.config
        self.enabled = bool(c.require("hardware.output_encoder.enable"))
        self.sign = -1 if c.require("hardware.output_encoder.invert") else 1
        self.max_bad_frames = max(1, int(c.require("hardware.output_encoder.max_bad_frames")))
        st = self._st
        for i in range(_ST_SIZE):
            st[i] = 0
        if not self.enabled:
            self.sm = None
            self.pins_hiz = True
            self._log.info("Output encoder: disabled (GP%d/GP%d/GP%d Hi-Z)",
                           self.pin_cs, self.pin_do, self.pin_clk)
            return
        if self._frame_provider is not None:
            self.pins_hiz = False
            self.sample()
            self._log.info("Output encoder: enabled (frame provider, angle=%d)",
                           st[_ST_RAW_ANGLE])
            return
        if rp2 is None or Pin is None or mt6701_ssi_pio is None:
            self.pins_hiz = False
            self._log.warning("PIO not available (host/mock mode): output encoder idle")
            return
        pin_cs = Pin(self.pin_cs, Pin.OUT, value=1)
        pin_do = Pin(self.pin_do, Pin.IN, Pin.PULL_UP)   # unplugged cable reads 0xFFFFFF (bad CRC/Mg)
        pin_clk = Pin(self.pin_clk, Pin.OUT, value=1)
        self.sm = rp2.StateMachine(
            self.sm_id,
            mt6701_ssi_pio,
            freq=self.clk_hz * 2,
            set_base=pin_cs,
            in_base=pin_do,
            sideset_base=pin_clk,
        )
        self.sm.active(1)
        self.pins_hiz = False
        self.sample()
        self._log.info("Output encoder: MT6701CT SSI on GP%d/~CS GP%d/DO GP%d/CLK PIO%d SM%d",
                       self.pin_cs, self.pin_do, self.pin_clk, self.pio, self.sm_index)

    def release_hiz(self):
        """Deactivate PIO and return output encoder pins to Hi-Z (only if previously claimed)."""
        self.core1_owner = False
        if self.sm is not None:
            self.sm.active(0)
            self.sm = None
        if not self.pins_hiz:
            if Pin is not None:
                Pin(self.pin_cs, Pin.IN, None)
                Pin(self.pin_do, Pin.IN, None)
                Pin(self.pin_clk, Pin.IN, None)
            self.pins_hiz = True

    def shutdown(self):
        self.release_hiz()
        self.started = False

    def reconfigure(self):
        """Apply updated output_encoder config while stopped (Core 0 only)."""
        if self.core1_owner:
            raise RuntimeError("output_encoder is owned by Core 1")
        self.release_hiz()
        self.start()

    @micropython.native
    def _ingest(self, frame24):
        st = self._st
        st[_ST_READS] = (st[_ST_READS] + 1) & 0x0FFFFFFF
        if frame24 < 0:
            st[_ST_TIMEOUTS] = (st[_ST_TIMEOUTS] + 1) & 0x0FFFFFFF
            st[_ST_LAST_ERR] = _ERR_TIMEOUT
            bad = st[_ST_BAD_STREAK] + 1
            st[_ST_BAD_STREAK] = bad
            if bad >= self.max_bad_frames:
                st[_ST_HEALTHY] = 0
            return self.sign * st[_ST_ACCUM]

        d18 = (frame24 >> 6) & 0x3FFFF
        angle = d18 >> 4
        mg = d18 & 0x0F
        rx_crc = frame24 & 0x3F
        tab = _CRC6_TAB
        c = tab[(d18 >> 12) & 0x3F]
        c = tab[c ^ ((d18 >> 6) & 0x3F)]
        c = tab[c ^ (d18 & 0x3F)]
        st[_ST_LAST_MG] = mg

        if c != rx_crc:
            st[_ST_CRC_ERRS] = (st[_ST_CRC_ERRS] + 1) & 0x0FFFFFFF
            st[_ST_LAST_ERR] = _ERR_CRC
            bad = st[_ST_BAD_STREAK] + 1
            st[_ST_BAD_STREAK] = bad
            if bad >= self.max_bad_frames:
                st[_ST_HEALTHY] = 0
            return self.sign * st[_ST_ACCUM]

        if ((mg & 3) != 0) or ((mg & MG_LOSS) != 0):
            st[_ST_FIELD_ERRS] = (st[_ST_FIELD_ERRS] + 1) & 0x0FFFFFFF
            st[_ST_LAST_ERR] = _ERR_FIELD
            bad = st[_ST_BAD_STREAK] + 1
            st[_ST_BAD_STREAK] = bad
            if bad >= self.max_bad_frames:
                st[_ST_HEALTHY] = 0
            return self.sign * st[_ST_ACCUM]

        st[_ST_BAD_STREAK] = 0
        st[_ST_HEALTHY] = 1
        st[_ST_LAST_ERR] = _ERR_NONE
        if st[_ST_SEEDED] == 0:
            st[_ST_RAW_ANGLE] = angle
            st[_ST_ACCUM] = 0
            st[_ST_SEEDED] = 1
        else:
            delta = angle - st[_ST_RAW_ANGLE]
            if delta > 8191:
                delta -= ENC_COUNTS
            elif delta < -HALF_TURN:
                delta += ENC_COUNTS
            st[_ST_RAW_ANGLE] = angle
            st[_ST_ACCUM] += delta
        return self.sign * st[_ST_ACCUM]

    @micropython.native
    def sample(self):
        """Read one 24-bit frame (owning core only) and return unwrapped count. No allocation."""
        if not self.enabled:
            return 0
        if self._frame_provider is not None:
            raw = self._frame_provider()
        elif self.sm is not None:
            raw = _pio_xfer24(self.pio, self.sm_index)
        else:
            return self.sign * self._st[_ST_ACCUM]
        return self._ingest(raw)

    @micropython.native
    def count(self):
        """Signed unwrapped output-shaft count since start. No allocation."""
        if not self.enabled:
            return 0
        if (self.sm is None and self._frame_provider is None) or self.core1_owner:
            return self.sign * self._st[_ST_ACCUM]
        return self.sample()

    @micropython.native
    def is_healthy(self):
        """True once valid frames arrive and consecutive errors remain below max_bad_frames."""
        self._sync_c()
        return self._st[_ST_HEALTHY] != 0

    def angle(self):
        self._sync_c()
        return self._st[_ST_RAW_ANGLE]

    def angle_deg(self):
        self._sync_c()
        return round(self._st[_ST_RAW_ANGLE] * 360.0 / ENC_COUNTS, 2)

    def fault_reason(self):
        if not self.enabled:
            return "disabled"
        self._sync_c()
        if self._st[_ST_HEALTHY] != 0:
            return "none"
        err = _ERR_NAMES[self._st[_ST_LAST_ERR]]
        return "no valid frame" if err == "none" else err

    def get_status(self):
        self._sync_c()
        st = self._st
        return {
            "enabled": self.enabled,
            "pins_hiz": self.pins_hiz,
            "healthy": self.is_healthy(),
            "fault": self.fault_reason(),
            "count": self.sign * st[_ST_ACCUM] if self.enabled else 0,
            "angle": st[_ST_RAW_ANGLE],
            "angle_deg": self.angle_deg(),
            "mg": st[_ST_LAST_MG],
            "reads": st[_ST_READS],
            "crc_errors": st[_ST_CRC_ERRS],
            "field_errors": st[_ST_FIELD_ERRS],
            "timeouts": st[_ST_TIMEOUTS],
        }

    def __repr__(self):
        if not self.enabled:
            return "<OutputEncoder: disabled (GP{}/GP{}/GP{} Hi-Z)>".format(
                self.pin_cs, self.pin_do, self.pin_clk)
        return "<OutputEncoder: GP{}/GP{}/GP{} angle={} healthy={} count={}>".format(
            self.pin_cs, self.pin_do, self.pin_clk, self._st[_ST_RAW_ANGLE],
            self.is_healthy(), self.sign * self._st[_ST_ACCUM])

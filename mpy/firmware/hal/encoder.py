# SPDX-License-Identifier: GPL-3.0-only AND BSD-3-Clause
# Copyright (C) 2026 ibScale
#
# The PIO program below is derived from pico-examples pio/quadrature_encoder and
# stays under BSD-3-Clause:
#   Copyright (c) 2023 Raspberry Pi (Trading) Ltd.
# Full license text: mpy/LICENSE.BSD-3-Clause.txt
#
# encoder.py - Drive motor quadrature encoder, decoded in PIO (4x, no CPU involvement).
#
# The state machine keeps the count in its Y register and pushes it to the RX FIFO on every
# sample (non-blocking, so the FIFO always holds the latest few counts). count() drains the
# FIFO and keeps the newest value, reading the PIO registers directly in viper: no allocation,
# so Core 1 can call it in its loop.
#
# Program: the pico-examples quadrature_encoder (BSD-3-Clause, Raspberry Pi). Each sample builds
# a 4-bit index (previous A/B state << 2 | new A/B state) and "mov pc, isr" jumps straight into
# the 16-entry transition table at the start of the program, so it has to sit at instruction
# offset 0. The SDK places programs at the highest free offset, so the program is padded to all
# 32 instructions: it owns its PIO block and always loads at 0.
#
# Pins: A and B on adjacent GPIOs (pin_a, pin_b; on Feeder_RP2350, B=GP8 and A=GP9, so
# in_base = min(pin_a, pin_b) = GP8). A transition skipping a state (00 <-> 11) is
# ignored rather than counted; at the PIO sample rate (~10 cycles per sample) that only happens
# on noise.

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

if rp2 is not None and hasattr(rp2, "asm_pio"):
    @rp2.asm_pio(in_shiftdir=rp2.PIO.SHIFT_LEFT, out_shiftdir=rp2.PIO.SHIFT_RIGHT)
    def quadrature_pio():
        # Transition table, index = previous state << 2 | new state (state = B << 1 | A)
        jmp("update")           # 00 -> 00
        jmp("decrement")        # 00 -> 01
        jmp("increment")        # 00 -> 10
        jmp("update")           # 00 -> 11 (skipped a state: ignore)
        jmp("increment")        # 01 -> 00
        jmp("update")           # 01 -> 01
        jmp("update")           # 01 -> 10 (ignore)
        jmp("decrement")        # 01 -> 11
        jmp("decrement")        # 10 -> 00
        jmp("update")           # 10 -> 01 (ignore)
        jmp("update")           # 10 -> 10
        jmp("increment")        # 10 -> 11
        jmp("update")           # 11 -> 00 (ignore)
        jmp("increment")        # 11 -> 01
        label("decrement")
        jmp(y_dec, "update")    # 11 -> 10: "jmp y--" to the next address is a plain decrement
        wrap_target()
        label("update")
        mov(isr, y)             # 11 -> 11
        push(noblock)
        out(isr, 2)             # previous state (kept in OSR) into the index
        in_(pins, 2)            # new state
        mov(osr, isr)           # remember it for the next sample
        mov(pc, isr)            # computed jump into the table
        label("increment")      # no increment instruction: negate, decrement, negate
        mov(y, invert(y))
        jmp(y_dec, "increment_cont")
        label("increment_cont")
        mov(y, invert(y))
        wrap()
        # Pad to 32 instructions so the program can only load at offset 0
        nop()
        nop()
        nop()
        nop()
        nop()
        nop()
        nop()
        nop()
else:
    quadrature_pio = None


if rp2 is not None:
    @micropython.viper
    def _latest(pio: int, sm: int, cache: ptr32) -> int:
        """Drain one SM's RX FIFO and return the newest count (signed), updating cache."""
        base = int(0x50200000) + pio * 0x100000     # PIO0/1/2 on the RP2350 (int(): the literal
                                                    # is above the small-int range)
        fstat = ptr32(base + 0x004)
        rxf = ptr32(base + 0x020 + sm * 4)
        empty = 0x100 << sm                         # FSTAT.RXEMPTY
        spins = 64
        while (int(fstat[0]) & empty) and spins > 0:
            spins -= 1
        v = int(cache[0])
        while not (int(fstat[0]) & empty):
            v = int(rxf[0])
            cache[0] = v
        return v
else:
    def _latest(pio, sm, cache):
        return int(cache[0])


class Encoder:
    """Quadrature count of the drive motor. count() is allocation-free (safe on Core 1)."""

    name = "encoder"

    def __init__(self, config):
        self.config = config
        self._log = get_logger("encoder")
        self.started = False
        self.pin_a = config.require("hardware.encoder.pin_a")
        pin_b = config.get("hardware.encoder.pin_b")
        self.pin_b = (self.pin_a + 1) if pin_b is None else int(pin_b)
        if abs(self.pin_a - self.pin_b) != 1:
            raise ValueError("hardware.encoder pin_a and pin_b must be adjacent GPIOs")
        self.pin_base = self.pin_a if self.pin_a < self.pin_b else self.pin_b
        self.pio = config.require("hardware.encoder.pio")
        self.pull = config.require("hardware.encoder.pull")
        self.sign = -1 if config.require("hardware.encoder.invert") else 1
        if not 0 <= self.pio <= 2:
            raise ValueError("hardware.encoder.pio must be 0-2")
        self.sm_id = self.pio * _SM_PER_PIO         # SM0 of the block
        self.sm = None
        self._cache = array("i", [0])
        self.core1_owner = False

    def start(self):
        """Claim the pins and the whole PIO block, start counting from 0."""
        self.started = True
        self._cache[0] = 0
        if rp2 is None or Pin is None or quadrature_pio is None:
            self._log.warning("PIO not available (host/mock mode): encoder reads 0")
            return
        pull = {"up": Pin.PULL_UP, "down": Pin.PULL_DOWN}.get(self.pull)
        pin_base = Pin(self.pin_base, Pin.IN, pull)
        Pin(self.pin_base + 1, Pin.IN, pull)
        rp2.PIO(self.pio).remove_program()          # the decoder needs all 32 instructions
        self.sm = rp2.StateMachine(self.sm_id, quadrature_pio, in_base=pin_base)
        self.sm.exec("set(y, 0)")
        self.sm.active(1)
        self._log.info("Encoder on GP%d(A)/GP%d(B), PIO%d SM0 (4x quadrature in hardware)",
                       self.pin_a, self.pin_b, self.pio)

    @micropython.native
    def sample(self):
        """Sample the PIO FIFO (owning core only) and update cached count. No allocation."""
        if self.sm is None:
            return self.sign * self._cache[0]
        return self.sign * _latest(self.pio, 0, self._cache)

    @micropython.native
    def count(self):
        """Signed tick count since start (feed direction counts up). No allocation."""
        if self.sm is None or self.core1_owner:
            return self.sign * self._cache[0]
        return self.sample()

    def shutdown(self):
        self.core1_owner = False
        if self.sm is not None:
            self.sm.active(0)
            self.sm = None
        self.started = False

    def __repr__(self):
        return "<Encoder: GP{}(A)/GP{}(B) PIO{} count={}>".format(self.pin_a, self.pin_b, self.pio,
                                                                  self.count())

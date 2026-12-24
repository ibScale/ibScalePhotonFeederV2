# SPDX-License-Identifier: GPL-3.0-only AND BSD-3-Clause
# Copyright (C) 2026 ibScale
#
# The PIO program below is derived from pico-examples pio/onewire/onewire_library and
# stays under BSD-3-Clause:
#   Copyright (c) 2023 mjcross
# Full license text: mpy/LICENSE.BSD-3-Clause.txt
#
# onewire.py - 1-Wire bus master in PIO: reset/presence and byte transfers, standard speed.
#
# Program: the pico-examples onewire_library PIO program (BSD-3-Clause, mjcross), clocked at
# 1 MHz so one cycle is 1 us. The pin is driven open-drain: its output value stays 0 and the
# side-set toggles the pin direction (side 1 = output = bus low, side 0 = input = released, the
# pull-up takes it high on J3.5 / GP4).
#
#   reset_bus: 480 us low, release, sample presence at ~70 us, push the pin level, wait out the
#              rest of the 960 us reset/presence sequence.
#   fetch_bit: one time slot per OSR bit (autopull, 8 bits, LSB first). '1' = 6 us low then
#              released, bus sampled at ~13 us; '0' = 60 us low. Every slot shifts the sampled
#              (or written 0) bit into the ISR, autopushed per byte, so writing 0xFF reads a byte.
#
# A reset is started by exec'ing a jump to reset_bus, i.e. the program's load offset, which
# MicroPython records in the program object once the StateMachine has loaded it.
#
# Used from Core 0 only (slot EEPROM reads at boot and floor programming): calls block for the
# length of the transfer, ~0.6 ms per byte.

import time

try:
    import rp2
    from machine import Pin
except ImportError:
    rp2 = None
    Pin = None

_PROG_OFFSET_PIO0 = 1           # rp2 program object: [data, offset PIO0, offset PIO1, offset PIO2, ...]
_STRONG_PULLUP_ON = 0xF001      # set(pins, 1).side(1): drive pin actively high
_STRONG_PULLUP_OFF = 0xE000     # set(pins, 0).side(0): output latch 0, release to open-drain

if rp2 is not None and hasattr(rp2, "asm_pio"):
    @rp2.asm_pio(
        set_init=rp2.PIO.IN_LOW,
        sideset_init=rp2.PIO.IN_LOW,
        side_pindir=True,
        in_shiftdir=rp2.PIO.SHIFT_RIGHT,
        out_shiftdir=rp2.PIO.SHIFT_RIGHT,
        autopush=True,
        autopull=True,
        push_thresh=8,
        pull_thresh=8,
    )
    def onewire_master_pio():
        label("reset_bus")                          # must stay the first instruction
        set(x, 28).side(1)[15]                      # bus low 16 us
        label("loop_a")
        jmp(x_dec, "loop_a").side(1)[15]            # + 29 x 16 us = 480 us
        set(x, 8).side(0)[6]                        # release
        label("loop_b")
        jmp(x_dec, "loop_b").side(0)[6]             # sample at ~70 us
        mov(isr, pins).side(0)                      # bit 0 = bus level (0 = presence pulse)
        push().side(0)
        set(x, 24).side(0)[7]
        label("loop_c")
        jmp(x_dec, "loop_c").side(0)[15]            # rest of the presence window
        wrap_target()
        label("fetch_bit")
        out(x, 1).side(0)                           # next bit to send (stalls released when idle)
        jmp(not_x, "send_0").side(1)[5]             # bus low 6 us
        set(x, 2).side(0)[6]                        # '1': release, sample at ~13 us (< 15 us t_MSR max)
        in_(pins, 1).side(0)[6]
        label("loop_e")
        jmp(x_dec, "loop_e").side(0)[15]            # end of the slot
        jmp("fetch_bit").side(0)
        label("send_0")
        set(x, 2).side(1)[5]                        # '0': keep the bus low
        label("loop_d")
        jmp(x_dec, "loop_d").side(1)[15]            # ~60 us low in total
        in_(null, 1).side(0)[8]                     # release, record the 0, recovery
        wrap()
else:
    onewire_master_pio = None


class OneWireTimeout(OSError):
    pass


class OneWirePIO:
    """One 1-Wire bus on one PIO state machine. Not a service: hal/ds28e07.py owns it."""

    def __init__(self, pin, pio, sm_index=0):
        self.pin_num = pin
        self.pio = pio
        self.sm_id = pio * 4 + sm_index
        self.sm = None
        self._reset_instr = 0

    def start(self):
        if rp2 is None or onewire_master_pio is None:
            return False
        pin = Pin(self.pin_num, Pin.IN)             # external pull-up; output latch stays 0
        self.sm = rp2.StateMachine(self.sm_id, onewire_master_pio, freq=1_000_000,
                                   in_base=pin, sideset_base=pin, set_base=pin)
        offset = onewire_master_pio[_PROG_OFFSET_PIO0 + self.pio]
        self._reset_instr = 0x0000 | offset         # JMP (always) to reset_bus, side 0
        self.sm.active(1)
        return True

    def stop(self):
        if self.sm is not None:
            self.sm.active(0)
            self.sm = None
        if Pin is not None:
            Pin(self.pin_num, Pin.IN)               # release the bus

    def power_hold_ms(self, duration_ms):
        """Drive the bus actively high for duration_ms (EEPROM tPROG strong pull-up), then release."""
        if self.sm is None:
            time.sleep_ms(duration_ms)
            return
        self.sm.exec(_STRONG_PULLUP_ON)
        try:
            time.sleep_ms(duration_ms)
        finally:
            self.sm.exec(_STRONG_PULLUP_OFF)

    def _flush(self):
        while self.sm.rx_fifo():
            self.sm.get()

    def _get(self, timeout_us):
        deadline = time.ticks_add(time.ticks_us(), timeout_us)
        while not self.sm.rx_fifo():
            if time.ticks_diff(deadline, time.ticks_us()) < 0:
                raise OneWireTimeout("1-Wire: no response from the PIO")
        return self.sm.get(None, 24)                # byte arrives in bits 31:24

    def reset(self):
        """Reset pulse; True if a device answered with a presence pulse."""
        self._flush()
        self.sm.exec(self._reset_instr)
        deadline = time.ticks_add(time.ticks_us(), 2000)
        while not self.sm.rx_fifo():
            if time.ticks_diff(deadline, time.ticks_us()) < 0:
                raise OneWireTimeout("1-Wire: reset did not complete")
        # The SM finishes the presence window before it takes the next byte, so the caller
        # can queue the ROM command straight away.
        return (self.sm.get() & 1) == 0

    def write_byte(self, b):
        self.sm.put(b & 0xFF)
        self._get(2000)                             # the slots' echo

    def read_byte(self):
        self.sm.put(0xFF)                           # read slots: master writes 1s
        return self._get(2000)

    def write(self, data):
        for b in data:
            self.write_byte(b)

    def read(self, n):
        buf = bytearray(n)
        for i in range(n):
            buf[i] = self.read_byte()
        return buf

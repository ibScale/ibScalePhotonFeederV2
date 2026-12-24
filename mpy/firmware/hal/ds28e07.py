# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# ds28e07.py - Slot EEPROM on the rail: DS28E07 1-Wire master (memory functions, CRCs).
#
# Implemented from the DS28E07 datasheet (references/DS28E07.pdf), standard speed, one device
# on the bus (Skip ROM). The other end is a real DS28E07 in a LumenPNP slot or the PhotonRailsRP2350
# emulator; both are covered:
#   - Write Scratchpad only arms a copy for a full, 8-byte-aligned row (E[2:0] = 111b), so writes
#     are read-modify-write of whole rows.
#   - The device's CRC-16 (poly 0x8005, reflected 0xA001) is sent inverted, LSB first.
#   - Copy Scratchpad needs the TA1, TA2, E/S authorisation exactly as read back, then tPROG
#     (14 ms, >= 12 ms max) with strong pull-up, after which the device sends alternating 1s and 0s.
#   - After the last byte of a command the slave has to queue its reply before the next read
#     slot. The emulator needs ~40 us for that, so byte_gap_us is waited before reading.
#
# Hardware only: what byte 0 means (the LumenPNP slot address) is base/feeder_id.py.

import time

from ..core.logger import get_logger
from ..core.mp_compat import micropython
from .onewire import OneWirePIO, OneWireTimeout

EEPROM_SIZE = 128
ROW = 8
FAMILY_CODE = 0x2D
TPROG_MS = 14

CMD_READ_ROM = 0x33
CMD_SKIP_ROM = 0xCC
CMD_READ_MEMORY = 0xF0
CMD_WRITE_SCRATCHPAD = 0x0F
CMD_READ_SCRATCHPAD = 0xAA
CMD_COPY_SCRATCHPAD = 0x55


# Precomputed Dallas/Maxim CRC-8 lookup table (polynomial X^8 + X^5 + X^4 + 1)
# 256 bytes for O(1) table lookup per byte in native execution
_CRC8_TABLE = bytes([
    0x00, 0x5E, 0xBC, 0xE2, 0x61, 0x3F, 0xDD, 0x83,
    0xC2, 0x9C, 0x7E, 0x20, 0xA3, 0xFD, 0x1F, 0x41,
    0x9D, 0xC3, 0x21, 0x7F, 0xFC, 0xA2, 0x40, 0x1E,
    0x5F, 0x01, 0xE3, 0xBD, 0x3E, 0x60, 0x82, 0xDC,
    0x23, 0x7D, 0x9F, 0xC1, 0x42, 0x1C, 0xFE, 0xA0,
    0xE1, 0xBF, 0x5D, 0x03, 0x80, 0xDE, 0x3C, 0x62,
    0xBE, 0xE0, 0x02, 0x5C, 0xDF, 0x81, 0x63, 0x3D,
    0x7C, 0x22, 0xC0, 0x9E, 0x1D, 0x43, 0xA1, 0xFF,
    0x46, 0x18, 0xFA, 0xA4, 0x27, 0x79, 0x9B, 0xC5,
    0x84, 0xDA, 0x38, 0x66, 0xE5, 0xBB, 0x59, 0x07,
    0xDB, 0x85, 0x67, 0x39, 0xBA, 0xE4, 0x06, 0x58,
    0x19, 0x47, 0xA5, 0xFB, 0x78, 0x26, 0xC4, 0x9A,
    0x65, 0x3B, 0xD9, 0x87, 0x04, 0x5A, 0xB8, 0xE6,
    0xA7, 0xF9, 0x1B, 0x45, 0xC6, 0x98, 0x7A, 0x24,
    0xF8, 0xA6, 0x44, 0x1A, 0x99, 0xC7, 0x25, 0x7B,
    0x3A, 0x64, 0x86, 0xD8, 0x5B, 0x05, 0xE7, 0xB9,
    0x8C, 0xD2, 0x30, 0x6E, 0xED, 0xB3, 0x51, 0x0F,
    0x4E, 0x10, 0xF2, 0xAC, 0x2F, 0x71, 0x93, 0xCD,
    0x11, 0x4F, 0xAD, 0xF3, 0x70, 0x2E, 0xCC, 0x92,
    0xD3, 0x8D, 0x6F, 0x31, 0xB2, 0xEC, 0x0E, 0x50,
    0xAF, 0xF1, 0x13, 0x4D, 0xCE, 0x90, 0x72, 0x2C,
    0x6D, 0x33, 0xD1, 0x8F, 0x0C, 0x52, 0xB0, 0xEE,
    0x32, 0x6C, 0x8E, 0xD0, 0x53, 0x0D, 0xEF, 0xB1,
    0xF0, 0xAE, 0x4C, 0x12, 0x91, 0xCF, 0x2D, 0x73,
    0xCA, 0x94, 0x76, 0x28, 0xAB, 0xF5, 0x17, 0x49,
    0x08, 0x56, 0xB4, 0xEA, 0x69, 0x37, 0xD5, 0x8B,
    0x57, 0x09, 0xEB, 0xB5, 0x36, 0x68, 0x8A, 0xD4,
    0x95, 0xCB, 0x29, 0x77, 0xF4, 0xAA, 0x48, 0x16,
    0xE9, 0xB7, 0x55, 0x0B, 0x88, 0xD6, 0x34, 0x6A,
    0x2B, 0x75, 0x97, 0xC9, 0x4A, 0x14, 0xF6, 0xA8,
    0x74, 0x2A, 0xC8, 0x96, 0x15, 0x4B, 0xA9, 0xF7,
    0xB6, 0xE8, 0x0A, 0x54, 0xD7, 0x89, 0x6B, 0x35,
])


@micropython.native
def crc8(data):
    """Dallas/Maxim 1-Wire CRC-8 using precomputed lookup table."""
    crc = 0
    table = _CRC8_TABLE
    for byte in data:
        crc = table[crc ^ byte]
    return crc


@micropython.native
def crc16_update(crc, byte):
    """Shift one byte into a Dallas/Maxim 1-Wire CRC-16 (polynomial X^16 + X^15 + X^2 + 1,
    init 0x0000; the device transmits it inverted, LSB first)."""
    crc ^= byte
    for _ in range(8):
        crc = (crc >> 1) ^ 0xA001 if (crc & 1) else (crc >> 1)
    return crc


def crc16(data, crc=0):
    """CRC-16 of a byte sequence (crc16_update over each byte)."""
    for b in data:
        crc = crc16_update(crc, b)
    return crc


class DS28E07Error(Exception):
    pass


class DS28E07Master:
    """The slot's DS28E07: ROM ID, memory read, verified row writes. Retries every transaction."""

    name = "eeprom"

    def __init__(self, config):
        self.config = config
        self._log = get_logger("eeprom")
        self.started = False
        self.pin = config.require("onewire.ds28e07.pin")
        self.pio = config.require("onewire.ds28e07.pio")
        self.byte_gap_us = config.require("onewire.ds28e07.byte_gap_us")
        self.retries = max(1, config.require("onewire.ds28e07.retries"))
        self.bus = OneWirePIO(self.pin, self.pio)
        self.rom = None             # 8-byte ROM ID once read
        self.errors = 0

    def start(self):
        """Claim the pin and PIO1 SM0; probe for a device (absence is not an error)."""
        self.started = True
        if not self.bus.start():
            self._log.warning("PIO not available (host/mock mode): no slot EEPROM")
            return
        try:
            self.rom = self.read_rom()
        except DS28E07Error as e:
            self._log.info("Slot EEPROM not found on GP%d (%s)", self.pin, e)
            return
        if self.rom[0] == FAMILY_CODE:
            self._log.info("DS28E07 on GP%d, ROM %s", self.pin, self.rom.hex())
        else:
            self._log.warning("1-Wire device on GP%d has family 0x%02x (expected 0x%02x), ROM %s",
                              self.pin, self.rom[0], FAMILY_CODE, self.rom.hex())

    # ------------------------------------------------------------------ transactions

    def _retry(self, fn, *args):
        err = None
        for _ in range(self.retries):
            try:
                return fn(*args)
            except (DS28E07Error, OneWireTimeout) as e:
                err = e
                self.errors += 1
                time.sleep_ms(2)
        raise DS28E07Error(str(err))

    def _begin(self, cmd):
        if not self.bus.reset():
            raise DS28E07Error("no presence pulse")
        self.bus.write_byte(CMD_SKIP_ROM)
        self.bus.write_byte(cmd)

    def _gap(self):
        if self.byte_gap_us:
            time.sleep_us(self.byte_gap_us)

    def _check_crc16(self, sent):
        lo = self.bus.read_byte()
        hi = self.bus.read_byte()
        if (lo | hi << 8) ^ 0xFFFF != crc16(sent):
            raise DS28E07Error("CRC-16 mismatch")

    def _read_rom_once(self):
        if not self.bus.reset():
            raise DS28E07Error("no presence pulse")
        self.bus.write_byte(CMD_READ_ROM)
        self._gap()
        rom = bytes(self.bus.read(8))
        if crc8(rom[:7]) != rom[7]:
            raise DS28E07Error("ROM CRC-8 mismatch")
        return rom

    def read_rom(self):
        """64-bit ROM ID (family, serial, CRC-8), CRC-checked."""
        return self._retry(self._read_rom_once)

    def _read_once(self, addr, length):
        self._begin(CMD_READ_MEMORY)
        self.bus.write_byte(addr & 0xFF)
        self.bus.write_byte(0x00)
        self._gap()
        return bytes(self.bus.read(length))

    def read_memory(self, addr, length):
        """Read user memory (0-127). Read Memory has no CRC, so it is read twice and compared."""
        if not (0 <= addr < EEPROM_SIZE and 0 < length <= EEPROM_SIZE - addr):
            raise ValueError("read outside the 128-byte memory")

        def twice():
            a = self._read_once(addr, length)
            if a != self._read_once(addr, length):
                raise DS28E07Error("read mismatch")
            return a
        return self._retry(twice)

    def _write_row_once(self, row, data8):
        # 1) Write Scratchpad: full aligned row, so the device returns its CRC-16
        self._begin(CMD_WRITE_SCRATCHPAD)
        self.bus.write_byte(row)
        self.bus.write_byte(0x00)
        self.bus.write(data8)
        self._gap()
        self._check_crc16(bytes((CMD_WRITE_SCRATCHPAD, row, 0x00)) + data8)
        # 2) Read Scratchpad: address echo, E/S, data, CRC-16
        self._begin(CMD_READ_SCRATCHPAD)
        self._gap()
        ta1 = self.bus.read_byte()
        ta2 = self.bus.read_byte()
        es = self.bus.read_byte()
        sp = bytes(self.bus.read(ROW))
        self._check_crc16(bytes((CMD_READ_SCRATCHPAD, ta1, ta2, es)) + sp)
        if ta1 != row or ta2 != 0 or es & 0x20 or es & 0x07 != 0x07 or sp != data8:
            raise DS28E07Error("scratchpad check failed (TA %02x%02x, E/S %02x)" % (ta2, ta1, es))
        # 3) Copy Scratchpad with the authorisation pattern, then tPROG with strong pull-up
        self._begin(CMD_COPY_SCRATCHPAD)
        self.bus.write(bytes((ta1, ta2, es)))
        if hasattr(self.bus, "power_hold_ms"):
            self.bus.power_hold_ms(TPROG_MS)
        else:
            time.sleep_ms(TPROG_MS)
        # 4) Done: the device now sends alternating bits (0x55 or 0xAA as a byte)
        if self.bus.read_byte() not in (0x55, 0xAA):
            raise DS28E07Error("no copy-complete pattern")

    def write_memory(self, addr, data):
        """Write user memory: read-modify-write of each affected row, unchanged rows skipped,
        then the whole range is read back and compared. Raises DS28E07Error on failure."""
        data = bytes(data)
        end = addr + len(data)
        if not (0 <= addr and 0 < len(data) and end <= EEPROM_SIZE):
            raise ValueError("write outside the 128-byte memory")
        for row in range(addr - addr % ROW, end, ROW):
            current = self.read_memory(row, ROW)
            merged = bytearray(current)
            for i in range(ROW):
                if addr <= row + i < end:
                    merged[i] = data[row + i - addr]
            if bytes(merged) != current:
                self._retry(self._write_row_once, row, bytes(merged))
        if self.read_memory(addr, len(data)) != data:
            raise DS28E07Error("verify failed")
        return True

    def shutdown(self):
        self.bus.stop()
        self.started = False

    def __repr__(self):
        return "<DS28E07Master: GP{} PIO{} rom={} errors={}>".format(
            self.pin, self.pio, self.rom.hex() if self.rom else None, self.errors)

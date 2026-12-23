# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# In-memory stand-in for the _feeder_ota partitions, for OTA tests.

import struct
import zlib

from firmware.core.ota import (
    _PICOBIN_END, _PICOBIN_ITEM_IMAGE_TYPE, _PICOBIN_START, _PICOBIN_TBYB_BIT, OTA_SLOT_A,
    OTA_SLOT_B, SECTOR_SIZE, SLOT_SIZE_DEFAULT, _find_picobin_image_type, patch_picobin_tbyb,
)


def picobin_sector0(tbyb=False):
    """A blank flash sector holding only a valid RP2350 ARM IMAGE_DEF."""
    s0 = bytearray(b"\xFF" * SECTOR_SIZE)
    itype = 0x1021 | (_PICOBIN_TBYB_BIT if tbyb else 0)
    struct.pack_into("<I", s0, 0x138, _PICOBIN_START)
    struct.pack_into("<BBH", s0, 0x13C, _PICOBIN_ITEM_IMAGE_TYPE, 1, itype)
    struct.pack_into("<I", s0, 0x140, _PICOBIN_END)
    return s0


class FakeOtaBackend:
    """In-memory RP2350 A/B partitions, plus the mask ROM's boot-slot choice."""

    def __init__(self, slot_size=SLOT_SIZE_DEFAULT, active_slot=OTA_SLOT_A):
        self.slot_size = slot_size
        self.slots = {
            OTA_SLOT_A: bytearray(b"\xFF" * slot_size),
            OTA_SLOT_B: bytearray(b"\xFF" * slot_size),
        }
        self.slots[active_slot][:SECTOR_SIZE] = picobin_sector0(tbyb=False)
        self.active_slot = active_slot
        self.buy_pending = False
        self.boot_type = 0
        self.last_reboot = None

    def _inactive(self):
        return OTA_SLOT_B if self.active_slot == OTA_SLOT_A else OTA_SLOT_A

    def _slot_valid(self, slot_id):
        found = _find_picobin_image_type(self.slots[slot_id][:SECTOR_SIZE])
        return found is not None, (bool(found[1] & _PICOBIN_TBYB_BIT) if found else False)

    def info(self):
        ina = self._inactive()
        _, active_tbyb = self._slot_valid(self.active_slot)
        other_valid, _ = self._slot_valid(ina)
        bp = self.buy_pending or active_tbyb
        return (
            True,
            self.active_slot,
            ina,
            bp,
            other_valid,
            0x001000,
            self.slot_size,
            0x0E1000,
            self.slot_size,
            0x1C1000,
            248 * 1024,
            self.boot_type,
            1 if bp else 0,
        )

    def read_slot_sector0(self, slot_id):
        return bytes(self.slots[slot_id][:SECTOR_SIZE])

    def slot_crc32(self, slot_id, length, sector0_bytes=None):
        if length > self.slot_size:
            raise ValueError("length out of bounds")
        crc = 0
        done = 0
        if sector0_bytes is not None and length > 0:
            first = min(length, SECTOR_SIZE)
            crc = zlib.crc32(sector0_bytes[:first], crc)
            done = first
        if done < length:
            crc = zlib.crc32(bytes(self.slots[slot_id][done:length]), crc)
        return crc

    def erase_slot_sector0(self, slot_id):
        if slot_id != self._inactive():
            raise ValueError("can only erase inactive slot")
        self.slots[slot_id][:SECTOR_SIZE] = b"\xFF" * SECTOR_SIZE

    def write_slot_sector(self, slot_id, offset, data_4k):
        if slot_id != self._inactive():
            raise ValueError("can only write inactive slot")
        if (offset & (SECTOR_SIZE - 1)) != 0 or len(data_4k) != SECTOR_SIZE or offset + SECTOR_SIZE > self.slot_size:
            raise ValueError("invalid sector write")
        self.slots[slot_id][offset : offset + SECTOR_SIZE] = data_4k

    def explicit_buy(self):
        s0 = bytearray(self.slots[self.active_slot][:SECTOR_SIZE])
        patch_picobin_tbyb(s0, False)
        self.slots[self.active_slot][:SECTOR_SIZE] = s0
        ina = self._inactive()
        self.slots[ina][:SECTOR_SIZE] = b"\xFF" * SECTOR_SIZE
        self.buy_pending = False
        return 0

    def reboot_flash_update(self, slot_id, delay_ms=80):
        self.last_reboot = ("flash_update", slot_id, delay_ms)

    def reboot_normal(self, delay_ms=80):
        self.last_reboot = ("normal", 0, delay_ms)

    def simulate_reset(self):
        """Mirror RP2350 mask-ROM slot selection after last_reboot or watchdog reset."""
        req = self.last_reboot
        self.last_reboot = None
        va, ta = self._slot_valid(OTA_SLOT_A)
        vb, tb = self._slot_valid(OTA_SLOT_B)
        if req is not None and req[0] == "flash_update":
            target = req[1]
            tv, tt = (va, ta) if target == OTA_SLOT_A else (vb, tb)
            if tv:
                self.active_slot = target
                self.boot_type = 4
                self.buy_pending = tt
                if not tt:
                    # Non-TBYB FLASH_UPDATE immediately invalidates opposite partition.
                    other = OTA_SLOT_B if target == OTA_SLOT_A else OTA_SLOT_A
                    self.slots[other][:SECTOR_SIZE] = b"\xFF" * SECTOR_SIZE
                return self.active_slot
        # NORMAL boot: non-TBYB image always beats TBYB image.
        self.boot_type = 0
        if va and not ta and (not vb or tb):
            self.active_slot = OTA_SLOT_A
            self.buy_pending = False
        elif vb and not tb and (not va or ta):
            self.active_slot = OTA_SLOT_B
            self.buy_pending = False
        elif va and not ta:
            self.active_slot = OTA_SLOT_A
            self.buy_pending = False
        elif vb and not tb:
            self.active_slot = OTA_SLOT_B
            self.buy_pending = False
        elif va:
            self.active_slot = OTA_SLOT_A
            self.buy_pending = ta
        elif vb:
            self.active_slot = OTA_SLOT_B
            self.buy_pending = tb
        return self.active_slot

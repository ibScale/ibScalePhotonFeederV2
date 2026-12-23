# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# feeder_id.py - The feeder's Photon identity: bus address (slot) and UUID.
#
# Address: with system.slot_id = "eeprom" (LumenPNP behaviour) it is byte 0 of the slot's DS28E07
# on the rail, read at boot. 1-239 is a programmed feeder slot (240 is reserved for rail auto-address
# probes and 241-254 for smart rails); anything else (0xFF blank, 0, >=240, or no EEPROM)
# leaves the feeder at 255, where it answers only broadcasts, until the host programs a floor
# address. A number in system.slot_id overrides the EEPROM.
#
# UUID: Photon identifies feeders by a 12-byte UUID (the STM32 96-bit ID on the reference board).
# The RP2354A's unique ID is 8 bytes, so the UUID is those 8 bytes plus a CRC-32 of them: stable
# for the life of the chip and across firmware versions. system.uuid (24 hex digits) overrides it.

import binascii

from ..core.logger import get_logger

UUID_LEN = 12
SLOT_ID_MAX = 239
UNPROGRAMMED = 255


class FeederId:
    """address (1-239, or 255 unprogrammed), uuid (12 bytes), program(address)."""

    name = "feeder_id"

    def __init__(self, config, eeprom=None, system=None, on_address_change=None):
        self.config = config
        self._log = get_logger("feeder_id")
        self.started = False
        self.eeprom = eeprom
        self._system = system
        self.on_address_change = on_address_change
        slot = config.require("system.slot_id")
        self.fixed = None if slot == "eeprom" else int(slot)
        if self.fixed is not None and not 1 <= self.fixed <= SLOT_ID_MAX:
            raise ValueError('system.slot_id must be "eeprom" or 1-{}'.format(SLOT_ID_MAX))
        self.uuid = self._make_uuid(config.get("system.uuid"),
                                    system.uid if system is not None else b"")
        self.address = UNPROGRAMMED
        self.source = "none"

    @staticmethod
    def _make_uuid(override, uid):
        if override:
            raw = bytes.fromhex(str(override))
            if len(raw) != UUID_LEN:
                raise ValueError("system.uuid must be 24 hex digits")
            return raw
        uid = (bytes(uid) + bytes(8))[:8]
        c = binascii.crc32(uid)
        return uid + bytes(((c >> 24) & 0xFF, (c >> 16) & 0xFF, (c >> 8) & 0xFF, c & 0xFF))

    def start(self):
        self.started = True
        self.refresh()
        self._log.info("Feeder UUID %s, address %d (%s)", self.uuid.hex(), self.address, self.source)

    def shutdown(self):
        self.started = False

    def _notify_address(self):
        if self.on_address_change is not None:
            try:
                self.on_address_change(self.address)
            except Exception:
                pass

    def refresh(self):
        """Re-read the address (e.g. after the feeder was moved to another slot)."""
        if self.fixed is not None:
            self.address = self.fixed
            self.source = "config"
            self._notify_address()
            return self.address
        self.address = UNPROGRAMMED
        self.source = "no EEPROM"
        if self.eeprom is None:
            self._notify_address()
            return self.address
        try:
            b = self.eeprom.read_memory(0, 1)[0]
        except Exception as e:
            self._log.warning("Slot EEPROM read failed: %s", e)
            self.source = "EEPROM read failed"
            self._notify_address()
            return self.address
        if 1 <= b <= SLOT_ID_MAX:
            self.address = b
            self.source = "slot EEPROM"
        else:
            self.source = "slot EEPROM blank (0x%02x)" % b
        self._notify_address()
        return self.address

    def reload_config(self):
        """Re-read system.slot_id and system.uuid from config and refresh active address."""
        slot = self.config.require("system.slot_id")
        fixed = None if slot == "eeprom" else int(slot)
        if fixed is not None and not 1 <= fixed <= SLOT_ID_MAX:
            raise ValueError('system.slot_id must be "eeprom" or 1-{}'.format(SLOT_ID_MAX))
        self.fixed = fixed
        self.uuid = self._make_uuid(
            self.config.get("system.uuid"),
            self._system.uid if self._system is not None else b"",
        )
        return self.refresh()

    def set_override(self, slot_id):
        """Set system.slot_id to 'eeprom' or fixed 1..239, save config, and apply live.
        Returns False if it is active but could not be saved."""
        val = "eeprom" if slot_id == "eeprom" else int(slot_id)
        if val != "eeprom" and not 1 <= val <= SLOT_ID_MAX:
            raise ValueError('system.slot_id must be "eeprom" or 1-{}'.format(SLOT_ID_MAX))
        self.config.set("system.slot_id", val)
        saved = self.config.save()
        self.reload_config()
        self._log.info("Slot ID config set to %r (address %d, %s)", val, self.address, self.source)
        return saved

    def program(self, address):
        """PROGRAM_FEEDER_FLOOR: write the slot EEPROM (verified) and switch address. Returns bool.
        With a fixed system.slot_id the config is updated instead (saved once motion is idle)."""
        address &= 0xFF
        if not 1 <= address <= SLOT_ID_MAX:
            self._log.warning("Refusing reserved floor address %d", address)
            return False
        if self.fixed is not None:
            self.config.set("system.slot_id", address)
            if not self.config.save():
                self.config.set("system.slot_id", self.fixed)
                return False
            self.fixed = address
        else:
            if self.eeprom is None:
                self._log.error("Cannot program the floor address: no slot EEPROM")
                return False
            try:
                self.eeprom.write_memory(0, bytes((address,)))
            except Exception as e:
                self._log.error("Floor address write failed: %s", e)
                return False
            self.source = "slot EEPROM"
        self.address = address
        self._notify_address()
        self._log.info("Floor address programmed: %d", address)
        return True

    def __repr__(self):
        return "<FeederId: address={} ({}) uuid={}>".format(self.address, self.source, self.uuid.hex())

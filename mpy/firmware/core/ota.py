# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# ota.py - Native RP2350 hardware A/B partition OTA manager.
#
# Streams .gpfw v2 bundles (48 B header + 16 KB raw-DEFLATE blocks) directly into the inactive
# RP2350 hardware partition (Firmware A or Firmware B) via _feeder_ota, verifies the full flash
# read-back CRC-32, snapshots the active slot's sector 0 to /ota/prev_s0.bin, writes the target
# slot's PICOBIN sector 0 last (with optional TBYB bit 0x8000), and boots it via the mask ROM's
# FLASH_UPDATE reboot. Core 1 runs entirely from SRAM with zero XIP, so flash writes never stall
# motion control.

import binascii
import gc
import io
import json
import os
import struct
import time

try:
    import deflate
except ImportError:
    deflate = None

try:
    import zlib             # host tests only
except ImportError:
    zlib = None

try:
    import machine
except ImportError:
    machine = None

try:
    import _feeder_ota
except ImportError:
    _feeder_ota = None

from .logger import get_logger
from .system import parse_version_tuple

EXT_PROTO_VERSION = 1

BOARD_FEEDER = 1

OTA_SLOT_FROZEN = 0
OTA_SLOT_A = 1
OTA_SLOT_B = 2

SLOT_TO_ID = {
    "frozen": OTA_SLOT_FROZEN,
    "slot_a": OTA_SLOT_A,
    "slot_b": OTA_SLOT_B,
}
ID_TO_SLOT = {
    OTA_SLOT_FROZEN: "frozen",
    OTA_SLOT_A: "slot_a",
    OTA_SLOT_B: "slot_b",
}

OTA_FLAG_CONFIRMED = 0x01
OTA_FLAG_TRIAL = 0x02
OTA_FLAG_STAGING = 0x04
OTA_FLAG_PENDING_SWAP = 0x08
OTA_FLAG_ROLLBACK_AVAIL = 0x10

OTA_REBOOT_APPLY = 0
OTA_REBOOT_ROLLBACK = 1
OTA_REBOOT_BOOTSEL = 2

OTA_CHUNK_MAX = 240
# Largest bundle a full 896 KB slot image can produce: 48 B header + 56 blocks of 16 KB, each with
# an 8 B block header plus a 64 B allowance for incompressible deflate expansion.
DEFAULT_MAX_BUNDLE_BYTES = 896 * 1024 + 48 + 56 * (8 + 64)  # 921,584 B
DEFAULT_TRIAL_TIMEOUT_MS = 60000
STAGING_TIMEOUT_MS = 60000       # upload abandoned: longer than the serial console's line timeout
SLOT_SIZE_DEFAULT = 896 * 1024
SECTOR_SIZE = 4096

OTA_ERR_NONE = 0
OTA_ERR_CRC = 1
OTA_ERR_BOARD_MISMATCH = 2
OTA_ERR_SIZE = 3
OTA_ERR_IO = 4
OTA_ERR_TRIAL_REVERTED = 5
OTA_ERR_BOOT_EXCEPTION = 6

OTA_ERR_NAMES = (
    "none",
    "crc",
    "board mismatch",
    "size",
    "io",
    "trial reverted",
    "boot exception",
)

GPFW_MAGIC = b"GPFW"
GPFW_HDR_VER = 2
GPFW_HDR_SIZE = 48
GPFW_FLAG_DEFLATE = 0x01
GPFW_FLAG_NATIVE_AB = 0x02
_GPFW_HDR_FMT = "<4sHHBBHIII20sI"
_GPFW_BLOCK_FMT = "<HHI"
_GPFW_BLOCK_HDR_SIZE = 8
GPFW_BLOCK_MAX_RAW = 16384

_PICOBIN_START = 0xFFFFDED3
_PICOBIN_END = 0xAB123579
_PICOBIN_ITEM_IMAGE_TYPE = 0x42
_PICOBIN_MAX_IMAGE_DEF_SIZE = 0x180
_PICOBIN_TBYB_BIT = 0x8000


def _join(a, b):
    if not a or a == "/":
        return "/" + b if a == "/" else b
    return a.rstrip("/") + "/" + b.lstrip("/")


def _dirname(path):
    idx = path.rfind("/")
    if idx < 0:
        return ""
    if idx == 0:
        return "/"
    return path[:idx]


def _exists(path):
    try:
        os.stat(path)
        return True
    except OSError:
        return False


def _isdir(path):
    try:
        return (os.stat(path)[0] & 0x4000) != 0
    except OSError:
        return False


def _mkdir_p(path):
    if not path or path == "/":
        return
    parts = [p for p in path.split("/") if p]
    cur = "/" if path.startswith("/") else ""
    for part in parts:
        cur = (cur + "/" + part) if (cur and cur != "/") else (cur + part)
        if not _isdir(cur):
            os.mkdir(cur)


def _remove_file(path):
    try:
        os.remove(path)
    except OSError:
        pass


def _crc32(data, init=0):
    return binascii.crc32(data, init) & 0xFFFFFFFF


def _inflate_raw(data):
    if deflate is not None and hasattr(deflate, "DeflateIO"):
        with deflate.DeflateIO(io.BytesIO(data), deflate.RAW, 10) as stream:
            return stream.read()
    if zlib is not None:
        return zlib.decompress(data, -10)
    raise RuntimeError("No raw deflate decoder available")


def _atomic_write_json(path, data):
    _mkdir_p(_dirname(path))
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(data, f)
    try:
        os.rename(tmp, path)
    except OSError:
        _remove_file(path)
        os.rename(tmp, path)


def _atomic_write_bytes(path, data):
    _mkdir_p(_dirname(path))
    tmp = path + ".tmp"
    with open(tmp, "wb") as f:
        f.write(data)
    try:
        os.rename(tmp, path)
    except OSError:
        _remove_file(path)
        os.rename(tmp, path)


def _find_picobin_image_type(buf):
    """Return (offset, image_type_u16) of a valid RP2350 ARM IMAGE_DEF in buf[:4096], else None."""
    limit = min(SECTOR_SIZE, len(buf)) - 16
    off = 0
    while off <= limit:
        if struct.unpack_from("<I", buf, off)[0] == _PICOBIN_START:
            if buf[off + 4] == _PICOBIN_ITEM_IMAGE_TYPE and buf[off + 5] == 1:
                itype = struct.unpack_from("<H", buf, off + 6)[0]
                if (itype & 0x770F) == 0x1001:
                    scan_end = min(SECTOR_SIZE - 4, off + _PICOBIN_MAX_IMAGE_DEF_SIZE)
                    end_off = off + 8
                    while end_off <= scan_end:
                        if struct.unpack_from("<I", buf, end_off)[0] == _PICOBIN_END:
                            return off, itype
                        end_off += 4
        off += 4
    return None


def patch_picobin_tbyb(sector0_ba, enable_tbyb):
    """Set or clear the PICOBIN TBYB bit (0x8000) in a 4096-byte sector-0 bytearray."""
    found = _find_picobin_image_type(sector0_ba)
    if found is None:
        raise OtaError(OTA_ERR_BOARD_MISMATCH, "Invalid RP2350 PICOBIN IMAGE_DEF")
    off, itype = found
    new_itype = (itype | _PICOBIN_TBYB_BIT) if enable_tbyb else (itype & ~_PICOBIN_TBYB_BIT)
    struct.pack_into("<H", sector0_ba, off + 6, new_itype)
    return off, new_itype


def _other_slot(slot_name):
    return "slot_b" if slot_name == "slot_a" else "slot_a"


def _empty_slot_meta():
    return {
        "version": "",
        "crc32": 0,
        "raw_crc32": 0,
        "raw_size": 0,
        "bundle_size": 0,
        "valid": False,
    }


def _default_state():
    return {
        "active_slot": "slot_a",
        "previous_slot": "",
        "pending_slot": "",
        "pending_trial": False,
        "pending_applied": False,       # a reboot into pending_slot was requested
        "prev_s0_slot": "",             # slot whose sector 0 is saved in prev_s0.bin
        "confirmed": True,
        "trial": False,
        "boot_attempts": 0,
        "last_error": OTA_ERR_NONE,
        "slots": {
            "slot_a": _empty_slot_meta(),
            "slot_b": _empty_slot_meta(),
        },
    }


def _normalize_state(raw):
    st = _default_state()
    if not isinstance(raw, dict):
        return st
    if raw.get("active_slot") in ("frozen", "slot_a", "slot_b"):
        st["active_slot"] = raw["active_slot"]
    if raw.get("previous_slot") in ("", "frozen", "slot_a", "slot_b"):
        st["previous_slot"] = raw["previous_slot"]
    if raw.get("pending_slot") in ("", "frozen", "slot_a", "slot_b"):
        st["pending_slot"] = raw["pending_slot"]
    st["pending_trial"] = bool(raw.get("pending_trial", False))
    st["pending_applied"] = bool(raw.get("pending_applied", False))
    if raw.get("prev_s0_slot") in ("slot_a", "slot_b"):
        st["prev_s0_slot"] = raw["prev_s0_slot"]
    st["confirmed"] = bool(raw.get("confirmed", True))
    st["trial"] = bool(raw.get("trial", False))
    st["boot_attempts"] = max(0, int(raw.get("boot_attempts", 0)))
    st["last_error"] = int(raw.get("last_error", OTA_ERR_NONE)) & 0xFF
    raw_slots = raw.get("slots")
    if isinstance(raw_slots, dict):
        for sname in ("slot_a", "slot_b"):
            entry = raw_slots.get(sname)
            if isinstance(entry, dict):
                st["slots"][sname] = {
                    "version": str(entry.get("version", ""))[:24],
                    "crc32": int(entry.get("crc32", 0)) & 0xFFFFFFFF,
                    "raw_crc32": int(entry.get("raw_crc32", 0)) & 0xFFFFFFFF,
                    "raw_size": max(0, int(entry.get("raw_size", 0))),
                    "bundle_size": max(0, int(entry.get("bundle_size", 0))),
                    "valid": bool(entry.get("valid", False)),
                }
    return st


class OtaError(ValueError):
    """Error carrying a packetizer OTA_ERR_* diagnostic code."""

    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


class _NativeOtaBackend:
    """Hardware RP2350 A/B partition backend backed by C module _feeder_ota."""

    def __init__(self, mod):
        self._mod = mod

    def info(self):
        return self._mod.info()

    def read_slot_sector0(self, slot_id):
        return self._mod.read_slot_sector0(slot_id)

    def slot_crc32(self, slot_id, length, sector0_bytes=None):
        if sector0_bytes is None:
            return self._mod.slot_crc32(slot_id, length)
        return self._mod.slot_crc32(slot_id, length, sector0_bytes)

    def erase_slot_sector0(self, slot_id):
        self._mod.erase_slot_sector0(slot_id)

    def write_slot_sector(self, slot_id, offset, data_4k):
        self._mod.write_slot_sector(slot_id, offset, data_4k)

    def explicit_buy(self):
        return self._mod.explicit_buy()

    def reboot_flash_update(self, slot_id, delay_ms=80):
        self._mod.reboot_flash_update(slot_id, delay_ms)

    def reboot_normal(self, delay_ms=80):
        self._mod.reboot_normal(delay_ms)


class OtaManager:
    """Native RP2350 A/B `.gpfw` v2 streaming OTA, confirmation, and rollback manager."""

    name = "ota"
    chunk_max = OTA_CHUNK_MAX
    REBOOT_APPLY = OTA_REBOOT_APPLY
    REBOOT_ROLLBACK = OTA_REBOOT_ROLLBACK

    @staticmethod
    def slot_name(slot_id):
        return ID_TO_SLOT.get(slot_id, "unknown")

    def __init__(self, config, board_type, system=None, ota_root="/ota",
                 max_bundle_bytes=DEFAULT_MAX_BUNDLE_BYTES, backend=None,
                 trial_timeout_ms=DEFAULT_TRIAL_TIMEOUT_MS):
        self.config = config
        self._log = get_logger("ota")
        self.started = False
        self.board_type = int(board_type) & 0xFF
        self.ota_root = ota_root.rstrip("/") or "/ota"
        self.state_path = _join(self.ota_root, "state.json")
        self.prev_s0_path = _join(self.ota_root, "prev_s0.bin")
        self.crash_path = _join(self.ota_root, "last_crash.txt")
        self.max_bundle_bytes = int(max_bundle_bytes)
        self.trial_timeout_ms = int(trial_timeout_ms)
        self.trial_hold = False
        self.system = system
        self.shutdown_hook = None
        if backend is not None:
            self.backend = backend
        elif _feeder_ota is not None:
            self.backend = _NativeOtaBackend(_feeder_ota)
        else:
            self.backend = None     # start() fails, and the feeder runs without OTA

        self.state = _default_state()
        self._partitioned = True
        self._slot_sizes = {"slot_a": SLOT_SIZE_DEFAULT, "slot_b": SLOT_SIZE_DEFAULT}
        self._other_valid = False
        self._buy_pending = False

        self._staging_active = False
        self._staging_at = 0            # last begin() or write(), for the abandoned-upload timeout
        self._target_slot = "slot_b"
        self._target_id = OTA_SLOT_B
        self._expected_size = 0
        self._expected_crc32 = 0
        self._staged_bytes = 0
        self._running_crc = 0
        self._last_offset = -1
        self._last_len = 0

        self._hdr_buf = bytearray()
        self._hdr_parsed = False
        self._compressed = True
        self._block_count = 0
        self._blocks_done = 0
        self._raw_size = 0
        self._raw_crc32 = 0
        self._bundle_version = ""
        self._blk_hdr_buf = bytearray()
        self._blk_raw_len = 0
        self._blk_stored_len = 0
        self._blk_crc32 = 0
        self._comp_buf = bytearray()
        self._sector_acc = bytearray()
        self._sector0_buf = None
        self._raw_written = 0
        self._raw_running_crc = 0
        self._next_sector_off = 0

        self._pending_reboot_mode = None
        self._reboot_at = 0
        self._reboot_delay_ms = 80
        self._trial_deadline_ms = None
        self.last_finish_info = None

    def start(self):
        if self.backend is None:
            raise RuntimeError("firmware built without the _feeder_ota module")
        self._load_state()
        self.reconcile_boot()
        self.started = True
        self._log.info(
            "OTA ready (native A/B=%s slot=%s confirmed=%s trial=%s other_valid=%s crash_log=%s)",
            self._partitioned,
            self.state["active_slot"],
            self.state["confirmed"],
            self.state["trial"],
            self._other_valid,
            self.has_crash_log(),
        )

    def shutdown(self):
        if self._staging_active:
            self.abort()
        self.started = False

    def _hw_info(self):
        info = self.backend.info()
        self._partitioned = bool(info[0])
        active_id = int(info[1])
        inactive_id = int(info[2])
        self._buy_pending = bool(info[3])
        self._other_valid = bool(info[4])
        self._slot_sizes["slot_a"] = int(info[6])
        self._slot_sizes["slot_b"] = int(info[8])
        return active_id, inactive_id, self._buy_pending, self._other_valid

    def reconcile_boot(self):
        """Sync persisted /ota/state.json with live RP2350 mask-ROM A/B boot state."""
        active_id, _inactive_id, buy_pending, other_valid = self._hw_info()
        if not self._partitioned or active_id not in (OTA_SLOT_A, OTA_SLOT_B):
            self.state["active_slot"] = "frozen"
            self.state["trial"] = False
            self.state["confirmed"] = True
            self._trial_deadline_ms = None
            return

        active_slot = ID_TO_SLOT[active_id]
        other_slot = _other_slot(active_slot)
        other_id = SLOT_TO_ID[other_slot]
        prev_active = self.state.get("active_slot", "")
        pending = self.state.get("pending_slot", "")
        was_trial = bool(self.state.get("trial", False))
        # Staged but never applied (power cycle, reset): not a failed trial, so keep it.
        still_staged = (pending == other_slot and other_valid
                        and not self.state["pending_applied"])
        changed = False

        if pending == active_slot:
            self._clear_pending()
            if prev_active in ("slot_a", "slot_b") and prev_active != active_slot:
                self.state["previous_slot"] = prev_active
            self.state["active_slot"] = active_slot
            self.state["trial"] = buy_pending
            self.state["confirmed"] = not buy_pending
            self.state["boot_attempts"] = 1 if buy_pending else 0
            changed = True
        elif ((pending == other_slot and not still_staged)
                or (prev_active == other_slot and was_trial and not buy_pending)):
            # Mask ROM skipped an unbought/failing TBYB image and reverted to active_slot.
            self._clear_pending()
            self.state["active_slot"] = active_slot
            self.state["trial"] = False
            self.state["confirmed"] = True
            self.state["boot_attempts"] = 0
            self.state["last_error"] = OTA_ERR_TRIAL_REVERTED
            self.state["slots"][other_slot]["valid"] = False
            if other_valid:
                try:
                    self.backend.erase_slot_sector0(other_id)
                    self._other_valid = False
                except Exception:
                    pass
            changed = True
        else:
            if self.state["active_slot"] != active_slot:
                self.state["active_slot"] = active_slot
                changed = True
            if self.state["trial"] != buy_pending or self.state["confirmed"] == buy_pending:
                self.state["trial"] = buy_pending
                self.state["confirmed"] = not buy_pending
                changed = True

        # The saved sector 0 is only for restoring the other slot.
        if self.state["prev_s0_slot"] == active_slot:
            self.state["prev_s0_slot"] = ""
            changed = True

        if self._sync_running_version(active_slot, just_updated=pending == active_slot):
            changed = True

        if self.state["trial"]:
            self._trial_deadline_ms = time.ticks_add(time.ticks_ms(), self.trial_timeout_ms)
        else:
            self._trial_deadline_ms = None

        if changed:
            self._save_state()

    def _clear_pending(self):
        self.state["pending_slot"] = ""
        self.state["pending_trial"] = False
        self.state["pending_applied"] = False

    def _sync_running_version(self, active_slot, just_updated):
        """Make the active slot's record match the running image. Returns True if it changed."""
        running = self._running_version()
        meta = self.state["slots"][active_slot]
        if not running or meta["version"] == running:
            return False
        if meta["version"] and not just_updated:
            # Replaced over USB (UF2 or picotool), so the recorded CRCs are for an older image.
            meta = self.state["slots"][active_slot] = _empty_slot_meta()
        meta["version"] = running
        meta["valid"] = True
        return True

    def update(self):
        now = time.ticks_ms()
        if self._staging_active and time.ticks_diff(now, self._staging_at) >= STAGING_TIMEOUT_MS:
            self._log.warning("OTA upload abandoned at %d/%d bytes; staging aborted",
                              self._staged_bytes, self._expected_size)
            self.abort()
            self._set_error(OTA_ERR_IO)
        if self._pending_reboot_mode is not None:
            if time.ticks_diff(now, self._reboot_at) >= 0:
                mode = self._pending_reboot_mode
                self._pending_reboot_mode = None
                self._execute_reboot(mode)
            return
        if (
            self._partitioned
            and self.state.get("trial")
            and not self.trial_hold
            and self._trial_deadline_ms is not None
            and time.ticks_diff(now, self._trial_deadline_ms) >= 0
        ):
            self._log.warning("Unconfirmed TBYB trial timed out; rebooting to revert.")
            self._trial_deadline_ms = None
            self.backend.reboot_normal(50)

    # ------------------------------------------------------------------ state persistence

    def _load_state(self):
        try:
            with open(self.state_path, "r") as f:
                self.state = _normalize_state(json.load(f))
        except (OSError, ValueError):
            self.state = _default_state()
        return self.state

    def _save_state(self):
        try:
            _atomic_write_json(self.state_path, self.state)
            return True
        except Exception as e:
            self._log.error("Failed saving OTA state: %s", e)
            return False

    def _reset_staging_vars(self):
        self._staging_active = False
        self._expected_size = 0
        self._expected_crc32 = 0
        self._staged_bytes = 0
        self._running_crc = 0
        self._last_offset = -1
        self._last_len = 0
        self._hdr_buf = bytearray()
        self._hdr_parsed = False
        self._compressed = True
        self._block_count = 0
        self._blocks_done = 0
        self._raw_size = 0
        self._raw_crc32 = 0
        self._bundle_version = ""
        self._blk_hdr_buf = bytearray()
        self._blk_raw_len = 0
        self._blk_stored_len = 0
        self._blk_crc32 = 0
        self._comp_buf = bytearray()
        self._sector_acc = bytearray()
        self._sector0_buf = None
        self._raw_written = 0
        self._raw_running_crc = 0
        self._next_sector_off = 0

    def _set_error(self, code):
        self.state["last_error"] = int(code) & 0xFF
        self._save_state()

    @property
    def staging_active(self):
        return self._staging_active

    def _free_flash_kb(self):
        if self.system is not None:
            try:
                return max(0, min(65535, int(self.system.storage_info().get("free_kb", 0))))
            except Exception:
                pass
        try:
            check = self.ota_root if _isdir(self.ota_root) else "/"
            st = os.statvfs(check)
            return max(0, min(65535, (st[0] * st[3]) // 1024))
        except Exception:
            return 0

    def _has_prev_s0(self, slot):
        """True if prev_s0.bin holds the saved sector 0 of slot."""
        if self.state["prev_s0_slot"] != slot:
            return False
        try:
            return os.stat(self.prev_s0_path)[6] == SECTOR_SIZE
        except OSError:
            return False

    def _rollback_target(self):
        if not self._partitioned:
            return None
        active = self.state["active_slot"]
        if active not in ("slot_a", "slot_b"):
            return None
        other = _other_slot(active)
        if self._other_valid:
            return other
        if self._has_prev_s0(other) and self.state["slots"][other].get("valid"):
            return other
        return None

    def _rollback_available(self):
        return self._rollback_target() is not None

    def _ota_flags(self):
        flags = 0
        if self.state["confirmed"]:
            flags |= OTA_FLAG_CONFIRMED
        if self.state["trial"]:
            flags |= OTA_FLAG_TRIAL
        if self._staging_active:
            flags |= OTA_FLAG_STAGING
        pending = self.state.get("pending_slot", "")
        if pending in ("slot_a", "slot_b") and pending != self.state["active_slot"]:
            flags |= OTA_FLAG_PENDING_SWAP
        if self._rollback_available():
            flags |= OTA_FLAG_ROLLBACK_AVAIL
        return flags

    def _running_version(self):
        if self.system is not None and self.system.version:
            return str(self.system.version).lstrip("v")[:24]
        return ""

    def _active_version(self):
        running = self._running_version()
        if running:
            return running
        active = self.state["active_slot"]
        if active in ("slot_a", "slot_b"):
            ver = self.state["slots"][active].get("version", "")
            if ver:
                return ver[:24]
        return "0.0.0"

    def _active_crc32(self):
        active = self.state["active_slot"]
        if active in ("slot_a", "slot_b"):
            return self.state["slots"][active].get("crc32", 0) & 0xFFFFFFFF
        return 0

    def _staged_summary(self):
        if self._staging_active:
            return (
                self._target_id,
                self._staged_bytes,
                self._expected_size,
                self._expected_crc32,
                self._bundle_version,
            )
        pending = self.state.get("pending_slot", "")
        if pending in ("slot_a", "slot_b"):
            meta = self.state["slots"][pending]
            sz = meta.get("bundle_size", 0)
            return SLOT_TO_ID[pending], sz, sz, meta.get("crc32", 0), meta.get("version", "")
        prev = self.state.get("previous_slot", "")
        if prev in ("slot_a", "slot_b") and self.state["slots"][prev].get("valid"):
            meta = self.state["slots"][prev]
            sz = meta.get("bundle_size", 0)
            return SLOT_TO_ID[prev], sz, sz, meta.get("crc32", 0), meta.get("version", "")
        return OTA_SLOT_FROZEN, 0, 0, 0, ""

    # ------------------------------------------------------------------ status encoding

    def encode_node_info(self, vdc_mv=0):
        uid = bytearray(8)
        if self.system is not None:
            for i in range(min(8, len(self.system.uid))):
                uid[i] = self.system.uid[i]
        active_ver = self._active_version()
        ver_tuple = parse_version_tuple(active_ver)
        ver_bytes = active_ver.encode("ascii", "ignore")[:24]
        free_kb = self._free_flash_kb()
        vdc_mv = max(0, min(65535, int(vdc_mv)))
        hdr = struct.pack(
            ">BB8sBBHHBBBB",
            self.board_type,
            EXT_PROTO_VERSION,
            bytes(uid),
            SLOT_TO_ID.get(self.state["active_slot"], OTA_SLOT_FROZEN),
            self._ota_flags(),
            free_kb,
            vdc_mv,
            ver_tuple[0] & 0xFF,
            ver_tuple[1] & 0xFF,
            ver_tuple[2] & 0xFF,
            len(ver_bytes),
        )
        return hdr + ver_bytes

    def encode_ota_info(self):
        staged_id, staged_bytes, expected_bytes, staged_crc, staged_ver = self._staged_summary()
        active_ver_b = self._active_version().encode("ascii", "ignore")[:24]
        staged_ver_b = str(staged_ver).encode("ascii", "ignore")[:24]
        hdr = struct.pack(
            ">BBBBBBIIIIIBB",
            self.board_type,
            SLOT_TO_ID.get(self.state["active_slot"], OTA_SLOT_FROZEN),
            staged_id,
            self._ota_flags(),
            min(255, int(self.state.get("boot_attempts", 0))),
            self.state.get("last_error", OTA_ERR_NONE) & 0xFF,
            self.max_bundle_bytes,
            staged_bytes & 0xFFFFFFFF,
            expected_bytes & 0xFFFFFFFF,
            staged_crc & 0xFFFFFFFF,
            self._active_crc32() & 0xFFFFFFFF,
            len(active_ver_b),
            len(staged_ver_b),
        )
        return hdr + active_ver_b + staged_ver_b

    def has_crash_log(self):
        return _exists(self.crash_path)

    def read_last_crash(self, max_bytes=1024):
        try:
            with open(self.crash_path, "r") as f:
                return f.read(max_bytes)
        except OSError:
            return None

    def clear_last_crash(self):
        _remove_file(self.crash_path)
        return True

    def get_status(self):
        self._hw_info()
        err = self.state.get("last_error", OTA_ERR_NONE) & 0xFF
        err_name = OTA_ERR_NAMES[err] if err < len(OTA_ERR_NAMES) else str(err)
        return {
            "mode": "native_ab" if self._partitioned else "unpartitioned",
            "active_slot": self.state["active_slot"],
            "active_version": self._active_version(),
            "active_crc32": "{:08x}".format(self._active_crc32()),
            "confirmed": bool(self.state["confirmed"]),
            "trial": bool(self.state["trial"]),
            "boot_attempts": int(self.state.get("boot_attempts", 0)),
            "pending_slot": self.state.get("pending_slot", "") or "none",
            "pending_trial": bool(self.state.get("pending_trial", False)),
            "previous_slot": self.state.get("previous_slot", "") or "none",
            "rollback_target": self._rollback_target() or "none",
            "other_valid": bool(self._other_valid),
            "staging_active": bool(self._staging_active),
            "last_error": err,
            "last_error_name": err_name,
            "has_crash_log": self.has_crash_log(),
            "free_kb": self._free_flash_kb(),
            "max_bundle_bytes": self.max_bundle_bytes,
            "slots": self.state["slots"],
        }

    def _feed_wdt(self):
        if self.system is not None and hasattr(self.system, "feed_watchdog"):
            self.system.feed_watchdog()

    # ------------------------------------------------------------------ streaming native A/B OTA

    def begin(self, total_size, expected_crc32):
        self._feed_wdt()
        self._reset_staging_vars()
        _active_id, inactive_id, _bp, _ov = self._hw_info()
        if not self._partitioned or inactive_id not in (OTA_SLOT_A, OTA_SLOT_B):
            self._set_error(OTA_ERR_IO)
            raise OtaError(OTA_ERR_IO, "No RP2350 A/B partition table; flash factory.uf2 once")

        total_size = int(total_size)
        expected_crc32 = int(expected_crc32) & 0xFFFFFFFF
        if total_size <= GPFW_HDR_SIZE or total_size > self.max_bundle_bytes:
            self._set_error(OTA_ERR_SIZE)
            raise OtaError(OTA_ERR_SIZE, "Invalid OTA bundle size {}".format(total_size))

        self._staging_active = True
        self._staging_at = time.ticks_ms()
        self._target_id = inactive_id
        self._target_slot = ID_TO_SLOT[inactive_id]
        self._expected_size = total_size
        self._expected_crc32 = expected_crc32
        self.state["last_error"] = OTA_ERR_NONE
        return inactive_id, OTA_CHUNK_MAX

    def _emit_sector(self, sec_bytes):
        off = self._next_sector_off
        if off == 0:
            self._sector0_buf = bytearray(sec_bytes)
        else:
            self.backend.write_slot_sector(self._target_id, off, sec_bytes)
        self._next_sector_off = off + SECTOR_SIZE
        self._feed_wdt()

    def _process_raw_block(self, raw_blk):
        self._raw_running_crc = _crc32(raw_blk, self._raw_running_crc)
        self._raw_written += len(raw_blk)
        self._sector_acc.extend(raw_blk)
        while len(self._sector_acc) >= SECTOR_SIZE:
            sec = bytes(self._sector_acc[:SECTOR_SIZE])
            del self._sector_acc[:SECTOR_SIZE]
            self._emit_sector(sec)

    def _parse_header(self):
        hdr = bytes(self._hdr_buf)
        (
            magic,
            hdr_ver,
            hdr_size,
            board_type,
            flags,
            block_count,
            payload_size,
            raw_size,
            raw_crc32,
            ver_raw,
            hdr_crc32,
        ) = struct.unpack(_GPFW_HDR_FMT, hdr)
        if magic != GPFW_MAGIC or hdr_ver != GPFW_HDR_VER or hdr_size != GPFW_HDR_SIZE:
            raise OtaError(OTA_ERR_SIZE, "Invalid GPFW v2 header")
        if _crc32(hdr[:44]) != hdr_crc32:
            raise OtaError(OTA_ERR_CRC, "GPFW header CRC mismatch")
        if board_type != self.board_type:
            raise OtaError(OTA_ERR_BOARD_MISMATCH, "Board mismatch: {} != {}".format(
                board_type, self.board_type))
        if not (flags & GPFW_FLAG_NATIVE_AB):
            raise OtaError(OTA_ERR_BOARD_MISMATCH, "Bundle is not a native A/B image")
        slot_cap = self._slot_sizes[self._target_slot]
        if raw_size < SECTOR_SIZE or raw_size > slot_cap:
            raise OtaError(OTA_ERR_SIZE, "Firmware size {} exceeds slot {} B".format(raw_size, slot_cap))
        if block_count < 1 or (GPFW_HDR_SIZE + payload_size) != self._expected_size:
            raise OtaError(OTA_ERR_SIZE, "Invalid GPFW payload size")

        self._compressed = bool(flags & GPFW_FLAG_DEFLATE)
        self._block_count = block_count
        self._raw_size = raw_size
        self._raw_crc32 = raw_crc32
        self._bundle_version = ver_raw.split(b"\x00", 1)[0].decode("ascii", "ignore")[:24]
        self._hdr_parsed = True
        self._hdr_buf = bytearray()
        # From here the target slot's old image is gone: nothing may boot, apply or restore it.
        self.state["slots"][self._target_slot] = _empty_slot_meta()
        if self.state["pending_slot"] == self._target_slot:
            self._clear_pending()
        if self.state["prev_s0_slot"] == self._target_slot:
            self.state["prev_s0_slot"] = ""
        self._save_state()
        # Erase inactive sector 0 immediately so an interrupted flash is never bootable.
        self.backend.erase_slot_sector0(self._target_id)
        self._other_valid = False

    def _feed_stream(self, data):
        mv = memoryview(data)
        pos = 0
        n = len(mv)
        while pos < n:
            if not self._hdr_parsed:
                need = GPFW_HDR_SIZE - len(self._hdr_buf)
                take = need if (n - pos) >= need else (n - pos)
                self._hdr_buf.extend(mv[pos : pos + take])
                pos += take
                if len(self._hdr_buf) == GPFW_HDR_SIZE:
                    self._parse_header()
                continue

            if self._blocks_done >= self._block_count:
                raise OtaError(OTA_ERR_SIZE, "Trailing bytes after final GPFW block")

            if self._blk_stored_len == 0:
                need = _GPFW_BLOCK_HDR_SIZE - len(self._blk_hdr_buf)
                take = need if (n - pos) >= need else (n - pos)
                self._blk_hdr_buf.extend(mv[pos : pos + take])
                pos += take
                if len(self._blk_hdr_buf) == _GPFW_BLOCK_HDR_SIZE:
                    raw_len, stored_len, blk_crc = struct.unpack(_GPFW_BLOCK_FMT, bytes(self._blk_hdr_buf))
                    self._blk_hdr_buf = bytearray()
                    if raw_len == 0 or raw_len > GPFW_BLOCK_MAX_RAW or stored_len == 0:
                        raise OtaError(OTA_ERR_SIZE, "Invalid GPFW block header")
                    if self._blocks_done == 0 and raw_len < SECTOR_SIZE:
                        raise OtaError(OTA_ERR_SIZE, "First block smaller than 4096 B")
                    if self._blocks_done < self._block_count - 1 and (raw_len % SECTOR_SIZE) != 0:
                        raise OtaError(OTA_ERR_SIZE, "Non-final block not 4096-aligned")
                    if self._raw_written + raw_len > self._raw_size:
                        raise OtaError(OTA_ERR_SIZE, "Block overflows declared raw_size")
                    self._blk_raw_len = raw_len
                    self._blk_stored_len = stored_len
                    self._blk_crc32 = blk_crc
                    self._comp_buf = bytearray()
                continue

            need = self._blk_stored_len - len(self._comp_buf)
            take = need if (n - pos) >= need else (n - pos)
            self._comp_buf.extend(mv[pos : pos + take])
            pos += take
            if len(self._comp_buf) == self._blk_stored_len:
                comp = bytes(self._comp_buf)
                self._comp_buf = bytearray()
                raw_blk = _inflate_raw(comp) if self._compressed else comp
                if len(raw_blk) != self._blk_raw_len:
                    raise OtaError(OTA_ERR_SIZE, "Inflated block size mismatch")
                if _crc32(raw_blk) != self._blk_crc32:
                    raise OtaError(OTA_ERR_CRC, "Block CRC-32 mismatch")
                self._process_raw_block(raw_blk)
                self._blocks_done += 1
                self._blk_raw_len = 0
                self._blk_stored_len = 0
                self._blk_crc32 = 0
                gc.collect()

    def write(self, offset, data):
        self._feed_wdt()
        if not self._staging_active:
            raise ValueError("No active OTA staging session")
        offset = int(offset)
        n = len(data)
        if n <= 0 or n > OTA_CHUNK_MAX:
            self._set_error(OTA_ERR_SIZE)
            raise OtaError(OTA_ERR_SIZE, "Invalid OTA chunk length {}".format(n))
        # Idempotent retry support for dropped ACKs.
        if offset == self._last_offset and n == self._last_len and (offset + n) == self._staged_bytes:
            self._staging_at = time.ticks_ms()
            return self._staged_bytes
        if offset != self._staged_bytes or (offset + n) > self._expected_size:
            self._set_error(OTA_ERR_SIZE)
            raise OtaError(OTA_ERR_SIZE, "Chunk offset {} size {} expected {}".format(
                offset, n, self._staged_bytes))
        try:
            self._feed_stream(data)
        except OtaError as e:
            self._set_error(e.code)
            self._reset_staging_vars()
            raise
        except Exception as e:
            self._set_error(OTA_ERR_IO)
            self._reset_staging_vars()
            raise OtaError(OTA_ERR_IO, "Stream flash failed: {}".format(e))

        self._running_crc = _crc32(data, self._running_crc)
        self._last_offset = offset
        self._last_len = n
        self._staged_bytes += n
        self._staging_at = time.ticks_ms()
        return self._staged_bytes

    def write_verified(self, offset, data, chunk_crc32):
        """Verify a chunk's CRC-32 before feeding it to the direct-to-partition stream."""
        expected = int(chunk_crc32) & 0xFFFFFFFF
        actual = _crc32(data)
        if actual != expected:
            raise OtaError(
                OTA_ERR_CRC,
                "Chunk CRC mismatch at {}: got {:08x}, expected {:08x}".format(
                    offset, actual, expected
                ),
            )
        return self.write(offset, data)

    def abort(self):
        self._reset_staging_vars()
        return True

    def finish(self, expected_crc32, mark_test=True):
        self._feed_wdt()
        if not self._staging_active:
            raise ValueError("No active OTA staging session")

        expected_crc32 = int(expected_crc32) & 0xFFFFFFFF
        total_bytes = self._staged_bytes
        running_crc = self._running_crc
        target_slot = self._target_slot
        target_id = self._target_id
        version = self._bundle_version
        block_count = self._block_count
        raw_size = self._raw_size
        raw_crc32 = self._raw_crc32

        try:
            if total_bytes != self._expected_size:
                raise OtaError(OTA_ERR_SIZE, "Incomplete transfer ({}/{})".format(
                    total_bytes, self._expected_size))
            if expected_crc32 != self._expected_crc32 or running_crc != expected_crc32:
                raise OtaError(OTA_ERR_CRC, "Bundle CRC mismatch")
            if not self._hdr_parsed or self._blocks_done != block_count:
                raise OtaError(OTA_ERR_SIZE, "Incomplete block stream")
            if self._raw_written != raw_size or self._raw_running_crc != raw_crc32:
                raise OtaError(OTA_ERR_CRC, "Raw firmware CRC mismatch")

            if self._sector_acc:
                pad_len = SECTOR_SIZE - len(self._sector_acc)
                self._sector_acc.extend(b"\xFF" * pad_len)
                self._emit_sector(bytes(self._sector_acc))
                self._sector_acc = bytearray()

            if self._sector0_buf is None:
                raise OtaError(OTA_ERR_SIZE, "Missing sector 0 buffer")

            # Verify canonical PICOBIN sector 0 and full physical partition CRC-32 readback.
            canon_s0 = bytearray(self._sector0_buf)
            patch_picobin_tbyb(canon_s0, False)
            flash_crc = self.backend.slot_crc32(target_id, raw_size, bytes(canon_s0)) & 0xFFFFFFFF
            if flash_crc != raw_crc32:
                raise OtaError(OTA_ERR_CRC, "Flash readback CRC mismatch: {:08x} != {:08x}".format(
                    flash_crc, raw_crc32))

            # Snapshot current active slot sector 0 to LittleFS for post-confirm rollback.
            active_slot = self.state["active_slot"]
            if active_slot in ("slot_a", "slot_b"):
                active_id = SLOT_TO_ID[active_slot]
                cur_s0 = self.backend.read_slot_sector0(active_id)
                _atomic_write_bytes(self.prev_s0_path, cur_s0)
                self.state["prev_s0_slot"] = active_slot

            # Write target sector 0 LAST (with TBYB set when mark_test=True).
            patched_s0 = bytearray(canon_s0)
            patch_picobin_tbyb(patched_s0, bool(mark_test))
            self.backend.write_slot_sector(target_id, 0, bytes(patched_s0))
            self._other_valid = True

            self.state["slots"][target_slot] = {
                "version": version,
                "crc32": running_crc,
                "raw_crc32": raw_crc32,
                "raw_size": raw_size,
                "bundle_size": total_bytes,
                "valid": True,
            }
            if active_slot in ("slot_a", "slot_b"):
                self.state["slots"][active_slot]["valid"] = True
                self.state["previous_slot"] = active_slot
            self.state["pending_slot"] = target_slot
            self.state["pending_trial"] = bool(mark_test)
            self.state["pending_applied"] = False
            self.state["last_error"] = OTA_ERR_NONE
            if not self._save_state():
                raise OtaError(OTA_ERR_IO, "Failed persisting OTA state")

            self.last_finish_info = {
                "slot": target_slot,
                "version": version,
                "block_count": block_count,
                "bundle_size": total_bytes,
                "crc32": running_crc,
                "raw_size": raw_size,
                "raw_crc32": raw_crc32,
                "trial": bool(mark_test),
            }
            return self.encode_ota_info()
        except OtaError as e:
            self._set_error(e.code)
            raise
        except Exception as e:
            self._set_error(OTA_ERR_IO)
            raise OtaError(OTA_ERR_IO, "OTA finish failed: {}".format(e))
        finally:
            self._reset_staging_vars()

    # ------------------------------------------------------------------ confirm / rollback / reboot

    def confirm(self):
        self._feed_wdt()
        active_id, inactive_id, buy_pending, other_valid = self._hw_info()
        if self._partitioned and buy_pending:
            other_slot = ID_TO_SLOT[inactive_id]
            if other_valid and not self._has_prev_s0(other_slot):
                try:
                    _atomic_write_bytes(self.prev_s0_path, self.backend.read_slot_sector0(inactive_id))
                    self.state["prev_s0_slot"] = other_slot
                except Exception:
                    pass
            self.backend.explicit_buy()
            self._buy_pending = False
            self._other_valid = False
        if active_id in (OTA_SLOT_A, OTA_SLOT_B):
            self.state["active_slot"] = ID_TO_SLOT[active_id]
        self.state["trial"] = False
        self.state["confirmed"] = True
        self.state["boot_attempts"] = 0
        self._trial_deadline_ms = None
        self._save_state()
        return self.encode_ota_info()

    def erase_staged(self):
        _active_id, inactive_id, _bp, _ov = self._hw_info()
        if self._partitioned and inactive_id in (OTA_SLOT_A, OTA_SLOT_B):
            self.backend.erase_slot_sector0(inactive_id)
            sname = ID_TO_SLOT[inactive_id]
            self.state["slots"][sname] = _empty_slot_meta()
            if self.state.get("pending_slot") == sname:
                self._clear_pending()
            self._other_valid = False
        _remove_file(self.prev_s0_path)
        self.state["prev_s0_slot"] = ""
        self._save_state()
        return self.encode_ota_info()

    def _prepare_rollback(self):
        active_id, inactive_id, buy_pending, other_valid = self._hw_info()
        if not self._partitioned or active_id not in (OTA_SLOT_A, OTA_SLOT_B):
            return None, False
        other_slot = ID_TO_SLOT[inactive_id]
        if buy_pending and other_valid:
            # Unbought trial: normal reboot causes mask ROM to boot the previous intact slot.
            self._mark_rollback(other_slot)
            return other_slot, False

        if other_valid:
            self._mark_rollback(other_slot)
            return other_slot, True

        if not self._has_prev_s0(other_slot):
            return None, False

        with open(self.prev_s0_path, "rb") as f:
            prev_s0 = bytearray(f.read(SECTOR_SIZE))
        if len(prev_s0) != SECTOR_SIZE:
            return None, False
        patch_picobin_tbyb(prev_s0, False)

        meta = self.state["slots"][other_slot]
        prev_raw_size = int(meta.get("raw_size", 0))
        prev_raw_crc = int(meta.get("raw_crc32", 0)) & 0xFFFFFFFF
        if prev_raw_size >= SECTOR_SIZE and prev_raw_crc != 0:
            actual_crc = self.backend.slot_crc32(inactive_id, prev_raw_size, bytes(prev_s0)) & 0xFFFFFFFF
            if actual_crc != prev_raw_crc:
                raise OtaError(OTA_ERR_CRC, "Rollback slot CRC mismatch")

        self.backend.write_slot_sector(inactive_id, 0, bytes(prev_s0))
        self._other_valid = True
        self._mark_rollback(other_slot)
        return other_slot, True

    def _mark_rollback(self, slot):
        self.state["pending_slot"] = slot
        self.state["pending_trial"] = False
        self.state["pending_applied"] = True
        self._save_state()

    def schedule_reboot(self, mode=OTA_REBOOT_APPLY, delay_ms=150):
        mode = int(mode)
        if mode not in (OTA_REBOOT_APPLY, OTA_REBOOT_ROLLBACK, OTA_REBOOT_BOOTSEL):
            return False
        if mode == OTA_REBOOT_APPLY:
            pending = self.state.get("pending_slot", "")
            if pending not in ("slot_a", "slot_b"):
                return False
        if mode == OTA_REBOOT_ROLLBACK and self._rollback_target() is None:
            return False
        self._pending_reboot_mode = mode
        self._reboot_delay_ms = 80
        self._reboot_at = time.ticks_add(time.ticks_ms(), max(0, int(delay_ms)))
        return True

    def _execute_reboot(self, mode):
        if mode == OTA_REBOOT_ROLLBACK:
            target_slot, use_flash_update = self._prepare_rollback()
            if target_slot is None:
                return
            if self.shutdown_hook is not None:
                try:
                    self.shutdown_hook()
                except Exception:
                    pass
            if use_flash_update:
                self.backend.reboot_flash_update(SLOT_TO_ID[target_slot], self._reboot_delay_ms)
            else:
                self.backend.reboot_normal(self._reboot_delay_ms)
            return

        if mode == OTA_REBOOT_APPLY:
            # Recorded first, so a trial that dies before saving its own state counts as reverted.
            self.state["pending_applied"] = True
            self._save_state()
        if self.shutdown_hook is not None:
            try:
                self.shutdown_hook()
            except Exception:
                pass
        if mode == OTA_REBOOT_BOOTSEL:
            if machine is not None and hasattr(machine, "bootloader"):
                machine.bootloader()
            return
        pending = self.state.get("pending_slot", "")
        if pending in ("slot_a", "slot_b") and self._partitioned:
            self.backend.reboot_flash_update(SLOT_TO_ID[pending], self._reboot_delay_ms)
        else:
            self.backend.reboot_normal(self._reboot_delay_ms)

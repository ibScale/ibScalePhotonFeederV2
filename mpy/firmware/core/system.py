# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# system.py - "system" service: firmware version, board identity and hardware metrics.

import gc
import os

try:
    import machine
except ImportError:
    machine = None

from .logger import get_logger

_RP2350_MAX_WDT_MS = 8388

# SYSINFO CHIP_ID (datasheet Appendix C): REVISION is bits 31:28; 0x2 = A2, 0x3 = A3, 0x8 = A4.
_SYSINFO_CHIP_ID = 0x40000000
_STEPPINGS = {0x2: "A2", 0x3: "A3", 0x8: "A4"}
EXPECTED_STEPPING = "A4"


def parse_version_tuple(ver_str):
    """(major, minor, patch) as ints; leading numeric digits per component."""
    parts = str(ver_str).lstrip("v").split(".")
    out = []
    for i in range(3):
        part = parts[i] if i < len(parts) else ""
        digits = ""
        for ch in part:
            if "0" <= ch <= "9":
                digits += ch
            else:
                break
        out.append((int(digits) & 0xFF) if digits else 0)
    return tuple(out)


class SystemInfo:
    """Firmware version, board name, device ID, chip unique ID and runtime metrics."""

    name = "system"
    MCU = "RP2354A (Dual Cortex-M33 @ QFN-60)"

    def __init__(self, config, version="0.0.0", wdt=None):
        self.config = config
        self._log = get_logger("system")
        self.started = False
        self.version = str(version).lstrip("v")
        self.board_name = config.require("system.board_name")
        self.device_id = config.require("system.device_id")
        raw_wdt_ms = config.get("system.watchdog_ms", _RP2350_MAX_WDT_MS)
        self.watchdog_ms = max(0, min(int(raw_wdt_ms), _RP2350_MAX_WDT_MS)) if raw_wdt_ms else 0
        self._wdt = wdt             # already running if main.py armed it for an OTA trial boot
        self._repl_timer = None
        uid = b""
        if machine is not None and hasattr(machine, "unique_id"):
            try:
                uid = bytes(machine.unique_id())
            except Exception:
                uid = b""
        self.uid = uid

    def start(self):
        self.started = True
        if self._wdt is None and self.watchdog_ms > 0 and self.config.get("app.autostart", True):
            if machine is not None and hasattr(machine, "WDT"):
                self._wdt = machine.WDT(timeout=self.watchdog_ms)
        self.feed_watchdog()

    def shutdown(self):
        if self._repl_timer is not None:
            try:
                self._repl_timer.deinit()
            except Exception:
                pass
            self._repl_timer = None
        self.started = False

    def feed_watchdog(self):
        """Feed the RP2350 hardware watchdog when active."""
        if self._wdt is not None and hasattr(self._wdt, "feed"):
            self._wdt.feed()

    def keep_watchdog_alive_in_repl(self):
        """Feed an active hardware WDT via soft timer after interactive Ctrl-C / REPL drop."""
        if self._wdt is None or machine is None or not hasattr(machine, "Timer"):
            return False
        if self._repl_timer is not None:
            return True
        period = max(500, self.watchdog_ms // 4) if self.watchdog_ms > 0 else 2000
        try:
            timer = machine.Timer(-1)
            timer.init(
                mode=machine.Timer.PERIODIC,
                period=period,
                callback=lambda _t: self.feed_watchdog(),
            )
            self._repl_timer = timer
            return True
        except Exception:
            return False

    def chip_stepping(self):
        """Silicon stepping name ("A4"), "rev 0x<n>" if unknown, or None off-target."""
        if machine is None or not hasattr(machine, "mem32"):
            return None
        try:
            rev = (machine.mem32[_SYSINFO_CHIP_ID] >> 28) & 0xF
        except Exception:
            return None
        return _STEPPINGS.get(rev, "rev 0x{:X}".format(rev))

    @property
    def uid_hex(self):
        return "".join("{:02X}".format(b) for b in self.uid) or "Unknown"

    def storage_info(self):
        """Filesystem capacity and free space (LittleFS mounted at /)."""
        total_kb = free_kb = 0
        try:
            st = os.statvfs("/")
            total_kb = st[0] * st[2] // 1024
            free_kb = st[0] * st[3] // 1024
        except Exception:
            pass

        def fmt(kb):
            return "{:.1f} MB".format(kb / 1024.0) if kb >= 1024 else "{} KB".format(kb)

        return {"type": "Internal stacked QSPI flash (RP2354A), LittleFS",
                "total_kb": total_kb, "free_kb": free_kb,
                "total_str": fmt(total_kb), "free_str": fmt(free_kb)}

    def hardware_info(self):
        """MCU, clock, heap and storage metrics."""
        freq = 150
        try:
            if machine is not None and hasattr(machine, "freq"):
                freq = machine.freq() // 1_000_000
        except Exception:
            pass
        gc.collect()
        free = gc.mem_free() if hasattr(gc, "mem_free") else 0
        alloc = gc.mem_alloc() if hasattr(gc, "mem_alloc") else 0
        return {
            "mcu": self.MCU,
            "uid": self.uid_hex,
            "cpu_freq_mhz": freq,
            "ram_total_kb": (free + alloc) // 1024,
            "ram_free_kb": free // 1024,
            "ram_alloc_kb": alloc // 1024,
            "flash": self.storage_info(),
        }

    def reset(self, kind="hard"):
        """Restart: "soft" (soft reset), "hard" (chip reset) or "bootloader" (UF2 mode)."""
        if machine is None:
            return
        if kind == "soft":
            machine.soft_reset()
        elif kind == "bootloader":
            machine.bootloader()
        else:
            machine.reset()

    def __repr__(self):
        return "<SystemInfo: {} v{}, uid={}>".format(self.board_name, self.version, self.uid_hex)

# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# main.py - Native RP2350 A/B boot entry point and REPL harness for PhotonFeederRP2350.
#
# Lives in mpy/firmware/ but is frozen at the top level (see mpy/manifest.py).
# Each RP2350 A/B partition boots its own complete frozen MicroPython + C _feeder_motion image
# mapped to 0x10000000 by QMI_ATRANS0. When the bootrom enters a TBYB trial boot (buy_pending),
# main.py arms an 8 s hardware watchdog immediately before importing firmware and reverts via
# normal reset on unhandled startup exceptions so the mask ROM falls back to the previous slot.

# Copy of firmware/__init__.py __version__ for the banner printed before the package imports.
# build.sh fails the build if the two differ.
FROZEN_VERSION = "2.0.0"
__version__ = FROZEN_VERSION

import gc
import io
import json
import os
import sys
import time

try:
    import machine
except ImportError:
    machine = None

try:
    import _feeder_ota
except ImportError:
    _feeder_ota = None

OTA_ROOT = "/ota"
OTA_ERR_BOOT_EXCEPTION = 6
# A crash after running this long restarts the feeder. An earlier one would probably just repeat, so
# it stops at the REPL instead of looping through resets.
RESTART_AFTER_MS = 60000

ctx = None
app = None
config = None
logger = None


def _join(a, b):
    if not a or a == "/":
        return "/" + b if a == "/" else b
    return a.rstrip("/") + "/" + b.lstrip("/")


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


def _atomic_write_json(path, data):
    idx = path.rfind("/")
    if idx > 0:
        _mkdir_p(path[:idx])
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(data, f)
    try:
        os.rename(tmp, path)
    except OSError:
        try:
            os.remove(path)
        except OSError:
            pass
        os.rename(tmp, path)


def _record_boot_exception(ota_root=OTA_ROOT):
    state_path = _join(ota_root, "state.json")
    try:
        with open(state_path, "r") as f:
            state = json.load(f)
    except (OSError, ValueError):
        state = {}
    if isinstance(state, dict):
        state["last_error"] = OTA_ERR_BOOT_EXCEPTION
        try:
            _atomic_write_json(state_path, state)
        except Exception:
            pass


def save_crash_log(exc, ota_root=OTA_ROOT, max_bytes=1024):
    """Persist a truncated exception traceback to /ota/last_crash.txt for post-mortem inspection."""
    path = _join(ota_root, "last_crash.txt")
    try:
        buf = io.StringIO()
        if hasattr(sys, "print_exception"):
            sys.print_exception(exc, buf)
            text = buf.getvalue()
        else:
            text = repr(exc)
        if not text:
            text = repr(exc)
        _mkdir_p(ota_root)
        tmp = path + ".tmp"
        with open(tmp, "w") as f:
            f.write(text[:max_bytes])
        try:
            os.rename(tmp, path)
        except OSError:
            try:
                os.remove(path)
            except OSError:
                pass
            os.rename(tmp, path)
        return True
    except Exception as save_exc:
        print("Crash log save failed:", save_exc)
        return False


def main():
    global ctx, app, config, logger, __version__
    gc.collect()

    partitioned = False
    active_name = "unpartitioned"
    buy_pending = False
    if _feeder_ota is not None:
        info = _feeder_ota.info()
        partitioned = bool(info[0])
        slot_id = int(info[1])
        buy_pending = bool(info[3])
        if partitioned:
            active_name = "slot_a" if slot_id == 1 else ("slot_b" if slot_id == 2 else "unknown")

    mode = " [TBYB TRIAL]" if buy_pending else ""
    print("\nPhotonFeederRP2350 Firmware v{} ({}){} booting...".format(
        FROZEN_VERSION, active_name, mode))

    wdt = None
    if buy_pending and machine is not None and hasattr(machine, "WDT"):
        wdt = machine.WDT(timeout=8000)
        if hasattr(wdt, "feed"):
            wdt.feed()

    ctx = None
    try:
        import firmware
        if wdt is not None:
            if hasattr(wdt, "feed"):
                wdt.feed()
        from firmware import bootstrap, logger as _logger
        import firmware.app
        logger = _logger
        __version__ = getattr(firmware, "__version__", FROZEN_VERSION)
        ctx = bootstrap(version=__version__, wdt=wdt)
        config = ctx.config
        if ctx.system is not None:
            ctx.system.feed_watchdog()
        app = firmware.app.create_app(ctx)

        if config.require("app.autostart"):
            app.run_forever()
        else:
            print("app.autostart is off: ready at the REPL (ctx, app, config, logger). Run app.run_forever() to start.")
    except Exception as exc:
        print("\n!!! EXCEPTION IN MAIN APPLICATION !!!")
        sys.print_exception(exc)
        save_crash_log(exc, OTA_ROOT)
        _record_boot_exception(OTA_ROOT)
        if buy_pending and _feeder_ota is not None:
            print("!!! Unconfirmed TBYB trial crashed; rebooting to revert slot... !!!\n")
            _feeder_ota.reboot_normal(100)
            time.sleep_ms(300)
        # The hardware watchdog cannot be disarmed once started, so without this the board
        # resets ~8 s later and crash-loops instead of staying at the REPL for inspection.
        kept = False
        if ctx is not None:
            try:
                if ctx.motors is not None:
                    ctx.motors.all_off()
            except Exception:
                pass
            if app is not None and app.uptime_ms >= RESTART_AFTER_MS and machine is not None:
                print("!!! Restarting. Crash log: {} !!!\n".format(_join(OTA_ROOT, "last_crash.txt")))
                time.sleep_ms(100)
                machine.reset()
            try:
                if ctx.system is not None:
                    kept = bool(ctx.system.keep_watchdog_alive_in_repl())
            except Exception:
                pass
        print("!!! Dropped to REPL{}. Crash log: {} !!!\n".format(
            " (watchdog fed by timer)" if kept else "", _join(OTA_ROOT, "last_crash.txt")))


if __name__ == "__main__":
    main()

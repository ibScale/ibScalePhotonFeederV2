# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# sysconfig.py - Schema-validated system configuration: defaults.py plus this board's overrides.
#
# defaults.py is the only source of default values. sysconfig.json holds just the values this
# board has changed (a nested diff against the defaults), so a firmware update that changes a
# default takes effect on every board that hasn't overridden that value, and the file shows at a
# glance what is customised. Example:
#
#   {"_version": 1, "system": {"slot_id": 12}}
#
# Schema/range validators run on both load() (invalid persisted entries are dropped with a
# safe fallback to defaults) and set() (raises ValueError immediately). ConfigSection exposes a
# read-only attribute view (e.g. cfg.rs485.baudrate, cfg.motion.nominal_v).

import json
import os
import sys

try:
    import machine
except ImportError:
    machine = None

from ..defaults import CONFIG_VERSION, DEFAULT_SYSCONFIG
from .logger import get_logger

CONFIG_PATH = "/sysconfig.json"         # LittleFS is mounted at /
HOST_CONFIG_PATH = "sysconfig.json"     # No VFS root (host tests): current directory
VERSION_KEY = "_version"

_MISSING = object()
_ENOENT = 2


def _deep_copy(src):
    """Recursively deep-copy nested dicts and lists without importing copy module."""
    if isinstance(src, dict):
        return {k: _deep_copy(v) for k, v in src.items()}
    elif isinstance(src, list):
        return [_deep_copy(item) for item in src]
    return src


def _is_int(v):
    return isinstance(v, int) and not isinstance(v, bool)


def _is_num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def _range_int(lo, hi):
    def _check(v):
        if not _is_int(v) or v < lo or v > hi:
            raise ValueError("expected int in {}..{}, got {!r}".format(lo, hi, v))
    return _check


def _check_motor_pwm_hz(v):
    """Core 1 steps once every whole number of PWM periods, so only multiples give exactly 5 kHz."""
    _range_int(5000, 100000)(v)
    if v % 5000:
        raise ValueError("expected a multiple of 5000, got {!r}".format(v))


def _check_slot_id(v):
    if v == "eeprom":
        return
    if not _is_int(v) or not (1 <= v <= 239):
        raise ValueError("expected 'eeprom' or int in 1..239, got {!r}".format(v))


def _check_one_of(choices):
    def _check(v):
        if v not in choices:
            raise ValueError("expected one of {!r}, got {!r}".format(choices, v))
    return _check


def _check_led_channels(v):
    if not isinstance(v, str) or sorted(v.upper()) != ["B", "G", "R"]:
        raise ValueError("expected a permutation of 'RGB', got {!r}".format(v))


def _range_num(lo, hi):
    def _check(v):
        if not _is_num(v) or v < lo or v > hi:
            raise ValueError("expected number in {}..{}, got {!r}".format(lo, hi, v))
    return _check


def _check_uuid(v):
    if v is None:
        return
    if not isinstance(v, str) or len(v) != 24:
        raise ValueError("expected None or 24 hex chars, got {!r}".format(v))
    for ch in v:
        if not ("0" <= ch <= "9" or "a" <= ch <= "f" or "A" <= ch <= "F"):
            raise ValueError("expected 24 hex chars, got {!r}".format(v))


def _check_part_number(v):
    if not isinstance(v, str) or len(v) > 64 or not all(" " <= ch <= "~" for ch in v):
        raise ValueError("expected up to 64 printable ASCII characters, got {!r}".format(v))


def _check_log_level(v):
    if not isinstance(v, str) or v.upper() not in ("DEBUG", "INFO", "WARN", "WARNING", "ERROR", "CRITICAL"):
        raise ValueError("expected log level name, got {!r}".format(v))


_VALIDATORS = {
    "system.watchdog_ms": _range_int(0, 8388),
    "system.slot_id": _check_slot_id,
    "system.uuid": _check_uuid,
    "system.heartbeat_interval_ms": _range_int(50, 60000),
    "system.temp_max_c": _range_num(30.0, 125.0),
    "app.loop_ms": _range_int(1, 500),
    "app.profile": _check_one_of(("gentle", "normal", "fast")),
    "app.part_number": _check_part_number,
    "app.jog_mm": _range_num(0.1, 100.0),
    "app.freerun_pct": _range_int(5, 100),
    "logger.level": _check_log_level,
    "logger.history_size": _range_int(0, 500),
    "logger.max_msg_len": _range_int(0, 1024),
    "rs485.baudrate": _range_int(9600, 500000),
    "rs485.max_chunks": _range_int(2, 64),
    "onewire.ds28e07.byte_gap_us": _range_int(0, 5000),
    "onewire.ds28e07.retries": _range_int(1, 20),
    "motion.watchdog_ms": _range_int(10, 5000),
    "motion.ticks_per_010mm": _range_num(0.1, 10000.0),
    "motion.output_ticks_per_010mm": _range_num(0.1, 10000.0),
    "motion.max_slip_mm": _range_num(0.0, 100.0),
    "motion.nominal_v": _range_num(3.0, 30.0),
    "motion.min_motor_v": _range_num(0.0, 30.0),
    "motion.trajectory.v_max_mm_s": _range_num(1.0, 500.0),
    "motion.trajectory.v_approach_mm_s": _range_num(0.5, 200.0),
    "motion.trajectory.accel_mm_s2": _range_num(10.0, 50000.0),
    "motion.trajectory.decel_mm_s2": _range_num(10.0, 50000.0),
    "motion.trajectory.tolerance_mm": _range_num(0.005, 5.0),
    "motion.trajectory.takeup_mm": _range_num(0.0, 20.0),
    "motion.trajectory.settle_ms": _range_int(1, 500),
    "motion.trajectory.settle_vel_mm_s": _range_num(0.1, 100.0),
    "motion.trajectory.stall_ms": _range_int(20, 10000),
    "motion.trajectory.stall_eps_mm": _range_num(0.001, 5.0),
    "motion.trajectory.timeout_ms": _range_int(100, 60000),
    "motion.controller.ff_static_pct": _range_num(0.0, 80.0),
    "motion.controller.ff_coulomb_pct": _range_num(0.0, 80.0),
    "motion.controller.ff_kv": _range_int(0, 500),
    "motion.controller.ff_ka": _range_int(0, 500),
    "motion.controller.kp": _range_int(0, 500),
    "motion.controller.ki": _range_int(0, 500),
    "motion.controller.kv": _range_int(0, 500),
    "motion.drive.max_duty_pct": _range_int(10, 100),
    "motion.drive.current_limit_ma": _range_int(0, 480),
    "motion.drive.stall_ma": _range_int(0, 480),
    "motion.drive.stall_ma_ms": _range_int(10, 5000),
    "motion.drive.unloaded_max_ma": _range_int(0, 1000),
    "motion.peel.pct": _range_int(0, 100),
    "motion.peel.kp": _range_int(0, 500),
    "motion.peel.ki": _range_int(0, 500),
    "motion.peel.stall_ma": _range_int(0, 480),
    "motion.peel.stall_ms": _range_int(10, 5000),
    "motion.peel.post_ms": _range_int(0, 5000),
    "motion.peel.unloaded_min_ma": _range_int(0, 1000),
    "motion.peel.unloaded_max_ma": _range_int(0, 1000),
    "motion.peel.tension_ma": _range_int(0, 400),
    "motion.peel.target_ma": _range_int(0, 480),
    "motion.peel.ff_kv": _range_int(0, 200),
    "motion.peel.film_min_tension_ma": _range_int(0, 200),
    "motion.peel.film_check_mm": _range_num(0.1, 50.0),
    "motion.peel.min_pct": _range_int(1, 100),
    "motion.peel.max_pct": _range_int(10, 100),
    "motion.peel.mode": _check_one_of(("speed", "torque")),
    "motion.idle": _check_one_of(("brake", "coast")),
    "hardware.encoder.pull": _check_one_of(("up", "down", "none")),
    "hardware.output_encoder.clk_hz": _range_int(100000, 4000000),
    "hardware.output_encoder.max_bad_frames": _range_int(1, 100),
    "hardware.monitoring.vdc.pin": _range_int(26, 29),
    "hardware.monitoring.v10.pin": _range_int(26, 29),
    "hardware.monitoring.imon_drive_pin": _range_int(26, 29),
    "hardware.monitoring.imon_peel_pin": _range_int(26, 29),
    "hardware.motors.pwm_hz": _check_motor_pwm_hz,
    "hardware.motors.imon_ohms": _range_num(10.0, 100000.0),
    "hardware.motors.imon_ua_per_a": _range_num(10.0, 100000.0),
    "hardware.motors.max_ma": _range_int(10, 480),
    "hardware.led.pwm_hz": _range_int(50, 20000),
    "hardware.led.blink_ms": _range_int(20, 5000),
    "hardware.led.channels": _check_led_channels,
}


def validate_value(path, value, default_val):
    """Validate value type against default_val and range/enum constraints for path."""
    validator = _VALIDATORS.get(path)
    if validator is not None:
        validator(value)
        return
    if default_val is None:
        return
    if isinstance(default_val, bool):
        if not isinstance(value, bool):
            raise ValueError("config '{}' expected bool, got {!r}".format(path, value))
    elif isinstance(default_val, int):
        if not _is_int(value):
            raise ValueError("config '{}' expected int, got {!r}".format(path, value))
    elif isinstance(default_val, float):
        if not _is_num(value):
            raise ValueError("config '{}' expected number, got {!r}".format(path, value))
    elif isinstance(default_val, str):
        if not isinstance(value, str):
            raise ValueError("config '{}' expected str, got {!r}".format(path, value))


def _merge_known(base, defaults, update, prefix, dropped):
    """Merge update into base, validating shapes, types and ranges; list rejected keys in dropped."""
    for key, val in update.items():
        path = prefix + key
        if key not in base:
            dropped.append(path)
        elif isinstance(base[key], dict):
            if isinstance(val, dict):
                _merge_known(base[key], defaults[key], val, path + ".", dropped)
            else:
                dropped.append(path)
        elif isinstance(val, dict):
            dropped.append(path)
        else:
            try:
                validate_value(path, val, defaults[key])
            except ValueError:
                dropped.append(path)
                continue
            base[key] = _deep_copy(val)


def _diff(data, defaults):
    """The parts of data that differ from defaults, as a nested dict (empty if none)."""
    out = {}
    for key, val in data.items():
        dflt = defaults.get(key, _MISSING)
        if isinstance(val, dict) and isinstance(dflt, dict):
            sub = _diff(val, dflt)
            if sub:
                out[key] = sub
        elif val != dflt:
            out[key] = _deep_copy(val)
    return out


class ConfigSection:
    """Read-only attribute view over a SysConfig dict section (e.g. cfg.motion.nominal_v)."""

    def __init__(self, config, prefix):
        object.__setattr__(self, "_cfg", config)
        object.__setattr__(self, "_prefix", prefix)

    def __getattr__(self, key):
        cfg = object.__getattribute__(self, "_cfg")
        prefix = object.__getattribute__(self, "_prefix")
        path = prefix + "." + key if prefix else key
        val = cfg._node(cfg._data, path)
        if val is _MISSING:
            raise AttributeError("Config section '{}' has no key '{}'".format(prefix, key))
        if isinstance(val, dict):
            return ConfigSection(cfg, path)
        return val

    def __setattr__(self, key, value):
        raise AttributeError("ConfigSection is read-only; use config.set(...)")

    def __repr__(self):
        prefix = object.__getattribute__(self, "_prefix")
        return "<ConfigSection '{}'>".format(prefix)


class SysConfig:
    """
    Schema-validated nested configuration with dot-path addressing and read-only attribute views.
    """

    def __init__(self, defaults=None, config_path=None):
        self._defaults = _deep_copy(defaults if defaults is not None else DEFAULT_SYSCONFIG)
        self._data = _deep_copy(self._defaults)
        self.config_path = config_path or self._detect_config_path()
        self.file_version = None    # CONFIG_VERSION of the loaded file (None: no file)
        self.dropped = []           # Paths rejected during last load (unknown or invalid)
        self.save_guard = None      # Callable: True when flash may be written now
        self.save_pending = False   # A save was deferred by save_guard; flush_pending() writes it

    @staticmethod
    def _detect_config_path():
        impl = getattr(sys, "implementation", None)
        if impl is not None and impl.name == "micropython":
            return CONFIG_PATH
        return HOST_CONFIG_PATH

    def section(self, path):
        """Return a read-only attribute view for a config section path."""
        node = self._node(self._data, path)
        if not isinstance(node, dict):
            raise KeyError("Config section '{}' not found".format(path))
        return ConfigSection(self, path)

    def __getattr__(self, key):
        if key in self._data and isinstance(self._data[key], dict):
            return ConfigSection(self, key)
        raise AttributeError("'SysConfig' object has no attribute '{}'".format(key))

    # ------------------------------------------------------------------ persistence

    def load(self, path=None):
        """
        Defaults, then the file's validated overrides. Returns True if a file was read.
        """
        file_path = path or self.config_path
        self._data = _deep_copy(self._defaults)
        self.file_version = None
        self.dropped = []
        try:
            with open(file_path, "r") as f:
                loaded = json.load(f)
        except (OSError, ValueError):
            return False
        if not isinstance(loaded, dict):
            return False
        version = loaded.pop(VERSION_KEY, None)
        self.file_version = version if isinstance(version, int) else 0
        _merge_known(self._data, self._defaults, loaded, "", self.dropped)
        peel = self._data.get("motion", {}).get("peel")
        if isinstance(peel, dict) and peel.get("min_pct", 0) > peel.get("max_pct", 100):
            dflt_peel = self._defaults["motion"]["peel"]
            peel["min_pct"] = dflt_peel["min_pct"]
            peel["max_pct"] = dflt_peel["max_pct"]
            for key in ("min_pct", "max_pct"):
                path = "motion.peel." + key
                if path not in self.dropped:
                    self.dropped.append(path)
        return True

    def save(self, path=None, force=False):
        """
        Write this board's overrides atomically. Returns False (and logs why) if the write failed.
        While save_guard refuses, the save is deferred to flush_pending() and True is returned.
        """
        if not force and self.save_guard is not None and not self.save_guard():
            self.save_pending = True
            return True
        self.save_pending = False
        file_path = path or self.config_path
        overrides = self.overrides()
        try:
            if not overrides:
                self._remove_if_present(file_path)
                self.file_version = None
                return True
            overrides[VERSION_KEY] = CONFIG_VERSION
            tmp_path = file_path + ".tmp"
            with open(tmp_path, "w") as f:
                json.dump(overrides, f)
            try:
                os.rename(tmp_path, file_path)          # LittleFS: replaces atomically
            except OSError:
                os.remove(file_path)                    # fallback for filesystems without overwrite rename
                os.rename(tmp_path, file_path)
            self.file_version = CONFIG_VERSION
            return True
        except Exception as e:
            get_logger("config").error("Saving %s failed: %s", file_path, e)
            return False

    @staticmethod
    def _remove_if_present(path):
        try:
            os.remove(path)
        except OSError as e:
            if e.errno != _ENOENT:
                raise

    def flush_pending(self):
        """Write a save that save_guard() deferred, if the guard allows it now. Returns True if written."""
        if self.save_pending and (self.save_guard is None or self.save_guard()):
            return self.save(force=True)
        return False

    def factory_reset(self):
        """Delete the override file and reboot: the board comes back up on pure defaults."""
        self._remove_if_present(self.config_path)
        print("Factory reset: {} removed. Rebooting...".format(self.config_path))
        if machine and hasattr(machine, "reset"):
            machine.reset()

    # ------------------------------------------------------------------ values

    def _node(self, root, path):
        curr = root
        for k in path.split("."):
            if isinstance(curr, dict) and k in curr:
                curr = curr[k]
            else:
                return _MISSING
        return curr

    def get(self, path, default=None):
        """Value at a dot path (cfg.get("rs485.baudrate")), or default if there is none."""
        v = self._node(self._data, path)
        return default if v is _MISSING else v

    def require(self, path):
        """Value at a dot path that must exist in defaults.py (raises KeyError if absent)."""
        v = self._node(self._data, path)
        if v is _MISSING:
            raise KeyError("Missing config key '{}' (not in defaults.py)".format(path))
        return v

    def set(self, path, value, autosave=False):
        """
        Validate and set a value defined in defaults.py. Unknown paths raise KeyError;
        invalid types or out-of-range values raise ValueError.
        """
        keys = path.split(".")
        parent = self._node(self._data, ".".join(keys[:-1])) if len(keys) > 1 else self._data
        if not isinstance(parent, dict) or keys[-1] not in parent:
            raise KeyError("Unknown config key '{}' (not in defaults.py)".format(path))
        if isinstance(parent[keys[-1]], dict):
            raise TypeError("Config key '{}' is a section, not a value".format(path))
        dflt = self._node(self._defaults, path)
        validate_value(path, value, dflt)
        if path == "motion.peel.min_pct" and value > self.require("motion.peel.max_pct"):
            raise ValueError("motion.peel.min_pct cannot exceed motion.peel.max_pct")
        if path == "motion.peel.max_pct" and value < self.require("motion.peel.min_pct"):
            raise ValueError("motion.peel.max_pct cannot be below motion.peel.min_pct")
        parent[keys[-1]] = value
        if autosave:
            self.save()

    def default(self, path):
        """The defaults.py value at a dot path (KeyError if it doesn't exist)."""
        v = self._node(self._defaults, path)
        if v is _MISSING:
            raise KeyError("Missing config key '{}' (not in defaults.py)".format(path))
        return _deep_copy(v)

    def overrides(self):
        """This board's changes: the values that differ from defaults.py, as a nested dict."""
        return _diff(self._data, self._defaults)

    def reset(self, path=None, autosave=False):
        """Return one value (or a whole section) to its default; no path resets everything."""
        if path is None:
            self._data = _deep_copy(self._defaults)
        else:
            keys = path.split(".")
            parent = self._node(self._data, ".".join(keys[:-1])) if len(keys) > 1 else self._data
            parent[keys[-1]] = self.default(path)
        if autosave:
            self.save()

    def reset_to_defaults(self, keep=(), autosave=False):
        """Drop every override except paths matching keep (dot paths; '*' matches one key)."""
        kept = []
        for path in self._expand(keep):
            v = self._node(self._data, path)
            if v is not _MISSING and v != self._node(self._defaults, path):
                kept.append((path, _deep_copy(v)))
        self._data = _deep_copy(self._defaults)
        for path, v in kept:
            self.set(path, v)
        if autosave:
            self.save()
        return [p for p, _ in kept]

    def _expand(self, patterns):
        """Dot paths matching patterns, against the keys defaults.py defines."""
        out = []
        for pattern in patterns:
            paths = [""]
            for k in pattern.split("."):
                nxt = []
                for p in paths:
                    node = self._node(self._defaults, p) if p else self._defaults
                    if not isinstance(node, dict):
                        continue
                    for key in (node if k == "*" else ((k,) if k in node else ())):
                        nxt.append(p + "." + key if p else key)
                paths = nxt
            out.extend(paths)
        return out

    # ------------------------------------------------------------------ REPL

    def show(self, section=None):
        """Print the configuration (optionally one section); overridden values are marked *."""
        data = self._data if section is None else self.get(section, {})
        over = self.overrides()
        if section is not None:
            over = self._node(over, section)
            over = over if isinstance(over, dict) else {}
        title = "SysConfig" if section is None else "SysConfig [{}]".format(section)
        print("=== {} ({}; * = overridden) ===".format(title, self.config_path))

        def _print_nested(d, o, indent=2):
            if isinstance(d, dict):
                for k, v in d.items():
                    sub = o.get(k) if isinstance(o, dict) else None
                    if isinstance(v, dict):
                        print(" " * indent + "{}:".format(k))
                        _print_nested(v, sub, indent + 2)
                    else:
                        mark = "*" if isinstance(o, dict) and k in o else " "
                        print(" " * (indent - 1) + "{}{}: {}".format(mark, k, v))
            else:
                print(" " * indent + str(d))

        _print_nested(data, over)
        print("=" * (len(title) + 8))

    def dump(self):
        """Print the override file contents (what save() writes)."""
        print(json.dumps(self.overrides()))

    def __getitem__(self, key):
        return self._data[key]

    def __contains__(self, key):
        return key in self._data

    def __repr__(self):
        return "<SysConfig: {} override(s), {}>".format(_count(self.overrides()), self.config_path)


def _count(d):
    """Number of values in a nested dict."""
    return sum(_count(v) if isinstance(v, dict) else 1 for v in d.values())

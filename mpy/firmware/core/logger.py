# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# logger.py - Lightweight logging facility with circular ring buffer,
# message truncation, delta polling, and REPL shortcuts.

import select
import sys
import time

DEBUG = 10
INFO = 20
WARNING = 30
ERROR = 40
CRITICAL = 50

_LEVEL_NAMES = {
    DEBUG: "DEBUG",
    INFO: "INFO",
    WARNING: "WARN",
    ERROR: "ERROR",
    CRITICAL: "CRIT",
}

_NAME_TO_LEVEL = {
    "DEBUG": DEBUG,
    "INFO": INFO,
    "WARN": WARNING,
    "WARNING": WARNING,
    "ERROR": ERROR,
    "CRITICAL": CRITICAL,
}

_default_level = INFO
_max_msg_len = 128
_loggers = {}
_stdout_poll = None
_POLLOUT = getattr(select, "POLLOUT", 4)
dropped_stdout = 0

if hasattr(select, "poll"):
    try:
        _p = select.poll()
        _p.register(sys.stdout, _POLLOUT)
        _stdout_poll = _p
    except Exception:
        _stdout_poll = None


def format_entry(item):
    """Format a compact raw log entry tuple (now_ms, level, name, msg) on demand."""
    if isinstance(item, str):
        return item
    now_ms, level, name, formatted_msg = item
    seconds = now_ms // 1000
    ms = now_ms % 1000
    lvl_name = _LEVEL_NAMES.get(level, str(level))
    return "[{:5d}.{:03d}] [{:^5s}] [{}] {}".format(seconds, ms, lvl_name, name, formatted_msg)


def _stdout_write_nonblocking(text):
    """Write formatted line to stdout without stalling Core 0 on a full USB CDC TX FIFO."""
    global dropped_stdout
    if _stdout_poll is not None:
        try:
            events = _stdout_poll.poll(0)
            if not events:
                dropped_stdout += 1
                return
            if not (events[0][1] & _POLLOUT):
                dropped_stdout += 1
                return
        except Exception:
            pass
    try:
        sys.stdout.write(text)
        sys.stdout.write("\n")
    except Exception:
        dropped_stdout += 1

try:
    _ticks_ms = time.ticks_ms
except AttributeError:
    def _ticks_ms():
        return int(time.time() * 1000)


class LogRingBuffer:
    """
    Fixed-capacity circular ring buffer for log messages with sequence numbering.
    New entries push out the oldest entries once capacity is reached.
    Supports tracking new entries via global sequence IDs.
    """

    def __init__(self, capacity=40):
        self.capacity = max(0, capacity)
        self._buffer = [None] * self.capacity if self.capacity > 0 else []
        self._head = 0
        self._count = 0
        self._seq = 0
        self._default_cursor = 0

    def set_capacity(self, capacity):
        current = self._raw_entries()
        self.capacity = max(0, capacity)
        self._buffer = [None] * self.capacity if self.capacity > 0 else []
        self._head = 0
        self._count = 0
        for seq_id, entry in current[-self.capacity:]:
            self._buffer[self._head] = (seq_id, entry)
            self._head = (self._head + 1) % self.capacity
            if self._count < self.capacity:
                self._count += 1

    def append(self, entry):
        if self.capacity <= 0:
            return
        self._seq += 1
        self._buffer[self._head] = (self._seq, entry)
        self._head = (self._head + 1) % self.capacity
        if self._count < self.capacity:
            self._count += 1

    def _raw_entries(self):
        """Internal helper returning list of (seq_id, entry) tuples in order."""
        if self._count == 0 or self.capacity <= 0:
            return []
        if self._count < self.capacity:
            return [e for e in self._buffer[:self._count] if e is not None]
        return [e for e in (self._buffer[self._head:] + self._buffer[:self._head]) if e is not None]

    def entries(self):
        """Return all stored entries formatted in chronological order (oldest to newest)."""
        return [format_entry(entry) for _, entry in self._raw_entries()]

    def get_new(self, since_seq=None):
        """
        Return new log entries added since the given sequence ID.
        If since_seq is None, uses and advances the default internal cursor.
        """
        all_raw = self._raw_entries()
        if not all_raw:
            return ([], since_seq or 0) if since_seq is not None else []

        cursor = self._default_cursor if since_seq is None else since_seq
        new_items = [format_entry(entry) for seq, entry in all_raw if seq > cursor]
        latest_seq = all_raw[-1][0]

        if since_seq is None:
            self._default_cursor = latest_seq
            return new_items
        else:
            return new_items, latest_seq

    def clear(self):
        self._buffer = [None] * self.capacity if self.capacity > 0 else []
        self._head = 0
        self._count = 0
        self._default_cursor = self._seq

    def __len__(self):
        return self._count


_history_buffer = LogRingBuffer(40)


def set_default_level(level):
    """Set the default log level for newly created loggers or by string name."""
    global _default_level
    if isinstance(level, str):
        level = _NAME_TO_LEVEL.get(level.upper(), INFO)
    _default_level = level


def set_max_msg_len(max_len):
    """Set the maximum character length for log messages (0 = unlimited)."""
    global _max_msg_len
    _max_msg_len = max(0, max_len) if max_len is not None else 128


def set_history_size(capacity):
    """Reconfigure the circular log buffer capacity."""
    _history_buffer.set_capacity(capacity)


def get_history():
    """Return all buffered log messages in chronological order."""
    return _history_buffer.entries()


def get_new(since_seq=None):
    """
    Get new log messages since the last call (or since a specific sequence number).
    """
    return _history_buffer.get_new(since_seq)


def clear_history():
    """Clear all entries in the log buffer."""
    _history_buffer.clear()


class LoggerController:
    """
    REPL shortcut object providing easy console interaction with logging.
    Allows logger.show(), logger.clear(), logger.set_level("DEBUG"), etc.
    """

    def show(self, count=None):
        """Print recent log history to console (optionally limited to last N lines)."""
        entries = get_history()
        if count is not None and count > 0:
            entries = entries[-count:]
        print("=== Log Buffer ({} / {} entries) ===".format(len(entries), _history_buffer.capacity))
        for entry in entries:
            print(entry)
        print("=== End Log Buffer ===")

    def get_new(self, since_seq=None):
        """Get new entries since last call."""
        return get_new(since_seq)

    def clear(self):
        """Clear all log buffer history."""
        clear_history()
        print("Log buffer cleared.")

    def set_level(self, level):
        """Set global log level (DEBUG, INFO, WARN, ERROR, CRITICAL)."""
        set_default_level(level)
        for log in _loggers.values():
            log.set_level(level)
        print(f"Log level set to {level.upper() if isinstance(level, str) else level}")

    def get_logger(self, name="root", level=None):
        """Return the named Logger."""
        return get_logger(name, level)

    @property
    def dropped_stdout(self):
        return dropped_stdout

    def get_level(self):
        """Return global default log level."""
        return _LEVEL_NAMES.get(_default_level, str(_default_level))

    def __repr__(self):
        return "<Logger: level={}, buffer={}/{}, max_len={}, dropped_stdout={}>".format(
            self.get_level(), len(_history_buffer), _history_buffer.capacity,
            _max_msg_len, dropped_stdout)


# Global REPL shortcut instance
logger = LoggerController()


class Logger:
    """Lightweight logger with formatted millisecond timestamps and level filtering."""

    def __init__(self, name, level=None):
        self.name = name
        self.level = level if level is not None else _default_level

    def set_level(self, level):
        if isinstance(level, str):
            level = _NAME_TO_LEVEL.get(level.upper(), INFO)
        self.level = level

    def is_enabled_for(self, level):
        return level >= self.level

    def _log(self, level, msg, args):
        if not self.is_enabled_for(level):
            return

        if args:
            try:
                formatted_msg = msg % args
            except Exception:
                formatted_msg = "{} {}".format(msg, args)
        else:
            formatted_msg = str(msg)

        # Enforce max message length truncation
        if _max_msg_len > 0 and len(formatted_msg) > _max_msg_len:
            formatted_msg = formatted_msg[:_max_msg_len - 3] + "..."

        now_ms = _ticks_ms()
        entry = (now_ms, level, self.name, formatted_msg)

        # Store compact tuple in circular ring buffer (formatted lazily on read)
        _history_buffer.append(entry)

        # Non-blocking console write (never stalls Core 0 if USB CDC host stops reading)
        _stdout_write_nonblocking(format_entry(entry))

    def debug(self, msg, *args):
        self._log(DEBUG, msg, args)

    def info(self, msg, *args):
        self._log(INFO, msg, args)

    def warning(self, msg, *args):
        self._log(WARNING, msg, args)

    def error(self, msg, *args):
        self._log(ERROR, msg, args)

    def critical(self, msg, *args):
        self._log(CRITICAL, msg, args)


def get_logger(name="root", level=None):
    """Retrieve or create a singleton Logger instance for the given name."""
    if name not in _loggers:
        _loggers[name] = Logger(name, level)
    elif level is not None:
        _loggers[name].set_level(level)
    return _loggers[name]

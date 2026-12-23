# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# async_compat.py - Tiny asyncio compatibility shim for MicroPython RP2350 and host CPython tests.

import asyncio

_HAS_SLEEP_MS = hasattr(asyncio, "sleep_ms")


def sleep_ms(ms):
    """Awaitable sleep in milliseconds on both MicroPython and CPython."""
    if _HAS_SLEEP_MS:
        return asyncio.sleep_ms(ms)
    return asyncio.sleep(ms / 1000.0)


if hasattr(asyncio, "ThreadSafeFlag"):
    ThreadSafeFlag = asyncio.ThreadSafeFlag
else:
    class ThreadSafeFlag:
        """CPython fallback matching MicroPython asyncio.ThreadSafeFlag (self-clearing on wait)."""

        def __init__(self):
            self._flag = False
            self._event = None
            self._loop = None

        def _bind_loop(self):
            try:
                loop = asyncio.get_running_loop()
            except RuntimeError:
                return None
            if self._loop is not loop:
                self._loop = loop
                self._event = asyncio.Event()
                if self._flag:
                    self._event.set()
            return self._event

        def set(self):
            self._flag = True
            loop = self._loop
            ev = self._event
            if loop is not None and ev is not None:
                try:
                    if not loop.is_closed():
                        loop.call_soon_threadsafe(ev.set)
                except RuntimeError:
                    pass

        def clear(self):
            self._flag = False
            ev = self._event
            if ev is not None:
                ev.clear()

        async def wait(self):
            ev = self._bind_loop()
            if self._flag:
                self._flag = False
                if ev is not None:
                    ev.clear()
                return
            if ev is not None:
                await ev.wait()
                self._flag = False
                ev.clear()
            else:
                while not self._flag:
                    await asyncio.sleep(0.001)
                self._flag = False

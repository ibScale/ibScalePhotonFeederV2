# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# serial_ota.py - Receives a .gpfw bundle over the USB console (menu 8 -> U).
#
# Line protocol spoken by flash_ota.py: one command per line, one reply per command. It is
# documented under "USB Serial OTA Line Protocol" in docs/protocol-and-config.md.

import binascii

from ..core import async_compat as _ac

_LINE_TIMEOUT_MS = 30000
_CTRL_C = "\x03"


def status_line(ota):
    """Machine-readable one-line OTA status."""
    st = ota.get_status()
    return (
        "OTA_STATUS active={} version={} crc32={} confirmed={} trial={} "
        "pending={} rollback={} last_error={} crash_log={} free_kb={}"
    ).format(
        st["active_slot"],
        st["active_version"],
        st["active_crc32"],
        1 if st["confirmed"] else 0,
        1 if st["trial"] else 0,
        st["pending_slot"],
        st["rollback_target"],
        st["last_error_name"].replace(" ", "_"),
        1 if st.get("has_crash_log") else 0,
        st["free_kb"],
    )


def _wants_trial(args, index, default):
    """The optional [trial|confirm] argument."""
    return args[index].lower() != "confirm" if len(args) > index else default


class SerialOtaReceiver:
    """One upload session. The caller holds the motion lease for its duration."""

    def __init__(self, console, ota):
        self.console = console
        self.ota = ota
        self.trial = True           # default for FINISH, set by BEGIN
        self._handlers = {
            "BEGIN": self._begin,
            "DATA": self._data,
            "FINISH": self._finish,
            "ABORT": self._abort,
            "STATUS": self._status,
            "CONFIRM": self._confirm,
        }

    def _reply(self, text):
        self.console.write(text + "\n")

    def _reply_error(self, exc, prefix=""):
        self._reply("ERR {} {}{}".format(getattr(exc, "code", 4), prefix, exc))

    async def run(self):
        self._reply("READY OTA chunk={} max={}".format(self.ota.chunk_max, self.ota.max_bundle_bytes))
        try:
            while await self._handle_next_line():
                pass
        finally:
            if self.ota.staging_active:
                self.ota.abort()

    async def _handle_next_line(self):
        """Process one line. False ends the session."""
        line = await self.console.read_raw_line(timeout_ms=_LINE_TIMEOUT_MS)
        if line is None:
            self._reply("ERR TIMEOUT Serial OTA upload timed out.")
            return False
        if line == _CTRL_C:
            self._reply("OK ABORT")
            return False
        parts = line.split()
        if not parts:
            return True
        verb = parts[0].upper()
        if verb in ("QUIT", "EXIT"):
            self._reply("OK QUIT")
            return False
        if verb == "REBOOT":
            return not await self._reboot()
        handler = self._handlers.get(verb)
        if handler is None:
            self._reply("ERR CMD Unknown OTA command: {}".format(verb))
        else:
            handler(parts[1:])
        return True

    def _begin(self, args):
        if len(args) < 2:
            self._reply("ERR ARGS Usage: BEGIN <size> <crc32_hex> [trial|confirm]")
            return
        try:
            size = int(args[0])
            crc = int(args[1], 16) & 0xFFFFFFFF
            self.trial = _wants_trial(args, 2, True)
            slot_id, chunk_max = self.ota.begin(size, crc)
            self._reply("OK BEGIN slot={} chunk={}".format(self.ota.slot_name(slot_id), chunk_max))
        except Exception as e:
            self._reply_error(e)

    def _data(self, args):
        if len(args) < 3:
            self._reply("NAK 0 Usage: DATA <offset> <crc32_hex> <base64>")
            return
        offset = 0
        try:
            offset = int(args[0])
            crc = int(args[1], 16) & 0xFFFFFFFF
            staged = self.ota.write_verified(offset, binascii.a2b_base64(args[2]), crc)
            self._reply("OK DATA {}".format(staged))
        except Exception as e:
            # NAK = resend this chunk. If the stream failed after the chunk CRC passed, staging
            # was reset and a resend can't succeed: say so.
            if self.ota.staging_active:
                self._reply("NAK {} {}".format(offset, e))
            else:
                self._reply_error(e, "Staging aborted: ")

    def _finish(self, args):
        if len(args) < 1:
            self._reply("ERR ARGS Usage: FINISH <crc32_hex> [trial|confirm]")
            return
        try:
            crc = int(args[0], 16) & 0xFFFFFFFF
            self.ota.finish(crc, mark_test=_wants_trial(args, 1, self.trial))
            info = self.ota.last_finish_info
            self._reply("OK FINISH slot={} version={} blocks={} size={} crc32={:08x} trial={}".format(
                info["slot"], info["version"], info["block_count"], info["bundle_size"],
                info["crc32"], 1 if info["trial"] else 0))
        except Exception as e:
            self._reply_error(e)

    def _abort(self, _args):
        self.ota.abort()
        self._reply("OK ABORT")

    def _status(self, _args):
        self._reply(status_line(self.ota))

    def _confirm(self, _args):
        self.ota.confirm()
        self._reply("OK CONFIRM")

    async def _reboot(self):
        """Reboot into the pending slot, or plainly if there is none. False if refused."""
        if self.ota.staging_active:
            self._reply("ERR STAGING Finish or abort active transfer before reboot.")
            return False
        self._reply("OK REBOOT")
        await _ac.sleep_ms(120)
        if self.ota.schedule_reboot(self.ota.REBOOT_APPLY, delay_ms=0):
            self.ota.update()
        else:
            self.ota.backend.reboot_normal(80)
        await _ac.sleep_ms(400)
        return True

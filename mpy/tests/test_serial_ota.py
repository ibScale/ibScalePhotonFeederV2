# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# The USB OTA line protocol, driven as flash_ota.py drives it.

import asyncio
import base64
import zlib

import pack_ota
import pytest
from fake_ota import FakeOtaBackend, picobin_sector0

from firmware.app.serial_ota import SerialOtaReceiver
from firmware.core.ota import OtaManager


class FakeConsole:
    """Feeds scripted lines to the receiver, then reports a timeout (None)."""

    def __init__(self, lines):
        self.lines = list(lines)
        self.output = ""

    def write(self, text):
        self.output += text

    async def read_raw_line(self, timeout_ms):
        return self.lines.pop(0) if self.lines else None


@pytest.fixture
def ota(tmp_path):
    manager = OtaManager(None, board_type=1, ota_root=str(tmp_path / "ota"), backend=FakeOtaBackend())
    manager.start()
    return manager


@pytest.fixture
def bundle(tmp_path):
    image = tmp_path / "firmware.bin"
    image.write_bytes(bytes(picobin_sector0()) + bytes(range(256)) * 40)
    return pack_ota.pack_native_bundle(firmware_bin=image, version="9.8.7")


def _session(ota, lines):
    """Run one session and return its replies, without the READY greeting."""
    console = FakeConsole(lines)
    asyncio.run(SerialOtaReceiver(console, ota).run())
    replies = console.output.splitlines()
    assert replies[0] == "READY OTA chunk=240 max={}".format(ota.max_bundle_bytes)
    return replies[1:]


def _data_lines(data):
    for offset in range(0, len(data), 240):
        chunk = data[offset:offset + 240]
        yield "DATA {} {:08x} {}".format(offset, zlib.crc32(chunk), base64.b64encode(chunk).decode())


def _begin(bundle, *args):
    return " ".join(["BEGIN", str(len(bundle.bundle_bytes)), "{:08x}".format(bundle.crc32), *args])


@pytest.mark.parametrize("mode,trial", [([], 1), (["trial"], 1), (["confirm"], 0)])
def test_upload(ota, bundle, mode, trial):
    data = list(_data_lines(bundle.bundle_bytes))
    finish = "FINISH {:08x}".format(bundle.crc32)
    replies = _session(ota, [_begin(bundle, *mode), *data, finish, "QUIT"])
    assert replies[0] == "OK BEGIN slot=slot_b chunk=240"
    assert replies[len(data)] == "OK DATA {}".format(len(bundle.bundle_bytes))
    assert replies[-2] == "OK FINISH slot=slot_b version=9.8.7 blocks={} size={} crc32={:08x} trial={}".format(
        bundle.block_count, len(bundle.bundle_bytes), bundle.crc32, trial)
    assert replies[-1] == "OK QUIT"


def test_damaged_chunk_can_be_resent(ota, bundle):
    good = next(_data_lines(bundle.bundle_bytes))
    verb, offset, _crc, body = good.split()
    bad = " ".join([verb, offset, "00000000", body])
    replies = _session(ota, [_begin(bundle), bad, good])
    assert replies[1].startswith("NAK 0 ")
    assert replies[2] == "OK DATA 240"


def test_lost_connection_aborts_staging(ota, bundle):
    replies = _session(ota, [_begin(bundle)])
    assert replies[-1].startswith("ERR TIMEOUT")
    assert not ota.staging_active


def test_reboot_is_refused_while_staging(ota, bundle):
    replies = _session(ota, [_begin(bundle), "REBOOT", "ABORT", "REBOOT", "STATUS"])
    assert replies[1].startswith("ERR STAGING")
    assert replies[2:] == ["OK ABORT", "OK REBOOT"]         # the session ends with the reboot
    assert ota.backend.last_reboot[0] == "normal"


def test_bad_input_gets_one_error_reply_each(ota):
    replies = _session(ota, ["BEGIN", "DATA", "FINISH", "nonsense", "BEGIN x y", "\x03"])
    assert [r.split()[0] for r in replies] == ["ERR", "NAK", "ERR", "ERR", "ERR", "OK"]

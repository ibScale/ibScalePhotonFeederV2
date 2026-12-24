# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale

import struct

import pytest

from firmware.app import packetizer as pkt
from firmware.app.gluon_ext import (
    FCFG_FLAG_PERSIST, FEEDER_GET_PART_NUMBER, FEEDER_SET_CONFIG, FEEDER_SET_PART_NUMBER,
    GluonExtensions,
)
from firmware.app.photon import Photon
from firmware.base.feeder_id import FeederId
from firmware.core.sysconfig import SysConfig

ADDRESS = 7


class FakeRS485:
    rx_flag = None

    def __init__(self):
        self.sent = []

    def set_address_filter(self, address):
        pass

    def send_packet(self, *args):
        self.sent.append(args)
        return True


class FakeMotion:
    lease_owner = None
    use_core1 = False

    def __init__(self):
        self.feeds = []

    def moving(self):
        return False

    def busy(self):
        return False

    def reseed(self):
        pass

    def mm_to_ticks(self, mm):
        return int(mm * 100)

    def expected_time_ms(self, *args):
        return 100

    def feed(self, *args, **kwargs):
        self.feeds.append(args)
        return True

    def load_config(self):
        pass


@pytest.fixture
def feeder(config):
    config.set("system.slot_id", ADDRESS)
    ident = FeederId(config)
    ident.start()
    photon = Photon(config, FakeRS485(), FakeMotion(), ident)
    photon.start()
    photon.initialized = True
    return photon


def _raise(_from_addr, _pkt_id, _cmd, exc):
    raise exc


def _send(photon, address, cmd, payload=b""):
    frame = pkt.format_packet(address, 0, 1, cmd, payload)
    return photon.router.validate_and_dispatch(memoryview(frame), photon.address, on_error=_raise)


@pytest.mark.parametrize("cmd", [pkt.CMD_MOVE_FEED_FORWARD, pkt.CMD_MOVE_FEED_BACKWARD])
def test_moves_are_unicast_only(feeder, cmd):
    assert _send(feeder, pkt.BROADCAST_ADDR, cmd, b"\x28") == pkt.ERR_BROADCAST
    assert feeder.motion.feeds == []
    assert feeder.rs485.sent == []

    assert _send(feeder, ADDRESS, cmd, b"\x28") == pkt.OK
    assert len(feeder.motion.feeds) == 1
    assert len(feeder.rs485.sent) == 1


@pytest.mark.parametrize("cmd", [pkt.CMD_INITIALIZE_FEEDER, pkt.CMD_GET_VERSION,
                                 pkt.CMD_MOVE_FEED_STATUS, pkt.CMD_VENDOR_OPTIONS])
def test_broadcast_that_every_feeder_would_answer_is_ignored(feeder, cmd):
    assert _send(feeder, pkt.BROADCAST_ADDR, cmd, bytes(feeder.uuid)) == pkt.ERR_BROADCAST
    assert feeder.rs485.sent == []

    assert _send(feeder, ADDRESS, cmd, bytes(feeder.uuid)) == pkt.OK
    assert len(feeder.rs485.sent) == 1


def _break_saving(config, tmp_path):
    config.config_path = str(tmp_path / "missing_dir" / "sysconfig.json")


def test_persisting_config_reports_a_failed_save(feeder, config, tmp_path):
    ext = GluonExtensions(config, feeder, feeder.motion)
    replies = []
    feeder.reply = lambda _to, _id, status, *data: replies.append(status)
    payload = struct.pack(">BBBBHHH", 0, FCFG_FLAG_PERSIST, 0, 0, 0, 0, 0xFFFF)
    ext.encode_telemetry = lambda: b""

    assert _send(feeder, ADDRESS, FEEDER_SET_CONFIG, payload) == pkt.OK
    _break_saving(config, tmp_path)
    assert _send(feeder, ADDRESS, FEEDER_SET_CONFIG, payload) == pkt.OK
    assert replies == [pkt.RESP_OK, pkt.RESP_FAIL]


def test_slot_address_survives_a_failed_save(feeder, config, tmp_path):
    _break_saving(config, tmp_path)
    assert feeder.ident.program(9) is False
    assert feeder.address == ADDRESS
    assert config.require("system.slot_id") == ADDRESS

    assert feeder.ident.set_override(9) is False
    assert feeder.address == 9                          # active now, but lost at reboot


@pytest.fixture
def ask(feeder, config):
    """Send one extension command and return the feeder's (status, data)."""
    GluonExtensions(config, feeder, feeder.motion)
    replies = []
    feeder.reply = lambda _to, _id, status, data=b"": replies.append((status, bytes(data)))

    def _ask(cmd, payload=b""):
        assert _send(feeder, ADDRESS, cmd, payload) == pkt.OK
        return replies.pop()
    return _ask


def _saved_part_number(config):
    fresh = SysConfig(config_path=config.config_path)
    fresh.load()
    return fresh.require("app.part_number")


def test_part_number_is_stored_saved_and_cleared(ask, config):
    assert ask(FEEDER_GET_PART_NUMBER) == (pkt.RESP_OK, b"")

    longest = b"RC0603FR-0710KL / reel 42".ljust(64, b"~")
    for part in (b"C25804", longest, b""):
        assert ask(FEEDER_SET_PART_NUMBER, part) == (pkt.RESP_OK, part)
        assert ask(FEEDER_GET_PART_NUMBER) == (pkt.RESP_OK, part)
        assert _saved_part_number(config) == part.decode()


@pytest.mark.parametrize("bad", [b"x" * 65, b"C25804\n", b"\xff\xfe", "10k\u03a9".encode()])
def test_bad_part_number_is_refused(ask, bad):
    ask(FEEDER_SET_PART_NUMBER, b"C25804")
    assert ask(FEEDER_SET_PART_NUMBER, bad) == (pkt.RESP_FAIL, b"")
    assert ask(FEEDER_GET_PART_NUMBER) == (pkt.RESP_OK, b"C25804")


def test_part_number_is_unchanged_when_it_cannot_be_saved(ask, config, tmp_path):
    ask(FEEDER_SET_PART_NUMBER, b"C25804")
    _break_saving(config, tmp_path)
    assert ask(FEEDER_SET_PART_NUMBER, b"C1644") == (pkt.RESP_FAIL, b"")
    assert ask(FEEDER_GET_PART_NUMBER) == (pkt.RESP_OK, b"C25804")


def test_part_number_can_be_read_but_not_set_while_motion_is_leased(ask, feeder):
    feeder.motion.lease_owner = "console"
    assert ask(FEEDER_SET_PART_NUMBER, b"C25804") == (pkt.RESP_FEEDING_IN_PROGRESS, b"")
    assert ask(FEEDER_GET_PART_NUMBER) == (pkt.RESP_OK, b"")


@pytest.mark.parametrize("cmd", [FEEDER_GET_PART_NUMBER, FEEDER_SET_PART_NUMBER])
def test_part_number_commands_are_unicast_only(ask, feeder, config, cmd):
    assert _send(feeder, pkt.BROADCAST_ADDR, cmd, b"C25804") == pkt.ERR_BROADCAST
    assert config.require("app.part_number") == ""


@pytest.mark.parametrize("cmd", [pkt.CMD_MOVE_FEED_FORWARD, pkt.CMD_MOVE_FEED_BACKWARD])
def test_overtemp_inhibits_moves(feeder, cmd):
    hot = [True]
    replies = []
    feeder.overtemp_check = lambda: hot[0]
    feeder.reply = lambda _to, _id, status, *data: replies.append(status)

    assert _send(feeder, ADDRESS, cmd, b"\x28") == pkt.OK
    assert replies == [pkt.RESP_FAIL]
    assert feeder.motion.feeds == []

    hot[0] = False
    assert _send(feeder, ADDRESS, cmd, b"\x28") == pkt.OK
    assert replies == [pkt.RESP_FAIL, pkt.RESP_OK]
    assert len(feeder.motion.feeds) == 1

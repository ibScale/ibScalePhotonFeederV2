# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale

import struct

import pytest

from firmware.app import packetizer as pkt
from firmware.app.gluon_ext import FCFG_FLAG_PERSIST, FEEDER_SET_CONFIG, GluonExtensions
from firmware.app.photon import Photon
from firmware.base.feeder_id import FeederId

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

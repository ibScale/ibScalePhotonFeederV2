# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale

from firmware.app import packetizer as pkt


def _crc8_reference(data):
    """Bitwise CRC-8, poly 0x07, init 0, MSB first (CRC8_107 in the reference Photon firmware)."""
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def test_crc_skips_crc_byte_and_matches_reference():
    frame = pkt.format_packet(5, 0, 42, 0x01, b"\x10\x20\x30")
    covered = frame[: pkt.IDX_CRC] + frame[pkt.IDX_CMD :]
    assert frame[pkt.IDX_CRC] == _crc8_reference(covered)
    assert pkt.calc_crc(memoryview(frame)) == frame[pkt.IDX_CRC]


def test_format_packet_rejects_bad_fields():
    assert pkt.format_packet(256, 0, 0, 1) is None
    assert pkt.format_packet(1, 0, 0, 1, b"\x00" * 255) is None


def _router(calls):
    r = pkt.PhotonRouter()
    r.register(0x01, lambda *a: calls.append(("any", a[0], bytes(a[4]))))
    r.register(0xB0, lambda *a: calls.append(("uni", a[0], bytes(a[4]))), unicast_only=True)
    return r


def test_router_dispatch_and_errors():
    calls = []
    r = _router(calls)
    me = 7
    ok = pkt.format_packet(me, 0, 1, 0x01, b"\xAA")
    assert r.validate_and_dispatch(memoryview(ok), me) == pkt.OK
    assert calls == [("any", me, b"\xAA")]

    assert r.validate_and_dispatch(memoryview(pkt.format_packet(8, 0, 1, 0x01)), me) == pkt.ERR_NOT_US
    assert r.validate_and_dispatch(memoryview(pkt.format_packet(me, 0, 1, 0x55)), me) == pkt.ERR_COMMAND
    assert r.validate_and_dispatch(memoryview(ok[:4]), me) == pkt.ERR_SHORT

    bad = bytearray(ok)
    bad[pkt.IDX_CRC] ^= 0xFF
    assert r.validate_and_dispatch(memoryview(bad), me) == pkt.ERR_CRC
    assert r.validate_and_dispatch(memoryview(ok + b"\x00"), me) == pkt.ERR_LENGTH


def test_broadcast_only_reaches_broadcast_commands():
    calls = []
    r = _router(calls)
    bc = pkt.BROADCAST_ADDR
    assert r.validate_and_dispatch(memoryview(pkt.format_packet(bc, 0, 1, 0x01)), 7) == pkt.OK
    assert r.validate_and_dispatch(memoryview(pkt.format_packet(bc, 0, 1, 0xB0)), 7) == pkt.ERR_BROADCAST
    assert [c[0] for c in calls] == ["any"]


def test_handler_exception_reported_not_raised():
    errors = []
    r = pkt.PhotonRouter()

    def boom(*_a):
        raise RuntimeError("x")

    r.register(0x02, boom)
    frame = pkt.format_packet(3, 9, 77, 0x02)
    assert r.validate_and_dispatch(memoryview(frame), 3, on_error=lambda *a: errors.append(a)) == pkt.OK
    assert errors and errors[0][:3] == (9, 77, 0x02)


def test_split_burst_separates_frames_and_resyncs_after_noise():
    a = pkt.format_packet(1, 0, 1, 0x01, b"\x01")
    b = pkt.format_packet(2, 0, 2, 0x01, b"\x02\x03")
    parts = [bytes(v) for v in pkt.split_burst_views(a + b)]
    assert parts == [a, b]

    noisy = b"\x00\xFF" + a
    parts = [bytes(v) for v in pkt.split_burst_views(noisy)]
    assert parts[-1] == a

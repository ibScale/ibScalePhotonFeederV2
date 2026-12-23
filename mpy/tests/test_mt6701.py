# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale

import pytest

from firmware.hal import mt6701


def _crc6_reference(data18):
    """Bitwise CRC-6, x^6 + x + 1, init 0, MSB first over 18 bits."""
    crc = 0
    for bit in range(17, -1, -1):
        crc ^= ((data18 >> bit) & 1) << 5
        crc = ((crc << 1) ^ 0x03) & 0x3F if crc & 0x20 else (crc << 1) & 0x3F
    return crc


@pytest.fixture
def encoder(config):
    """An enabled encoder reading from a list of raw frames; the first read happens in start()."""
    config.set("hardware.output_encoder.enable", True)
    enc = mt6701.OutputEncoder(config)
    enc.frames = [mt6701.encode_frame(16000)]
    enc.set_frame_provider(lambda: enc.frames.pop(0))
    enc.start()
    return enc


@pytest.mark.parametrize("angle,mg", [(0, 0), (1, 0), (8192, 0), (16383, 0), (0x1555, 5)])
def test_frame_round_trip(angle, mg):
    frame = mt6701.encode_frame(angle, mg)
    assert frame & 0x3F == _crc6_reference(frame >> 6)
    assert mt6701.decode_frame(frame)[:3] == (angle, mg, True)


def test_decode_flags_bad_crc_and_field():
    good = mt6701.encode_frame(100)
    assert mt6701.decode_frame(good) == (100, 0, True, True)
    assert mt6701.decode_frame(good ^ 1)[2] is False
    assert mt6701.decode_frame(mt6701.encode_frame(100, mt6701.MG_WEAK))[3] is False
    assert mt6701.decode_frame(mt6701.encode_frame(100, mt6701.MG_LOSS))[3] is False


def test_count_unwraps_through_zero(encoder):
    assert encoder.is_healthy()
    encoder.frames = [mt6701.encode_frame(100), mt6701.encode_frame(16000)]
    assert encoder.sample() == 484                      # 16000 -> 16384/0 -> 100
    assert encoder.sample() == 0


@pytest.mark.parametrize("raw,reason", [
    (mt6701.encode_frame(5) ^ 1, "crc"),
    (mt6701.encode_frame(5, mt6701.MG_LOSS), "field"),
    (-1, "timeout"),
])
def test_repeated_bad_frames_make_it_unhealthy(encoder, raw, reason):
    encoder.frames = [raw] * encoder.max_bad_frames
    for _ in range(encoder.max_bad_frames - 1):
        encoder.sample()
    assert encoder.is_healthy()
    assert encoder.sample() == 0                        # count is held, never jumps
    assert not encoder.is_healthy()
    assert encoder.fault_reason() == reason

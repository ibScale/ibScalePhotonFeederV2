# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale

import importlib
import sys
import types
from pathlib import Path

import pytest

from firmware.hal import ds28e07, onewire, rs485


def _load_vendored_rp2():
    """Load MicroPython's pure-Python PIO assembler without the _rp2 C extension."""
    rp2_dir = Path(__file__).resolve().parents[2] / "vendor" / "micropython" / "ports" / "rp2" / "modules"
    fake_rp2_c = types.ModuleType("_rp2")

    class _PIO:
        IN_LOW = 0
        IN_HIGH = 1
        OUT_LOW = 2
        OUT_HIGH = 3
        SHIFT_LEFT = 0
        SHIFT_RIGHT = 1
        JOIN_NONE = 0
        JOIN_TX = 1
        JOIN_RX = 2
        IRQ_SM0 = 0x100
        IRQ_SM1 = 0x200
        IRQ_SM2 = 0x400
        IRQ_SM3 = 0x800

    fake_rp2_c.PIO = _PIO
    fake_mp = types.ModuleType("micropython")
    fake_mp.const = lambda x: x

    old_rp2_c = sys.modules.get("_rp2")
    old_rp2 = sys.modules.get("rp2")
    old_mp = sys.modules.get("micropython")
    sys.modules["_rp2"] = fake_rp2_c
    sys.modules["micropython"] = fake_mp
    sys.path.insert(0, str(rp2_dir))
    try:
        sys.modules.pop("rp2", None)
        return importlib.import_module("rp2")
    finally:
        sys.path.remove(str(rp2_dir))
        if old_rp2_c is None:
            sys.modules.pop("_rp2", None)
        else:
            sys.modules["_rp2"] = old_rp2_c
        if old_rp2 is None:
            sys.modules.pop("rp2", None)
        else:
            sys.modules["rp2"] = old_rp2
        if old_mp is None:
            sys.modules.pop("micropython", None)
        else:
            sys.modules["micropython"] = old_mp


def test_onewire_strong_pullup_holds_and_releases_on_error(clock, monkeypatch):
    events = []

    class FakeSM:
        def exec(self, instr):
            events.append(("exec", instr, clock.us))

    bus = onewire.OneWirePIO(4, 1)
    bus.sm = FakeSM()
    bus.power_hold_ms(ds28e07.TPROG_MS)
    assert ds28e07.TPROG_MS == 14
    assert events == [
        ("exec", onewire._STRONG_PULLUP_ON, 0),
        ("exec", onewire._STRONG_PULLUP_OFF, 14_000),
    ]

    events.clear()

    def boom(_ms):
        raise RuntimeError("interrupted")

    monkeypatch.setattr(onewire.time, "sleep_ms", boom)
    with pytest.raises(RuntimeError, match="interrupted"):
        bus.power_hold_ms(14)
    assert [e[1] for e in events] == [onewire._STRONG_PULLUP_ON, onewire._STRONG_PULLUP_OFF]


def test_ds28e07_write_row_uses_strong_pullup(config):
    row = 0x00
    data8 = bytes(range(8))
    wr_crc = ds28e07.crc16(bytes((ds28e07.CMD_WRITE_SCRATCHPAD, row, 0x00)) + data8) ^ 0xFFFF
    rd_crc = ds28e07.crc16(bytes((ds28e07.CMD_READ_SCRATCHPAD, row, 0x00, 0x07)) + data8) ^ 0xFFFF
    rx = [
        wr_crc & 0xFF, (wr_crc >> 8) & 0xFF,
        row, 0x00, 0x07, *data8,
        rd_crc & 0xFF, (rd_crc >> 8) & 0xFF,
        0x55,
    ]
    holds = []

    class FakeBus:
        def reset(self):
            return True

        def write_byte(self, _b):
            pass

        def write(self, _data):
            pass

        def read_byte(self):
            return rx.pop(0)

        def read(self, n):
            out = bytes(rx[:n])
            del rx[:n]
            return out

        def power_hold_ms(self, ms):
            holds.append(ms)

    ee = ds28e07.DS28E07Master(config)
    ee.bus = FakeBus()
    ee._write_row_once(row, data8)
    assert holds == [14]


def test_rs485_shutdown_reclaims_de_and_re_pins(config, monkeypatch):
    calls = []

    class FakePin:
        OUT = 1

        def __init__(self, num, mode, value=None):
            calls.append(("init", num, mode, value))

        def __call__(self, val):
            calls.append(("call", val))

    class FakeSM:
        def active(self, val):
            calls.append(("sm_active", val))

    class FakeUART:
        def irq(self, handler):
            calls.append(("uart_irq", handler))

    monkeypatch.setattr(rs485, "Pin", FakePin)
    bus = rs485.RS485(config)
    bus.uart = FakeUART()
    bus._tx_sm = FakeSM()
    bus._pin_de = FakePin(bus.pin_de_num, FakePin.OUT, value=1)
    bus._pin_re = FakePin(bus.pin_re_num, FakePin.OUT, value=1)
    calls.clear()

    bus.shutdown()
    assert ("uart_irq", None) in calls
    assert ("sm_active", 0) in calls
    assert ("init", bus.pin_de_num, FakePin.OUT, 0) in calls
    assert ("init", bus.pin_re_num, FakePin.OUT, 0) in calls
    assert bus._tx_sm is None
    assert bus.started is False


def test_pio1_programs_fit_and_strong_pullup_opcodes_match(monkeypatch):
    rp2 = _load_vendored_rp2()
    assert rp2.asm_pio_encode("set(pins, 1).side(1)", 1) == onewire._STRONG_PULLUP_ON
    assert rp2.asm_pio_encode("set(pins, 0).side(0)", 1) == onewire._STRONG_PULLUP_OFF

    monkeypatch.setitem(sys.modules, "rp2", rp2)
    monkeypatch.setitem(sys.modules, "machine", types.SimpleNamespace(Pin=object, UART=object))
    importlib.reload(onewire)
    importlib.reload(rs485)
    try:
        ow = onewire.onewire_master_pio
        rs = rs485._rs485_tx_pio
        assert ow is not None and rs is not None
        assert ow[7] == rp2.PIO.IN_LOW         # set_init configured for GP4 strong pull-up
        assert len(ow[0]) == 17
        assert len(rs[0]) == 12
        assert len(ow[0]) + len(rs[0]) <= 32
    finally:
        monkeypatch.undo()
        importlib.reload(onewire)
        importlib.reload(rs485)

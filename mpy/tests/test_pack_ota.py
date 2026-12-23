# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale

import struct

import pack_ota
import pytest
from fake_ota import picobin_sector0


def _fw(tmp_path, size=20_000):
    img = bytearray(picobin_sector0())
    img += bytes(range(256)) * ((size - len(img)) // 256 + 1)
    p = tmp_path / "firmware.bin"
    p.write_bytes(bytes(img[:size]))
    return p


def test_board_names():
    assert pack_ota.resolve_board_type("feeder") == 1
    assert pack_ota.resolve_board_type("ibScalePhotonFeederV2") == 1
    assert pack_ota.resolve_board_type(1) == 1
    with pytest.raises(ValueError):
        pack_ota.resolve_board_type("head")


def test_header_round_trip(tmp_path):
    packed = pack_ota.pack_native_bundle(firmware_bin=_fw(tmp_path), version="3.2.1")
    b = packed.bundle_bytes
    assert b[:4] == b"GPFW"
    fields = struct.unpack_from(pack_ota.GPFW_HDR_PREFIX_FMT, b, 0)
    assert fields[3] == 1                                  # board type
    assert fields[5] == packed.block_count
    assert fields[7] == packed.raw_size
    assert fields[9].rstrip(b"\x00") == b"3.2.1"


def test_version_detection_requires_a_version(tmp_path):
    fw_dir = tmp_path / "firmware"
    fw_dir.mkdir()
    (fw_dir / "__init__.py").write_text("# no version here\n")
    with pytest.raises(ValueError):
        pack_ota.detect_firmware_version(fw_dir)
    (fw_dir / "__init__.py").write_text('__version__ = "4.5.6"\n')
    assert pack_ota.detect_firmware_version(fw_dir) == "4.5.6"


def test_repo_versions_agree():
    """main.py's early-banner copy must match the package version (build.sh enforces this too)."""
    import re
    fw = pack_ota.MPY_DIR / "firmware"
    pkg = pack_ota.detect_firmware_version(fw)
    main = re.search(r'^FROZEN_VERSION\s*=\s*"([^"]+)"', (fw / "main.py").read_text(), re.M).group(1)
    assert pkg == main


def test_factory_uf2_has_no_e10_write(tmp_path):
    pt = tmp_path / "pt.uf2"
    pt.write_bytes(pack_ota._make_uf2_block(0x10000000, b"\xAA" * 256, pack_ota.UF2_FAMILY_RP2350_ABSOLUTE))
    out = tmp_path / "factory.uf2"
    total = pack_ota.make_factory_uf2(pt, _fw(tmp_path), out)
    raw = out.read_bytes()
    addrs = [struct.unpack_from("<I", raw, i + 12)[0] for i in range(0, len(raw), 512)]
    assert len(addrs) == total
    assert pack_ota.E10_ABS_BLOCK_ADDR not in addrs
    assert addrs[0] == 0x10000000 and addrs[1] == pack_ota.SLOT_A_BASE_ADDR
    assert addrs[-1] == pack_ota.SLOT_B_BASE_ADDR               # slot B sector 0 erase comes last

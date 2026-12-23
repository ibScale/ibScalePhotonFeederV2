# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# End-to-end native A/B OTA on the in-memory mask-ROM simulator (FakeOtaBackend):
# pack a .gpfw with pack_ota.py, stream it like flash_ota.py does, reboot into the TBYB trial,
# confirm, and check failure paths.

import os
import random
import zlib
from types import SimpleNamespace

import pack_ota
import pytest
from fake_ota import FakeOtaBackend, picobin_sector0

from firmware.core import ota as ota_mod
from firmware.core.ota import OTA_SLOT_A, OTA_SLOT_B, OtaError, OtaManager


def _firmware_bin(tmp_path, size=60_000, seed=1):
    """A fake firmware.bin: valid PICOBIN IMAGE_DEF in sector 0, partly compressible body."""
    rnd = random.Random(seed)
    img = bytearray(picobin_sector0())
    while len(img) < size:
        img += bytes(rnd.randrange(16) for _ in range(256)) + b"\x00" * 256
    path = tmp_path / "firmware.bin"
    path.write_bytes(bytes(img[:size]))
    return path


def _bundle(tmp_path, **kw):
    packed = pack_ota.pack_native_bundle(firmware_bin=_firmware_bin(tmp_path, **kw), version="9.8.7")
    return packed.bundle_bytes, packed.crc32


def _manager(tmp_path, backend):
    m = OtaManager(None, board_type=1, ota_root=str(tmp_path / "ota"), backend=backend)
    m.start()
    return m


def _stream(m, bundle, corrupt_at=None):
    """Send the bundle in OTA_CHUNK_MAX chunks via write_verified(), as the serial console does."""
    off = 0
    while off < len(bundle):
        chunk = bytearray(bundle[off : off + m.chunk_max])
        if corrupt_at is not None and off <= corrupt_at < off + len(chunk):
            chunk[corrupt_at - off] ^= 0xFF
        m.write_verified(off, bytes(chunk), zlib.crc32(chunk))
        off += len(chunk)


@pytest.fixture
def backend():
    return FakeOtaBackend(active_slot=OTA_SLOT_A)


def test_full_update_trial_and_confirm(tmp_path, backend):
    bundle, crc = _bundle(tmp_path)
    m = _manager(tmp_path, backend)
    target, chunk_max = m.begin(len(bundle), crc)
    assert target == OTA_SLOT_B and chunk_max == m.chunk_max
    _stream(m, bundle)
    m.finish(crc, mark_test=True)
    assert m.last_finish_info["block_count"] >= 1
    assert m.last_finish_info["version"] == "9.8.7"

    assert m.schedule_reboot(m.REBOOT_APPLY, delay_ms=0)
    m.update()
    assert backend.last_reboot[0] == "flash_update"
    assert backend.simulate_reset() == OTA_SLOT_B

    # New boot of slot B in TBYB trial: the manager must report the trial, then buy it.
    m2 = _manager(tmp_path, backend)
    assert m2.state["active_slot"] == "slot_b"
    assert m2.state["trial"] is True
    m2.confirm()
    assert m2.state["confirmed"] is True and m2.state["trial"] is False
    assert backend.buy_pending is False


def test_unconfirmed_trial_reverts(tmp_path, backend):
    bundle, crc = _bundle(tmp_path)
    m = _manager(tmp_path, backend)
    m.begin(len(bundle), crc)
    _stream(m, bundle)
    m.finish(crc, mark_test=True)
    m.schedule_reboot(m.REBOOT_APPLY, delay_ms=0)
    m.update()
    backend.simulate_reset()                       # boots B in trial
    backend.last_reboot = None
    backend.simulate_reset()                       # reset without buying: mask ROM goes back to A

    m3 = _manager(tmp_path, backend)
    assert backend.active_slot == OTA_SLOT_A
    assert m3.state["active_slot"] == "slot_a"
    assert m3.state["last_error"] == ota_mod.OTA_ERR_TRIAL_REVERTED


def test_resent_chunk_is_idempotent(tmp_path, backend):
    bundle, crc = _bundle(tmp_path)
    m = _manager(tmp_path, backend)
    m.begin(len(bundle), crc)
    first = bundle[: m.chunk_max]
    staged = m.write_verified(0, first, zlib.crc32(first))
    assert m.write_verified(0, first, zlib.crc32(first)) == staged     # dropped-ACK retry
    _stream_from(m, bundle, staged)
    m.finish(crc, mark_test=True)


def _stream_from(m, bundle, off):
    while off < len(bundle):
        chunk = bundle[off : off + m.chunk_max]
        m.write_verified(off, chunk, zlib.crc32(chunk))
        off += len(chunk)


def test_transport_crc_error_keeps_staging(tmp_path, backend):
    """A chunk whose CRC doesn't match is rejected before use: staging survives, resend works."""
    bundle, crc = _bundle(tmp_path)
    m = _manager(tmp_path, backend)
    m.begin(len(bundle), crc)
    chunk = bundle[: m.chunk_max]
    with pytest.raises(OtaError):
        m.write_verified(0, chunk, zlib.crc32(chunk) ^ 1)
    assert m.staging_active
    _stream(m, bundle)
    m.finish(crc, mark_test=True)


def test_corrupt_block_aborts_staging(tmp_path, backend):
    """Corruption that passes the chunk CRC but breaks a block resets staging (console sends ERR)."""
    bundle, crc = _bundle(tmp_path)
    m = _manager(tmp_path, backend)
    m.begin(len(bundle), crc)
    corrupt_at = 48 + 8 + 100                      # inside block 0's stored data
    with pytest.raises(OtaError):
        _stream(m, bundle, corrupt_at=corrupt_at)
    assert not m.staging_active
    assert backend.slots[OTA_SLOT_B][:4096] == b"\xFF" * 4096     # sector 0 never written


def test_bundle_size_limits(tmp_path, backend):
    m = _manager(tmp_path, backend)
    with pytest.raises(OtaError):
        m.begin(ota_mod.DEFAULT_MAX_BUNDLE_BYTES + 1, 0)
    # A full 896 KB slot image of incompressible data must still fit the limit.
    full = _firmware_bin(tmp_path, size=pack_ota.SLOT_MAX_BYTES)
    data = bytearray(full.read_bytes())
    data[4096:] = os.urandom(len(data) - 4096)
    full.write_bytes(bytes(data))
    packed = pack_ota.pack_native_bundle(firmware_bin=full, version="1.0.0")
    assert len(packed.bundle_bytes) <= ota_mod.DEFAULT_MAX_BUNDLE_BYTES


# ------------------------------------------------------------------ slot records across reboots


def _boot(tmp_path, backend, version):
    """The manager as firmware `version` brings it up."""
    system = SimpleNamespace(version=version)
    m = OtaManager(None, board_type=1, system=system, ota_root=str(tmp_path / "ota"), backend=backend)
    m.start()
    return m


def _stage(m, tmp_path, version):
    """Upload an image whose sector 0 is unique to this version."""
    path = _firmware_bin(tmp_path)
    img = bytearray(path.read_bytes())
    img[:len(version)] = version.encode()
    path.write_bytes(bytes(img))
    packed = pack_ota.pack_native_bundle(firmware_bin=path, version=version)
    m.begin(len(packed.bundle_bytes), packed.crc32)
    _stream(m, packed.bundle_bytes)
    m.finish(packed.crc32, mark_test=True)


def _reboot(m, backend, mode):
    assert m.schedule_reboot(mode, delay_ms=0)
    m.update()
    assert backend.last_reboot is not None
    return backend.simulate_reset()


def _write_over_usb(backend, slot, tag):
    """UF2 or picotool: a new image in the inactive slot, booted without the feeder's OTA code."""
    backend.slots[slot][:4096] = picobin_sector0()
    backend.slots[slot][:len(tag)] = tag
    backend.reboot_flash_update(slot)
    assert backend.simulate_reset() == slot


def test_rollback_is_offered_once(tmp_path, backend):
    backend.slots[OTA_SLOT_A][:3] = b"OLD"
    m = _boot(tmp_path, backend, "1.0.0")
    _stage(m, tmp_path, "2.0.0")
    assert _reboot(m, backend, m.REBOOT_APPLY) == OTA_SLOT_B
    m = _boot(tmp_path, backend, "2.0.0")
    m.confirm()

    assert _reboot(m, backend, m.REBOOT_ROLLBACK) == OTA_SLOT_A
    assert backend.slots[OTA_SLOT_A][:3] == b"OLD"
    m = _boot(tmp_path, backend, "1.0.0")
    assert m.state["last_error"] == ota_mod.OTA_ERR_NONE
    assert m.get_status()["rollback_target"] == "none"      # slot B's sector 0 is gone
    assert not m.schedule_reboot(m.REBOOT_ROLLBACK)


def test_update_survives_a_power_cycle_before_it_is_applied(tmp_path, backend):
    m = _boot(tmp_path, backend, "1.0.0")
    _stage(m, tmp_path, "2.0.0")
    assert backend.simulate_reset() == OTA_SLOT_A           # power lost, no reboot requested

    m = _boot(tmp_path, backend, "1.0.0")
    assert m.state["pending_slot"] == "slot_b"
    assert m.state["last_error"] == ota_mod.OTA_ERR_NONE
    assert _reboot(m, backend, m.REBOOT_APPLY) == OTA_SLOT_B
    m = _boot(tmp_path, backend, "2.0.0")
    assert m.state["trial"]
    m.confirm()
    assert m.get_status()["rollback_target"] == "slot_a"


def test_trial_that_dies_before_starting_ota_is_reverted(tmp_path, backend):
    m = _boot(tmp_path, backend, "1.0.0")
    _stage(m, tmp_path, "2.0.0")
    assert _reboot(m, backend, m.REBOOT_APPLY) == OTA_SLOT_B
    assert backend.simulate_reset() == OTA_SLOT_A           # crashed before OtaManager.start()

    m = _boot(tmp_path, backend, "1.0.0")
    assert m.state["pending_slot"] == ""
    assert m.state["last_error"] == ota_mod.OTA_ERR_TRIAL_REVERTED


def test_reports_the_running_version_after_usb_updates(tmp_path, backend):
    m = _boot(tmp_path, backend, "1.0.0")
    _stage(m, tmp_path, "2.0.0")
    _reboot(m, backend, m.REBOOT_APPLY)
    m = _boot(tmp_path, backend, "2.0.0")
    m.confirm()

    _write_over_usb(backend, OTA_SLOT_A, b"2.1.0")
    assert _boot(tmp_path, backend, "2.1.0").get_status()["active_version"] == "2.1.0"
    _write_over_usb(backend, OTA_SLOT_B, b"2.2.0")
    st = _boot(tmp_path, backend, "2.2.0").get_status()
    assert st["active_version"] == "2.2.0"
    assert st["active_crc32"] == "00000000"                 # the recorded CRC was for 2.0.0
    assert st["rollback_target"] == "none"                  # the saved sector 0 was 1.0.0's


def test_abandoned_upload_times_out(tmp_path, backend, clock):
    bundle, crc = _bundle(tmp_path)
    m = _manager(tmp_path, backend)
    m.begin(len(bundle), crc)
    clock.advance_ms(ota_mod.STAGING_TIMEOUT_MS - 1)
    m.write(0, bundle[: m.chunk_max])                       # each chunk restarts the timeout
    clock.advance_ms(ota_mod.STAGING_TIMEOUT_MS - 1)
    m.update()
    assert m.staging_active
    clock.advance_ms(1)
    m.update()
    assert not m.staging_active


def test_interrupted_upload_withdraws_the_old_slot(tmp_path, backend):
    """Once the target slot is being overwritten, it can't be applied or rolled back to."""
    m = _boot(tmp_path, backend, "1.0.0")
    _stage(m, tmp_path, "2.0.0")
    bundle, crc = _bundle(tmp_path)
    m.begin(len(bundle), crc)
    m.write(0, bundle[: m.chunk_max])
    m.abort()
    assert not m.schedule_reboot(m.REBOOT_APPLY)
    assert not m.schedule_reboot(m.REBOOT_ROLLBACK)

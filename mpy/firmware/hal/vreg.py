# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# vreg.py - The RP2350's on-chip core voltage regulator (POWMAN VREG).
#
# This board powers DVDD (1.1 V) from an external TLV74311P LDO: VREG_FB is tied to GND and there
# is no inductor on VREG_LX (RP2350 datasheet section 6.3.7, Figure 24). The on-chip regulator still
# starts up at power-on and draws about 400 uA until software puts it in high-impedance mode by
# setting the VREG register's HIZ bit (section 6.3.2).
#
# Only do that when the regulator is not the one powering DVDD: entering high-impedance mode then
# resets the chip, which would repeat on every boot. VREG_STS.VOUT_OK tells them apart. It is set
# only while the regulator holds its output in regulation, which it can never do with VREG_FB
# grounded.
#
# The Pico SDK's vreg_set_voltage() (used by MicroPython when the clock needs a higher core voltage)
# only rewrites the VSEL bits, so HIZ stays set. Nothing here ever selects the regulator's
# low-power mode, which would connect it straight to the externally supplied DVDD.

try:
    from machine import mem32
except ImportError:
    mem32 = None

POWMAN_BASE = 0x40100000
VREG_CTRL = POWMAN_BASE + 0x004     # Voltage Regulator Control
VREG_STS = POWMAN_BASE + 0x008      # Voltage Regulator Status
VREG = POWMAN_BASE + 0x00C          # Voltage Regulator Settings

PASSWORD = 0x5AFE << 16             # Writes to POWMAN registers need this in bits 31:16
CTRL_UNLOCK = 1 << 13               # VREG_CTRL: unlock software control (cannot be relocked)
STS_VOUT_OK = 1 << 4                # VREG_STS: output in regulation
VREG_UPDATE_IN_PROGRESS = 1 << 15   # VREG: writes are ignored while set
VREG_VSEL = 0x1F << 4               # VREG: output voltage select
VREG_HIZ = 1 << 1                   # VREG: high-impedance mode

_WAIT_READS = 100_000               # bound on polling UPDATE_IN_PROGRESS (well over any real update)


def _read(addr):
    return mem32[addr] & 0xFFFFFFFF


def _wait_idle():
    for _ in range(_WAIT_READS):
        if not _read(VREG) & VREG_UPDATE_IN_PROGRESS:
            return True
    return False


def disable_onchip_regulator(log):
    """
    Put the on-chip core regulator in high-impedance mode if it is not powering DVDD.
    Returns "off" (switched off now), "already_off", "regulating" (left on: VOUT_OK says it
    powers DVDD), "busy" (an update never finished), "failed" (HIZ did not read back) or
    "unavailable" (no machine.mem32, host test).
    """
    if mem32 is None:
        return "unavailable"

    if _read(VREG) & VREG_HIZ:
        log.info("Core regulator already off (HIZ); DVDD from external LDO")
        return "already_off"

    if _read(VREG_STS) & STS_VOUT_OK:
        log.warning("Core regulator is in regulation (VOUT_OK), so it powers DVDD on this board: "
                    "left on. Set hardware.vreg.external_dvdd to false for boards without the LDO")
        return "regulating"

    mem32[VREG_CTRL] = PASSWORD | (_read(VREG_CTRL) & 0xFFFF) | CTRL_UNLOCK
    if not _wait_idle():
        log.error("Core regulator update still in progress; HIZ not set")
        return "busy"

    mem32[VREG] = PASSWORD | (_read(VREG) & VREG_VSEL) | VREG_HIZ
    if not _wait_idle() or not _read(VREG) & VREG_HIZ:
        log.error("Core regulator HIZ did not take (VREG=0x%08x)", _read(VREG))
        return "failed"

    log.info("Core regulator switched off (HIZ); DVDD from external LDO")
    return "off"

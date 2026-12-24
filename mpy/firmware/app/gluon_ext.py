# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# gluon_ext.py - GluonPNP unicast RS-485 extensions (0xB0-0xBC): node info, A/B OTA,
# telemetry, live config, loaded part number.
#
# Registered separately on Photon.router (unicast_only=True) so standard Opulo/LumenPNP Photon
# handling in app/photon.py stays clean and decoupled.

import struct

from ..core.logger import get_logger
from . import packetizer as pkt

FEEDER_GET_TELEMETRY = 0xB9
FEEDER_SET_CONFIG = 0xBA
FEEDER_GET_PART_NUMBER = 0xBB
FEEDER_SET_PART_NUMBER = 0xBC

FEEDER_FLAG_INITIALIZED = 0x01
FEEDER_FLAG_MOVING = 0x02
FEEDER_FLAG_PEEL_ENABLE = 0x04
FEEDER_FLAG_PEEL_TORQUE = 0x08
FEEDER_FLAG_OUT_ENC_ENABLED = 0x10
FEEDER_FLAG_OUT_ENC_HEALTHY = 0x20
FEEDER_FLAG_VCOMP = 0x40
FEEDER_FLAG_FAULT_ACTIVE = 0x80

# FEEDER_CONFIG payload: byte 0 is set_mask (FCFG_SET_*: which fields to apply), byte 1 is flags
# (bits 0-4 carry the boolean values at the same positions; FCFG_FLAG_PERSIST is bit 7 of this
# byte). FCFG_SET_CREEP_PCT and FCFG_FLAG_PERSIST both being 0x80 is intentional: different bytes.
FCFG_SET_OUT_ENC_ENABLE = 0x01
FCFG_SET_OUT_ENC_INVERT = 0x02
FCFG_SET_PEEL_ENABLE = 0x04
FCFG_SET_PEEL_TORQUE = 0x08
FCFG_SET_VCOMP = 0x10
FCFG_SET_PROFILE = 0x20
FCFG_SET_MAX_PCT = 0x40
FCFG_SET_CREEP_PCT = 0x80
FCFG_FLAG_PERSIST = 0x80

_PROFILES = ("gentle", "normal", "fast")
_OUT_ENC_ERR_CODES = {
    "none": 0,
    "disabled": 0,
    "crc": 1,
    "field": 2,
    "timeout": 3,
    "no valid frame": 4,
}


class GluonExtensions:
    """Registers unicast-only GluonPNP OTA & feeder commands (0xB0-0xBC)."""

    def __init__(self, config, photon, motion, ota=None, sensors=None,
                 output_encoder=None, fault_check=None):
        self.config = config
        self._log = get_logger("gluon_ext")
        self.photon = photon
        self.motion = motion
        self.ota = ota
        self.sensors = sensors
        self.output_encoder = output_encoder
        self.fault_check = fault_check      # Optional callable -> bool

        if ota is not None:
            photon.ota_staging_check = lambda: ota.staging_active

        r = photon.router
        r.register(pkt.EXT_GET_INFO, self._h_ext_info, unicast_only=True)
        r.register(pkt.EXT_OTA_INFO, self._h_ota_info, unicast_only=True)
        r.register(pkt.EXT_OTA_BEGIN, self._h_ota_begin, unicast_only=True)
        r.register(pkt.EXT_OTA_WRITE, self._h_ota_write, unicast_only=True)
        r.register(pkt.EXT_OTA_FINISH, self._h_ota_finish, unicast_only=True)
        r.register(pkt.EXT_OTA_ABORT, self._h_ota_abort, unicast_only=True)
        r.register(pkt.EXT_OTA_CONFIRM, self._h_ota_confirm, unicast_only=True)
        r.register(pkt.EXT_OTA_REBOOT, self._h_ota_reboot, unicast_only=True)
        r.register(pkt.EXT_OTA_ERASE_STAGED, self._h_ota_erase_staged, unicast_only=True)
        r.register(FEEDER_GET_TELEMETRY, self._h_feeder_telemetry, unicast_only=True)
        r.register(FEEDER_SET_CONFIG, self._h_feeder_set_config, unicast_only=True)
        r.register(FEEDER_GET_PART_NUMBER, self._h_get_part_number, unicast_only=True)
        r.register(FEEDER_SET_PART_NUMBER, self._h_set_part_number, unicast_only=True)

    def _ota_guard(self, from_addr, pkt_id, check_busy=False):
        if self.ota is None:
            self.photon.reply(from_addr, pkt_id, pkt.RESP_FAIL)
            return False
        if check_busy and (self.motion.busy() or self.motion.lease_owner is not None):
            self.photon.reply(from_addr, pkt_id, pkt.RESP_FEEDING_IN_PROGRESS)
            return False
        return True

    # ------------------------------------------------------------------ node info & OTA (0xB0-0xB8)

    def _h_ext_info(self, _to, from_addr, pkt_id, _cmd, _payload):
        if not self._ota_guard(from_addr, pkt_id):
            return
        vdc_mv = 0
        if self.sensors is not None:
            vdc_mv = self.sensors.vdc_mv() if hasattr(self.sensors, "vdc_mv") else int(self.sensors.read_vdc() * 1000)
        self.photon.reply(from_addr, pkt_id, pkt.RESP_OK, self.ota.encode_node_info(vdc_mv=vdc_mv))

    def _h_ota_info(self, _to, from_addr, pkt_id, _cmd, _payload):
        if not self._ota_guard(from_addr, pkt_id):
            return
        self.photon.reply(from_addr, pkt_id, pkt.RESP_OK, self.ota.encode_ota_info())

    def _h_ota_begin(self, _to, from_addr, pkt_id, _cmd, payload):
        if not self._ota_guard(from_addr, pkt_id, check_busy=True):
            return
        if len(payload) < 9:
            self.photon.reply(from_addr, pkt_id, pkt.RESP_FAIL)
            return
        total_size, expected_crc32, _reserved = struct.unpack(">IIB", bytes(payload[:9]))
        slot_id, chunk_max = self.ota.begin(total_size, expected_crc32)
        self.photon.reply(from_addr, pkt_id, pkt.RESP_OK, bytes((slot_id, chunk_max)))

    def _h_ota_write(self, _to, from_addr, pkt_id, _cmd, payload):
        if not self._ota_guard(from_addr, pkt_id, check_busy=True):
            return
        if len(payload) < 5:
            self.photon.reply(from_addr, pkt_id, pkt.RESP_FAIL)
            return
        offset = struct.unpack(">I", bytes(payload[:4]))[0]
        staged = self.ota.write(offset, bytes(payload[4:]))
        self.photon.reply(from_addr, pkt_id, pkt.RESP_OK, struct.pack(">I", staged))

    def _h_ota_finish(self, _to, from_addr, pkt_id, _cmd, payload):
        if not self._ota_guard(from_addr, pkt_id, check_busy=True):
            return
        if len(payload) < 5:
            self.photon.reply(from_addr, pkt_id, pkt.RESP_FAIL)
            return
        expected_crc32, mark_test = struct.unpack(">IB", bytes(payload[:5]))
        info = self.ota.finish(expected_crc32, mark_test=bool(mark_test))
        self.photon.reply(from_addr, pkt_id, pkt.RESP_OK, info)

    def _h_ota_abort(self, _to, from_addr, pkt_id, _cmd, _payload):
        if not self._ota_guard(from_addr, pkt_id):
            return
        self.ota.abort()
        self.photon.reply(from_addr, pkt_id, pkt.RESP_OK)

    def _h_ota_confirm(self, _to, from_addr, pkt_id, _cmd, _payload):
        if not self._ota_guard(from_addr, pkt_id):
            return
        info = self.ota.confirm()
        self.photon.reply(from_addr, pkt_id, pkt.RESP_OK, info)

    def _h_ota_reboot(self, _to, from_addr, pkt_id, _cmd, payload):
        if not self._ota_guard(from_addr, pkt_id, check_busy=True):
            return
        mode = payload[0] if len(payload) else pkt.OTA_REBOOT_APPLY
        ok = self.ota.schedule_reboot(mode)
        self.photon.reply(from_addr, pkt_id, pkt.RESP_OK if ok else pkt.RESP_FAIL)

    def _h_ota_erase_staged(self, _to, from_addr, pkt_id, _cmd, _payload):
        if not self._ota_guard(from_addr, pkt_id):
            return
        info = self.ota.erase_staged()
        self.photon.reply(from_addr, pkt_id, pkt.RESP_OK, info)

    # ------------------------------------------------------------------ telemetry & live config

    def encode_telemetry(self):
        motion = self.motion
        sensors = self.sensors
        out_enc = self.output_encoder

        moving = bool(motion.moving())
        state_code = int(motion.state_code) & 0xFF
        last_result = int(motion.result) & 0xFF

        flags = 0
        if self.photon.initialized:
            flags |= FEEDER_FLAG_INITIALIZED
        if moving:
            flags |= FEEDER_FLAG_MOVING
        if motion.engine_config.peel_en:
            flags |= FEEDER_FLAG_PEEL_ENABLE
        if motion.engine_config.peel_torque:
            flags |= FEEDER_FLAG_PEEL_TORQUE
        if motion.engine_config.vcomp_en:
            flags |= FEEDER_FLAG_VCOMP

        enc_enabled = False
        enc_healthy = False
        enc_err_code = 0
        enc_angle = 0
        enc_crc_errs = 0
        enc_field_errs = 0
        if out_enc is not None:
            st = out_enc.get_status()
            enc_enabled = bool(st.get("enabled", False))
            enc_healthy = bool(st.get("healthy", False))
            enc_err_code = _OUT_ENC_ERR_CODES.get(st.get("fault", "none"), 0)
            enc_angle = int(st.get("angle", 0)) & 0x3FFF
            enc_crc_errs = min(65535, int(st.get("crc_errors", 0)) + int(st.get("timeouts", 0)))
            enc_field_errs = min(65535, int(st.get("field_errors", 0)))
        if enc_enabled:
            flags |= FEEDER_FLAG_OUT_ENC_ENABLED
        if enc_healthy:
            flags |= FEEDER_FLAG_OUT_ENC_HEALTHY

        if self.fault_check is not None:
            fault_active = bool(self.fault_check())
        else:
            fault_active = False
            if sensors is not None:
                if not sensors.is_vdc_valid() or not sensors.is_10v_valid():
                    fault_active = True
            if enc_enabled and not enc_healthy:
                fault_active = True
        if fault_active:
            flags |= FEEDER_FLAG_FAULT_ACTIVE

        try:
            profile_code = _PROFILES.index(self.photon.profile)
        except ValueError:
            profile_code = 1
        profile_and_err = ((enc_err_code & 0x0F) << 4) | (profile_code & 0x0F)

        vdc_mv = 0
        v10_mv = 9850
        drive_ma = 0
        peel_ma = 0
        temp_deci_c = 250
        if sensors is not None:
            raw_vdc = sensors.vdc_mv() if hasattr(sensors, "vdc_mv") else int(round(sensors.read_vdc() * 1000))
            raw_v10 = sensors.v10_mv() if hasattr(sensors, "v10_mv") else int(round(sensors.read_10v() * 1000))
            vdc_mv = max(0, min(65535, int(raw_vdc)))
            v10_mv = max(0, min(65535, int(raw_v10)))
            drive_ma = max(0, min(65535, int(sensors.drive_ma())))
            peel_ma = max(0, min(65535, int(sensors.peel_ma())))
            temp_deci_c = max(-32768, min(32767, int(round(sensors.read_temp() * 10))))

        scale = float(motion.ticks_per_010mm or 0.0)
        position_um = 0
        last_err_um = 0
        if scale > 0.0:
            um_per_tick = 100.0 / scale
            position_um = int(round(motion.position * um_per_tick))
            last_err_um = int(round(motion.last_error_ticks * um_per_tick))

        return struct.pack(
            ">BBBBHHHhHHHHii",
            state_code,
            last_result,
            flags,
            profile_and_err,
            vdc_mv,
            v10_mv,
            drive_ma,
            temp_deci_c,
            peel_ma,
            enc_angle,
            enc_crc_errs,
            enc_field_errs,
            position_um,
            last_err_um,
        )

    def _h_feeder_telemetry(self, _to, from_addr, pkt_id, _cmd, _payload):
        self.photon.reply(from_addr, pkt_id, pkt.RESP_OK, self.encode_telemetry())

    def _config_guard(self, from_addr, pkt_id):
        """True if settings may change now; otherwise replies with the reason."""
        if self.ota is not None and self.ota.staging_active:
            self.photon.reply(from_addr, pkt_id, pkt.RESP_FAIL)
            return False
        if self.motion.busy() or self.motion.lease_owner is not None:
            self.photon.reply(from_addr, pkt_id, pkt.RESP_FEEDING_IN_PROGRESS)
            return False
        return True

    def _h_feeder_set_config(self, _to, from_addr, pkt_id, _cmd, payload):
        if not self._config_guard(from_addr, pkt_id):
            return
        if len(payload) < 10:
            self.photon.reply(from_addr, pkt_id, pkt.RESP_FAIL)
            return
        set_mask, flags_val, profile_code, max_pct, creep_pct, out_scale_x100, max_slip_um = (
            struct.unpack(">BBBBHHH", bytes(payload[:10]))
        )
        if (set_mask & FCFG_SET_PROFILE) and profile_code >= len(_PROFILES):
            self.photon.reply(from_addr, pkt_id, pkt.RESP_FAIL)
            return
        if (set_mask & FCFG_SET_MAX_PCT) and not (10 <= max_pct <= 100):
            self.photon.reply(from_addr, pkt_id, pkt.RESP_FAIL)
            return
        if (set_mask & FCFG_SET_CREEP_PCT) and not (3 <= creep_pct <= 80):
            self.photon.reply(from_addr, pkt_id, pkt.RESP_FAIL)
            return
        if out_scale_x100 != 0 and not (100 <= out_scale_x100 <= 65000):
            self.photon.reply(from_addr, pkt_id, pkt.RESP_FAIL)
            return

        cfg = self.config
        enc_changed = False
        if set_mask & FCFG_SET_OUT_ENC_ENABLE:
            new_en = bool(flags_val & FCFG_SET_OUT_ENC_ENABLE)
            if bool(cfg.get("hardware.output_encoder.enable")) != new_en:
                enc_changed = True
            cfg.set("hardware.output_encoder.enable", new_en, autosave=False)
        if set_mask & FCFG_SET_OUT_ENC_INVERT:
            new_inv = bool(flags_val & FCFG_SET_OUT_ENC_INVERT)
            if bool(cfg.get("hardware.output_encoder.invert")) != new_inv:
                enc_changed = True
            cfg.set("hardware.output_encoder.invert", new_inv, autosave=False)
        if set_mask & FCFG_SET_PEEL_ENABLE:
            cfg.set("motion.peel.enable", bool(flags_val & FCFG_SET_PEEL_ENABLE), autosave=False)
        if set_mask & FCFG_SET_PEEL_TORQUE:
            mode = "torque" if (flags_val & FCFG_SET_PEEL_TORQUE) else "speed"
            cfg.set("motion.peel.mode", mode, autosave=False)
        if set_mask & FCFG_SET_VCOMP:
            cfg.set("motion.voltage_comp", bool(flags_val & FCFG_SET_VCOMP), autosave=False)
        if set_mask & FCFG_SET_PROFILE:
            cfg.set("app.profile", _PROFILES[profile_code], autosave=False)
        if set_mask & FCFG_SET_MAX_PCT:
            cfg.set("motion.drive.max_duty_pct", int(max_pct), autosave=False)
        if set_mask & FCFG_SET_CREEP_PCT:
            v_app = round(max(2.0, min(30.0, int(creep_pct) * 0.5)), 1)
            cfg.set("motion.trajectory.v_approach_mm_s", v_app, autosave=False)
        if out_scale_x100 != 0:
            cfg.set("motion.output_ticks_per_010mm", out_scale_x100 / 100.0, autosave=False)
        if max_slip_um != 0xFFFF:
            cfg.set("motion.max_slip_mm", max_slip_um / 1000.0, autosave=False)

        if enc_changed and self.output_encoder is not None:
            self.motion.reconfigure_output_encoder()
        else:
            self.motion.load_config()

        if (flags_val & FCFG_FLAG_PERSIST) and not cfg.save():
            self.photon.reply(from_addr, pkt_id, pkt.RESP_FAIL)     # applied live, but not saved
            return
        self.photon.reply(from_addr, pkt_id, pkt.RESP_OK, self.encode_telemetry())

    # ------------------------------------------------------------------ loaded part number

    def _reply_part_number(self, from_addr, pkt_id):
        self.photon.reply(from_addr, pkt_id, pkt.RESP_OK, self.config.require("app.part_number").encode())

    def _h_get_part_number(self, _to, from_addr, pkt_id, _cmd, _payload):
        self._reply_part_number(from_addr, pkt_id)

    def _h_set_part_number(self, _to, from_addr, pkt_id, _cmd, payload):
        """Store the payload as the part number (empty clears it). Always saved, or not changed."""
        if not self._config_guard(from_addr, pkt_id):
            return
        previous = self.config.require("app.part_number")
        try:
            self.config.set("app.part_number", bytes(payload).decode())
        except ValueError:      # too long, or not printable ASCII
            self.photon.reply(from_addr, pkt_id, pkt.RESP_FAIL)
            return
        if not self.config.save():
            self.config.set("app.part_number", previous)
            self.photon.reply(from_addr, pkt_id, pkt.RESP_FAIL)
            return
        self._reply_part_number(from_addr, pkt_id)

# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# photon.py - Opulo/LumenPNP Photon feeder protocol node on the RS-485 bus.
#
# Uses PhotonRouter (O(1) dispatch, zero-alloc memoryview frames) and RS485's ThreadSafeFlag
# for low-latency event-driven servicing. GluonPNP extensions (0xB0-0xBC) live in gluon_ext.py
# and register themselves on self.router.

from ..base.motion_defs import RESULT_NAMES, is_success
from ..core.logger import get_logger
from . import packetizer as pkt

PROTOCOL_VERSION = 1
UUID_LEN = 12
VENDOR_OPTIONS_LEN = 20
IDENTIFY_S = 5

_IDLE = 0
_MOVING = 1


class Photon:
    """Standard Photon feeder protocol node over RS-485 (non-blocking moves on Core 1)."""

    name = "photon"

    @property
    def profile(self):
        # Read live so console, tuning and Gluon config changes apply without re-syncing.
        return self.config.require("app.profile")

    def __init__(self, config, rs485, motion, feeder_id, status_led=None):
        self.config = config
        self._log = get_logger("photon")
        self.started = False
        self.rs485 = rs485
        self.motion = motion
        self.ident = feeder_id
        self.led = status_led
        self.initialized = False
        self.last_status = pkt.RESP_OK         # MOVE_FEED_STATUS reply once a move finishes
        self._move = _IDLE
        self._move_desc = ""
        self.ota_staging_check = None          # Optional callable -> bool (wired by GluonExtensions)
        self.overtemp_check = None             # Optional callable -> bool (wired by create_app)

        # Statistics
        self.rx_ok = 0
        self.rx_other = 0
        self.rx_errors = 0
        self.rx_noise = 0
        self.tx = 0
        self.moves = 0
        self.move_failures = 0

        self.router = pkt.PhotonRouter()
        r = self.router
        r.register(pkt.CMD_GET_FEEDER_ID, self._h_get_id)
        # Unicast only: every feeder would answer a broadcast (or move) at once.
        r.register(pkt.CMD_INITIALIZE_FEEDER, self._h_initialize, unicast_only=True)
        r.register(pkt.CMD_GET_VERSION, self._h_version, unicast_only=True)
        r.register(pkt.CMD_VENDOR_OPTIONS, self._h_vendor, unicast_only=True)
        r.register(pkt.CMD_MOVE_FEED_FORWARD, self._h_move_forward, unicast_only=True)
        r.register(pkt.CMD_MOVE_FEED_BACKWARD, self._h_move_backward, unicast_only=True)
        r.register(pkt.CMD_MOVE_FEED_STATUS, self._h_status, unicast_only=True)
        r.register(pkt.CMD_GET_FEEDER_ADDRESS, self._h_get_address)
        r.register(pkt.CMD_IDENTIFY_FEEDER, self._h_identify)
        r.register(pkt.CMD_PROGRAM_FEEDER_FLOOR, self._h_program_floor)
        r.register(pkt.CMD_UNINITIALIZED_FEEDERS_RESPOND, self._h_uninit_respond)

    def start(self):
        self.started = True
        self.rs485.set_address_filter(self.address)
        if self.led is not None:
            self.led.set_state("waiting")
        self._log.info("Photon feeder at address %d, UUID %s", self.address, self.uuid.hex())

    def shutdown(self):
        self.started = False

    @property
    def address(self):
        return self.ident.address

    @property
    def uuid(self):
        return self.ident.uuid

    # ------------------------------------------------------------------ loop / async task

    def _on_handler_error(self, from_addr, pkt_id, cmd, exc):
        self._log.error("Handler error (cmd=0x%02x): %s", cmd, exc)
        self.reply(from_addr, pkt_id, pkt.RESP_FAIL)

    def update(self):
        """Finish a completed move, then drain and dispatch queued bursts (zero-alloc views)."""
        if self._move == _MOVING and not self.motion.moving():
            self._move_finished()
        handled = 0
        while True:
            burst_mv = self.rs485.peek_chunk_view()
            if burst_mv is None:
                break
            try:
                for frame_mv in pkt.split_burst_views(burst_mv):
                    result = self.router.validate_and_dispatch(
                        frame_mv, self.address, on_error=self._on_handler_error
                    )
                    if result == pkt.OK:
                        self.rx_ok += 1
                        handled += 1
                    elif result == pkt.ERR_NOT_US:
                        self.rx_other += 1
                    elif result == pkt.ERR_SHORT:
                        self.rx_noise += 1
                    else:
                        self.rx_errors += 1
                        self._log.debug(
                            "Rejected packet: %s (%s)", pkt.ERR_NAMES[result], bytes(frame_mv).hex()
                        )
            finally:
                self.rs485.consume_chunk()
        return handled

    async def run_task(self):
        """Event-driven Core 0 task: wakes immediately on RS-485 RXIDLE ThreadSafeFlag."""
        flag = self.rs485.rx_flag
        while self.started:
            await flag.wait()
            if self.started:
                try:
                    self.update()
                except Exception as e:
                    self._log.error("Packet handling failed: %s", e)

    def reply(self, from_addr, pkt_id, status, payload=b""):
        resp = pkt.format_packet(from_addr, self.address, pkt_id, status, payload)
        if resp is not None and self.rs485.send_packet(resp):
            self.tx += 1

    def _uuid_matches(self, payload_mv):
        if len(payload_mv) < UUID_LEN:
            return False
        uuid = self.uuid
        for i in range(UUID_LEN):
            if payload_mv[i] != uuid[i]:
                return False
        return True

    # ------------------------------------------------------------------ moves

    def _start_move(self, from_addr, pkt_id, payload_mv, forward):
        if not self.initialized:
            self.reply(from_addr, pkt_id, pkt.RESP_UNINITIALIZED_FEEDER, self.uuid)
            return
        if not payload_mv:
            self.reply(from_addr, pkt_id, pkt.RESP_FAIL)
            return
        if self.ota_staging_check is not None and self.ota_staging_check():
            self.reply(from_addr, pkt_id, pkt.RESP_FAIL)
            return
        if self.overtemp_check is not None and self.overtemp_check():
            self.reply(from_addr, pkt_id, pkt.RESP_FAIL)
            return
        if self.motion.moving() or self.motion.lease_owner is not None:
            self.reply(from_addr, pkt_id, pkt.RESP_FEEDING_IN_PROGRESS)
            return
        tenths = payload_mv[0]
        if tenths == 0:
            self.reply(from_addr, pkt_id, pkt.RESP_OK, b"\x00\x00")
            return
        ticks = self.motion.mm_to_ticks(tenths / 10)
        expected = self.motion.expected_time_ms(ticks)
        if not self.motion.feed(ticks if forward else -ticks, self.profile):
            self.reply(from_addr, pkt_id, pkt.RESP_COULDNT_REACH)
            return
        self.reply(from_addr, pkt_id, pkt.RESP_OK,
                   bytes(((expected >> 8) & 0xFF, expected & 0xFF)))
        self._move = _MOVING
        self._move_desc = "{} {}.{} mm ({} ticks)".format("fwd" if forward else "rev",
                                                          tenths // 10, tenths % 10, ticks)
        self.moves += 1
        if self.led is not None:
            self.led.set_state("feeding")

    def _move_finished(self):
        self._move = _IDLE
        result = self.motion.result
        if is_success(result):
            self.last_status = pkt.RESP_OK
            self._log.debug("Move %s: %s", self._move_desc, RESULT_NAMES[result])
            if self.led is not None:
                self.led.set_state("ready" if self.initialized else "waiting")
        else:
            self.last_status = pkt.RESP_COULDNT_REACH
            self.move_failures += 1
            self.motion.reseed()
            self._log.warning("Move %s failed: %s", self._move_desc, RESULT_NAMES[result])
            if self.led is not None:
                self.led.set_state("fault")

    # ------------------------------------------------------------------ standard handlers

    def _h_get_id(self, _to, from_addr, pkt_id, _cmd, _payload):
        self.reply(from_addr, pkt_id, pkt.RESP_OK, self.uuid)

    def _h_initialize(self, _to, from_addr, pkt_id, _cmd, payload):
        if not self._uuid_matches(payload):
            self.reply(from_addr, pkt_id, pkt.RESP_WRONG_FEEDER_ID, self.uuid)
            return
        self.initialized = True
        self.last_status = pkt.RESP_OK
        if self.motion.lease_owner is None:
            self.motion.reseed()
        if self.led is not None and self._move == _IDLE:
            self.led.set_state("ready")
        self._log.info("Initialized by host %d", from_addr)
        self.reply(from_addr, pkt_id, pkt.RESP_OK, self.uuid)

    def _h_version(self, _to, from_addr, pkt_id, _cmd, _payload):
        self.reply(from_addr, pkt_id, pkt.RESP_OK, bytes((PROTOCOL_VERSION,)))

    def _h_move_forward(self, _to, from_addr, pkt_id, _cmd, payload):
        self._start_move(from_addr, pkt_id, payload, True)

    def _h_move_backward(self, _to, from_addr, pkt_id, _cmd, payload):
        self._start_move(from_addr, pkt_id, payload, False)

    def _h_status(self, _to, from_addr, pkt_id, _cmd, _payload):
        if self._move == _MOVING:
            if self.motion.moving():
                self.reply(from_addr, pkt_id, pkt.RESP_FEEDING_IN_PROGRESS)
                return
            self._move_finished()
        self.reply(from_addr, pkt_id, self.last_status)

    def _h_get_address(self, _to, from_addr, pkt_id, _cmd, payload):
        if self._uuid_matches(payload):
            self.reply(from_addr, pkt_id, pkt.RESP_OK)

    def _h_identify(self, _to, from_addr, pkt_id, _cmd, payload):
        if self._uuid_matches(payload):
            if self.led is not None:
                self.led.identify(IDENTIFY_S)
            self.reply(from_addr, pkt_id, pkt.RESP_OK)

    def _h_program_floor(self, _to, from_addr, pkt_id, _cmd, payload):
        if not self._uuid_matches(payload) or len(payload) < UUID_LEN + 1:
            return
        ok = self.ident.program(payload[UUID_LEN])
        self.reply(from_addr, pkt_id, pkt.RESP_OK if ok else pkt.RESP_FAIL)

    def _h_uninit_respond(self, _to, from_addr, pkt_id, _cmd, _payload):
        if not self.initialized:
            self.reply(from_addr, pkt_id, pkt.RESP_OK, self.uuid)

    def _h_vendor(self, _to, from_addr, pkt_id, _cmd, _payload):
        if not self.initialized:
            self.reply(from_addr, pkt_id, pkt.RESP_UNINITIALIZED_FEEDER, self.uuid)
            return
        self.reply(from_addr, pkt_id, pkt.RESP_OK, bytes(VENDOR_OPTIONS_LEN))

    # ------------------------------------------------------------------ status

    def get_stats(self):
        return {
            "address": self.address,
            "initialized": self.initialized,
            "moving": self._move == _MOVING,
            "moves": self.moves,
            "move_failures": self.move_failures,
            "rx_ok": self.rx_ok,
            "rx_other": self.rx_other,
            "rx_errors": self.rx_errors,
            "rx_noise": self.rx_noise,
            "tx": self.tx,
        }

    def __repr__(self):
        return "<Photon: addr={} init={} rx_ok={} other={} errors={} tx={} moves={}>".format(
            self.address, self.initialized, self.rx_ok, self.rx_other, self.rx_errors, self.tx,
            self.moves)

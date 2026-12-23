# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# packetizer.py - Photon packet framing, zero-alloc memoryview CRC-8 validation & O(1) router.
#
# Packet layout (https://docs.opulo.io/misc/photon/):
#   [to][from][packet_id][payload_len][crc8][cmd/status][data...]
#   payload_len counts cmd/status + data (>= 1). crc8 covers bytes 0-3 and the payload.

# Re-exported for gluon_ext.py (pkt.OTA_REBOOT_APPLY).
from ..core.ota import OTA_REBOOT_APPLY  # noqa: F401
from ..core.mp_compat import HAS_VIPER, micropython

# --- Layout ---
IDX_TO_ADDR = 0
IDX_FROM_ADDR = 1
IDX_PACKET_ID = 2
IDX_PAYLOAD_LEN = 3
IDX_CRC = 4
IDX_CMD = 5
MIN_HEADER_LEN = 5
MIN_PAYLOAD_LEN = 1
MIN_TOTAL_PACKET_LEN = MIN_HEADER_LEN + MIN_PAYLOAD_LEN
HOST_ADDR = 0x00
BROADCAST_ADDR = 0xFF

# --- Opulo/LumenPNP Photon command codes ---
CMD_GET_FEEDER_ID = 0x01
CMD_INITIALIZE_FEEDER = 0x02
CMD_GET_VERSION = 0x03
CMD_MOVE_FEED_FORWARD = 0x04
CMD_MOVE_FEED_BACKWARD = 0x05
CMD_MOVE_FEED_STATUS = 0x06
CMD_VENDOR_OPTIONS = 0xBF
CMD_GET_FEEDER_ADDRESS = 0xC0
CMD_IDENTIFY_FEEDER = 0xC1
CMD_PROGRAM_FEEDER_FLOOR = 0xC2
CMD_UNINITIALIZED_FEEDERS_RESPOND = 0xC3

# --- GluonPNP RP2350 extension commands (0xB0-0xB8, unicast-only; 0xB9-0xBA live in gluon_ext.py) ---
EXT_GET_INFO = 0xB0            # -> board_type, ext_ver, uid[8], slot, flags, free_kb(u16), vdc_mv(u16), fw(3), ver_len, ver
EXT_OTA_INFO = 0xB1            # -> OTA slots, flags, attempts, error, sizes, CRCs, active/staged versions
EXT_OTA_BEGIN = 0xB2           # [total_size(u32 BE), crc32(u32 BE), reserved(u8)=0] -> [target_slot, chunk_max]
EXT_OTA_WRITE = 0xB3           # [offset(u32 BE), chunk[1..240]] -> [staged_bytes(u32 BE)]
EXT_OTA_FINISH = 0xB4          # [crc32(u32 BE), mark_test(u8)] -> EXT_OTA_INFO payload
EXT_OTA_ABORT = 0xB5           # -> OK
EXT_OTA_CONFIRM = 0xB6         # -> EXT_OTA_INFO payload
EXT_OTA_REBOOT = 0xB7          # [mode: 0 apply/reset, 1 rollback+reset, 2 USB BOOTSEL] -> OK
EXT_OTA_ERASE_STAGED = 0xB8    # -> EXT_OTA_INFO payload

# --- Response codes ---
RESP_OK = 0x00
RESP_WRONG_FEEDER_ID = 0x01
RESP_COULDNT_REACH = 0x02
RESP_UNINITIALIZED_FEEDER = 0x03
RESP_FEEDING_IN_PROGRESS = 0x04
RESP_FAIL = 0x05
RESP_TIMEOUT = 0xFE
RESP_UNKNOWN = 0xFF

# --- PhotonRouter.validate_and_dispatch() results ---
OK = 0
ERR_SHORT = 1           # Fewer than 6 bytes
ERR_NOT_US = 2          # Addressed to another node (normal on a shared bus)
ERR_BROADCAST = 3       # Broadcast, and broadcasts weren't accepted
ERR_LENGTH = 4          # payload_len doesn't match the burst length
ERR_COMMAND = 5         # Unknown command code
ERR_CRC = 6
ERR_NAMES = ("ok", "short", "not addressed to us", "broadcast", "length mismatch",
             "unknown command", "CRC mismatch")


if HAS_VIPER:
    @micropython.viper
    def _crc8(data: ptr8, start: int, end: int, crc: int) -> int:
        for i in range(start, end):
            crc ^= int(data[i])
            for _ in range(8):
                if crc & 0x80:
                    crc = ((crc << 1) ^ 0x07) & 0xFF
                else:
                    crc = (crc << 1) & 0xFF
        return crc
else:
    def _crc8(data, start, end, crc):
        for i in range(start, end):
            crc ^= data[i]
            for _ in range(8):
                if crc & 0x80:
                    crc = ((crc << 1) ^ 0x07) & 0xFF
                else:
                    crc = (crc << 1) & 0xFF
        return crc


def calc_crc(packet):
    """
    CRC-8, polynomial 0x07 (x^8+x^2+x+1), MSB first, init 0 - bit-identical to CRC8_107
    used by the reference Photon firmware. Works directly on bytes, bytearray, or memoryview.
    """
    crc = _crc8(packet, 0, IDX_CRC, 0)
    return _crc8(packet, IDX_CMD, len(packet), crc)


def format_packet(to_addr, from_addr, packet_id, cmd, payload=b""):
    """Build a packet (command or response status in `cmd`) with its CRC. None if invalid."""
    if not (0 <= to_addr <= 255 and 0 <= from_addr <= 255 and
            0 <= packet_id <= 255 and 0 <= cmd <= 255):
        return None
    plen = len(payload) + MIN_PAYLOAD_LEN
    if plen > 255:
        return None
    pkt = bytearray(MIN_HEADER_LEN + plen)
    pkt[IDX_TO_ADDR] = to_addr
    pkt[IDX_FROM_ADDR] = from_addr
    pkt[IDX_PACKET_ID] = packet_id
    pkt[IDX_PAYLOAD_LEN] = plen
    pkt[IDX_CMD] = cmd
    for i in range(len(payload)):
        pkt[IDX_CMD + 1 + i] = payload[i]
    pkt[IDX_CRC] = calc_crc(pkt)
    return bytes(pkt)


def _find_next_valid_frame(mv, start, total):
    limit = total - MIN_TOTAL_PACKET_LEN
    scan = start
    while scan <= limit:
        plen = mv[scan + IDX_PAYLOAD_LEN]
        frame_len = MIN_HEADER_LEN + plen
        if plen >= MIN_PAYLOAD_LEN and scan + frame_len <= total:
            cand = mv[scan:scan + frame_len]
            if calc_crc(cand) == cand[IDX_CRC]:
                return scan
        scan += 1
    return -1


def split_burst_views(raw):
    """Yield zero-alloc memoryview slices for individual Photon frames inside an RXIDLE burst."""
    mv = raw if isinstance(raw, memoryview) else memoryview(raw)
    total = len(mv)
    if total < MIN_TOTAL_PACKET_LEN:
        yield mv
        return
    off = 0
    while off < total:
        rem = total - off
        if rem < MIN_TOTAL_PACKET_LEN:
            yield mv[off:]
            return
        plen = mv[off + IDX_PAYLOAD_LEN]
        frame_len = MIN_HEADER_LEN + plen
        if plen >= MIN_PAYLOAD_LEN and frame_len <= rem:
            sub = mv[off:off + frame_len]
            if calc_crc(sub) == sub[IDX_CRC]:
                yield sub
                off += frame_len
                continue
        nxt = _find_next_valid_frame(mv, off + 1, total)
        if nxt > off:
            yield mv[off:nxt]
            off = nxt
        else:
            yield mv[off:]
            return


class PhotonRouter:
    """
    O(1) Photon command dispatch table with zero-alloc memoryview payloads.

    Handlers are called as: handler(to_addr, from_addr, pkt_id, cmd, payload_mv).
    Mode table values: 0 = unregistered, 1 = unicast + broadcast, 2 = unicast-only.
    """

    def __init__(self):
        self._accept = bytearray(256)
        self._handlers = [None] * 256

    def register(self, cmd, handler, unicast_only=False):
        cmd &= 0xFF
        self._accept[cmd] = 2 if unicast_only else 1
        self._handlers[cmd] = handler

    def validate_and_dispatch(self, frame_mv, address, on_error=None):
        """
        Validate frame_mv (zero alloc) and dispatch to registered handler.
        Returns OK or ERR_* result code.
        """
        n = len(frame_mv)
        if n < MIN_TOTAL_PACKET_LEN:
            return ERR_SHORT
        to_addr = frame_mv[IDX_TO_ADDR]
        is_bcast = to_addr == BROADCAST_ADDR
        if not is_bcast and to_addr != address:
            return ERR_NOT_US
        plen = frame_mv[IDX_PAYLOAD_LEN]
        if plen < MIN_PAYLOAD_LEN or n != MIN_HEADER_LEN + plen:
            return ERR_LENGTH
        cmd = frame_mv[IDX_CMD]
        mode = self._accept[cmd]
        if mode == 0:
            return ERR_COMMAND
        if is_bcast and mode == 2:
            return ERR_BROADCAST
        if calc_crc(frame_mv) != frame_mv[IDX_CRC]:
            return ERR_CRC
        handler = self._handlers[cmd]
        if handler is None:
            return ERR_COMMAND
        from_addr = frame_mv[IDX_FROM_ADDR]
        pkt_id = frame_mv[IDX_PACKET_ID]
        try:
            handler(to_addr, from_addr, pkt_id, cmd, frame_mv[IDX_CMD + 1:])
        except Exception as e:
            if on_error is not None:
                on_error(from_addr, pkt_id, cmd, e)
        return OK

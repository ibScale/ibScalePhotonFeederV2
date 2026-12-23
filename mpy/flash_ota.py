#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
"""Upload and validate a native RP2350 A/B `.gpfw` v2 bundle over USB serial console."""

from __future__ import annotations

import argparse
import base64
import os
import select
import struct
import sys
import time
import zlib
from dataclasses import dataclass
from pathlib import Path

try:
    import serial as pyserial  # type: ignore
except ImportError:
    pyserial = None

try:  # POSIX-only fallback when pyserial is absent (termios/tty don't exist on Windows)
    import termios
    import tty
except ImportError:
    termios = tty = None

GPFW_MAGIC = b"GPFW"
GPFW_HDR_VER = 2
GPFW_HDR_SIZE = 48
GPFW_FLAG_DEFLATE = 0x01
GPFW_FLAG_NATIVE_AB = 0x02
GPFW_HDR_FMT = "<4sHHBBHIII20sI"
GPFW_BLOCK_FMT = "<HHI"
GPFW_BLOCK_HDR_SIZE = 8
GPFW_BLOCK_MAX_RAW = 16384
SLOT_MAX_BYTES = 896 * 1024  # 917,504 B

PICOBIN_MARKER_START = 0xFFFFDED3
PICOBIN_MARKER_END = 0xAB123579
PICOBIN_ITEM_IMAGE_TYPE = 0x42
PICOBIN_MAX_IMAGE_DEF_SIZE = 0x180

BOARD_NAMES = {1: "feeder"}


@dataclass(frozen=True)
class BundleInfo:
    path: Path
    data: bytes
    crc32: int
    board_type: int
    version: str
    compressed: bool
    block_count: int
    raw_size: int
    raw_crc32: int


def _has_valid_picobin(img: bytes) -> bool:
    limit = min(4096, len(img)) - 16
    for off in range(0, limit + 1, 4):
        if struct.unpack_from("<I", img, off)[0] != PICOBIN_MARKER_START:
            continue
        if img[off + 4] != PICOBIN_ITEM_IMAGE_TYPE or img[off + 5] != 1:
            continue
        itype = struct.unpack_from("<H", img, off + 6)[0]
        if (itype & 0x770F) != 0x1001:
            continue
        scan_end = min(4096 - 4, off + PICOBIN_MAX_IMAGE_DEF_SIZE)
        for end_off in range(off + 8, scan_end + 1, 4):
            if struct.unpack_from("<I", img, end_off)[0] == PICOBIN_MARKER_END:
                return True
    return False


def validate_bundle_locally(bundle_path: Path, expected_board: int = 1) -> BundleInfo:
    """Validate `.gpfw` v2 header, board type, block CRCs, raw CRC-32, and PICOBIN IMAGE_DEF."""
    data = bundle_path.read_bytes()
    if len(data) < GPFW_HDR_SIZE:
        raise ValueError(f"Bundle too small ({len(data)} B < {GPFW_HDR_SIZE} B)")

    (
        magic,
        hdr_ver,
        hdr_size,
        board_type,
        flags,
        block_count,
        payload_size,
        raw_size,
        raw_crc32,
        ver_raw,
        hdr_crc32,
    ) = struct.unpack(GPFW_HDR_FMT, data[:GPFW_HDR_SIZE])

    if magic != GPFW_MAGIC or hdr_ver != GPFW_HDR_VER or hdr_size != GPFW_HDR_SIZE:
        raise ValueError(f"Invalid GPFW v2 header (magic={magic!r}, ver={hdr_ver}, size={hdr_size})")
    if (zlib.crc32(data[:44]) & 0xFFFFFFFF) != hdr_crc32:
        raise ValueError("GPFW header CRC-32 mismatch")
    if expected_board and board_type != expected_board:
        raise ValueError(
            f"Bundle board type is {board_type} ({BOARD_NAMES.get(board_type, '?')}), "
            f"expected {expected_board} ({BOARD_NAMES.get(expected_board, '?')})"
        )
    if not (flags & GPFW_FLAG_NATIVE_AB):
        raise ValueError("Bundle is missing GPFW_FLAG_NATIVE_AB flag")
    if raw_size < 4096 or raw_size > SLOT_MAX_BYTES:
        raise ValueError(f"Invalid raw firmware size {raw_size} B (expected 4096..{SLOT_MAX_BYTES})")
    if block_count < 1 or (GPFW_HDR_SIZE + payload_size) != len(data):
        raise ValueError(
            f"Bundle payload length mismatch: header={payload_size}, actual={len(data) - GPFW_HDR_SIZE}"
        )

    payload = data[GPFW_HDR_SIZE:]
    compressed = bool(flags & GPFW_FLAG_DEFLATE)
    pos = 0
    raw_out = bytearray()
    for idx in range(block_count):
        if pos + GPFW_BLOCK_HDR_SIZE > len(payload):
            raise ValueError(f"Truncated block header at block #{idx}")
        raw_len, stored_len, block_crc32 = struct.unpack(
            GPFW_BLOCK_FMT, payload[pos : pos + GPFW_BLOCK_HDR_SIZE]
        )
        pos += GPFW_BLOCK_HDR_SIZE
        if raw_len == 0 or raw_len > GPFW_BLOCK_MAX_RAW:
            raise ValueError(f"Invalid raw_len {raw_len} at block #{idx}")
        if idx == 0 and raw_len < 4096:
            raise ValueError(f"Block #0 too small ({raw_len} B < 4096 B)")
        if idx < block_count - 1 and (raw_len % 4096) != 0:
            raise ValueError(f"Non-final block #{idx} not 4096-aligned ({raw_len} B)")
        if pos + stored_len > len(payload):
            raise ValueError(f"Truncated block data at block #{idx}")
        stored = payload[pos : pos + stored_len]
        pos += stored_len

        raw_blk = zlib.decompress(stored, -10) if compressed else stored
        if len(raw_blk) != raw_len:
            raise ValueError(f"Inflated size mismatch at block #{idx}: {len(raw_blk)} != {raw_len}")
        if (zlib.crc32(raw_blk) & 0xFFFFFFFF) != block_crc32:
            raise ValueError(f"Block CRC-32 mismatch at block #{idx}")
        raw_out.extend(raw_blk)

    if pos != len(payload):
        raise ValueError(f"Trailing bytes in payload: consumed {pos} != {len(payload)}")
    if len(raw_out) != raw_size:
        raise ValueError(f"Unpacked image size mismatch: {len(raw_out)} != {raw_size}")
    if (zlib.crc32(raw_out) & 0xFFFFFFFF) != raw_crc32:
        raise ValueError("Unpacked firmware.bin CRC-32 mismatch")
    if not _has_valid_picobin(bytes(raw_out[:4096])):
        raise ValueError("Unpacked firmware.bin missing valid RP2350 ARM PICOBIN IMAGE_DEF")

    version = ver_raw.split(b"\x00", 1)[0].decode("ascii", "ignore")
    bundle_crc = zlib.crc32(data) & 0xFFFFFFFF
    return BundleInfo(
        path=bundle_path,
        data=data,
        crc32=bundle_crc,
        board_type=board_type,
        version=version,
        compressed=compressed,
        block_count=block_count,
        raw_size=raw_size,
        raw_crc32=raw_crc32,
    )


class SerialLink:
    """Minimal serial port wrapper using pyserial if available, else POSIX termios."""

    def __init__(self, port: str, baud: int = 115200):
        self.port = port
        self.baud = baud
        self._ser = None
        self._fd: int | None = None
        self._buf = bytearray()

    def open(self) -> None:
        if pyserial is not None:
            self._ser = pyserial.Serial(self.port, self.baud, timeout=0.05, write_timeout=5.0)
            return
        if termios is None:
            raise RuntimeError("pyserial is required on this platform: pip install pyserial")
        fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            attrs = termios.tcgetattr(fd)
            tty.setraw(fd)
            attrs = termios.tcgetattr(fd)
            baud_const = getattr(termios, f"B{self.baud}", termios.B115200)
            attrs[4] = baud_const
            attrs[5] = baud_const
            attrs[2] |= termios.CLOCAL | termios.CREAD
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
        except Exception:
            os.close(fd)
            raise
        self._fd = fd

    def close(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None
        if self._fd is not None:
            try:
                os.close(self._fd)
            except Exception:
                pass
            self._fd = None
        self._buf.clear()

    def __enter__(self) -> SerialLink:
        self.open()
        return self

    def __exit__(self, *_exc) -> None:
        self.close()

    def write(self, data: bytes) -> None:
        if self._ser is not None:
            self._ser.write(data)
            self._ser.flush()
            return
        assert self._fd is not None
        view = memoryview(data)
        sent = 0
        while sent < len(data):
            _, writable, _ = select.select([], [self._fd], [], 5.0)
            if not writable:
                raise TimeoutError("Serial write timed out")
            n = os.write(self._fd, view[sent:])
            if n <= 0:
                raise OSError("Serial write returned 0")
            sent += n

    def read_some(self, timeout_s: float = 0.05) -> bytes:
        if self._ser is not None:
            self._ser.timeout = timeout_s
            n = self._ser.in_waiting
            return self._ser.read(max(1, n))
        assert self._fd is not None
        readable, _, _ = select.select([self._fd], [], [], timeout_s)
        if not readable:
            return b""
        try:
            return os.read(self._fd, 4096)
        except BlockingIOError:
            return b""

    def drain(self, quiet_s: float = 0.15) -> bytes:
        out = bytearray(self._buf)
        self._buf.clear()
        deadline = time.monotonic() + quiet_s
        while time.monotonic() < deadline:
            chunk = self.read_some(0.05)
            if chunk:
                out.extend(chunk)
                deadline = time.monotonic() + quiet_s
        return bytes(out)

    def read_until(self, markers: tuple[bytes, ...], timeout_s: float = 5.0) -> tuple[bytes, bytes]:
        deadline = time.monotonic() + timeout_s
        while True:
            for m in markers:
                idx = self._buf.find(m)
                if idx >= 0:
                    end = idx + len(m)
                    chunk = bytes(self._buf[:end])
                    del self._buf[:end]
                    return chunk, m
            rem = deadline - time.monotonic()
            if rem <= 0:
                got = bytes(self._buf)
                self._buf.clear()
                raise TimeoutError(
                    f"Timed out waiting for {markers!r}; received tail={got[-200:]!r}"
                )
            data = self.read_some(min(0.1, rem))
            if data:
                self._buf.extend(data)

    def read_line(self, timeout_s: float = 5.0) -> str:
        raw, _ = self.read_until((b"\n",), timeout_s=timeout_s)
        return raw.decode("utf-8", errors="replace").strip()


def parse_kv(line: str) -> dict[str, str]:
    out: dict[str, str] = {}
    for tok in line.split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
    return out


def enter_ota_menu(link: SerialLink, timeout_s: float = 6.0) -> str:
    """Open the feeder service console (ESC x3) and navigate to the OTA submenu."""
    link.drain(0.15)
    link.write(b"\r")
    probe = link.drain(0.25)
    if b"ota>" in probe:
        return probe.decode("utf-8", errors="replace")
    if b"config>" in probe or b"motion>" in probe or b"slot>" in probe:
        link.write(b"0\r")
        probe = link.drain(0.2)
    if b"feeder>" not in probe:
        for _ in range(3):
            link.write(b"\x1b")
            time.sleep(0.04)
        _, matched = link.read_until((b"feeder>", b"ota>"), timeout_s=timeout_s)
        if matched == b"ota>":
            return ""
    link.write(b"8\r")
    text, _ = link.read_until((b"ota>",), timeout_s=timeout_s)
    return text.decode("utf-8", errors="replace")


def exit_console(link: SerialLink) -> None:
    """Leave OTA submenu and main console so the feeder resumes normal operation."""
    try:
        link.write(b"0\r")
        link.read_until((b"feeder>",), timeout_s=2.0)
        link.write(b"0\r")
        link.drain(0.2)
    except Exception:
        pass


def fetch_ota_status(link: SerialLink) -> tuple[str, dict[str, str]]:
    """Query `S` inside the OTA submenu and parse the `OTA_STATUS ...` line."""
    link.write(b"s\r")
    text, _ = link.read_until((b"ota>",), timeout_s=5.0)
    decoded = text.decode("utf-8", errors="replace")
    for line in decoded.splitlines():
        s = line.strip()
        if s.startswith("OTA_STATUS "):
            return decoded, parse_kv(s)
    raise RuntimeError(f"No OTA_STATUS line received:\n{decoded}")


def wait_for_port_reappear(port: str, timeout_s: float = 15.0) -> None:
    """Wait for the RP2354 USB CDC device to disconnect and re-enumerate after reboot."""
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3.0:
        if not os.path.exists(port):
            break
        time.sleep(0.1)
    deadline = t0 + timeout_s
    while time.monotonic() < deadline:
        if os.path.exists(port):
            try:
                with SerialLink(port) as test_link:
                    test_link.drain(0.15)
                return
            except OSError:
                pass
        time.sleep(0.2)
    raise TimeoutError(f"Serial port {port} did not reappear within {timeout_s:.1f}s after reboot")


def upload_bundle(
    link: SerialLink,
    bundle: BundleInfo,
    *,
    trial: bool = True,
    max_retries: int = 5,
) -> dict[str, str]:
    """Stream `.gpfw` v2 over the console serial OTA protocol with per-chunk CRC-32 & ACK."""
    link.write(b"u\r")
    ready_line = ""
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        line = link.read_line(timeout_s=max(0.2, deadline - time.monotonic()))
        if line.startswith("READY OTA "):
            ready_line = line
            break
        if line.startswith("ERR "):
            raise RuntimeError(f"Feeder refused serial OTA upload: {line}")
    if not ready_line:
        raise TimeoutError("Did not receive READY OTA handshake from feeder")

    ready_kv = parse_kv(ready_line)
    chunk_max = min(240, int(ready_kv.get("chunk", "240")))
    max_bytes = int(ready_kv["max"])
    if len(bundle.data) > max_bytes:
        link.write(b"QUIT\n")
        raise ValueError(f"Bundle size {len(bundle.data)} B exceeds feeder limit {max_bytes} B")

    mode_str = "trial" if trial else "confirm"
    link.write(f"BEGIN {len(bundle.data)} {bundle.crc32:08x} {mode_str}\n".encode("ascii"))
    resp = link.read_line(timeout_s=10.0)
    if not resp.startswith("OK BEGIN "):
        link.write(b"QUIT\n")
        raise RuntimeError(f"BEGIN failed: {resp}")
    begin_kv = parse_kv(resp)
    target_slot = begin_kv.get("slot", "?")
    chunk_max = min(chunk_max, int(begin_kv.get("chunk", str(chunk_max))))
    print(f"Target partition: {target_slot} (chunk={chunk_max} B, mode={mode_str})")

    total = len(bundle.data)
    offset = 0
    t_start = time.monotonic()
    retries_total = 0

    while offset < total:
        chunk = bundle.data[offset : offset + chunk_max]
        chunk_crc = zlib.crc32(chunk) & 0xFFFFFFFF
        b64 = base64.b64encode(chunk).decode("ascii")
        cmd = f"DATA {offset} {chunk_crc:08x} {b64}\n".encode("ascii")

        acked = False
        last_err = ""
        for _attempt in range(1, max_retries + 1):
            link.write(cmd)
            try:
                line = link.read_line(timeout_s=10.0)
            except TimeoutError as exc:
                last_err = str(exc)
                retries_total += 1
                continue
            if line.startswith("OK DATA "):
                staged = int(line.split()[2])
                if staged == offset + len(chunk):
                    acked = True
                    break
                last_err = f"unexpected staged offset {staged} != {offset + len(chunk)}"
            elif line.startswith("ERR "):
                # Device reset its staging session; resending this chunk cannot succeed.
                last_err = line
                break
            else:
                last_err = line
            retries_total += 1

        if not acked:
            link.write(b"ABORT\n")
            raise RuntimeError(
                f"Chunk at offset {offset} failed ({retries_total} retries so far): {last_err}"
            )

        offset += len(chunk)
        pct = (offset * 100) // total
        elapsed = max(0.001, time.monotonic() - t_start)
        rate_kbs = (offset / 1024.0) / elapsed
        sys.stdout.write(
            f"\rUploading: [{pct:3d}%] {offset}/{total} B ({rate_kbs:.1f} KB/s, retries={retries_total})"
        )
        sys.stdout.flush()

    sys.stdout.write("\nVerifying full partition CRC-32 & writing TBYB sector 0...\n")
    sys.stdout.flush()

    link.write(f"FINISH {bundle.crc32:08x} {mode_str}\n".encode("ascii"))
    finish_line = link.read_line(timeout_s=60.0)
    if not finish_line.startswith("OK FINISH "):
        raise RuntimeError(f"Device validation/flashing failed: {finish_line}")

    finish_kv = parse_kv(finish_line)
    dev_crc = finish_kv.get("crc32", "").lower()
    if dev_crc != f"{bundle.crc32:08x}":
        raise RuntimeError(
            f"Device reported mismatched CRC-32: {dev_crc} != {bundle.crc32:08x}"
        )
    print(
        f"Flashed & verified on device: slot={finish_kv.get('slot')} "
        f"v{finish_kv.get('version')} ({finish_kv.get('blocks')} blocks, "
        f"crc32=0x{dev_crc}, trial={finish_kv.get('trial')})"
    )
    return finish_kv


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Upload and validate a native RP2350 A/B .gpfw v2 bundle over USB serial."
    )
    parser.add_argument("port", nargs="?", help="Serial device (e.g. /dev/ttyACM0)")
    parser.add_argument("bundle", nargs="?", type=Path, help="Path to firmware.gpfw bundle")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate (default 115200)")
    parser.add_argument(
        "--verify-only",
        type=Path,
        metavar="BUNDLE",
        help="Validate a .gpfw v2 bundle locally without connecting to a feeder",
    )
    parser.add_argument("--status", action="store_true", help="Print feeder OTA status and exit")
    parser.add_argument("--confirm", action="store_true", help="Confirm active trial slot and exit")
    parser.add_argument("--rollback", action="store_true", help="Roll back to previous slot and reboot")
    parser.add_argument("--no-reboot", action="store_true", help="Stage & verify only; do not reboot")
    parser.add_argument(
        "--confirm-immediately",
        action="store_true",
        help="Skip TBYB trial auto-rollback protection and clear TBYB immediately",
    )
    parser.add_argument(
        "--trial-only",
        action="store_true",
        help="Boot into trial mode and verify boot, but do NOT auto-confirm",
    )
    parser.add_argument(
        "--skip-verify-boot",
        action="store_true",
        help="Reboot into the new slot without reconnecting to verify and confirm",
    )
    parser.add_argument(
        "--boot-timeout",
        type=float,
        default=15.0,
        help="Seconds to wait for feeder USB serial re-enumeration after reboot (default 15)",
    )
    args = parser.parse_args(argv)

    if args.verify_only is not None:
        info = validate_bundle_locally(args.verify_only)
        print(
            f"OK: {info.path} (board={BOARD_NAMES.get(info.board_type, info.board_type)}, "
            f"v{info.version}, native A/B GPFW v2, {info.block_count} blocks, "
            f"raw={info.raw_size} B, raw_crc32=0x{info.raw_crc32:08x}, "
            f"bundle={len(info.data)} B, crc32=0x{info.crc32:08x})"
        )
        return 0

    if not args.port:
        parser.error("serial port is required (e.g. /dev/ttyACM0)")

    if args.status or args.confirm or args.rollback:
        with SerialLink(args.port, args.baud) as link:
            enter_ota_menu(link)
            if args.confirm:
                link.write(b"c\r")
                text, _ = link.read_until((b"ota>",), timeout_s=5.0)
                print(text.decode("utf-8", errors="replace").strip())
            elif args.rollback:
                link.write(b"r\r")
                text, _ = link.read_until((b"?", b"ota>"), timeout_s=5.0)
                if b"?" in text:
                    link.write(b"y\r")
                    time.sleep(0.3)
                    print("Rollback triggered; feeder is rebooting.")
                else:
                    print(text.decode("utf-8", errors="replace").strip())
                return 0
            else:
                raw, _kv = fetch_ota_status(link)
                print(raw.strip())
            exit_console(link)
        return 0

    if args.bundle is None:
        parser.error("bundle path is required (e.g. build/PhotonFeederRP2350/firmware.gpfw)")

    bundle = validate_bundle_locally(args.bundle)
    print(
        f"Bundle valid: {bundle.path.name} v{bundle.version} "
        f"(native A/B GPFW v2, {bundle.block_count} blocks, raw={bundle.raw_size} B, "
        f"bundle={len(bundle.data)} B, crc32=0x{bundle.crc32:08x})"
    )

    trial_mode = not args.confirm_immediately
    with SerialLink(args.port, args.baud) as link:
        enter_ota_menu(link)
        finish_kv = upload_bundle(link, bundle, trial=trial_mode)
        expected_slot = finish_kv.get("slot", "")

        if args.no_reboot:
            link.write(b"QUIT\n")
            link.read_until((b"ota>",), timeout_s=3.0)
            exit_console(link)
            print("Staged without rebooting (--no-reboot).")
            return 0

        print(f"Rebooting feeder via FLASH_UPDATE into {expected_slot}...")
        link.write(b"REBOOT\n")
        try:
            link.read_line(timeout_s=2.0)
        except Exception:
            pass

    if args.skip_verify_boot:
        print("Reboot triggered (--skip-verify-boot).")
        return 0

    print(f"Waiting for {args.port} to re-enumerate...")
    wait_for_port_reappear(args.port, timeout_s=args.boot_timeout)
    time.sleep(1.0)

    with SerialLink(args.port, args.baud) as link:
        enter_ota_menu(link, timeout_s=10.0)
        _raw, st = fetch_ota_status(link)
        active = st.get("active", "")
        active_crc = st.get("crc32", "").lower()
        active_ver = st.get("version", "")
        if active != expected_slot or active_crc != f"{bundle.crc32:08x}":
            exit_console(link)
            raise RuntimeError(
                f"Post-boot verification FAILED! Expected {expected_slot} crc32={bundle.crc32:08x}, "
                f"but feeder booted active={active} v{active_ver} crc32={active_crc} "
                f"(last_error={st.get('last_error')})"
            )
        print(
            f"Post-boot verification PASSED: active={active} v{active_ver} crc32=0x{active_crc}"
        )
        if trial_mode and not args.trial_only and st.get("trial") == "1":
            link.write(b"c\r")
            link.read_until((b"ota>",), timeout_s=5.0)
            print(f"Confirmed {active} (hardware TBYB cleared).")
        exit_console(link)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

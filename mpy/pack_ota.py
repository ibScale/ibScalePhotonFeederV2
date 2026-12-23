#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
"""Pack a native RP2350 A/B `.gpfw` v2 OTA bundle or combine a `factory.uf2`."""

from __future__ import annotations

import argparse
import re
import struct
import zlib
from dataclasses import dataclass
from pathlib import Path

MPY_DIR = Path(__file__).resolve().parent

GPFW_MAGIC = b"GPFW"
GPFW_HDR_VER = 2
GPFW_HDR_SIZE = 48
GPFW_FLAG_DEFLATE = 0x01
GPFW_FLAG_NATIVE_AB = 0x02
GPFW_HDR_PREFIX_FMT = "<4sHHBBHIII20s"
GPFW_BLOCK_FMT = "<HHI"
GPFW_BLOCK_SIZE = 16384
SLOT_MAX_BYTES = 896 * 1024  # 917,504 B (Partitions 0 and 1)

PICOBIN_MARKER_START = 0xFFFFDED3
PICOBIN_MARKER_END = 0xAB123579
PICOBIN_ITEM_IMAGE_TYPE = 0x42
PICOBIN_MAX_IMAGE_DEF_SIZE = 0x180
PICOBIN_TBYB_BIT = 0x8000

UF2_MAGIC_START0 = 0x0A324655
UF2_MAGIC_START1 = 0x9E5D5157
UF2_MAGIC_END = 0x0AB16F30
UF2_FLAG_FAMILY_ID = 0x00002000
UF2_FAMILY_RP2350_ABSOLUTE = 0xE48BFF57
SLOT_A_BASE_ADDR = 0x10001000
SLOT_B_BASE_ADDR = 0x100E1000
E10_ABS_BLOCK_ADDR = 0x101FFF00

BOARD_NAME_TO_ID = {
    "feeder": 1,
    "ibscalephotonfeederv2": 1,
    "1": 1,
}
_VERSION_RE = re.compile(r'__version__\s*=\s*["\']([^"\']+)["\']')


@dataclass(frozen=True, slots=True)
class PackedNativeBundle:
    """In-memory native RP2350 A/B `.gpfw` v2 bundle plus packing stats."""

    board_type: int
    version: str
    compressed: bool
    block_count: int
    raw_size: int
    raw_crc32: int
    bundle_bytes: bytes

    @property
    def crc32(self) -> int:
        return zlib.crc32(self.bundle_bytes) & 0xFFFFFFFF


def resolve_board_type(spec: str | int) -> int:
    """Convert ``feeder`` or ``1`` into the ``GPFW`` board type ID."""
    if isinstance(spec, int):
        if spec == 1:
            return spec
        raise ValueError(f"Unsupported board type {spec}; expected 1 ('feeder')")
    key = spec.strip().lower().replace("-", "").replace("_", "")
    if key not in BOARD_NAME_TO_ID:
        raise ValueError(f"Unknown board type {spec!r}; expected 'feeder'")
    return BOARD_NAME_TO_ID[key]


def detect_firmware_version(firmware_dir: Path) -> str:
    """Extract ``__version__`` from ``firmware/__init__.py`` or ``main.py``."""
    for candidate in (firmware_dir / "__init__.py", firmware_dir / "main.py"):
        if candidate.is_file():
            text = candidate.read_text(encoding="utf-8", errors="replace")
            m = _VERSION_RE.search(text)
            if m:
                return m.group(1).strip()
    raise ValueError(f"No __version__ found in {firmware_dir}/__init__.py or main.py; pass --version")


def canonicalize_picobin_tbyb(data: bytearray, clear_tbyb: bool = True) -> int:
    """Validate RP2350 ARM executable PICOBIN IMAGE_DEF in bytes 0..4095; optionally clear TBYB."""
    limit = min(4096, len(data)) - 16
    for off in range(0, limit + 1, 4):
        if struct.unpack_from("<I", data, off)[0] != PICOBIN_MARKER_START:
            continue
        if data[off + 4] != PICOBIN_ITEM_IMAGE_TYPE or data[off + 5] != 1:
            continue
        itype = struct.unpack_from("<H", data, off + 6)[0]
        if (itype & 0x770F) != 0x1001:
            continue
        scan_end = min(4096 - 4, off + PICOBIN_MAX_IMAGE_DEF_SIZE)
        for end_off in range(off + 8, scan_end + 1, 4):
            if struct.unpack_from("<I", data, end_off)[0] == PICOBIN_MARKER_END:
                if clear_tbyb and (itype & PICOBIN_TBYB_BIT):
                    itype &= ~PICOBIN_TBYB_BIT
                    struct.pack_into("<H", data, off + 6, itype)
                return off
    raise ValueError("No valid RP2350 ARM PICOBIN IMAGE_DEF found in first 4096 bytes")


def _compress_raw_deflate(data: bytes) -> bytes:
    comp = zlib.compressobj(level=9, method=zlib.DEFLATED, wbits=-10)
    return comp.compress(data) + comp.flush()


def pack_native_bundle(
    *,
    board_type: int | str = 1,
    firmware_bin: Path,
    version: str | None = None,
    firmware_dir: Path | None = None,
    compress: bool = True,
) -> PackedNativeBundle:
    """Pack a compiled RP2350 `firmware.bin` into a `.gpfw` v2 native A/B bundle."""
    btype = resolve_board_type(board_type)
    bin_path = firmware_bin.resolve()
    if not bin_path.is_file():
        raise FileNotFoundError(f"Firmware binary not found: {bin_path}")

    raw_ba = bytearray(bin_path.read_bytes())
    if len(raw_ba) < 4096 or len(raw_ba) > SLOT_MAX_BYTES:
        raise ValueError(
            f"firmware.bin size {len(raw_ba)} B outside valid slot range 4096..{SLOT_MAX_BYTES}"
        )
    canonicalize_picobin_tbyb(raw_ba, clear_tbyb=True)
    raw_bytes = bytes(raw_ba)
    raw_size = len(raw_bytes)
    raw_crc32 = zlib.crc32(raw_bytes) & 0xFFFFFFFF

    fw_dir = (firmware_dir or (MPY_DIR / "firmware")).resolve()
    resolved_version = (version or detect_firmware_version(fw_dir)).strip()
    if not resolved_version:
        raise ValueError("Empty firmware version")
    ver_bytes = resolved_version.encode("ascii", errors="ignore")[:20].ljust(20, b"\x00")

    payload = bytearray()
    block_count = 0
    for off in range(0, raw_size, GPFW_BLOCK_SIZE):
        blk = raw_bytes[off : off + GPFW_BLOCK_SIZE]
        blk_crc = zlib.crc32(blk) & 0xFFFFFFFF
        stored = _compress_raw_deflate(blk) if compress else blk
        if len(stored) > 0xFFFF:
            raise ValueError(f"Compressed block #{block_count} too large ({len(stored)} B)")
        payload.extend(struct.pack(GPFW_BLOCK_FMT, len(blk), len(stored), blk_crc))
        payload.extend(stored)
        block_count += 1

    payload_bytes = bytes(payload)
    flags = GPFW_FLAG_NATIVE_AB | (GPFW_FLAG_DEFLATE if compress else 0)
    hdr_prefix = struct.pack(
        GPFW_HDR_PREFIX_FMT,
        GPFW_MAGIC,
        GPFW_HDR_VER,
        GPFW_HDR_SIZE,
        btype,
        flags,
        block_count,
        len(payload_bytes),
        raw_size,
        raw_crc32,
        ver_bytes,
    )
    hdr_crc = zlib.crc32(hdr_prefix) & 0xFFFFFFFF
    bundle_bytes = hdr_prefix + struct.pack("<I", hdr_crc) + payload_bytes
    return PackedNativeBundle(
        board_type=btype,
        version=resolved_version,
        compressed=compress,
        block_count=block_count,
        raw_size=raw_size,
        raw_crc32=raw_crc32,
        bundle_bytes=bundle_bytes,
    )


def _make_uf2_block(target_addr: int, data256: bytes, family_id: int) -> bytes:
    assert len(data256) <= 256
    padded = data256.ljust(476, b"\x00")
    hdr = struct.pack(
        "<8I",
        UF2_MAGIC_START0,
        UF2_MAGIC_START1,
        UF2_FLAG_FAMILY_ID,
        target_addr,
        len(data256),
        0,
        1,
        family_id,
    )
    return hdr + padded + struct.pack("<I", UF2_MAGIC_END)


def make_factory_uf2(pt_uf2: Path, firmware_bin: Path, out_uf2: Path) -> int:
    """Combine partition table UF2, Firmware A image, and Slot B sector-0 erase.

    Every block here uses the absolute family, so no RP2350-E10 block is needed. (The E10
    workaround is an *ignored* 0xEF-filled absolute block at the start of non-absolute UF2s;
    picotool adds it to firmware.uf2.) The top sector at E10_ABS_BLOCK_ADDR is left unpartitioned
    for that block and is not written.
    """
    pt_raw = pt_uf2.read_bytes()
    if len(pt_raw) == 0 or (len(pt_raw) % 512) != 0:
        raise ValueError(f"Invalid partition table UF2 length: {len(pt_raw)}")

    fw_ba = bytearray(firmware_bin.read_bytes())
    if len(fw_ba) < 4096 or len(fw_ba) > SLOT_MAX_BYTES:
        raise ValueError(
            f"firmware.bin size {len(fw_ba)} B outside valid slot range 4096..{SLOT_MAX_BYTES}"
        )
    canonicalize_picobin_tbyb(fw_ba, clear_tbyb=True)
    fw_bytes = bytes(fw_ba)

    blocks: list[bytes] = []
    # Keep partition table blocks from slot 0 (0x10000000..0x10000FFF); skip any E10 block.
    for off in range(0, len(pt_raw), 512):
        blk = pt_raw[off : off + 512]
        m0, m1, _flags, addr, plen, _bno, _num, fam = struct.unpack_from("<8I", blk, 0)
        if m0 != UF2_MAGIC_START0 or m1 != UF2_MAGIC_START1:
            raise ValueError(f"Corrupt UF2 block in {pt_uf2} at offset {off}")
        if addr == E10_ABS_BLOCK_ADDR:
            continue
        blocks.append(_make_uf2_block(addr, blk[32 : 32 + plen], fam))

    # Firmware A image placed at physical offset 0x001000 (XIP 0x10001000).
    for off in range(0, len(fw_bytes), 256):
        chunk = fw_bytes[off : off + 256]
        if len(chunk) < 256:
            chunk = chunk.ljust(256, b"\xFF")
        blocks.append(_make_uf2_block(SLOT_A_BASE_ADDR + off, chunk, UF2_FAMILY_RP2350_ABSOLUTE))

    # Erase Slot B sector 0 so Firmware A boots deterministically on reused chips.
    # LittleFS at 0x101C1000 is untouched.
    blocks.append(_make_uf2_block(SLOT_B_BASE_ADDR, b"\xFF" * 256, UF2_FAMILY_RP2350_ABSOLUTE))

    total = len(blocks)
    out = bytearray()
    for idx, blk in enumerate(blocks):
        b = bytearray(blk)
        struct.pack_into("<II", b, 20, idx, total)
        out.extend(b)
    out_uf2.parent.mkdir(parents=True, exist_ok=True)
    out_uf2.write_bytes(bytes(out))
    return total


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Pack an ibScalePhotonFeederV2 native RP2350 A/B .gpfw v2 OTA bundle"
    )
    parser.add_argument("--board", default="feeder", help="Target board: 'feeder' (1, default)")
    parser.add_argument(
        "--firmware-bin",
        type=Path,
        default=MPY_DIR / "build" / "PhotonFeederRP2350" / "firmware.bin",
        help="Path to compiled firmware.bin",
    )
    parser.add_argument(
        "--firmware-dir",
        type=Path,
        default=MPY_DIR / "firmware",
        help="Path to firmware directory for __version__ detection",
    )
    parser.add_argument("--version", help="Override version string stored in header")
    parser.add_argument(
        "--out",
        type=Path,
        default=MPY_DIR / "build" / "PhotonFeederRP2350" / "firmware.gpfw",
        help="Output .gpfw or factory.uf2 path",
    )
    parser.add_argument(
        "--no-compress", action="store_true", help="Disable per-block raw DEFLATE compression"
    )
    parser.add_argument(
        "--make-factory-uf2",
        action="store_true",
        help="Build combined factory.uf2 from --pt and --firmware-bin",
    )
    parser.add_argument("--pt", type=Path, help="Path to partition_table.uf2 (with --make-factory-uf2)")
    args = parser.parse_args(argv)

    if args.make_factory_uf2:
        if args.pt is None:
            parser.error("--pt is required with --make-factory-uf2")
        count = make_factory_uf2(args.pt, args.firmware_bin, args.out)
        print(f"Created factory UF2 {args.out}: {count} blocks ({args.out.stat().st_size} B)")
        return 0

    board_id = resolve_board_type(args.board)
    packed = pack_native_bundle(
        board_type=board_id,
        firmware_bin=args.firmware_bin,
        version=args.version,
        firmware_dir=args.firmware_dir,
        compress=not args.no_compress,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_bytes(packed.bundle_bytes)
    eta_57k = len(packed.bundle_bytes) / 4200.0
    eta_500k = len(packed.bundle_bytes) / 35000.0
    print(
        f"Packed {args.out} (feeder v{packed.version}, native A/B GPFW v2): "
        f"{packed.block_count} blocks, raw={packed.raw_size} B, "
        f"raw_crc32=0x{packed.raw_crc32:08x}, bundle={len(packed.bundle_bytes)} B, "
        f"crc32=0x{packed.crc32:08x}, ~{eta_57k:.1f}s @ 57.6k / ~{eta_500k:.1f}s @ 500k"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

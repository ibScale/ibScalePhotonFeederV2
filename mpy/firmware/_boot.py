# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# _boot.py - Mount LittleFS from Partition 2 via untranslated _feeder_ota.Flash().
# Falls back to rp2.Flash() only if _feeder_ota is absent (non-partitioned fallback).

import vfs

try:
    import _feeder_ota
    bdev = _feeder_ota.Flash()
except ImportError:
    import rp2
    bdev = rp2.Flash()

try:
    fs = vfs.VfsLfs2(bdev, progsize=256)
except Exception:
    vfs.VfsLfs2.mkfs(bdev, progsize=256)
    fs = vfs.VfsLfs2(bdev, progsize=256)
vfs.mount(fs, "/")

del vfs, bdev, fs

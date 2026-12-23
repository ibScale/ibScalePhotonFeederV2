# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
# Frozen module manifest for PhotonFeederRP2350.

import os

# Core RP2 module (rp2.py PIO assembler); _boot.py comes from $(BOARD_DIR)/firmware below
# so LittleFS accesses Partition 2 through untranslated XIP when running from A/B partitions.
module("rp2.py", base_path="$(PORT_DIR)/modules")

# Asyncio coroutine framework
include("$(MPY_DIR)/extmod/asyncio")

# Entry point: firmware/main.py is frozen at the top level, because MicroPython runs "main" by
# name at reset (a frozen copy runs in preference to one on the filesystem). It is left out of
# the package below. There is no boot.py: frozen _boot.py mounts the filesystem.
_ENTRY = ("main.py", "_boot.py")
for _f in _ENTRY:
    module(_f, base_path="$(BOARD_DIR)/firmware")

# Application, frozen as the "firmware" package so relative imports resolve. The manifest runs
# with this directory as the working directory, so the file list is built from firmware/.
_files = []
for _dir, _, _names in os.walk("firmware"):
    for _n in _names:
        _rel = os.path.relpath(os.path.join(_dir, _n), "firmware")
        if _n.endswith(".py") and _rel not in _ENTRY:
            _files.append(_rel)
package("firmware", files=sorted(_files), base_path="$(BOARD_DIR)")

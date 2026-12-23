#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
"""Collect the licenses of the third-party code linked into the firmware into one text file.

Ship the result with every binary release. The texts come from the MicroPython tree the firmware is
built from, so they always match it. If you enable a feature that links in another library, add
that library to COMPONENTS.
"""

from __future__ import annotations

import argparse
import re
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_MICROPYTHON = SCRIPT_DIR.parent / "vendor" / "micropython"

_BSD3 = SCRIPT_DIR / "LICENSE.BSD-3-Clause.txt"
_SDK = "lib/pico-sdk/src/rp2_common"

# (name, note, files). A license file is copied whole; for source code, only its opening comments.
COMPONENTS = (
    ("MicroPython", "", ["LICENSE"]),
    ("Raspberry Pi Pico SDK", "", ["lib/pico-sdk/LICENSE.TXT"]),
    ("printf (Pico SDK)", "", [f"{_SDK}/pico_printf/LICENSE"]),
    ("CMSIS headers (Pico SDK)", "", [f"{_SDK}/cmsis/stub/CMSIS/LICENSE.txt"]),
    ("TinyUSB", "", ["lib/tinyusb/LICENSE"]),
    ("Mbed TLS", "Used here under Apache-2.0.", ["lib/mbedtls/LICENSE"]),
    ("littlefs", "BSD-3-Clause; the conditions are under \"BSD-3-Clause conditions\" below.",
     ["lib/littlefs/lfs2.c"]),
    ("re1.5", "BSD-3-Clause; the conditions are under \"BSD-3-Clause conditions\" below.",
     ["lib/re1.5/re1.5.h"]),
    ("ooFatFs", "", ["lib/oofatfs/ff.c"]),
    ("uzlib", "", ["lib/uzlib/tinflate.c", "lib/uzlib/defl_static.c", "lib/uzlib/lz77.c"]),
    ("Math functions from newlib and musl",
     "The musl parts are Copyright (c) 2005-2014 Rich Felker, et al., under the MIT license\n"
     "(the same terms as MicroPython, above).",
     ["lib/libm/ef_rem_pio2.c", "lib/libm/atan2f.c"]),
)

_RULE = "=" * 80


def leading_comments(source: str) -> str:
    """The comments before the first line of code."""
    match = re.match(r"(?:\s*(?:/\*.*?\*/|//[^\n]*))+", source, re.S)
    if match is None:
        raise ValueError("no leading comment")
    return match.group(0).strip()


def _read(path: Path) -> str:
    text = path.read_text(encoding="utf-8", errors="replace")
    return leading_comments(text) if path.suffix in (".c", ".h") else text.strip()


def _bsd3_conditions() -> str:
    text = _BSD3.read_text(encoding="utf-8")
    return text[text.index("Redistribution and use"):].strip()


def _section(name: str, *parts: str) -> str:
    return "\n\n".join([f"{_RULE}\n{name}\n{_RULE}", *(p for p in parts if p)])


def collect(micropython: Path) -> str:
    """The complete text. Raises FileNotFoundError if a listed file has moved."""
    sections = [
        "Third-party licenses for the ibScalePhotonFeederV2 firmware\n\n"
        "The firmware itself is GPL-3.0-only, except for the parts listed in\n"
        "LICENSE.BSD-3-Clause.txt. The binaries also contain the software below, and support\n"
        "code from GCC's libgcc (GPL-3.0 with the GCC Runtime Library Exception)."
    ]
    for name, note, files in COMPONENTS:
        sections.append(_section(name, note, *(_read(micropython / f) for f in files)))
    sections.append(_section("BSD-3-Clause conditions", _bsd3_conditions()))
    sections.append(_section("newlib", _read(SCRIPT_DIR / "licenses" / "COPYING.NEWLIB")))
    return "\n\n\n".join(sections) + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--micropython", type=Path, default=DEFAULT_MICROPYTHON,
                        help="MicroPython source tree the firmware is built from")
    parser.add_argument("--out", type=Path, required=True, help="file to write")
    args = parser.parse_args()
    args.out.write_text(collect(args.micropython), encoding="utf-8")
    print(f"Wrote {args.out}")


if __name__ == "__main__":
    main()

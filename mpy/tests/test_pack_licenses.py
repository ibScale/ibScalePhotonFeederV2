# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale

import pack_licenses
import pytest


def test_leading_comments_stop_at_the_code():
    source = "/* one */\n\n// two\n#include <x.h>\n/* not this */\n"
    assert pack_licenses.leading_comments(source) == "/* one */\n\n// two"
    with pytest.raises(ValueError):
        pack_licenses.leading_comments("int x;  /* late */")


@pytest.mark.skipif(not (pack_licenses.DEFAULT_MICROPYTHON / "lib/mbedtls/LICENSE").exists(),
                    reason="needs the vendor/micropython submodules")
def test_every_component_is_included():
    text = pack_licenses.collect(pack_licenses.DEFAULT_MICROPYTHON)
    for name, _note, _files in pack_licenses.COMPONENTS:
        assert f"\n{name}\n====" in text
    for holder in ("Damien P. George", "Raspberry Pi (Trading) Ltd", "Marco Paland", "hathach",
                   "littlefs authors", "Russ Cox", "ChaN", "Joergen Ibsen", "Simon Tatham",
                   "Sun Microsystems", "Red Hat"):
        assert holder in text, holder

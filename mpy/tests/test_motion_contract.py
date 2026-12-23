# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# motion_defs.py repeats numbers defined in feeder_motion.c. Check the two still agree.

import re

import pytest
from c_engine import SOURCE, config_fields

from firmware.base import motion_defs as md


def test_config_fields_match_the_c_order():
    assert md.ENGINE_CONFIG_FIELDS == config_fields()


@pytest.mark.parametrize("c_prefix,py_prefix", [
    ("FM_ST_", ""), ("FM_R_", "R_"), ("FM_CMD_", "CMD_"), ("FM_PEEL_", "PEEL_"),
])
def test_codes_match(c_prefix, py_prefix):
    defines = re.findall(r"#define {}(\w+)\s+(\d+)".format(c_prefix), SOURCE.read_text())
    assert defines
    for name, value in defines:
        assert getattr(md, py_prefix + name) == int(value), name


def test_status_length_matches():
    body = SOURCE.read_text().split("static mp_obj_t fm_read_status(", 1)[1].split("\n}\n", 1)[0]
    written = [int(i) for i in re.findall(r"out\[\s*(\d+)\]\s*=", body)]
    assert written == list(range(md.STATUS_LEN))

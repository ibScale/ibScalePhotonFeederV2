# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# core package - system infrastructure, logging, config, and OTA.

from .logger import get_logger
from .ota import BOARD_FEEDER, OtaManager
from .sysconfig import ConfigSection, SysConfig
from .system import SystemInfo

__all__ = [
    "BOARD_FEEDER",
    "ConfigSection",
    "OtaManager",
    "SysConfig",
    "SystemInfo",
    "get_logger",
]

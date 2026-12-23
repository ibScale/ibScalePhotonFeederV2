# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# firmware package init. Layers: core -> hal -> base -> app, where each may use only the ones
# before it. bootstrap.py sits above core, hal and base: it creates their objects and connects them.

__version__ = "2.0.0"

from . import core
from . import hal
from . import base
from . import app
from .bootstrap import BoardContext, bootstrap
from .core import SysConfig
from .core.logger import get_logger, logger

__all__ = [
    "__version__",
    "core",
    "hal",
    "base",
    "app",
    "BoardContext",
    "SysConfig",
    "bootstrap",
    "get_logger",
    "logger",
]

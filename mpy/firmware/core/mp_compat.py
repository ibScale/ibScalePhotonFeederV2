# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# mp_compat.py - Host (CPython) stand-ins for the MicroPython compiler hooks, so modules using
# @micropython.native / @micropython.viper and const() can also be imported by the host tests.
# The board's compiler recognises them by name, wherever they are imported from. They are not
# attributes of the micropython module, so test HAS_VIPER rather than hasattr(micropython, "viper").

try:
    import micropython
    from micropython import const
    HAS_VIPER = True
except ImportError:
    HAS_VIPER = False

    class micropython:
        @staticmethod
        def native(f):
            return f

        @staticmethod
        def viper(f):
            return f

    def const(x):
        return x

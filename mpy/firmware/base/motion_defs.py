# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# motion_defs.py - Constants and small integer helpers shared by motion.py (policy) and
# motion_sim.py (Python engine). Every number here must match cmodules/feeder_motion/feeder_motion.c;
# tests/test_motion_contract.py checks that.

from collections import namedtuple

# Control rate of the C engine. Its integral gains and film timing are counted in these ticks.
LOOP_HZ = 5000

# States
IDLE = 0
BACKOFF = 1
APPROACH = 2
SETTLE = 3
FREERUN = 4
STATE_NAMES = ("idle", "backoff", "approach", "settle", "freerun")

# Results (latched until next command)
R_NONE = 0
R_REACHED = 1
R_OVERSHOT = 2
R_STALLED = 3
R_TIMEOUT = 4
R_OVERCURRENT = 5
R_STOPPED = 6
R_PEEL_JAM = 7
R_FAULT = 8
R_ENCODER_FAULT = 9
R_SLIP = 10
R_UNDERVOLTAGE = 11
R_PEEL_FILM = 12
RESULT_NAMES = (
    "none", "reached", "overshot", "stalled", "timeout", "overcurrent",
    "stopped", "peel jam", "fault", "encoder fault", "slip", "undervoltage",
    "peel film",
)

# Mailbox commands
CMD_FEED = 1
CMD_STOP = 2
CMD_FREERUN = 3
CMD_RESEED = 4
CMD_ZERO = 5
CMD_PEEL = 6
CMD_SET_FLAGS = 7
CMD_ALL_OFF = 8

# Peel states
PEEL_OFF = 0
PEEL_RUN = 1
PEEL_POST = 2
PEEL_MANUAL = 3
PEEL_JAMMED = 4
PEEL_NAMES = ("off", "run", "post", "manual", "jammed")

# Flight recorder
TRACE_CAP = 256
TRACE_FMT = "<HhhhhhHH"
TRACE_SIZE = 16

# Status snapshot indices, as written by _feeder_motion.read_status()
S_STATE = 0
S_RESULT = 1
S_POS = 2
S_TARGET = 3
S_MOT_POS = 4
S_ENC_OK = 5
S_LAST_ERR = 6
S_VEL_TPS = 7
S_X_REF = 8
S_V_REF = 9
S_DRV_DUTY = 10
S_PEEL_DUTY = 11
S_PEEL_STATE = 12
S_DRV_MA = 13
S_PEEL_MA = 14
S_V10_MV = 15
S_VDC_MV = 16
S_TEMP_Q4 = 17
S_MOVES = 18
S_MAX_LOOP_US = 19
S_OVERRUNS = 20
S_HEART = 21
S_FILM_OK = 22
S_FILM_WARNS = 23
S_RUNNING = 24
S_TRACE_CNT = 25
STATUS_LEN = 26

# Control configuration in the order _feeder_motion.configure() reads it. Names and units are those
# of the C struct: *_d permille duty, *_tps ticks/s, *_tps2 ticks/s^2, *_mv mV, *_ma mA.
# Each speed profile i has a velocity (prof_v<i>) and acceleration (prof_a<i>) scale in permille.
MAX_PROFILES = 4
ENGINE_CONFIG_FIELDS = (
    "v_max_tps", "v_land_tps", "a_tps2", "d_tps2",
    "tol_ticks", "takeup_ticks", "settle_ticks", "settle_vel_tps",
    "stall_ms", "stall_eps", "timeout_ms",
    "ff_static_d", "ff_coulomb_d", "ff_kv", "ff_ka", "kp", "ki", "kv",
    "max_duty_d", "current_limit_ma", "drive_stall_ma", "drive_stall_ms",
    "nom_mv", "min_motor_mv", "vcomp_en", "idle_brake",
    "peel_en", "peel_torque", "peel_duty_d", "peel_min_d", "peel_max_d",
    "peel_tension_ma", "peel_fallback_ma", "peel_unloaded_min_ma", "peel_unloaded_max_ma",
    "peel_ff_kv", "peel_kp", "peel_ki", "peel_stall_ma", "peel_stall_ms", "peel_post_ms",
    "film_min_tension_ma", "film_check_ticks", "fault_on_missing_film",
    "mot_to_out_q10", "max_slip_ticks",
    "prof_v0", "prof_a0", "prof_v1", "prof_a1", "prof_v2", "prof_a2", "prof_v3", "prof_a3",
)
EngineConfig = namedtuple("EngineConfig", ENGINE_CONFIG_FIELDS)


def is_success(result):
    """True when a feed positioned the tape within tolerance (overshoot is absorbed by grid)."""
    return result == R_REACHED or result == R_OVERSHOT


def clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


def cdiv(a, b):
    """a / b for b > 0, truncated toward zero like C (Python's // rounds down)."""
    return a // b if a >= 0 else -(-a // b)


def peel_baseline_ma(unloaded_min_ma, unloaded_max_ma, duty_d):
    """Expected no-tension peel current at duty_d, from the 2-point unloaded calibration.
    0 when uncalibrated. Without a low-speed point, 70% of the full-speed current stands in."""
    if unloaded_max_ma <= 0:
        return 0
    lo = unloaded_min_ma if unloaded_min_ma > 0 else unloaded_max_ma * 7 // 10
    return lo + cdiv((unloaded_max_ma - lo) * duty_d, 1000)


def peel_target_ma(cfg, baseline_ma, max_ma):
    """Peel current setpoint: baseline plus tension, or the fixed fallback when uncalibrated.
    Always kept below the stall threshold and the hardware limit."""
    if cfg.peel_unloaded_max_ma > 0 and cfg.peel_tension_ma > 0:
        target = baseline_ma + cfg.peel_tension_ma
    else:
        target = cfg.peel_fallback_ma
    ceiling = max_ma
    stall = cfg.peel_stall_ma
    if stall > 0:
        ceiling = min(ceiling, stall - 25 if stall > 45 else max(20, stall - 5))
    return clamp(target, 20, max(20, ceiling))

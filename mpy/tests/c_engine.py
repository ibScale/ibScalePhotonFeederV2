# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
#
# Runs the real Core 1 control code from feeder_motion.c on the host.
#
# build() copies the engine (everything from the "// States" constants up to core1_main) into a
# shared library with stand-ins for the few Pico SDK registers it touches. The C is not modified,
# so tests compare against what actually runs on the board.

import ctypes
import re
import subprocess
from pathlib import Path

SOURCE = Path(__file__).resolve().parent.parent / "cmodules" / "feeder_motion" / "feeder_motion.c"

_ENGINE_START = "// States\n"
_ENGINE_END = "static void __no_inline_not_in_flash_func(core1_main)(void) {"

_PRELUDE = """
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#define __force_inline inline
#define __not_in_flash(group)
#define __no_inline_not_in_flash_func(name) name
typedef struct { volatile uint32_t fstat, txf[4], rxf[4]; } pio_hw_t;
static struct { struct { uint32_t cc; } slice[12]; } g_pwm;
#define pwm_hw (&g_pwm)
"""

_ADAPTER = """
static pio_hw_t g_enc_pio = { .fstat = 0x100 };

void host_init(int32_t loop_hz, int32_t max_ma) {
    memset(&g_fm, 0, sizeof(g_fm));
    g_fm.loop_hz = loop_hz;
    g_fm.half_top = 3000;
    g_fm.peel_slice = 1;
    g_fm.d_chan2 = g_fm.p_chan2 = 1;
    g_fm.enc_pio = &g_enc_pio;
    g_fm.enc_sign = g_fm.out_sign = 1;
    g_fm.max_ma = max_ma;
    // Full scale 4095 for all three makes ADC counts equal mA and mV.
    g_fm.imon_k10 = 40950;
    g_fm.v10_full_mv = g_fm.vdc_full_mv = 16380;
    g_fm.enc_ok = g_fm.last_film_ok = 1;
    g_fm.peel_warm_acc = 180000;
}

void host_command(int32_t cmd, int32_t a0, int32_t a1) {
    g_fm.cmd_code = cmd;
    g_fm.cmd_arg0 = a0;
    g_fm.cmd_arg1 = a1;
    g_fm.cmd_seq++;
}

void host_step(uint32_t now_us, int32_t encoder, int32_t drive_ma, int32_t peel_ma, int32_t v10_mv) {
    g_adc_dma_buf[0] = g_adc_dma_buf[3] = g_adc_dma_buf[6] = peel_ma;
    g_adc_dma_buf[1] = g_adc_dma_buf[4] = drive_ma;
    g_adc_dma_buf[2] = v10_mv / 4;
    g_fm.enc_cache = encoder;
    fm_sample_encoder_25khz(now_us);
    fm_step_5khz(now_us);
}

int32_t host_v10_mv(void) { return g_fm.v10_mv; }

void host_step_raw_adc(uint32_t now_us, uint16_t v10_raw, uint16_t vdc_raw, uint16_t temp_raw) {
    g_adc_dma_buf[2] = v10_raw;
    g_adc_dma_buf[5] = vdc_raw;
    g_adc_dma_buf[7] = temp_raw;
    fm_step_5khz(now_us);
}

int32_t host_v10_q4(void) { return g_fm.v10_q4; }
int32_t host_vdc_q4(void) { return g_fm.vdc_q4; }
int32_t host_temp_q4(void) { return g_fm.temp_q4; }
"""


def config_fields():
    """Names of the control config ints, in the order fm_configure() reads them."""
    body = SOURCE.read_text().split("static mp_obj_t fm_configure(", 1)[1].split("\n}\n", 1)[0]
    fields = {int(i): name for name, i in re.findall(r"g_fm\.(\w+) = mp_obj_get_int\(it\[(\d+)\]\);", body)}
    for name, first, stride in re.findall(r"g_fm\.(\w+)\[i\] = mp_obj_get_int\(it\[(\d+) \+ i \* (\d+)\]\);", body):
        for i in range(4):
            fields[int(first) + i * int(stride)] = "{}{}".format(name, i)
    assert sorted(fields) == list(range(len(fields)))
    return tuple(fields[i] for i in range(len(fields)))


def build(out_dir, compiler):
    """Compile the engine and return it as a ctypes library with host_* entry points."""
    text = SOURCE.read_text()
    engine = text[text.index(_ENGINE_START):text.index(_ENGINE_END)]
    engine = re.sub(r"__asm volatile \([^;]*\);", "", engine)
    fields = config_fields()
    configure = "void host_configure(const int32_t *v) {\n"
    for i, name in enumerate(fields):
        target = re.sub(r"^(prof_[va])(\d)$", r"\1[\2]", name)
        configure += "    g_fm.{} = v[{}];\n".format(target, i)
    configure += "}\n"
    getters = "".join(
        "int32_t get_{0}(void) {{ return (int32_t)g_fm.{0}; }}\n".format(name)
        for name in STATE_FIELDS
    )
    src = Path(out_dir) / "engine.c"
    lib = Path(out_dir) / "engine.so"
    src.write_text(_PRELUDE + engine + _ADAPTER + configure + getters)
    subprocess.run([compiler, "-O1", "-w", "-fwrapv", "-shared", "-fPIC", "-o", str(lib), str(src)], check=True)
    return ctypes.CDLL(str(lib))


# Engine state compared with the simulator after every step (same names on both sides).
STATE_FIELDS = (
    "state", "result", "pos", "target", "commanded", "last_err", "vel_tps", "x_ref", "v_ref",
    "a_ref", "i_acc", "duty_cap", "drive_duty", "settled_cnt", "moves", "peel_state", "peel_duty",
    "peel_acc", "peel_warm_acc", "peel_run_ticks", "peel_taut_ticks", "last_film_ok",
    "film_warn_count", "trace_count", "trace_stride",
)

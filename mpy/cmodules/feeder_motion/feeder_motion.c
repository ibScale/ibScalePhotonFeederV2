// SPDX-License-Identifier: GPL-3.0-only
// Copyright (C) 2026 ibScale
//
// feeder_motion.c - SRAM Core 1 5 kHz motion engine, center-aligned PWM-midpoint DMA ADC,
// cascaded trajectory + hybrid 1/dt velocity + feedforward/PID servo, coupled dual-axis peel
// tension controller, and 4 KB flight-recorder ring buffer for ibScalePhotonFeederV2 (RP2354A).
//
// Architecture and core separation:
//   - Core 0 runs MicroPython (RS-485 Photon, LittleFS, OTA, USB console). It owns hardware setup
//     and teardown, never steps the motors in normal operation, and communicates with Core 1 only
//     through four shared-SRAM paths in g_fm:
//       1) fm_configure(): writes the 54-int control/tuning block followed by a DMB barrier.
//       2) fm_init(): preserves that block, sets up PWM/DMA/ADC/encoder offsets, launches Core 1.
//       3) fm_send_cmd_wait(): lock-free single-slot mailbox using cmd_seq / ack_seq handshaking.
//       4) fm_read_status() / fm_read_adc() / fm_read_out_enc() / fm_get_trace(): DMB-ordered reads.
//   - Core 1 runs pure C in SRAM only. It wakes on PWM_IRQ_WRAP_1 (25 kHz / 40 us), drains the
//     PIO0 quadrature FIFO on every wrap, and executes fm_step_5khz() every wrap_div wraps (5 kHz).
//
// Real-time and zero-XIP guarantees on Core 1:
//   - Core 1 keeps PRIMASK=1 (cpsid i) and enables SEVONPEND in SCB->SCR. Rather than vectoring
//     through an ISR, __wfe() wakes directly on the pending PWM_IRQ_WRAP_1 edge with minimal jitter.
//   - All Core 1 code and constant tables live in SRAM (__no_inline_not_in_flash_func /
//     __not_in_flash). Helpers are static __force_inline so everything folds into two auditable
//     SRAM symbols: core1_main and fm_step_5khz.
//   - Avoided on Core 1 so GCC never emits calls or loads into Flash XIP (0x10xxxxxx):
//     floating-point math, 64-bit division, switch statements (which can emit jump tables in
//     rodata), and large struct copies (which can emit bl memcpy).
//   - Core 1 never registers multicore_lockout_victim_init(), keeping MicroPython core1_entry==NULL
//     so LittleFS and OTA flash erase/write operations on Core 0 never stall or lock out motion.

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "py/runtime.h"
#include "py/objarray.h"

#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "hardware/regs/dreq.h"
#include "hardware/regs/intctrl.h"
#include "hardware/regs/m33.h"
#include "hardware/structs/nvic.h"
#include "hardware/structs/scb.h"
#include "hardware/structs/timer.h"

#include "feeder_motion.h"

// States
#define FM_ST_IDLE      0
#define FM_ST_BACKOFF   1
#define FM_ST_APPROACH  2
#define FM_ST_SETTLE    3
#define FM_ST_FREERUN   4

// Results
#define FM_R_NONE           0
#define FM_R_REACHED        1
#define FM_R_OVERSHOT       2
#define FM_R_STALLED        3
#define FM_R_TIMEOUT        4
#define FM_R_OVERCURRENT    5
#define FM_R_STOPPED        6
#define FM_R_PEEL_JAM       7
#define FM_R_FAULT          8
#define FM_R_ENCODER_FAULT  9
#define FM_R_SLIP           10
#define FM_R_UNDERVOLTAGE   11
#define FM_R_PEEL_FILM      12

// Commands
#define FM_CMD_FEED     1
#define FM_CMD_STOP     2
#define FM_CMD_FREERUN  3
#define FM_CMD_RESEED   4
#define FM_CMD_ZERO      5
#define FM_CMD_PEEL      6
#define FM_CMD_SET_FLAGS 7
#define FM_CMD_ALL_OFF   8

// Peel states
#define FM_PEEL_OFF     0
#define FM_PEEL_RUN     1
#define FM_PEEL_POST    2
#define FM_PEEL_MANUAL  3
#define FM_PEEL_JAMMED  4

// Output encoder error codes
#define FM_ENC_ERR_NONE     0
#define FM_ENC_ERR_CRC      1
#define FM_ENC_ERR_FIELD    2
#define FM_ENC_ERR_TIMEOUT  3

#define FM_TRACE_CAP        256
#define FM_UV_DEBOUNCE_MS   20
#define FM_FILM_SPINUP_TICKS 150  // 30 ms @ 5 kHz
#define FM_FILM_MIN_TICKS   75    // 15 ms @ 5 kHz
#define FM_MAX_PROFILES     4

// 16-byte flight-recorder sample matching Python struct format "<HhhhhhHH".
// Aligned to 4 bytes (not packed) so the XIP-safe 2:1 compaction loop can safely alias g_trace as
// uint32_t* and copy 4 words per sample without triggering -Werror=address-of-packed-member.
typedef struct __attribute__((aligned(4))) {
    uint16_t t_ms;        // Elapsed ms since feed started (clamped at 65535)
    int16_t  pos_rel;     // Measured position relative to move start (ticks)
    int16_t  ref_rel;     // Trajectory reference position relative to move start (ticks)
    int16_t  vel_tps;     // Filtered hybrid 1/dt velocity estimate (ticks/s)
    int16_t  drive_duty;  // Commanded drive duty in permille (-1000..1000)
    int16_t  peel_duty;   // Commanded peel duty in permille (-1000..1000)
    uint16_t drive_ma;    // Midpoint DMA drive current (mA)
    uint16_t peel_ma;     // Midpoint DMA peel current (mA)
} fm_trace_sample_t;
_Static_assert(sizeof(fm_trace_sample_t) == 16, "fm_trace_sample_t must be 16 bytes");

typedef struct {
    // Hardware handles and scaling constants (written on Core 0 before Core 1 launch).
    uint32_t hw_init;
    uint32_t pwm_hz;            // Shared PWM carrier frequency (default 25 kHz)
    uint32_t loop_hz;           // Quantized control rate = pwm_hz / wrap_div (default 5 kHz)
    uint32_t wrap_div;          // PWM wraps per control tick (e.g. 25000 / 5000 = 5)
    uint32_t period_us;         // Control tick period in us (1e6 / loop_hz = 200 us)
    uint32_t half_top;          // Phase-correct PWM TOP value (clk_sys / (2 * pwm_hz))
    uint32_t drive_slice;       // PWM slice driving U2 (GP10/GP11 -> slice 5)
    uint32_t peel_slice;        // PWM slice driving U1 (GP12/GP13 -> slice 6)
    uint32_t trig_slice;        // Unused PWM slice shifted 180 deg to pace ADC DMA (slice 7)
    uint32_t drive_slice_mask;
    uint32_t d_pin1, d_pin2, d_chan1, d_chan2;
    uint32_t p_pin1, p_pin2, p_chan1, p_chan2;
    volatile int32_t d_inv, p_inv;
    int32_t  dma_recv;          // DMA channel: adc_hw->fifo -> g_adc_dma_buf[8]
    int32_t  dma_trig;          // DMA channel: g_adc_cs_cmds[8] -> adc_hw->cs
    pio_hw_t *enc_pio;
    uint32_t enc_sm;
    volatile int32_t enc_sign;
    uint32_t out_en;            // 1 when optional MT6701CT output encoder is active
    pio_hw_t *out_pio;
    uint32_t out_sm;
    volatile int32_t out_sign;
    uint32_t out_max_bad;
    uint32_t imon_k10;          // 10 * full-scale mA (keeps 12-bit math inside 32-bit unsigned)
    uint32_t v10_full_mv;       // Full-scale +10V rail reading at ADC 4095 (mV)
    uint32_t vdc_full_mv;       // Full-scale +24V rail reading at ADC 4095 (mV)
    int32_t  max_ma;            // Hard software ceiling below DRV8213 I_TRIP (mA)

    // Core 1 lifecycle flags
    volatile uint32_t core1_should_run;
    volatile uint32_t core1_active;

    // Lock-free single-slot mailbox (Core 0 -> Core 1).
    // Core 0 writes args/code, issues DMB, then bumps cmd_seq; Core 1 handles it on its next
    // 5 kHz tick, publishes state, issues DMB, and echoes seq into ack_seq.
    volatile uint32_t cmd_seq;
    volatile int32_t  cmd_code;
    volatile int32_t  cmd_arg0;
    volatile int32_t  cmd_arg1;
    volatile uint32_t ack_seq;
    uint32_t last_seq;

    // Runtime configuration block: [offsetof(v_max_tps) .. offsetof(enc_cache)) is preserved
    // verbatim across memset(&g_fm, 0) in fm_init() so configure() may run before init().
    // Units: *_d = permille duty (-1000..1000), *_tps = ticks/s, *_tps2 = ticks/s^2, *_mv = mV.
    int32_t v_max_tps;
    int32_t v_land_tps;
    int32_t a_tps2;
    int32_t d_tps2;
    int32_t tol_ticks;
    int32_t takeup_ticks;
    int32_t settle_ticks;
    int32_t settle_vel_tps;
    int32_t stall_ms;
    int32_t stall_eps;
    int32_t timeout_ms;
    int32_t ff_static_d;        // Breakaway static friction feedforward (permille)
    int32_t ff_coulomb_d;       // Running Coulomb friction feedforward (permille)
    int32_t ff_kv;              // Velocity feedforward: permille per 1000 ticks/s
    int32_t ff_ka;              // Acceleration feedforward: permille per 100k ticks/s^2
    int32_t kp;                 // Position P gain: permille per tick
    int32_t ki;                 // Position I gain: scaled >> 8 per 5 kHz tick
    int32_t kv;                 // Velocity damping gain: permille per 1000 ticks/s
    int32_t max_duty_d;
    int32_t current_limit_ma;   // Cycle-by-cycle current foldback limit (0 = disabled)
    int32_t drive_stall_ma;
    int32_t drive_stall_ms;
    int32_t nom_mv;             // Reference +10V rail for voltage compensation (9850 mV)
    int32_t min_motor_mv;       // Undervoltage interlock threshold (7500 mV, 0 = disabled)
    int32_t vcomp_en;
    int32_t idle_brake;
    int32_t peel_en;
    int32_t peel_torque;        // 1 = constant-tension current PI, 0 = fixed duty speed mode
    int32_t peel_duty_d;
    int32_t peel_min_d;
    int32_t peel_max_d;
    int32_t peel_tension_ma;    // Desired net tension above speed-matched unloaded baseline (mA)
    int32_t peel_fallback_ma;   // Absolute target when uncalibrated or tension_ma == 0 (mA)
    int32_t peel_unloaded_min_ma;
    int32_t peel_unloaded_max_ma;
    int32_t peel_ff_kv;         // Coupled drive-velocity feedforward into peel duty
    int32_t peel_kp;
    int32_t peel_ki;
    int32_t peel_stall_ma;
    int32_t peel_stall_ms;
    int32_t peel_post_ms;       // Tension hold time after a reached forward feed (ms)
    int32_t film_min_tension_ma;
    int32_t film_check_ticks;
    int32_t fault_on_missing_film;
    int32_t mot_to_out_q10;     // Expected output ticks per motor tick, Q10 fixed point (x1024)
    int32_t max_slip_ticks;
    int32_t prof_v[FM_MAX_PROFILES]; // Profile speed multipliers (permille: 1000 = 100%)
    int32_t prof_a[FM_MAX_PROFILES]; // Profile accel/decel multipliers (permille: 1000 = 100%)

    // Encoder & velocity state (Core 1 only; enc_cache marks the end of the preserved cfg block)
    int32_t enc_cache;
    int32_t mot_offset;
    int32_t out_offset;
    int32_t last_edge_pos;
    uint32_t last_edge_us;
    int32_t vel_tps;
    int32_t out_seeded;
    int32_t out_raw_angle;
    int32_t out_accum;
    int32_t out_mg;
    int32_t out_bad_streak;
    int32_t out_reads;
    int32_t out_crc_errs;
    int32_t out_field_errs;
    int32_t out_timeouts;
    int32_t out_last_err;
    int32_t out_pending_xfer;
    int32_t enc_ok;

    // ADC smoothed telemetry (Core 1 -> Core 0).
    // *_q4 holds 12-bit ADC counts shifted left by 4 bits for fractional IIR smoothing.
    volatile int32_t v10_q4;
    volatile int32_t vdc_q4;
    volatile int32_t temp_q4;
    volatile int32_t v10_mv;
    volatile int32_t vdc_mv;
    volatile int32_t drive_ma;
    volatile int32_t peel_ma;

    // Drive servo & trajectory state (Core 1)
    int32_t state;
    int32_t result;
    int32_t pos;
    int32_t mot_pos;
    int32_t target;
    int32_t commanded;
    int32_t move_start_ms;
    int32_t move_dist_ticks;
    int32_t seg_start_pos;
    int32_t seg_start_mot;
    int32_t seg_target;
    int32_t seg_vmax_tps;
    int32_t seg_dv_acc;
    int32_t seg_dv_dec;
    int32_t seg_a_tps2;
    int32_t seg_d_tps2;
    int32_t dx_ref_sub;         // Integrated reference distance in sub-ticks (ticks * loop_hz)
    int32_t total_sub;          // Segment length in sub-ticks (ticks * loop_hz, clamped < 2^31)
    int32_t v_ref;              // Instantaneous trajectory velocity reference (ticks/s)
    int32_t a_ref;              // Instantaneous trajectory acceleration reference (ticks/s^2)
    int32_t x_ref;              // Instantaneous trajectory position reference (ticks)
    int32_t i_acc;              // Drive position integrator, Q8 permille-ticks (>> 8 before output)
    int32_t duty_cap;           // Dynamic duty ceiling adjusted by cycle-by-cycle current foldback
    int32_t drive_duty;
    int32_t drive_cc_last;      // Last written PWM CC word (-1 forces refresh after polarity change)
    int32_t peel_duty;
    int32_t peel_cc_last;
    int32_t settled_cnt;
    int32_t progress_pos;
    uint32_t progress_ms;
    int32_t drive_over;
    uint32_t drive_over_ms;
    int32_t uv_active;
    uint32_t uv_ms;
    int32_t freerun_duty;
    int32_t last_err;
    int32_t moves;
    int32_t last_move_fwd;
    int32_t coast_hold;         // 1 after FM_CMD_ALL_OFF so idle_brake does not re-energize brake

    // Peel state (Core 1)
    int32_t peel_state;
    uint32_t peel_until_ms;
    int32_t peel_acc;
    int32_t peel_warm_acc;
    int32_t peel_manual_d;
    int32_t peel_over;
    uint32_t peel_over_ms;
    int32_t peel_run_ticks;
    int32_t peel_taut_ticks;
    int32_t peel_check_armed;
    volatile int32_t last_film_ok;
    volatile int32_t film_warn_count;

    // Timing & heartbeat
    uint32_t ms_now;            // Monotonic ms counter (wraps at 2^32, unlike timerawl / 1000)
    uint32_t ms_last_us;        // timerawl at the last ms_now update
    uint32_t ms_frac_us;        // Sub-millisecond remainder carried between steps
    uint32_t wrap_cnt;
    volatile uint32_t heart;
    volatile uint32_t max_loop_us;
    volatile uint32_t overruns;

    // Published snapshot (Core 1 -> Core 0)
    volatile int32_t pub_state;
    volatile int32_t pub_result;
    volatile int32_t pub_pos;
    volatile int32_t pub_target;
    volatile int32_t pub_mot_pos;
    volatile int32_t pub_enc_ok;
    volatile int32_t pub_last_err;
    volatile int32_t pub_vel_tps;
    volatile int32_t pub_x_ref;
    volatile int32_t pub_v_ref;
    volatile int32_t pub_drive_duty;
    volatile int32_t pub_peel_duty;
    volatile int32_t pub_peel_state;
    volatile int32_t pub_moves;

    // Flight recorder (4 KB = 256 x 16 B)
    volatile uint32_t trace_count;
    volatile uint32_t trace_stride;
    volatile uint32_t trace_tick;
    int32_t trace_origin_pos;
    uint32_t trace_start_ms;
    volatile uint32_t trace_seq;
} fm_engine_t;

// SRAM-resident buffers and constant tables (ZERO flash references from Core 1)
static fm_engine_t g_fm;
static uint32_t g_core1_stack[1024] __attribute__((aligned(8)));
static fm_trace_sample_t g_trace[FM_TRACE_CAP] __attribute__((aligned(4)));
static uint32_t g_adc_cs_cmds[8] __attribute__((aligned(32)));
static volatile uint16_t g_adc_dma_buf[8] __attribute__((aligned(16)));

static const uint8_t __not_in_flash("feeder_motion") g_crc6_tab[64] = {
    0x00, 0x03, 0x06, 0x05, 0x0C, 0x0F, 0x0A, 0x09,
    0x18, 0x1B, 0x1E, 0x1D, 0x14, 0x17, 0x12, 0x11,
    0x30, 0x33, 0x36, 0x35, 0x3C, 0x3F, 0x3A, 0x39,
    0x28, 0x2B, 0x2E, 0x2D, 0x24, 0x27, 0x22, 0x21,
    0x23, 0x20, 0x25, 0x26, 0x2F, 0x2C, 0x29, 0x2A,
    0x3B, 0x38, 0x3D, 0x3E, 0x37, 0x34, 0x31, 0x32,
    0x13, 0x10, 0x15, 0x16, 0x1F, 0x1C, 0x19, 0x1A,
    0x0B, 0x08, 0x0D, 0x0E, 0x07, 0x04, 0x01, 0x02,
};

// ------------------------------------------------------------------ SRAM Core 1 helpers

static __force_inline int32_t fm_clamp(int32_t v, int32_t lo, int32_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

// Integer floor(sqrt(n)) via Newton-Raphson with a power-of-two bit-length seed.
// Avoids libm float sqrt() (Flash XIP) and converges in <= 5 hardware 32-bit UDIV iterations.
static __force_inline uint32_t fm_isqrt32(uint32_t n) {
    if (n == 0u) return 0u;
    // Bit-length seed converges in <= 5 iterations with native 32-bit UDIV
    uint32_t s = 1u;
    uint32_t t = n;
    while (t > 3u) {
        t >>= 2;
        s <<= 1;
    }
    uint32_t x = s << 1;
    uint32_t y = (x + n / x) >> 1;
    while (y < x) {
        x = y;
        y = (x + n / x) >> 1;
    }
    return x;
}

static __force_inline uint32_t fm_crc6(uint32_t data18) {
    uint32_t c = g_crc6_tab[(data18 >> 12) & 0x3Fu];
    c = g_crc6_tab[c ^ ((data18 >> 6) & 0x3Fu)];
    return g_crc6_tab[c ^ (data18 & 0x3Fu)];
}

// Slow-decay (drive/brake) phase-correct PWM writer for DRV8213 H-bridges:
//   mode 0 = coast (IN1=0, IN2=0 -> Hi-Z, DRV8213 sleeps after ~1 ms)
//   mode 1 = brake (IN1=1, IN2=1 -> both low-side FETs on, dynamic electric brake)
//   mode 2 = drive (one input held at top+1 = 100%, the other switches at cc_sw)
// Keeping both low-side FETs conducting during the off-time preserves continuous low-side
// recirculation current through the DRV8213 IPROPI mirror, enabling clean midpoint ADC sampling.
static __force_inline void fm_pwm_write(
    uint32_t slice, uint32_t chan1, uint32_t chan2, int32_t inv,
    int32_t mode, int32_t duty, int32_t *cc_last
) {
    uint32_t top = g_fm.half_top;
    uint32_t c1 = 0u, c2 = 0u;
    if (mode == 0) {
        c1 = 0u;
        c2 = 0u;
    } else if (mode == 1 || duty == 0) {
        c1 = top + 1u;
        c2 = top + 1u;
    } else {
        int32_t d = fm_clamp(duty, -1000, 1000);
        if (inv) d = -d;
        int32_t mag = (d >= 0) ? d : -d;
        uint32_t cc_sw = (mag >= 1000) ? 0u : (top - ((uint32_t)mag * top) / 1000u);
        if (d >= 0) {
            c1 = top + 1u;
            c2 = cc_sw;
        } else {
            c1 = cc_sw;
            c2 = top + 1u;
        }
    }
    uint32_t cc_a = (chan1 == 0u) ? c1 : c2;
    uint32_t cc_b = (chan1 == 0u) ? c2 : c1;
    uint32_t packed = ((cc_b & 0xFFFFu) << 16) | (cc_a & 0xFFFFu);
    if ((int32_t)packed != *cc_last) {
        *cc_last = (int32_t)packed;
        pwm_hw->slice[slice].cc = packed;
    }
}

static __force_inline void fm_drive_set(int32_t duty) {
    int32_t d = fm_clamp(duty, -1000, 1000);
    g_fm.drive_duty = d;
    fm_pwm_write(g_fm.drive_slice, g_fm.d_chan1, g_fm.d_chan2, g_fm.d_inv,
                 (d == 0) ? 1 : 2, d, &g_fm.drive_cc_last);
}

static __force_inline void fm_drive_brake(void) {
    g_fm.drive_duty = 0;
    fm_pwm_write(g_fm.drive_slice, g_fm.d_chan1, g_fm.d_chan2, g_fm.d_inv,
                 1, 0, &g_fm.drive_cc_last);
}

static __force_inline void fm_drive_coast(void) {
    g_fm.drive_duty = 0;
    fm_pwm_write(g_fm.drive_slice, g_fm.d_chan1, g_fm.d_chan2, g_fm.d_inv,
                 0, 0, &g_fm.drive_cc_last);
}

static __force_inline void fm_peel_set(int32_t duty) {
    int32_t d = fm_clamp(duty, -1000, 1000);
    g_fm.peel_duty = d;
    fm_pwm_write(g_fm.peel_slice, g_fm.p_chan1, g_fm.p_chan2, g_fm.p_inv,
                 (d == 0) ? 0 : 2, d, &g_fm.peel_cc_last);
}

static __force_inline void fm_peel_coast(void) {
    g_fm.peel_duty = 0;
    fm_pwm_write(g_fm.peel_slice, g_fm.p_chan1, g_fm.p_chan2, g_fm.p_inv,
                 0, 0, &g_fm.peel_cc_last);
}

static __force_inline void fm_all_off_sram(void) {
    fm_drive_coast();
    fm_peel_coast();
}

static __force_inline int32_t fm_scale_vcomp(int32_t duty) {
    if (duty == 0 || !g_fm.vcomp_en) return duty;
    int32_t mv = g_fm.v10_mv;
    if (mv < 3500 || mv > 15000) return duty;
    int32_t s = (duty * g_fm.nom_mv) / mv;
    return fm_clamp(s, -1000, 1000);
}

static __force_inline int32_t fm_resolve_peel_target(int32_t i_base) {
    int32_t raw = (g_fm.peel_unloaded_max_ma > 0 && g_fm.peel_tension_ma > 0)
        ? (i_base + g_fm.peel_tension_ma)
        : g_fm.peel_fallback_ma;
    int32_t ceiling = g_fm.max_ma;
    int32_t st = g_fm.peel_stall_ma;
    if (st > 0) {
        int32_t safe = (st > 45) ? (st - 25) : ((st - 5 > 20) ? (st - 5) : 20);
        if (safe < ceiling) ceiling = safe;
    }
    if (ceiling < 20) ceiling = 20;
    return fm_clamp(raw, 20, ceiling);
}

// 25 kHz (40 us) non-blocking PIO0 quadrature FIFO drain and hybrid 1/dt velocity estimator.
// Edges are only noticed at these samples, up to 40 us late. Each estimate therefore spans at least
// VEL_WINDOW_US between two noticed edges: timing single edges at cruise (about 59 us apart) would
// read about 14 % high, because the average of 1/dt is larger than 1/average dt. At low speed edges
// are further apart than the window, so every edge still gives an estimate.
#define VEL_WINDOW_US 180u

static __force_inline void fm_sample_encoder_25khz(uint32_t now_us) {
    pio_hw_t *pio = g_fm.enc_pio;
    if (pio == NULL) return;
    uint32_t empty_mask = 0x100u << g_fm.enc_sm;
    int32_t v = g_fm.enc_cache;
    while (!(pio->fstat & empty_mask)) {
        v = (int32_t)pio->rxf[g_fm.enc_sm];
        g_fm.enc_cache = v;
    }
    int32_t signed_pos = (g_fm.enc_sign >= 0) ? v : -v;
    int32_t dp = signed_pos - g_fm.last_edge_pos;
    uint32_t dt_us = now_us - g_fm.last_edge_us;
    if (dp != 0 && dt_us >= VEL_WINDOW_US) {
        if (dt_us < 250000u && dp > -1000 && dp < 1000) {
            int32_t inst_v = (dp * 1000000) / (int32_t)dt_us;
            g_fm.vel_tps += (inst_v - g_fm.vel_tps) >> 2;
        }
        g_fm.last_edge_pos = signed_pos;
        g_fm.last_edge_us = now_us;
    }
}

// Pipelined 2-tick reader for the optional MT6701CT magnetic output encoder (PIO2 24-bit SSI).
// Each 5 kHz call collects the frame started 200 us earlier (takes ~12 us on the wire), validates
// CRC-6 (x^6 + x + 1) and magnet-field flags, unwraps the 14-bit angle across +/-8192 half-turns,
// and immediately kicks off the next SSI frame so Core 1 never stalls waiting on serial I/O.
static __force_inline void fm_poll_out_encoder(void) {
    if (!g_fm.out_en || g_fm.out_pio == NULL) {
        g_fm.enc_ok = 1;
        return;
    }
    pio_hw_t *pio = g_fm.out_pio;
    uint32_t sm = g_fm.out_sm;
    uint32_t rx_empty = 0x100u << sm;
    if (g_fm.out_pending_xfer) {
        g_fm.out_pending_xfer = 0;
        g_fm.out_reads++;
        if (pio->fstat & rx_empty) {
            g_fm.out_timeouts++;
            g_fm.out_bad_streak++;
            g_fm.out_last_err = FM_ENC_ERR_TIMEOUT;
        } else {
            uint32_t frame = pio->rxf[sm] & 0xFFFFFFu;
            while (!(pio->fstat & rx_empty)) {
                frame = pio->rxf[sm] & 0xFFFFFFu;
            }
            uint32_t d18 = (frame >> 6) & 0x3FFFFu;
            uint32_t angle = d18 >> 4;
            uint32_t mg = d18 & 0x0Fu;
            g_fm.out_mg = (int32_t)mg;
            if (fm_crc6(d18) != (frame & 0x3Fu)) {
                g_fm.out_crc_errs++;
                g_fm.out_bad_streak++;
                g_fm.out_last_err = FM_ENC_ERR_CRC;
            } else if (((mg & 3u) != 0u) || ((mg & 8u) != 0u)) {
                g_fm.out_field_errs++;
                g_fm.out_bad_streak++;
                g_fm.out_last_err = FM_ENC_ERR_FIELD;
            } else {
                if (!g_fm.out_seeded) {
                    g_fm.out_seeded = 1;
                    g_fm.out_raw_angle = (int32_t)angle;
                    g_fm.out_accum = 0;
                } else {
                    int32_t delta = (int32_t)angle - g_fm.out_raw_angle;
                    if (delta > 8192) delta -= 16384;
                    else if (delta < -8192) delta += 16384;
                    g_fm.out_raw_angle = (int32_t)angle;
                    g_fm.out_accum += delta;
                }
                g_fm.out_bad_streak = 0;
                g_fm.out_last_err = FM_ENC_ERR_NONE;
            }
        }
        g_fm.enc_ok = (g_fm.out_bad_streak < (int32_t)g_fm.out_max_bad && g_fm.out_seeded) ? 1 : 0;
    }
    // Kick next 24-bit SSI frame (finishes in ~12 us, read 200 us later)
    pio->txf[sm] = 1u;
    g_fm.out_pending_xfer = 1;
}

// Reset trajectory generator and servo state for a single unidirectional segment.
// Backlash-compensated reverse moves execute a BACKOFF segment past target followed by a forward
// APPROACH segment, so the final landing always loads the same gear tooth flank.
static __force_inline void fm_begin_segment(int32_t target, int32_t pos, int32_t vmax, int32_t a_tps2, int32_t d_tps2) {
    g_fm.seg_start_pos = pos;
    g_fm.seg_start_mot = g_fm.mot_pos;
    g_fm.seg_target = target;
    int32_t dist = target - pos;
    if (dist < 0) dist = -dist;
    // Clamp distance so dist * loop_hz fits comfortably inside signed int32_t sub-tick math.
    int32_t max_dist = (int32_t)(0x70000000u / g_fm.loop_hz);
    if (dist > max_dist) dist = max_dist;
    g_fm.total_sub = dist * (int32_t)g_fm.loop_hz;
    g_fm.dx_ref_sub = 0;
    g_fm.v_ref = 0;
    g_fm.a_ref = 0;
    g_fm.x_ref = pos;
    g_fm.seg_vmax_tps = vmax;
    g_fm.seg_a_tps2 = a_tps2;
    g_fm.seg_d_tps2 = d_tps2;
    int32_t dv_a = a_tps2 / (int32_t)g_fm.loop_hz;
    int32_t dv_d = d_tps2 / (int32_t)g_fm.loop_hz;
    g_fm.seg_dv_acc = (dv_a > 0) ? dv_a : 1;
    g_fm.seg_dv_dec = (dv_d > 0) ? dv_d : 1;
    g_fm.i_acc = 0;
    g_fm.duty_cap = g_fm.max_duty_d;
    g_fm.settled_cnt = 0;
}

static __force_inline void fm_peel_stop_sram(void) {
    if (g_fm.peel_state != FM_PEEL_JAMMED) {
        g_fm.peel_state = FM_PEEL_OFF;
    }
    fm_peel_coast();
}

static __force_inline void fm_peel_start_sram(uint32_t now_ms, int32_t state) {
    if (g_fm.peel_state == FM_PEEL_JAMMED && state != FM_PEEL_MANUAL) {
        g_fm.peel_state = FM_PEEL_OFF;
    }
    g_fm.peel_state = state;
    g_fm.peel_over = 0;
    g_fm.peel_run_ticks = 0;
    g_fm.peel_taut_ticks = 0;
    g_fm.peel_over_ms = now_ms;
    if (g_fm.peel_torque) {
        int32_t w = fm_clamp(g_fm.peel_warm_acc, -200000, (g_fm.peel_max_d - g_fm.peel_min_d) * 1000);
        g_fm.peel_acc = w;
    } else {
        g_fm.peel_acc = 0;
    }
}

static __force_inline void fm_finish_film_check(void) {
    if (!g_fm.peel_check_armed) return;
    g_fm.peel_check_armed = 0;
    if (g_fm.peel_unloaded_max_ma > 0 && g_fm.peel_torque) {
        if (g_fm.peel_taut_ticks < FM_FILM_MIN_TICKS) {
            g_fm.last_film_ok = 0;
            g_fm.film_warn_count++;
            if (g_fm.fault_on_missing_film &&
                (g_fm.result == FM_R_REACHED || g_fm.result == FM_R_OVERSHOT)) {
                g_fm.result = FM_R_PEEL_FILM;
            }
        } else {
            g_fm.last_film_ok = 1;
        }
    } else {
        g_fm.last_film_ok = 1;
    }
}

// Finalize the drive segment: brake immediately, update the peel PI warm-start average, and
// decide whether to hold cover-film tension during PEEL_POST.
// If enough ticks elapsed to evaluate missing-film detection already, finalize it here *before*
// state transitions to FM_ST_IDLE so Core 0 observes FM_R_PEEL_FILM immediately instead of after
// the 200 ms post-feed hold window.
static __force_inline void fm_move_done(uint32_t now_ms) {
    fm_drive_brake();
    if (g_fm.peel_state == FM_PEEL_RUN) {
        int32_t res = g_fm.result;
        int32_t ok = (res == FM_R_REACHED || res == FM_R_OVERSHOT);
        if (ok && g_fm.peel_torque) {
            int32_t hi_w = 350000;
            int32_t lim_w = (g_fm.peel_max_d - g_fm.peel_min_d) * 1000;
            if (hi_w > lim_w) hi_w = lim_w;
            int32_t w = fm_clamp(g_fm.peel_acc, 0, hi_w);
            g_fm.peel_warm_acc = (g_fm.peel_warm_acc + w) >> 1;
        }
        if (ok && g_fm.peel_post_ms > 0) {
            if (g_fm.peel_check_armed &&
                (g_fm.peel_taut_ticks >= FM_FILM_MIN_TICKS ||
                 g_fm.peel_run_ticks >= (FM_FILM_SPINUP_TICKS + FM_FILM_MIN_TICKS))) {
                fm_finish_film_check();
                ok = (g_fm.result == FM_R_REACHED || g_fm.result == FM_R_OVERSHOT);
            }
            if (ok) {
                g_fm.peel_state = FM_PEEL_POST;
                g_fm.peel_until_ms = now_ms + (uint32_t)g_fm.peel_post_ms;
            } else {
                fm_peel_stop_sram();
            }
        } else {
            fm_finish_film_check();
            fm_peel_stop_sram();
        }
    }
}

static __force_inline void fm_trace_reset(uint32_t now_ms, int32_t origin_pos) {
    uint32_t stride = g_fm.loop_hz / 1000u;
    if (stride == 0u) stride = 1u;
    g_fm.trace_seq++;
    __asm volatile ("dmb" ::: "memory");
    g_fm.trace_count = 0u;
    g_fm.trace_stride = stride;
    g_fm.trace_tick = stride - 1u;
    g_fm.trace_origin_pos = origin_pos;
    g_fm.trace_start_ms = now_ms;
    __asm volatile ("dmb" ::: "memory");
    g_fm.trace_seq++;
}

// Append one 16-byte sample while drive is active. When all 256 slots fill (e.g. moves
// longer than 256 ms at 1 kHz), compact in place 2:1 (keep even samples) and double trace_stride
// so the entire move stays captured in the fixed 4 KB SRAM buffer without stopping capture.
static __force_inline void fm_trace_record(uint32_t now_ms) {
    if (g_fm.state == FM_ST_IDLE) return;
    uint32_t tick = g_fm.trace_tick + 1u;
    if (tick < g_fm.trace_stride) {
        g_fm.trace_tick = tick;
        return;
    }
    g_fm.trace_tick = 0u;
    g_fm.trace_seq++;
    __asm volatile ("dmb" ::: "memory");
    uint32_t cnt = g_fm.trace_count;
    if (cnt >= FM_TRACE_CAP) {
        // Explicit 4-word copy loop so GCC never emits bl memcpy into Flash XIP
        uint32_t *base = (uint32_t *)g_trace;
        for (uint32_t i = 0; i < (FM_TRACE_CAP / 2u); i++) {
            uint32_t dst = i << 2;
            uint32_t src = i << 3;
            base[dst + 0u] = base[src + 0u];
            base[dst + 1u] = base[src + 1u];
            base[dst + 2u] = base[src + 2u];
            base[dst + 3u] = base[src + 3u];
        }
        cnt = FM_TRACE_CAP / 2u;
        g_fm.trace_stride <<= 1;
    }
    uint32_t t_ms = now_ms - g_fm.trace_start_ms;
    if (t_ms > 65535u) t_ms = 65535u;
    g_trace[cnt].t_ms = (uint16_t)t_ms;
    g_trace[cnt].pos_rel = (int16_t)fm_clamp(g_fm.pos - g_fm.trace_origin_pos, -32768, 32767);
    g_trace[cnt].ref_rel = (int16_t)fm_clamp(g_fm.x_ref - g_fm.trace_origin_pos, -32768, 32767);
    g_trace[cnt].vel_tps = (int16_t)fm_clamp(g_fm.vel_tps, -32768, 32767);
    g_trace[cnt].drive_duty = (int16_t)fm_clamp(g_fm.drive_duty, -1000, 1000);
    g_trace[cnt].peel_duty = (int16_t)fm_clamp(g_fm.peel_duty, -1000, 1000);
    g_trace[cnt].drive_ma = (uint16_t)fm_clamp(g_fm.drive_ma, 0, 65535);
    g_trace[cnt].peel_ma = (uint16_t)fm_clamp(g_fm.peel_ma, 0, 65535);
    g_fm.trace_count = cnt + 1u;
    __asm volatile ("dmb" ::: "memory");
    g_fm.trace_seq++;
}

// Execute one Core 0 mailbox command atomically inside Core 1's 5 kHz loop.
// Written as if/else-if rather than switch so GCC never emits a jump table in Flash XIP rodata.
static __force_inline void fm_handle_cmd(int32_t cmd, int32_t a0, int32_t a1, uint32_t now_ms) {
    int32_t pos = g_fm.pos;
    if (cmd == FM_CMD_FEED) {
        g_fm.coast_hold = 0;
        int32_t prof = (a1 >= 0 && a1 < FM_MAX_PROFILES) ? a1 : 0;
        int32_t v_sc = g_fm.prof_v[prof];
        int32_t a_sc = g_fm.prof_a[prof];
        int32_t vmax = (g_fm.v_max_tps * v_sc) / 1000;
        if (vmax < g_fm.v_land_tps) vmax = g_fm.v_land_tps;
        int32_t atps = (g_fm.a_tps2 * a_sc) / 1000;
        int32_t dtps = (g_fm.d_tps2 * a_sc) / 1000;
        if (atps < 1000) atps = 1000;
        if (dtps < 1000) dtps = 1000;
        g_fm.commanded += a0;
        g_fm.target = g_fm.commanded;
        g_fm.result = FM_R_NONE;
        g_fm.move_start_ms = (int32_t)now_ms;
        g_fm.move_dist_ticks = (a0 >= 0) ? a0 : -a0;
        g_fm.progress_pos = pos;
        g_fm.progress_ms = now_ms;
        g_fm.drive_over = 0;
        g_fm.last_move_fwd = (a0 > 0 && g_fm.target > pos) ? 1 : 0;
        g_fm.moves++;
        fm_trace_reset(now_ms, pos);
        if (g_fm.target < pos - g_fm.tol_ticks) {
            g_fm.state = FM_ST_BACKOFF;
            fm_begin_segment(g_fm.target - g_fm.takeup_ticks, pos, vmax, atps, dtps);
        } else {
            g_fm.state = FM_ST_APPROACH;
            fm_begin_segment(g_fm.target, pos, vmax, atps, dtps);
        }
        if (g_fm.last_move_fwd && g_fm.peel_en && g_fm.peel_state != FM_PEEL_MANUAL) {
            g_fm.peel_check_armed = (g_fm.move_dist_ticks >= g_fm.film_check_ticks) ? 1 : 0;
            fm_peel_start_sram(now_ms, FM_PEEL_RUN);
        } else if (g_fm.peel_state == FM_PEEL_RUN || g_fm.peel_state == FM_PEEL_POST) {
            g_fm.peel_check_armed = 0;
            fm_peel_stop_sram();
        }
    } else if (cmd == FM_CMD_STOP) {
        g_fm.coast_hold = 0;
        if (g_fm.state != FM_ST_IDLE) g_fm.result = FM_R_STOPPED;
        g_fm.state = FM_ST_IDLE;
        g_fm.peel_check_armed = 0;
        fm_peel_stop_sram();
        fm_drive_brake();
    } else if (cmd == FM_CMD_FREERUN) {
        g_fm.coast_hold = 0;
        g_fm.result = FM_R_NONE;
        g_fm.freerun_duty = fm_clamp(a0, -1000, 1000);
        g_fm.move_start_ms = (int32_t)now_ms;
        g_fm.progress_pos = pos;
        g_fm.progress_ms = now_ms;
        g_fm.drive_over = 0;
        g_fm.state = FM_ST_FREERUN;
        g_fm.peel_check_armed = 0;
        if (a0 > 0 && g_fm.peel_en && g_fm.peel_state != FM_PEEL_MANUAL) {
            fm_peel_start_sram(now_ms, FM_PEEL_RUN);
        } else if (g_fm.peel_state == FM_PEEL_RUN || g_fm.peel_state == FM_PEEL_POST) {
            fm_peel_stop_sram();
        }
    } else if (cmd == FM_CMD_RESEED) {
        g_fm.commanded = pos;
        g_fm.target = pos;
    } else if (cmd == FM_CMD_ZERO) {
        g_fm.mot_offset += g_fm.mot_pos;
        g_fm.out_offset += g_fm.pos;
        g_fm.pos = 0;
        g_fm.mot_pos = 0;
        g_fm.commanded = 0;
        g_fm.target = 0;
        g_fm.x_ref = 0;
    } else if (cmd == FM_CMD_PEEL) {
        g_fm.coast_hold = 0;
        g_fm.peel_check_armed = 0;
        if (a0) {
            g_fm.peel_manual_d = fm_clamp(a1, -1000, 1000);
            fm_peel_start_sram(now_ms, FM_PEEL_MANUAL);
        } else {
            fm_peel_stop_sram();
        }
    } else if (cmd == FM_CMD_SET_FLAGS) {
        // Atomically apply motor invert bits and encoder sign bits on Core 1.
        // Force PWM CC rewrite (-1) and re-anchor encoder offsets when signs flip so reported
        // position does not jump and vel_tps does not spike on the next 25 kHz sample.
        g_fm.d_inv = (a0 & 1) ? 1 : 0;
        g_fm.p_inv = (a0 & 2) ? 1 : 0;
        g_fm.drive_cc_last = -1;
        g_fm.peel_cc_last = -1;
        int32_t new_es = (a0 & 4) ? -1 : 1;
        if (new_es != g_fm.enc_sign) {
            g_fm.enc_sign = new_es;
            int32_t sp = (new_es >= 0) ? g_fm.enc_cache : -g_fm.enc_cache;
            g_fm.mot_offset = sp - g_fm.mot_pos;
            g_fm.last_edge_pos = sp;
            g_fm.vel_tps = 0;
        }
        int32_t new_os = (a0 & 8) ? -1 : 1;
        if (new_os != g_fm.out_sign) {
            g_fm.out_sign = new_os;
            int32_t ro = (new_os >= 0) ? g_fm.out_accum : -g_fm.out_accum;
            g_fm.out_offset = ro - g_fm.pos;
        }
    } else if (cmd == FM_CMD_ALL_OFF) {
        // Latch coast_hold=1 so idle_brake does not re-enable low-side braking on subsequent ticks.
        if (g_fm.state != FM_ST_IDLE) g_fm.result = FM_R_STOPPED;
        g_fm.state = FM_ST_IDLE;
        g_fm.coast_hold = 1;
        g_fm.peel_check_armed = 0;
        g_fm.peel_state = FM_PEEL_OFF;
        fm_all_off_sram();
    }
}

// Advance the monotonic ms clock from the 32-bit us timer. now_us / 1000 alone tops out at
// 4294967 and jumps back to 0 every 71.6 min, which breaks every (int32_t)(now_ms - t) deadline
// spanning the wrap (move timeout, UV debounce, peel post-hold). Accumulating deltas keeps ms_now
// wrapping at 2^32, where the signed-difference comparisons stay valid. 32-bit UDIV is native.
static __force_inline uint32_t fm_tick_ms(uint32_t now_us) {
    uint32_t d_us = (now_us - g_fm.ms_last_us) + g_fm.ms_frac_us;
    g_fm.ms_last_us = now_us;
    uint32_t whole = d_us / 1000u;
    g_fm.ms_frac_us = d_us - whole * 1000u;
    g_fm.ms_now += whole;
    return g_fm.ms_now;
}

static void __no_inline_not_in_flash_func(fm_step_5khz)(uint32_t now_us) {
    uint32_t now_ms = fm_tick_ms(now_us);
    g_fm.heart = (g_fm.heart + 1u) & 0x0FFFFFFFu;

    // 1. Convert latest midpoint-sampled DMA ADC ring buffer (zero contention with Core 0).
    //    8-slot schedule: [0:PEEL, 1:DRV, 2:10V, 3:PEEL, 4:DRV, 5:VDC, 6:PEEL, 7:TEMP].
    //    Divisors convert summed 12-bit counts using imon_k10 = 10 * full_scale_mA:
    //      3 peel samples  -> 3 * 4095 * 10 = 122850
    //      2 drive samples -> 2 * 4095 * 10 =  81900
    uint32_t rp = (uint32_t)g_adc_dma_buf[0] + (uint32_t)g_adc_dma_buf[3] + (uint32_t)g_adc_dma_buf[6];
    uint32_t rd = (uint32_t)g_adc_dma_buf[1] + (uint32_t)g_adc_dma_buf[4];
    int32_t peel_ma = (int32_t)((rp * g_fm.imon_k10) / 122850u);
    int32_t drive_ma = (int32_t)((rd * g_fm.imon_k10) / 81900u);
    g_fm.peel_ma = peel_ma;
    g_fm.drive_ma = drive_ma;

    int32_t s_v10 = ((int32_t)g_adc_dma_buf[2]) << 4;
    int32_t s_vdc = ((int32_t)g_adc_dma_buf[5]) << 4;
    int32_t s_tmp = ((int32_t)g_adc_dma_buf[7]) << 4;
    if (g_fm.v10_q4 == 0 && s_v10 > 0) {
        g_fm.v10_q4 = s_v10;
    } else {
        g_fm.v10_q4 += (s_v10 - g_fm.v10_q4) >> 2;
    }
    if (g_fm.vdc_q4 == 0 && s_vdc > 0) {
        g_fm.vdc_q4 = s_vdc;
    } else {
        g_fm.vdc_q4 += (s_vdc - g_fm.vdc_q4) >> 2;
    }
    if (g_fm.temp_q4 == 0 && s_tmp > 0) {
        g_fm.temp_q4 = s_tmp;
    } else {
        g_fm.temp_q4 += (s_tmp - g_fm.temp_q4) >> 2;
    }
    g_fm.v10_mv = (int32_t)(((uint32_t)(g_fm.v10_q4 >> 4) * g_fm.v10_full_mv) / 4095u);
    g_fm.vdc_mv = (int32_t)(((uint32_t)(g_fm.vdc_q4 >> 4) * g_fm.vdc_full_mv) / 4095u);

    // 2. Decay hybrid 1/dt velocity estimate when no encoder edge arrives for > 1.5 ms.
    //    Clamping |vel| to 1 / idle_us guarantees the estimate tracks deceleration toward zero even
    //    before the next edge arrives, avoiding stale speed feedback during stall or stop.
    uint32_t idle_us = now_us - g_fm.last_edge_us;
    if (idle_us > 1500u && g_fm.vel_tps != 0) {
        int32_t bound = (idle_us > 250000u) ? 0 : (int32_t)(1000000u / idle_us);
        if (g_fm.vel_tps > bound) g_fm.vel_tps = (bound > 35) ? bound : 0;
        else if (g_fm.vel_tps < -bound) g_fm.vel_tps = (bound > 35) ? -bound : 0;
    }

    // 3. Update active position (and optional MT6701CT output encoder)
    int32_t raw_mot = (g_fm.enc_sign >= 0) ? g_fm.enc_cache : -g_fm.enc_cache;
    g_fm.mot_pos = raw_mot - g_fm.mot_offset;
    fm_poll_out_encoder();
    if (g_fm.out_en) {
        int32_t raw_out = (g_fm.out_sign >= 0) ? g_fm.out_accum : -g_fm.out_accum;
        g_fm.pos = raw_out - g_fm.out_offset;
    } else {
        g_fm.pos = g_fm.mot_pos;
    }

    // 4. Handle pending Core 0 mailbox command
    uint32_t seq = g_fm.cmd_seq;
    if (seq != g_fm.last_seq) {
        g_fm.last_seq = seq;
        fm_handle_cmd(g_fm.cmd_code, g_fm.cmd_arg0, g_fm.cmd_arg1, now_ms);
        g_fm.pub_state = g_fm.state;
        g_fm.pub_result = g_fm.result;
        g_fm.pub_target = g_fm.commanded;
        g_fm.pub_peel_state = g_fm.peel_state;
        __asm volatile ("dmb" ::: "memory");
        g_fm.ack_seq = seq;
    }

    // 5. Motor undervoltage interlock
    int32_t was_active = (g_fm.state != FM_ST_IDLE);
    int32_t peel_active = (g_fm.peel_state == FM_PEEL_RUN ||
                           g_fm.peel_state == FM_PEEL_POST ||
                           g_fm.peel_state == FM_PEEL_MANUAL);
    if (g_fm.min_motor_mv > 0 && (was_active || peel_active)) {
        if (g_fm.v10_mv < g_fm.min_motor_mv) {
            if (!g_fm.uv_active) {
                g_fm.uv_active = 1;
                g_fm.uv_ms = now_ms;
            } else if ((int32_t)(now_ms - g_fm.uv_ms) >= FM_UV_DEBOUNCE_MS) {
                if (was_active && g_fm.state != FM_ST_FREERUN) {
                    g_fm.last_err = g_fm.pos - g_fm.target;
                }
                g_fm.state = FM_ST_IDLE;
                g_fm.result = FM_R_UNDERVOLTAGE;
                g_fm.peel_check_armed = 0;
                g_fm.uv_active = 0;
                fm_peel_stop_sram();
                fm_all_off_sram();
                goto publish;
            }
        } else {
            g_fm.uv_active = 0;
        }
    } else {
        g_fm.uv_active = 0;
    }

    // 6. Output encoder fault & slip check
    if (g_fm.out_en && !g_fm.enc_ok && was_active) {
        g_fm.last_err = g_fm.pos - g_fm.target;
        g_fm.state = FM_ST_IDLE;
        g_fm.result = FM_R_ENCODER_FAULT;
        fm_move_done(now_ms);
        goto step_peel;
    }
    if (g_fm.out_en && g_fm.max_slip_ticks > 0 &&
        (g_fm.state == FM_ST_APPROACH || g_fm.state == FM_ST_BACKOFF)) {
        int32_t mot_d = g_fm.mot_pos - g_fm.seg_start_mot;
        int32_t out_d = g_fm.pos - g_fm.seg_start_pos;
        if (mot_d < 0) mot_d = -mot_d;
        if (out_d < 0) out_d = -out_d;
        int32_t est_out = (mot_d * g_fm.mot_to_out_q10) >> 10;
        if (est_out - out_d > g_fm.max_slip_ticks) {
            g_fm.last_err = g_fm.pos - g_fm.target;
            g_fm.state = FM_ST_IDLE;
            g_fm.result = FM_R_SLIP;
            fm_move_done(now_ms);
            goto step_peel;
        }
    }

    // 7. Drive safety checks (timeout, stall, sustained overcurrent)
    if (was_active) {
        if (g_fm.state != FM_ST_FREERUN &&
            (int32_t)(now_ms - (uint32_t)g_fm.move_start_ms) >= g_fm.timeout_ms) {
            g_fm.last_err = g_fm.pos - g_fm.target;
            g_fm.state = FM_ST_IDLE;
            g_fm.result = FM_R_TIMEOUT;
            fm_move_done(now_ms);
            goto step_peel;
        }
        if (g_fm.state != FM_ST_SETTLE) {
            int32_t pd = g_fm.pos - g_fm.progress_pos;
            if (pd >= g_fm.stall_eps || pd <= -g_fm.stall_eps) {
                g_fm.progress_pos = g_fm.pos;
                g_fm.progress_ms = now_ms;
            } else if ((int32_t)(now_ms - g_fm.progress_ms) >= g_fm.stall_ms) {
                g_fm.last_err = g_fm.pos - g_fm.target;
                g_fm.state = FM_ST_IDLE;
                g_fm.result = FM_R_STALLED;
                fm_move_done(now_ms);
                goto step_peel;
            }
            if (g_fm.drive_stall_ma > 0) {
                if (drive_ma >= g_fm.drive_stall_ma) {
                    if (!g_fm.drive_over) {
                        g_fm.drive_over = 1;
                        g_fm.drive_over_ms = now_ms;
                    } else {
                        int32_t moving_now = ((int32_t)(now_ms - g_fm.progress_ms) < 25);
                        int32_t limit_ms = moving_now ? (g_fm.drive_stall_ms * 3) : g_fm.drive_stall_ms;
                        if ((int32_t)(now_ms - g_fm.drive_over_ms) >= limit_ms) {
                            g_fm.last_err = g_fm.pos - g_fm.target;
                            g_fm.state = FM_ST_IDLE;
                            g_fm.result = FM_R_OVERCURRENT;
                            fm_move_done(now_ms);
                            goto step_peel;
                        }
                    }
                } else {
                    g_fm.drive_over = 0;
                }
            }
        }
    }

    // 8. Cascaded kinematic trajectory + feedforward/PID + cycle-by-cycle current limit
    if (g_fm.state == FM_ST_IDLE) {
        if (g_fm.idle_brake && !g_fm.coast_hold) fm_drive_brake();
        else fm_drive_coast();
    } else if (g_fm.state == FM_ST_FREERUN) {
        int32_t u = fm_scale_vcomp(g_fm.freerun_duty);
        // Cycle-by-cycle current foldback: immediately trims duty_cap proportional to overshoot
        // above current_limit_ma and recovers smoothly (+2.5% per tick) once back under the limit.
        if (g_fm.current_limit_ma > 0) {
            if (drive_ma > g_fm.current_limit_ma) {
                int32_t cap = g_fm.duty_cap - (drive_ma - g_fm.current_limit_ma) * 3;
                g_fm.duty_cap = (cap > 0) ? cap : 0;
            } else if (g_fm.duty_cap < 1000) {
                int32_t cap = g_fm.duty_cap + 25;
                g_fm.duty_cap = (cap < 1000) ? cap : 1000;
            }
            u = fm_clamp(u, -g_fm.duty_cap, g_fm.duty_cap);
        }
        fm_drive_set(u);
    } else if (g_fm.state == FM_ST_BACKOFF || g_fm.state == FM_ST_APPROACH) {
        int32_t dir = (g_fm.state == FM_ST_APPROACH) ? 1 : -1;
        int32_t rem_sub = g_fm.total_sub - g_fm.dx_ref_sub;
        if (rem_sub > 0) {
            uint32_t rem_ticks = (uint32_t)(rem_sub / (int32_t)g_fm.loop_hz);
            uint32_t d_u = (uint32_t)g_fm.seg_d_tps2;
            // Online kinematic braking curve: v_brk = sqrt(2 * decel * remaining_ticks).
            uint32_t v_brk = (d_u > 0u && rem_ticks > (0x7FFFFFFFu / d_u))
                ? (uint32_t)g_fm.seg_vmax_tps
                : fm_isqrt32(2u * d_u * rem_ticks);
            // Smooth linear landing floor within 2*tol_ticks: v_floor = v_land * rem_sub / denom.
            // Computed as a Q12 ratio (capped at 1.0) so every product fits in 32 bits at any
            // sysconfig-legal v_approach/tolerance/encoder scale, without 64-bit software division
            // (which would call a flash-resident libgcc helper from this SRAM loop).
            int32_t land_zone = g_fm.tol_ticks * 2;
            if (land_zone > 0 && (int32_t)rem_ticks <= land_zone) {
                int32_t denom = land_zone * (int32_t)g_fm.loop_hz;
                int32_t ratio_q12 = (denom >= 4096)
                    ? (rem_sub / (denom >> 12))
                    : ((rem_sub << 12) / denom);       // rem_sub < denom + loop_hz < 14096: no overflow
                if (ratio_q12 > 4096) ratio_q12 = 4096;
                int32_t v_land = g_fm.v_land_tps;
                int32_t v_floor = (v_land <= 0x7FFFF)
                    ? ((v_land * ratio_q12) >> 12)
                    : ((v_land >> 12) * ratio_q12);
                if (v_floor < 250) v_floor = 250;
                if ((int32_t)v_brk < v_floor) v_brk = (uint32_t)v_floor;
            }
            int32_t v_cmd = ((int32_t)v_brk > g_fm.seg_vmax_tps) ? g_fm.seg_vmax_tps : (int32_t)v_brk;
            if (g_fm.v_ref < v_cmd) {
                int32_t vn = g_fm.v_ref + g_fm.seg_dv_acc;
                g_fm.v_ref = (vn > v_cmd) ? v_cmd : vn;
                g_fm.a_ref = g_fm.seg_a_tps2;
            } else if (g_fm.v_ref > v_cmd) {
                int32_t vn = g_fm.v_ref - g_fm.seg_dv_dec;
                g_fm.v_ref = (vn < v_cmd) ? v_cmd : vn;
                g_fm.a_ref = -g_fm.seg_d_tps2;
            } else {
                g_fm.a_ref = 0;
            }
            g_fm.dx_ref_sub += g_fm.v_ref;
            if (g_fm.dx_ref_sub >= g_fm.total_sub) {
                g_fm.dx_ref_sub = g_fm.total_sub;
                g_fm.v_ref = 0;
                g_fm.a_ref = 0;
            }
        } else {
            g_fm.v_ref = 0;
            g_fm.a_ref = 0;
        }
        int32_t dx_ticks = g_fm.dx_ref_sub / (int32_t)g_fm.loop_hz;
        g_fm.x_ref = g_fm.seg_start_pos + dir * dx_ticks;
        int32_t v_ref_s = dir * g_fm.v_ref;
        int32_t a_ref_s = dir * g_fm.a_ref;
        int32_t pos_err = (g_fm.x_ref - g_fm.pos) * dir;
        int32_t vel_err = (v_ref_s - g_fm.vel_tps) * dir;
        int32_t final_err = g_fm.pos - g_fm.target;

        if (g_fm.state == FM_ST_BACKOFF) {
            if (g_fm.dx_ref_sub >= g_fm.total_sub && g_fm.pos <= g_fm.seg_target + g_fm.tol_ticks) {
                g_fm.state = FM_ST_APPROACH;
                fm_begin_segment(g_fm.target, g_fm.pos, g_fm.seg_vmax_tps, g_fm.seg_a_tps2, g_fm.seg_d_tps2);
                fm_drive_brake();
                goto step_peel;
            }
        } else {
            if (g_fm.dx_ref_sub >= g_fm.total_sub && final_err > g_fm.tol_ticks) {
                g_fm.last_err = final_err;
                g_fm.state = FM_ST_IDLE;
                g_fm.result = FM_R_OVERSHOT;
                fm_move_done(now_ms);
                goto step_peel;
            }
            if (g_fm.dx_ref_sub >= g_fm.total_sub &&
                final_err >= -g_fm.tol_ticks && final_err <= g_fm.tol_ticks &&
                g_fm.vel_tps >= -g_fm.settle_vel_tps && g_fm.vel_tps <= g_fm.settle_vel_tps) {
                g_fm.state = FM_ST_SETTLE;
                g_fm.settled_cnt = 1;
                fm_drive_brake();
                goto step_peel;
            }
        }

        // Feedforward + PID computed in positive segment direction, then rotated by dir (+1/-1).
        // Static breakaway friction switches to lower Coulomb drag once moving (> 120 ticks/s).
        int32_t u_ff = 0;
        if (g_fm.v_ref > 0 || pos_err > 2) {
            int32_t abs_v = (g_fm.vel_tps >= 0) ? g_fm.vel_tps : -g_fm.vel_tps;
            u_ff = (abs_v < 120) ? g_fm.ff_static_d : g_fm.ff_coulomb_d;
            u_ff += (g_fm.ff_kv * g_fm.v_ref) / 1000;
            u_ff += (g_fm.ff_ka * (a_ref_s * dir / 1000)) / 100;
        }
        if (g_fm.current_limit_ma == 0 || drive_ma < g_fm.current_limit_ma) {
            int32_t i_lim = 250 << 8;
            g_fm.i_acc = fm_clamp(g_fm.i_acc + g_fm.ki * pos_err, -i_lim, i_lim);
        }
        int32_t u = u_ff + g_fm.kp * pos_err + (g_fm.i_acc >> 8) + (g_fm.kv * vel_err) / 1000;
        // Never reverse into gear lash during unidirectional approach/backoff
        if (u < 0) u = 0;
        u = fm_scale_vcomp(u);
        // Cycle-by-cycle current foldback: immediately trims duty_cap proportional to overshoot
        // above current_limit_ma and recovers smoothly (+2.5% per tick) once back under the limit.
        if (g_fm.current_limit_ma > 0) {
            if (drive_ma > g_fm.current_limit_ma) {
                int32_t cap = g_fm.duty_cap - (drive_ma - g_fm.current_limit_ma) * 3;
                g_fm.duty_cap = (cap > 0) ? cap : 0;
            } else if (g_fm.duty_cap < g_fm.max_duty_d) {
                int32_t cap = g_fm.duty_cap + 25;
                g_fm.duty_cap = (cap < g_fm.max_duty_d) ? cap : g_fm.max_duty_d;
            }
            if (u > g_fm.duty_cap) u = g_fm.duty_cap;
        } else if (u > g_fm.max_duty_d) {
            u = g_fm.max_duty_d;
        }
        fm_drive_set(dir * u);
    } else if (g_fm.state == FM_ST_SETTLE) {
        fm_drive_brake();
        int32_t err = g_fm.pos - g_fm.target;
        int32_t tol = g_fm.tol_ticks;
        if (err >= -tol && err <= tol) {
            g_fm.settled_cnt++;
            if (g_fm.settled_cnt >= g_fm.settle_ticks) {
                g_fm.last_err = err;
                g_fm.state = FM_ST_IDLE;
                g_fm.result = FM_R_REACHED;
                fm_move_done(now_ms);
            }
        } else if (err < -tol) {
            // Drifted back short: gently re-enter forward approach
            g_fm.state = FM_ST_APPROACH;
            fm_begin_segment(g_fm.target, g_fm.pos, g_fm.v_land_tps, g_fm.seg_a_tps2, g_fm.seg_d_tps2);
        } else {
            g_fm.last_err = err;
            g_fm.state = FM_ST_IDLE;
            g_fm.result = FM_R_OVERSHOT;
            fm_move_done(now_ms);
        }
    }

step_peel:
    // 9. Coupled Dual-Axis Peel Controller (5 kHz)
    if (g_fm.peel_state == FM_PEEL_OFF || g_fm.peel_state == FM_PEEL_JAMMED) {
        if (g_fm.peel_duty != 0) fm_peel_coast();
    } else if (g_fm.peel_state == FM_PEEL_POST &&
               (int32_t)(now_ms - g_fm.peel_until_ms) >= 0) {
        fm_finish_film_check();
        g_fm.peel_state = FM_PEEL_OFF;
        fm_peel_coast();
    } else {
        int32_t jammed = 0;
        if (g_fm.peel_stall_ma > 0) {
            if (peel_ma >= g_fm.peel_stall_ma) {
                if (!g_fm.peel_over) {
                    g_fm.peel_over = 1;
                    g_fm.peel_over_ms = now_ms;
                } else if ((int32_t)(now_ms - g_fm.peel_over_ms) >= g_fm.peel_stall_ms) {
                    g_fm.peel_state = FM_PEEL_JAMMED;
                    g_fm.peel_check_armed = 0;
                    g_fm.result = FM_R_PEEL_JAM;
                    fm_peel_coast();
                    if (g_fm.state != FM_ST_IDLE) {
                        g_fm.last_err = g_fm.pos - g_fm.target;
                        g_fm.state = FM_ST_IDLE;
                        fm_drive_brake();
                    }
                    jammed = 1;
                }
            } else {
                g_fm.peel_over = 0;
            }
        }
        if (!jammed) {
            if (g_fm.peel_state == FM_PEEL_MANUAL && g_fm.peel_manual_d != 0) {
                fm_peel_set(g_fm.peel_manual_d);
            } else if (!g_fm.peel_torque) {
                fm_peel_set(fm_scale_vcomp(g_fm.peel_duty_d));
            } else {
                // Speed-matched 2-point unloaded baseline: I_base(duty)
                int32_t i_base = 0;
                if (g_fm.peel_unloaded_max_ma > 0) {
                    int32_t bmin = (g_fm.peel_unloaded_min_ma > 0)
                        ? g_fm.peel_unloaded_min_ma
                        : ((g_fm.peel_unloaded_max_ma * 7) / 10);
                    i_base = bmin + ((g_fm.peel_unloaded_max_ma - bmin) * g_fm.peel_duty) / 1000;
                }
                int32_t p_target = fm_resolve_peel_target(i_base);
                int32_t err_p = p_target - peel_ma;
                // Coupled drive-velocity feedforward
                int32_t v_couple = 0;
                if (g_fm.peel_state == FM_PEEL_RUN) {
                    if (g_fm.state == FM_ST_APPROACH && g_fm.v_ref > 0) {
                        v_couple = g_fm.v_ref;
                    } else if (g_fm.state == FM_ST_FREERUN && g_fm.vel_tps > 0) {
                        v_couple = g_fm.vel_tps;
                    }
                }
                int32_t d_ff = g_fm.peel_min_d + (g_fm.peel_ff_kv * v_couple) / 1000;
                d_ff = fm_clamp(d_ff, g_fm.peel_min_d, g_fm.peel_max_d);
                // 4x fast unwind on over-tension + back-calculation anti-windup around d_ff.
                // Tightening errors pull slack in gently while over-tension errors unwind 4x faster
                // so the peel motor never yanks carrier tape forward out of the pick window.
                int32_t step_i = (err_p >= 0)
                    ? (g_fm.peel_ki * err_p)
                    : ((g_fm.peel_ki << 2) * err_p);
                int32_t min_acc = (g_fm.peel_min_d - d_ff) * 1000;
                int32_t max_acc = (g_fm.peel_max_d - d_ff) * 1000;
                g_fm.peel_acc = fm_clamp(g_fm.peel_acc + step_i, min_acc, max_acc);
                int32_t pd = d_ff + (g_fm.peel_acc / 1000) + (g_fm.peel_kp * err_p) / 10;
                pd = fm_clamp(pd, g_fm.peel_min_d, g_fm.peel_max_d);
                fm_peel_set(pd);

                // Sustained net-tension broken-film tracker
                if (g_fm.peel_check_armed) {
                    g_fm.peel_run_ticks++;
                    if (g_fm.peel_run_ticks >= FM_FILM_SPINUP_TICKS) {
                        if ((peel_ma - i_base) >= g_fm.film_min_tension_ma) {
                            g_fm.peel_taut_ticks++;
                        }
                    }
                }
            }
        }
    }

    // 10. 4 KB flight recorder capture
    fm_trace_record(now_ms);

publish:
    // Publish snapshot for Core 0; DMB ensures all pub_* updates become visible together.
    g_fm.pub_state = g_fm.state;
    g_fm.pub_result = g_fm.result;
    g_fm.pub_pos = g_fm.pos;
    g_fm.pub_target = g_fm.commanded;
    g_fm.pub_mot_pos = g_fm.mot_pos;
    g_fm.pub_enc_ok = g_fm.enc_ok;
    g_fm.pub_last_err = g_fm.last_err;
    g_fm.pub_vel_tps = g_fm.vel_tps;
    g_fm.pub_x_ref = g_fm.x_ref;
    g_fm.pub_v_ref = g_fm.v_ref;
    g_fm.pub_drive_duty = g_fm.drive_duty;
    g_fm.pub_peel_duty = g_fm.peel_duty;
    g_fm.pub_peel_state = g_fm.peel_state;
    g_fm.pub_moves = g_fm.moves;
    __asm volatile ("dmb" ::: "memory");
}

static void __no_inline_not_in_flash_func(core1_main)(void) {
    // Mask all IRQs permanently on Core 1 and enable SEVONPEND so __wfe() wakes straight on the
    // pending PWM_IRQ_WRAP_1 edge (25 kHz / 40 us) with zero vector-table or ISR prologue latency.
    __asm volatile ("cpsid i" ::: "memory");
    scb_hw->scr |= M33_SCR_SEVONPEND_BITS;
    uint32_t mask = g_fm.drive_slice_mask;
    uint32_t wrap_div = g_fm.wrap_div;
    uint32_t period_us = g_fm.period_us;
    g_fm.last_edge_us = timer0_hw->timerawl;
    g_fm.ms_last_us = g_fm.last_edge_us;
    g_fm.ms_frac_us = 0u;
    g_fm.core1_active = 1u;

    while (g_fm.core1_should_run) {
        while (!(pwm_hw->irq_ctrl[1].ints & mask) && g_fm.core1_should_run) {
            __asm volatile ("wfe" ::: "memory");
        }
        if (!g_fm.core1_should_run) break;
        // Clear both the PWM slice interrupt latch and NVIC pending bit before sleeping again.
        pwm_hw->intr = mask;
        nvic_hw->icpr[0] = (1u << PWM_IRQ_WRAP_1);
        uint32_t now_us = timer0_hw->timerawl;
        // Drain encoder FIFO on every 25 kHz wrap; run the full control loop every wrap_div wraps.
        fm_sample_encoder_25khz(now_us);
        g_fm.wrap_cnt++;
        if (g_fm.wrap_cnt >= wrap_div) {
            g_fm.wrap_cnt = 0u;
            uint32_t t0 = timer0_hw->timerawl;
            fm_step_5khz(t0);
            uint32_t dt = timer0_hw->timerawl - t0;
            if (dt > g_fm.max_loop_us) g_fm.max_loop_us = dt;
            if (dt >= period_us) g_fm.overruns = (g_fm.overruns + 1u) & 0x0FFFFFFFu;
        }
    }

    fm_all_off_sram();
    g_fm.core1_active = 0u;
    __asm volatile ("sev" ::: "memory");
}

// ------------------------------------------------------------------ Core 0 hardware lifecycle

static void fm_drive_motor_gpios_low(void) {
    uint32_t pins[4] = { g_fm.d_pin1, g_fm.d_pin2, g_fm.p_pin1, g_fm.p_pin2 };
    for (int i = 0; i < 4; i++) {
        gpio_init(pins[i]);
        gpio_set_dir(pins[i], GPIO_OUT);
        gpio_put(pins[i], 0);
    }
}

static void fm_hw_stop(void) {
    if (!g_fm.hw_init) return;
    g_fm.core1_should_run = 0u;
    __asm volatile ("sev" ::: "memory");
    uint32_t t0 = time_us_32();
    while (g_fm.core1_active && (time_us_32() - t0) < 20000u) {
        tight_loop_contents();
    }
    multicore_reset_core1();
    g_fm.core1_active = 0u;

    hw_clear_bits(&pwm_hw->en, (1u << g_fm.trig_slice) | (1u << g_fm.drive_slice) | (1u << g_fm.peel_slice));
    hw_clear_bits(&pwm_hw->irq_ctrl[1].inte, g_fm.drive_slice_mask);
    pwm_hw->intr = g_fm.drive_slice_mask;
    pwm_hw->slice[g_fm.drive_slice].cc = 0u;
    pwm_hw->slice[g_fm.peel_slice].cc = 0u;
    fm_drive_motor_gpios_low();

    // Errata RP2350-E5: clear CTRL.EN before calling dma_channel_abort() on endless ring channels.
    dma_channel_config zero_cfg = { .ctrl = 0 };
    if (g_fm.dma_trig >= 0) {
        dma_channel_configure((uint)g_fm.dma_trig, &zero_cfg, NULL, NULL, 0, false);
        dma_channel_abort((uint)g_fm.dma_trig);
        dma_channel_unclaim((uint)g_fm.dma_trig);
        g_fm.dma_trig = -1;
    }
    if (g_fm.dma_recv >= 0) {
        dma_channel_configure((uint)g_fm.dma_recv, &zero_cfg, NULL, NULL, 0, false);
        dma_channel_abort((uint)g_fm.dma_recv);
        dma_channel_unclaim((uint)g_fm.dma_recv);
        g_fm.dma_recv = -1;
    }
    adc_run(false);
    adc_fifo_setup(false, false, 0, false, false);
    adc_fifo_drain();
    g_fm.hw_init = 0u;
}

void feeder_motion_soft_reset(void) {
    fm_hw_stop();
}

static pio_hw_t *fm_pio_ptr(int id) {
    if (id == 1) return pio1_hw;
    if (id == 2) return pio2_hw;
    return pio0_hw;
}

static uint32_t fm_pick_trig_slice(uint32_t d_slice, uint32_t p_slice) {
    // Prefer slice 7 (unused on Feeder_RP2350); avoid LED slices 3 & 4 and motor slices.
    static const uint32_t cands[] = { 7u, 8u, 9u, 10u, 11u, 2u, 1u, 0u };
    for (size_t i = 0; i < sizeof(cands) / sizeof(cands[0]); i++) {
        if (cands[i] != d_slice && cands[i] != p_slice) return cands[i];
    }
    return 7u;
}

// ------------------------------------------------------------------ MicroPython bindings

static mp_obj_t fm_init(mp_obj_t tuple_obj) {
    size_t len = 0;
    mp_obj_t *items = NULL;
    mp_obj_get_array(tuple_obj, &len, &items);
    if (len < 20) {
        mp_raise_ValueError(MP_ERROR_TEXT("expected 20 hardware config ints"));
    }
    if (g_fm.hw_init) {
        fm_hw_stop();
    }
    // Preserve the 54-int control/tuning block written by configure() before zeroing runtime state.
    const size_t cfg_off = offsetof(fm_engine_t, v_max_tps);
    const size_t cfg_len = offsetof(fm_engine_t, enc_cache) - cfg_off;
    uint8_t saved_cfg[offsetof(fm_engine_t, enc_cache) - offsetof(fm_engine_t, v_max_tps)];
    memcpy(saved_cfg, ((const uint8_t *)&g_fm) + cfg_off, cfg_len);
    memset(&g_fm, 0, sizeof(g_fm));
    memcpy(((uint8_t *)&g_fm) + cfg_off, saved_cfg, cfg_len);
    g_fm.dma_recv = -1;
    g_fm.dma_trig = -1;

    uint32_t pwm_hz = (uint32_t)mp_obj_get_int(items[0]);
    uint32_t loop_hz = (uint32_t)mp_obj_get_int(items[1]);
    if (pwm_hz < 1000u) pwm_hz = 25000u;
    if (loop_hz < 500u) loop_hz = 5000u;
    uint32_t wrap_div = pwm_hz / loop_hz;
    if (wrap_div == 0u) wrap_div = 1u;

    g_fm.pwm_hz = pwm_hz;
    g_fm.wrap_div = wrap_div;
    g_fm.loop_hz = pwm_hz / wrap_div;
    g_fm.period_us = 1000000u / g_fm.loop_hz;
    g_fm.d_pin1 = (uint32_t)mp_obj_get_int(items[2]);
    g_fm.d_pin2 = (uint32_t)mp_obj_get_int(items[3]);
    g_fm.d_inv = mp_obj_get_int(items[4]) ? 1 : 0;
    g_fm.p_pin1 = (uint32_t)mp_obj_get_int(items[5]);
    g_fm.p_pin2 = (uint32_t)mp_obj_get_int(items[6]);
    g_fm.p_inv = mp_obj_get_int(items[7]) ? 1 : 0;
    g_fm.enc_pio = fm_pio_ptr(mp_obj_get_int(items[8]));
    g_fm.enc_sm = (uint32_t)mp_obj_get_int(items[9]);
    g_fm.enc_sign = mp_obj_get_int(items[10]) >= 0 ? 1 : -1;
    g_fm.out_en = mp_obj_get_int(items[11]) ? 1u : 0u;
    g_fm.out_pio = fm_pio_ptr(mp_obj_get_int(items[12]));
    g_fm.out_sm = (uint32_t)mp_obj_get_int(items[13]);
    g_fm.out_sign = mp_obj_get_int(items[14]) >= 0 ? 1 : -1;
    g_fm.out_max_bad = (uint32_t)mp_obj_get_int(items[15]);
    if (g_fm.out_max_bad == 0u) g_fm.out_max_bad = 3u;
    g_fm.imon_k10 = (uint32_t)mp_obj_get_int(items[16]);
    g_fm.v10_full_mv = (uint32_t)mp_obj_get_int(items[17]);
    g_fm.vdc_full_mv = (uint32_t)mp_obj_get_int(items[18]);
    g_fm.max_ma = mp_obj_get_int(items[19]);
    g_fm.enc_ok = 1;
    g_fm.last_film_ok = 1;
    g_fm.peel_warm_acc = 180000;
    g_fm.pub_enc_ok = 1;

    uint32_t d_slice = pwm_gpio_to_slice_num(g_fm.d_pin1);
    uint32_t p_slice = pwm_gpio_to_slice_num(g_fm.p_pin1);
    uint32_t t_slice = fm_pick_trig_slice(d_slice, p_slice);
    uint32_t sys_hz = clock_get_hz(clk_sys);
    uint32_t half_top = sys_hz / (2u * pwm_hz);
    if (half_top < 100u) half_top = 100u;
    if (half_top > 65534u) half_top = 65534u;

    g_fm.drive_slice = d_slice;
    g_fm.peel_slice = p_slice;
    g_fm.trig_slice = t_slice;
    g_fm.drive_slice_mask = 1u << d_slice;
    g_fm.d_chan1 = pwm_gpio_to_channel(g_fm.d_pin1);
    g_fm.d_chan2 = pwm_gpio_to_channel(g_fm.d_pin2);
    g_fm.p_chan1 = pwm_gpio_to_channel(g_fm.p_pin1);
    g_fm.p_chan2 = pwm_gpio_to_channel(g_fm.p_pin2);
    g_fm.half_top = half_top;

    // Safe motor PWM configuration (center-aligned phase-correct 25 kHz)
    uint32_t all_mask = (1u << d_slice) | (1u << p_slice) | (1u << t_slice);
    hw_clear_bits(&pwm_hw->en, all_mask);
    uint32_t slices[3] = { d_slice, p_slice, t_slice };
    for (int i = 0; i < 3; i++) {
        uint32_t s = slices[i];
        pwm_hw->slice[s].csr = PWM_CH0_CSR_PH_CORRECT_BITS;
        pwm_hw->slice[s].div = 1u << PWM_CH0_DIV_INT_LSB;
        pwm_hw->slice[s].top = half_top;
        pwm_hw->slice[s].cc = 0u;
    }
    pwm_hw->slice[d_slice].ctr = 0u;
    pwm_hw->slice[p_slice].ctr = 0u;
    // 180 deg phase shift: Slice 7 wraps at ctr=0 while motor slices sit at ctr=half_top, firing
    // DREQ_PWM_WRAP7 at the exact active conduction midpoint for ripple-free IPROPI sampling.
    pwm_hw->slice[t_slice].ctr = half_top;
    gpio_set_function(g_fm.d_pin1, GPIO_FUNC_PWM);
    gpio_set_function(g_fm.d_pin2, GPIO_FUNC_PWM);
    gpio_set_function(g_fm.p_pin1, GPIO_FUNC_PWM);
    gpio_set_function(g_fm.p_pin2, GPIO_FUNC_PWM);

    // Seed encoder offset from current PIO FIFO count
    if (g_fm.enc_pio != NULL) {
        uint32_t empty_mask = 0x100u << g_fm.enc_sm;
        while (!(g_fm.enc_pio->fstat & empty_mask)) {
            g_fm.enc_cache = (int32_t)g_fm.enc_pio->rxf[g_fm.enc_sm];
        }
        int32_t sp = (g_fm.enc_sign >= 0) ? g_fm.enc_cache : -g_fm.enc_cache;
        g_fm.mot_offset = sp;
        g_fm.last_edge_pos = sp;
    }

    // Optional ADC monitoring pin args (indices 20..23); default to GP26..GP29.
    uint32_t pin_peel = (len > 20) ? (uint32_t)mp_obj_get_int(items[20]) : 26u;
    uint32_t pin_drv  = (len > 21) ? (uint32_t)mp_obj_get_int(items[21]) : 27u;
    uint32_t pin_v10  = (len > 22) ? (uint32_t)mp_obj_get_int(items[22]) : 28u;
    uint32_t pin_vdc  = (len > 23) ? (uint32_t)mp_obj_get_int(items[23]) : 29u;
    if (pin_peel < 26u || pin_peel > 29u || pin_drv < 26u || pin_drv > 29u ||
        pin_v10 < 26u || pin_v10 > 29u || pin_vdc < 26u || pin_vdc > 29u) {
        mp_raise_ValueError(MP_ERROR_TEXT("ADC monitoring pins must be GP26..GP29"));
    }

    // Configure ADC + 2-channel endless DMA ring (PWM midpoint triggered)
    adc_init();
    adc_gpio_init(pin_peel);
    adc_gpio_init(pin_drv);
    adc_gpio_init(pin_v10);
    adc_gpio_init(pin_vdc);
    adc_set_temp_sensor_enabled(true);
    adc_set_clkdiv(0.0f);
    adc_run(false);
    adc_set_round_robin(0);
    adc_fifo_setup(true, true, 1, false, false);
    adc_fifo_drain();

    const uint8_t ch_seq[8] = {
        (uint8_t)(pin_peel - 26u), (uint8_t)(pin_drv - 26u), (uint8_t)(pin_v10 - 26u),
        (uint8_t)(pin_peel - 26u), (uint8_t)(pin_drv - 26u), (uint8_t)(pin_vdc - 26u),
        (uint8_t)(pin_peel - 26u), 4u,
    };
    for (int i = 0; i < 8; i++) {
        g_adc_dma_buf[i] = 0u;
        g_adc_cs_cmds[i] = ((uint32_t)ch_seq[i] << ADC_CS_AINSEL_LSB) |
                           ADC_CS_START_ONCE_BITS | ADC_CS_TS_EN_BITS | ADC_CS_EN_BITS;
    }

    g_fm.dma_recv = dma_claim_unused_channel(true);
    g_fm.dma_trig = dma_claim_unused_channel(true);

    dma_channel_config cr = dma_channel_get_default_config((uint)g_fm.dma_recv);
    channel_config_set_transfer_data_size(&cr, DMA_SIZE_16);
    channel_config_set_read_increment(&cr, false);
    channel_config_set_write_increment(&cr, true);
    channel_config_set_dreq(&cr, DREQ_ADC);
    channel_config_set_ring(&cr, true, 4); // 16-byte ring (8 x uint16)
    dma_channel_configure(
        (uint)g_fm.dma_recv, &cr, (void *)g_adc_dma_buf, &adc_hw->fifo,
        dma_encode_endless_transfer_count(), true
    );

    dma_channel_config ct = dma_channel_get_default_config((uint)g_fm.dma_trig);
    channel_config_set_transfer_data_size(&ct, DMA_SIZE_32);
    channel_config_set_read_increment(&ct, true);
    channel_config_set_write_increment(&ct, false);
    channel_config_set_dreq(&ct, pwm_get_dreq(t_slice));
    channel_config_set_ring(&ct, false, 5); // 32-byte ring (8 x uint32)
    dma_channel_configure(
        (uint)g_fm.dma_trig, &ct, &adc_hw->cs, g_adc_cs_cmds,
        dma_encode_endless_transfer_count(), true
    );

    pwm_hw->intr = g_fm.drive_slice_mask;
    hw_set_bits(&pwm_hw->irq_ctrl[1].inte, g_fm.drive_slice_mask);
    g_fm.hw_init = 1u;
    g_fm.core1_should_run = 1u;
    __asm volatile ("dmb" ::: "memory");
    multicore_reset_core1();
    multicore_launch_core1_with_stack(core1_main, g_core1_stack, sizeof(g_core1_stack));
    // Start all three slices atomically so midpoint phase stays exact.
    hw_set_bits(&pwm_hw->en, all_mask);

    // Wait until Core 1 sets active and completes >= 3 ticks (~600 us = 15 PWM wraps) so every
    // slot in the 8-word PWM-midpoint DMA ADC ring buffer contains fresh hardware data and each
    // IIR filter has seeded independently on return.
    uint32_t t0 = time_us_32();
    while ((!g_fm.core1_active || g_fm.heart < 3u) && (time_us_32() - t0) < 20000u) {
        tight_loop_contents();
    }
    if (!g_fm.core1_active || g_fm.heart < 3u) {
        fm_hw_stop();
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("Core 1 motion engine failed to start"));
    }
    return MP_OBJ_NEW_SMALL_INT((mp_int_t)g_fm.loop_hz);
}
static MP_DEFINE_CONST_FUN_OBJ_1(fm_init_obj, fm_init);

static mp_obj_t fm_deinit(void) {
    fm_hw_stop();
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(fm_deinit_obj, fm_deinit);

static mp_obj_t fm_configure(mp_obj_t tuple_obj) {
    size_t len = 0;
    mp_obj_t *it = NULL;
    mp_obj_get_array(tuple_obj, &len, &it);
    if (len < 54) {
        mp_raise_ValueError(MP_ERROR_TEXT("expected 54 control config ints"));
    }
    if (g_fm.core1_active && (g_fm.pub_state != FM_ST_IDLE ||
        g_fm.pub_peel_state == FM_PEEL_RUN ||
        g_fm.pub_peel_state == FM_PEEL_POST ||
        g_fm.pub_peel_state == FM_PEEL_MANUAL)) {
        mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("motion is busy"));
    }
    g_fm.v_max_tps = mp_obj_get_int(it[0]);
    g_fm.v_land_tps = mp_obj_get_int(it[1]);
    g_fm.a_tps2 = mp_obj_get_int(it[2]);
    g_fm.d_tps2 = mp_obj_get_int(it[3]);
    g_fm.tol_ticks = mp_obj_get_int(it[4]);
    g_fm.takeup_ticks = mp_obj_get_int(it[5]);
    g_fm.settle_ticks = mp_obj_get_int(it[6]);
    g_fm.settle_vel_tps = mp_obj_get_int(it[7]);
    g_fm.stall_ms = mp_obj_get_int(it[8]);
    g_fm.stall_eps = mp_obj_get_int(it[9]);
    g_fm.timeout_ms = mp_obj_get_int(it[10]);
    g_fm.ff_static_d = mp_obj_get_int(it[11]);
    g_fm.ff_coulomb_d = mp_obj_get_int(it[12]);
    g_fm.ff_kv = mp_obj_get_int(it[13]);
    g_fm.ff_ka = mp_obj_get_int(it[14]);
    g_fm.kp = mp_obj_get_int(it[15]);
    g_fm.ki = mp_obj_get_int(it[16]);
    g_fm.kv = mp_obj_get_int(it[17]);
    g_fm.max_duty_d = mp_obj_get_int(it[18]);
    g_fm.current_limit_ma = mp_obj_get_int(it[19]);
    g_fm.drive_stall_ma = mp_obj_get_int(it[20]);
    g_fm.drive_stall_ms = mp_obj_get_int(it[21]);
    g_fm.nom_mv = mp_obj_get_int(it[22]);
    g_fm.min_motor_mv = mp_obj_get_int(it[23]);
    g_fm.vcomp_en = mp_obj_get_int(it[24]);
    g_fm.idle_brake = mp_obj_get_int(it[25]);
    g_fm.peel_en = mp_obj_get_int(it[26]);
    g_fm.peel_torque = mp_obj_get_int(it[27]);
    g_fm.peel_duty_d = mp_obj_get_int(it[28]);
    g_fm.peel_min_d = mp_obj_get_int(it[29]);
    g_fm.peel_max_d = mp_obj_get_int(it[30]);
    g_fm.peel_tension_ma = mp_obj_get_int(it[31]);
    g_fm.peel_fallback_ma = mp_obj_get_int(it[32]);
    g_fm.peel_unloaded_min_ma = mp_obj_get_int(it[33]);
    g_fm.peel_unloaded_max_ma = mp_obj_get_int(it[34]);
    g_fm.peel_ff_kv = mp_obj_get_int(it[35]);
    g_fm.peel_kp = mp_obj_get_int(it[36]);
    g_fm.peel_ki = mp_obj_get_int(it[37]);
    g_fm.peel_stall_ma = mp_obj_get_int(it[38]);
    g_fm.peel_stall_ms = mp_obj_get_int(it[39]);
    g_fm.peel_post_ms = mp_obj_get_int(it[40]);
    g_fm.film_min_tension_ma = mp_obj_get_int(it[41]);
    g_fm.film_check_ticks = mp_obj_get_int(it[42]);
    g_fm.fault_on_missing_film = mp_obj_get_int(it[43]);
    g_fm.mot_to_out_q10 = mp_obj_get_int(it[44]);
    g_fm.max_slip_ticks = mp_obj_get_int(it[45]);
    for (int i = 0; i < FM_MAX_PROFILES; i++) {
        g_fm.prof_v[i] = mp_obj_get_int(it[46 + i * 2]);
        g_fm.prof_a[i] = mp_obj_get_int(it[47 + i * 2]);
    }
    __asm volatile ("dmb" ::: "memory");
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(fm_configure_obj, fm_configure);

static bool fm_send_cmd_wait(int32_t cmd, int32_t a0, int32_t a1, uint32_t timeout_us) {
    if (!g_fm.core1_active) return false;
    g_fm.cmd_arg0 = a0;
    g_fm.cmd_arg1 = a1;
    g_fm.cmd_code = cmd;
    __asm volatile ("dmb" ::: "memory");
    uint32_t seq = (g_fm.cmd_seq + 1u) & 0x0FFFFFFFu;
    g_fm.cmd_seq = seq;
    uint32_t t0 = time_us_32();
    while (g_fm.ack_seq != seq) {
        if ((time_us_32() - t0) > timeout_us) {
            return false;
        }
        tight_loop_contents();
    }
    return true;
}

static mp_obj_t fm_set_hw_flags(size_t n_args, const mp_obj_t *args) {
    (void)n_args;
    int32_t d_inv = mp_obj_get_int(args[0]) ? 1 : 0;
    int32_t p_inv = mp_obj_get_int(args[1]) ? 1 : 0;
    int32_t enc_sign = mp_obj_get_int(args[2]) >= 0 ? 1 : -1;
    int32_t out_sign = mp_obj_get_int(args[3]) >= 0 ? 1 : -1;
    int32_t flags = (d_inv ? 1 : 0) | (p_inv ? 2 : 0) |
                    (enc_sign < 0 ? 4 : 0) | (out_sign < 0 ? 8 : 0);
    if (g_fm.core1_active) {
        if (!fm_send_cmd_wait(FM_CMD_SET_FLAGS, flags, 0, 20000u)) {
            return mp_const_false;
        }
    } else {
        g_fm.d_inv = d_inv;
        g_fm.p_inv = p_inv;
        g_fm.enc_sign = enc_sign;
        g_fm.out_sign = out_sign;
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(fm_set_hw_flags_obj, 4, 4, fm_set_hw_flags);

static mp_obj_t fm_command(size_t n_args, const mp_obj_t *args) {
    int32_t cmd = mp_obj_get_int(args[0]);
    int32_t a0 = (n_args >= 2) ? mp_obj_get_int(args[1]) : 0;
    int32_t a1 = (n_args >= 3) ? mp_obj_get_int(args[2]) : 0;
    return fm_send_cmd_wait(cmd, a0, a1, 20000u) ? mp_const_true : mp_const_false;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(fm_command_obj, 1, 3, fm_command);

static mp_obj_t fm_read_status(mp_obj_t buf_obj) {
    mp_buffer_info_t bi;
    mp_get_buffer_raise(buf_obj, &bi, MP_BUFFER_WRITE);
    if (bi.len < 26 * sizeof(int32_t)) {
        mp_raise_ValueError(MP_ERROR_TEXT("status buffer needs 26 int32s"));
    }
    __asm volatile ("dmb" ::: "memory");
    int32_t *out = (int32_t *)bi.buf;
    out[0]  = g_fm.pub_state;
    out[1]  = g_fm.pub_result;
    out[2]  = g_fm.pub_pos;
    out[3]  = g_fm.pub_target;
    out[4]  = g_fm.pub_mot_pos;
    out[5]  = g_fm.pub_enc_ok;
    out[6]  = g_fm.pub_last_err;
    out[7]  = g_fm.pub_vel_tps;
    out[8]  = g_fm.pub_x_ref;
    out[9]  = g_fm.pub_v_ref;
    out[10] = g_fm.pub_drive_duty;
    out[11] = g_fm.pub_peel_duty;
    out[12] = g_fm.pub_peel_state;
    out[13] = g_fm.drive_ma;
    out[14] = g_fm.peel_ma;
    out[15] = g_fm.v10_mv;
    out[16] = g_fm.vdc_mv;
    out[17] = g_fm.temp_q4;
    out[18] = g_fm.pub_moves;
    out[19] = (int32_t)g_fm.max_loop_us;
    out[20] = (int32_t)g_fm.overruns;
    out[21] = (int32_t)g_fm.heart;
    out[22] = g_fm.last_film_ok;
    out[23] = g_fm.film_warn_count;
    out[24] = (int32_t)g_fm.core1_active;
    out[25] = (int32_t)g_fm.trace_count;
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(fm_read_status_obj, fm_read_status);

static mp_obj_t fm_read_adc(mp_obj_t buf_obj) {
    mp_buffer_info_t bi;
    mp_get_buffer_raise(buf_obj, &bi, MP_BUFFER_WRITE);
    if (bi.len < 5 * sizeof(int32_t)) {
        mp_raise_ValueError(MP_ERROR_TEXT("adc buffer needs 5 int32s"));
    }
    int32_t *out = (int32_t *)bi.buf;
    out[0] = g_fm.vdc_mv;
    out[1] = g_fm.v10_mv;
    out[2] = g_fm.drive_ma;
    out[3] = g_fm.peel_ma;
    out[4] = g_fm.temp_q4;
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(fm_read_adc_obj, fm_read_adc);

static mp_obj_t fm_read_out_enc(mp_obj_t buf_obj) {
    mp_buffer_info_t bi;
    mp_get_buffer_raise(buf_obj, &bi, MP_BUFFER_WRITE);
    if (bi.len < 9 * sizeof(int32_t)) {
        mp_raise_ValueError(MP_ERROR_TEXT("out_enc buffer needs 9 int32s"));
    }
    __asm volatile ("dmb" ::: "memory");
    int32_t *out = (int32_t *)bi.buf;
    out[0] = g_fm.out_raw_angle;
    out[1] = g_fm.out_mg;
    out[2] = g_fm.enc_ok;
    out[3] = g_fm.out_reads;
    out[4] = g_fm.out_crc_errs;
    out[5] = g_fm.out_field_errs;
    out[6] = g_fm.out_last_err;
    out[7] = g_fm.out_accum;
    out[8] = g_fm.out_timeouts;
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(fm_read_out_enc_obj, fm_read_out_enc);

static mp_obj_t fm_get_trace(void) {
    fm_trace_sample_t *snap = m_new(fm_trace_sample_t, FM_TRACE_CAP);
    uint32_t cnt = 0u;
    uint32_t stride = g_fm.trace_stride;
    for (int attempt = 0; attempt < 8; attempt++) {
        uint32_t t0 = time_us_32();
        uint32_t s1 = g_fm.trace_seq;
        while ((s1 & 1u) && (time_us_32() - t0) < 50u) {
            tight_loop_contents();
            s1 = g_fm.trace_seq;
        }
        __asm volatile ("dmb" ::: "memory");
        cnt = g_fm.trace_count;
        if (cnt > FM_TRACE_CAP) cnt = FM_TRACE_CAP;
        stride = g_fm.trace_stride;
        if (cnt > 0u) {
            memcpy(snap, (const void *)g_trace, cnt * sizeof(fm_trace_sample_t));
        }
        __asm volatile ("dmb" ::: "memory");
        if (g_fm.trace_seq == s1 && !(s1 & 1u)) {
            break;
        }
    }
    uint32_t period_us = stride * g_fm.period_us;
    mp_obj_t bytes_obj = mp_obj_new_bytes((const byte *)snap, cnt * sizeof(fm_trace_sample_t));
    m_del(fm_trace_sample_t, snap, FM_TRACE_CAP);
    mp_obj_t tup[2] = {
        MP_OBJ_NEW_SMALL_INT((mp_int_t)period_us),
        bytes_obj,
    };
    return mp_obj_new_tuple(2, tup);
}
static MP_DEFINE_CONST_FUN_OBJ_0(fm_get_trace_obj, fm_get_trace);

static mp_obj_t fm_all_off(void) {
    if (g_fm.hw_init) {
        // Prefer cooperative FM_CMD_ALL_OFF so Core 1 latches coast_hold cleanly.
        if (g_fm.core1_active && fm_send_cmd_wait(FM_CMD_ALL_OFF, 0, 0, 2000u)) {
            return mp_const_none;
        }
        // Fallback when Core 1 is inactive or hung (e.g. watchdog timeout): kill PWM & pins directly.
        g_fm.core1_should_run = 0u;
        hw_clear_bits(&pwm_hw->en, (1u << g_fm.trig_slice) | (1u << g_fm.drive_slice) | (1u << g_fm.peel_slice));
        pwm_hw->slice[g_fm.drive_slice].cc = 0u;
        pwm_hw->slice[g_fm.peel_slice].cc = 0u;
        g_fm.drive_cc_last = 0;
        g_fm.peel_cc_last = 0;
        fm_drive_motor_gpios_low();
        // Core 1 did not ack within 2 ms: treat it as hung. Reset it and clear core1_active so
        // status[_S_RUNNING] drops to 0, Core 0 stops issuing commands, and the heartbeat
        // supervisor latches instead of re-tripping every tick. deinit()/init() restarts it.
        if (g_fm.core1_active) {
            multicore_reset_core1();
            g_fm.core1_active = 0u;
        }
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(fm_all_off_obj, fm_all_off);

static const mp_rom_map_elem_t fm_module_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR__feeder_motion) },
    { MP_ROM_QSTR(MP_QSTR_init), MP_ROM_PTR(&fm_init_obj) },
    { MP_ROM_QSTR(MP_QSTR_deinit), MP_ROM_PTR(&fm_deinit_obj) },
    { MP_ROM_QSTR(MP_QSTR_configure), MP_ROM_PTR(&fm_configure_obj) },
    { MP_ROM_QSTR(MP_QSTR_set_hw_flags), MP_ROM_PTR(&fm_set_hw_flags_obj) },
    { MP_ROM_QSTR(MP_QSTR_command), MP_ROM_PTR(&fm_command_obj) },
    { MP_ROM_QSTR(MP_QSTR_read_status), MP_ROM_PTR(&fm_read_status_obj) },
    { MP_ROM_QSTR(MP_QSTR_read_adc), MP_ROM_PTR(&fm_read_adc_obj) },
    { MP_ROM_QSTR(MP_QSTR_read_out_enc), MP_ROM_PTR(&fm_read_out_enc_obj) },
    { MP_ROM_QSTR(MP_QSTR_get_trace), MP_ROM_PTR(&fm_get_trace_obj) },
    { MP_ROM_QSTR(MP_QSTR_all_off), MP_ROM_PTR(&fm_all_off_obj) },
};
static MP_DEFINE_CONST_DICT(fm_module_globals, fm_module_globals_table);

const mp_obj_module_t mp_module_feeder_motion = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&fm_module_globals,
};

MP_REGISTER_MODULE(MP_QSTR__feeder_motion, mp_module_feeder_motion);

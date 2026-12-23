/*
 * Copyright (c) 2026 ibScale
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

// -----------------------------------------------------
// NOTE: THIS HEADER IS ALSO INCLUDED BY ASSEMBLER SO
//       SHOULD ONLY CONSIST OF PREPROCESSOR DIRECTIVES
// -----------------------------------------------------

#ifndef _BOARDS_PHOTONFEEDERRP2350_H
#define _BOARDS_PHOTONFEEDERRP2350_H

pico_board_cmake_set(PICO_PLATFORM, rp2350)

// For board detection
#define PHOTONFEEDERRP2350

// --- RP2350 VARIANT ---
// RP2354A uses the RP2350A package (30 GPIOs / QFN-60 with internal 2MB stacked flash)
#define PICO_RP2350A 1

// --- RS-485 UART ---
// Do not define PICO_DEFAULT_UART*: Pico SDK stdio/panic output must never go onto the shared
// RS-485 bus. hal/rs485.py configures UART0 explicitly; the pin map lives in firmware/defaults.py.

// --- FLASH ---
#define PICO_BOOT_STAGE2_CHOOSE_W25Q080 1

#ifndef PICO_FLASH_SPI_CLKDIV
#define PICO_FLASH_SPI_CLKDIV 2
#endif

pico_board_cmake_set_default(PICO_FLASH_SIZE_BYTES, (2 * 1024 * 1024))
#ifndef PICO_FLASH_SIZE_BYTES
#define PICO_FLASH_SIZE_BYTES (2 * 1024 * 1024)
#endif

pico_board_cmake_set_default(PICO_RP2350_A2_SUPPORTED, 1)
#ifndef PICO_RP2350_A2_SUPPORTED
#define PICO_RP2350_A2_SUPPORTED 1
#endif

// Core 1 runs _feeder_motion entirely in SRAM with zero XIP access and does not register
// multicore_lockout, so Core 0 flash_safe_execute() calls (rom_flash_op, rom_explicit_buy)
// must treat Core 1 as safe during flash erase/program operations.
#ifndef PICO_FLASH_ASSUME_CORE1_SAFE
#define PICO_FLASH_ASSUME_CORE1_SAFE 1
#endif

// Fallback PICOBIN IMAGE_DEF version (overridden by mpconfigboard.cmake from firmware/__init__.py)
#ifndef PICO_CRT0_VERSION_MAJOR
#define PICO_CRT0_VERSION_MAJOR 2
#endif
#ifndef PICO_CRT0_VERSION_MINOR
#define PICO_CRT0_VERSION_MINOR 0
#endif

// --- CRYSTAL (12 MHz ABM8-272-T3 + 1k series damping) ---
#ifndef PICO_XOSC_STARTUP_DELAY_MULTIPLIER
#define PICO_XOSC_STARTUP_DELAY_MULTIPLIER 64
#endif

#endif // _BOARDS_PHOTONFEEDERRP2350_H

// SPDX-License-Identifier: GPL-3.0-only
// Copyright (C) 2026 ibScale
// Board and hardware specific configuration
#define MICROPY_HW_BOARD_NAME                   "PhotonFeederRP2350"

#ifndef PICO_FLASH_SIZE_BYTES
#define PICO_FLASH_SIZE_BYTES                   (2 * 1024 * 1024)
#endif

// No I2C or SPI peripherals are enabled by default on this board: UART0 (GP0-3) is reserved for
// RS-485 with explicit pins in hal/rs485.py, GP4 is 1-Wire, GP5-7 are reserved (must stay Hi-Z by
// default), and GP8-9 are the J2 quadrature encoder. Pins must always be passed explicitly.
#define MICROPY_HW_I2C_NO_DEFAULT_PINS          (1)
#define MICROPY_HW_SPI_NO_DEFAULT_PINS          (1)
#define MICROPY_HW_UART_NO_DEFAULT_PINS         (1)

// Safely stop Core 1 SRAM motion loop, PWM slices, and DMA channels before soft reboot.
void feeder_motion_soft_reset(void);
#define MICROPY_BOARD_START_SOFT_RESET()        feeder_motion_soft_reset()

# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
# cmake file for PhotonFeederRP2350 (Raspberry Pi RP2354A)

# The board header defines hardware configuration for the RP2354A
list(APPEND PICO_BOARD_HEADER_DIRS ${MICROPY_BOARD_DIR})
set(PICO_BOARD "photonfeederrp2350")
set(PICO_PLATFORM "rp2350")

# RP2354A has 30 GPIOs (QFN-60 package)
set(PICO_NUM_GPIOS 30)

# RP2354A has 2MB internal stacked flash (2097152 bytes)
set(PICO_FLASH_SIZE_BYTES 2097152 CACHE INTERNAL "")

# Freeze manifest and modules
set(MICROPY_FROZEN_MANIFEST ${MICROPY_BOARD_DIR}/manifest.py)

# RP2354A has 2MB internal flash partitioned for native RP2350 A/B OTA:
#   0x000000..0x000FFF (4 KB)   singleton PICOBIN partition table
#   0x001000..0x0E0FFF (896 KB) Partition 0: Firmware A
#   0x0E1000..0x1C0FFF (896 KB) Partition 1: Firmware B
#   0x1C1000..0x1FEFFF (248 KB) Partition 2: LittleFS data (/sysconfig.json, /ota/*)
#   0x1FF000..0x1FFFFF (4 KB)   unused (kept free for the A2-only RP2350-E10 UF2 block)
# Reserve 2097152 - 917504 = 1179648 bytes so the linker enforces LENGTH(FLASH) = 896 KB.
if(NOT DEFINED MICROPY_HW_FLASH_STORAGE_BYTES)
    set(MICROPY_HW_FLASH_STORAGE_BYTES 1179648)
endif()

# Embed firmware semantic version into PICOBIN IMAGE_DEF for RP2350 A/B version ordering.
set(FW_MAJOR 2)
set(FW_MINOR_PACKED 0)
if(EXISTS "${MICROPY_BOARD_DIR}/firmware/__init__.py")
    file(READ "${MICROPY_BOARD_DIR}/firmware/__init__.py" _FW_INIT_CONTENT)
    if(_FW_INIT_CONTENT MATCHES "__version__[ \t]*=[ \t]*[\"']([0-9]+)\\.([0-9]+)\\.([0-9]+)")
        set(FW_MAJOR "${CMAKE_MATCH_1}")
        math(EXPR FW_MINOR_PACKED "${CMAKE_MATCH_2} * 256 + ${CMAKE_MATCH_3}")
    endif()
endif()
add_compile_definitions(
    PICO_CRT0_VERSION_MAJOR=${FW_MAJOR}
    PICO_CRT0_VERSION_MINOR=${FW_MINOR_PACKED}
)

# SRAM Core 1 5 kHz motion control & PWM-DMA current engine + native RP2350 A/B OTA module
list(APPEND USER_C_MODULES
    ${MICROPY_BOARD_DIR}/cmodules/feeder_motion/micropython.cmake
    ${MICROPY_BOARD_DIR}/cmodules/feeder_ota/micropython.cmake
)

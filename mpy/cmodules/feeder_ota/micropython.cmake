# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
add_library(usermod_feeder_ota INTERFACE)

target_sources(usermod_feeder_ota INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/feeder_ota.c
)

target_include_directories(usermod_feeder_ota INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}
    ${PICO_SDK_PATH}/src/common/boot_picobin_headers/include
    ${PICO_SDK_PATH}/src/common/boot_picoboot_headers/include
)

target_link_libraries(usermod INTERFACE usermod_feeder_ota)

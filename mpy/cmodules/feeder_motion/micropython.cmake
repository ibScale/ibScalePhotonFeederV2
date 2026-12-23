# SPDX-License-Identifier: GPL-3.0-only
# Copyright (C) 2026 ibScale
add_library(usermod_feeder_motion INTERFACE)

target_sources(usermod_feeder_motion INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/feeder_motion.c
)

target_include_directories(usermod_feeder_motion INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(usermod INTERFACE usermod_feeder_motion)

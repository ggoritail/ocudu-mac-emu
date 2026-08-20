# SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
# SPDX-License-Identifier: BSD-3-Clause-Open-MPI
# Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

add_library(ocudu_mac_emu STATIC
        bler_curve_table.cpp
        emulated_channel.cpp
        fading_process.cpp
        mac_emu_slot_clock.cpp
        softue/macemu_downlink_translator.cpp
        softue/macemu_softue_phy.cpp
        softue/macemu_transport.cpp
        softue/macemu_ue_registry.cpp
        softue/macemu_uplink_translator.cpp)
target_link_libraries(ocudu_mac_emu ocudulog ocudu_support ocudu_mac sched_support)
# The CQI a UE reports has to map back to the MCS the scheduler will then pick, so the emulator derives it with the
# scheduler's own table rather than a copy that could drift from it.
target_include_directories(ocudu_mac_emu PRIVATE ${CMAKE_SOURCE_DIR})

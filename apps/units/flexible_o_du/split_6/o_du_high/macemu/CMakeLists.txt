# SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
# SPDX-License-Identifier: BSD-3-Clause-Open-MPI
# Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

# Defines create_split6_plugin() with the MAC emulator instead of the dummy. Consumed together with the
# "unbound" split-6 unit (which leaves that symbol undefined); see apps/du/CMakeLists.txt for why link order
# against the plugin-bound unit cannot do this.
add_library(ocudu_macemu_split6_plugin STATIC macemu_channel_scenario.cpp macemu_split6_plugin.cpp)
target_include_directories(ocudu_macemu_split6_plugin PRIVATE ${CMAKE_SOURCE_DIR} ${CMAKE_SOURCE_DIR}/external)
target_link_libraries(ocudu_macemu_split6_plugin ocudu_mac_emu yaml-cpp)

// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#pragma once

#include "lib/du/du_high/mac_emu/emulated_channel.h"
#include "ocudu/adt/flat_map.h"
#include <optional>
#include <string>

namespace ocudu {

/// \brief A channel scenario: which radio conditions each software UE stands in.
///
/// The file layout follows the shape MAC-Gyver's mac-emu uses for the same job -- named path-loss models bound to
/// groups of UE ids -- so a scenario written for one can be transcribed for the other. The layout is followed;
/// none of that project's code is.
///
/// \note Keys this parser does not implement are REJECTED, not skipped. A scenario naming a fading profile that
/// silently ran with a static channel would be the worst kind of failure: every result plausible, every result
/// wrong. Refusing loudly is the same policy the channel model itself applies to an unreadable curve library.
struct macemu_channel_scenario {
  /// Cell-wide radio parameters, applied over the emulator's defaults when present.
  std::optional<float> gnb_tx_power_dbm;
  std::optional<float> gnb_antenna_gain_dbi;
  std::optional<float> gnb_noise_figure_db;
  std::optional<float> ue_noise_figure_db;
  /// Fraction of transport blocks that fail regardless of SNR. The emulator's default is a borrowed measurement.
  std::optional<float> error_floor;
  /// Directory of fitted BLER curves. May instead come from the command line; one of the two must be set.
  std::optional<std::string> bler_curve_dir;
  /// PUCCH short-format missed detection: receiver delay window, timing noise, and its correlation time.
  /// Rig-level, not per-UE -- each profile's miss rate emerges from its own delay spread. Absent means off.
  std::optional<float> pucch_dtx_window_ns;
  std::optional<float> pucch_dtx_sigma_ns;
  std::optional<float> pucch_dtx_tcorr_ms;

  /// Conditions for a UE whose id has no entry in \ref per_ue.
  odu::emulated_ue_channel ue_default;
  /// Conditions per wire ue_id (the softmodem's node number).
  flat_map<uint8_t, odu::emulated_ue_channel> per_ue;
};

/// \brief Loads a scenario, terminating the application with a stated reason on any error.
///
/// Fatal rather than recoverable by design: a cell that starts without the channel it was configured with would
/// produce results that are wrong in a way nothing reports.
macemu_channel_scenario load_macemu_channel_scenario(const std::string& path);

} // namespace ocudu

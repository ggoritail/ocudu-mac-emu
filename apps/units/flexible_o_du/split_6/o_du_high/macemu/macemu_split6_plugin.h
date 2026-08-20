// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#pragma once

#include "apps/units/flexible_o_du/split_6/o_du_high/split6_plugin.h"
#include <string>

namespace ocudu {

/// \brief Split 6 plugin whose O-DU low is a link to software UEs rather than a radio.
///
/// Split 6 already puts the cell's FAPI P7 boundary on the outside of the O-DU high, which is exactly where a
/// PHY-less emulation has to sit. This plugin fills that boundary with \c macemu_softue_phy: the cell's downlink
/// is written to a UDP link that real OAI UE stacks read, their transmissions come back the same way, and the
/// channel model decides what the radio would have done to each transport block.
///
/// Nothing above the boundary changes. The DU high, its scheduler and the deployed FAPI translation layer are the
/// same code that drives a radio, which is the property the whole emulation exists to preserve.
class macemu_split6_plugin : public split6_plugin
{
public:
  // See interface for documentation.
  void on_parsing_configuration_registration(CLI::App& app) override;

  // See interface for documentation.
  bool on_configuration_validation() const override { return true; }

  // See interface for documentation. Also captures the cell's PRB count -- see the member below.
  bool is_ran_config_supported(const odu::du_high_ran_config& configuration) const override;

  // See interface for documentation.
  void on_loggers_registration() override;

  // See interface for documentation.
  std::unique_ptr<fapi_adaptor::phy_fapi_adaptor>
  create_fapi_adaptor(const fapi_adaptor::split6_o_du_low_fapi_adaptor_configuration& fapi_cfg,
                      const o_du_unit_dependencies&                                   dependencies) override;

  // See interface for documentation.
  void fill_worker_manager_config(worker_manager_config& config) override {}

private:
  /// Base of the UDP port block the UEs attach on. Default interoperates with a UE built against the reference.
  unsigned port_base = 3609;
  /// Directory of fitted BLER curves. Empty leaves the link lossless.
  std::string bler_curve_dir;
  /// Path loss every UE starts at, in dB.
  double pathloss_db = 90.0;
  /// absoluteFrequencySSB the cell broadcasts. The UEs' RRC derives security keys from it.
  unsigned ssb_arfcn = 0;
  /// Channel scenario file: which radio conditions each UE stands in. Empty means every UE gets --pathloss_db.
  std::string channel_config;
  /// MAC-EMU log level. debug shows every measurement sent (the model's end of the CQI reporting loop).
  std::string log_level = "info";

  /// \brief The cell's PRB count, captured from the RAN configuration.
  ///
  /// The downlink budget spreads the cell's transmit power over the carrier, so the channel model needs the real
  /// PRB count -- its 273-PRB default overstates a 51-PRB cell's per-subcarrier power by ~7 dB. The FAPI adaptor
  /// config this plugin is handed does not carry it; the RAN-config validation hook is the one place the full
  /// cell configuration passes through this class, hence the capture there. Mutable because that hook is const.
  mutable unsigned cell_nof_prbs = 0;
};

} // namespace ocudu

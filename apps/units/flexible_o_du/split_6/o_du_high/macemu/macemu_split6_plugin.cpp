// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "macemu_split6_plugin.h"
#include "macemu_channel_scenario.h"
#include "apps/units/flexible_o_du/o_du_unit.h"
#include "apps/units/flexible_o_du/split_6/o_du_high/split6_o_du_low_fapi_adaptor_configuration.h"
#include "lib/du/du_high/mac_emu/mac_emu_slot_clock.h"
#include "lib/du/du_high/mac_emu/softue/macemu_softue_phy.h"
#include "ocudu/du/du_high/du_high_configuration.h"
#include "ocudu/fapi/p5/p5_requests_gateway.h"
#include "ocudu/fapi_adaptor/phy/p5/phy_fapi_p5_sector_adaptor.h"
#include "ocudu/fapi_adaptor/phy/p7/phy_fapi_p7_sector_adaptor.h"
#include "ocudu/fapi_adaptor/phy/phy_fapi_adaptor.h"
#include "ocudu/ocudulog/ocudulog.h"
#include "external/CLI/CLI11.hpp"

using namespace ocudu;

namespace {

/// \brief Presents the software-UE link to the O-DU high as if it were a PHY behind FAPI.
///
/// One cell. The P7 half is the emulation proper; the P5 half accepts the cell configuration exchange and does
/// nothing with it, because there is no radio to configure -- the parameters that matter to a UE reach it through
/// the SSB and SIB the cell already broadcasts over the link.
class macemu_fapi_adaptor : public fapi_adaptor::phy_fapi_adaptor,
                            fapi_adaptor::phy_fapi_sector_adaptor,
                            fapi_adaptor::phy_fapi_p7_sector_adaptor,
                            fapi_adaptor::phy_fapi_p5_sector_adaptor
{
  /// Accepts the cell configuration exchange. There is no radio to program, and the O-DU high does not wait on a
  /// response to proceed.
  class p5_gateway_sink : public fapi::p5_requests_gateway
  {
  public:
    void send_param_request(const fapi::param_request& msg) override {}
    void send_config_request(const fapi::config_request& msg) override {}
    void send_start_request(const fapi::start_request& msg) override {}
    void send_stop_request(const fapi::stop_request& msg) override {}
  };

public:
  macemu_fapi_adaptor(const odu::macemu_softue_phy_config& phy_cfg, const odu::mac_emu_slot_clock_config& clock_cfg) :
    logger(ocudulog::fetch_basic_logger("MAC-EMU")), phy(phy_cfg), clock(clock_cfg)
  {
  }

  // See interface for documentation.
  void start() override
  {
    report_error_if_not(phy.start(),
                        "MAC emulator: could not open the link the UEs attach on. Is another cell already using "
                        "these ports?");
    logger.info("MAC emulator: link open, waiting for software UEs.");

    // The clock is what makes this a PHY: it paces the cell at the real slot rate, and every slot it hands the
    // link its turn to report what arrived and to tell the UEs the slot has advanced.
    //
    // The clock's own health is logged alongside the link stats: this thread runs without real-time priority
    // when the binary lacks CAP_SYS_NICE, and on a loaded host that shows up as late slots and jumps that mimic
    // channel problems. Making the jitter visible is what tells those apart.
    clock.start([this](slot_point sl) {
      phy.on_slot(sl);
      if (sl.count() % 4000 == 0 and logger.info.enabled()) {
        const auto m = clock.get_metrics();
        logger.info("MAC emulator clock: slots={} late={} max_jitter={}us avg_jitter={}us",
                    m.nof_slots,
                    m.nof_late_slots,
                    m.max_jitter_ns / 1000,
                    m.nof_slots != 0 ? (m.sum_jitter_ns / m.nof_slots) / 1000 : 0);
      }
    });
  }

  // See interface for documentation.
  void stop() override
  {
    clock.stop();
    const auto metrics = clock.get_metrics();
    logger.info("MAC emulator: stopped after {} slots ({} late, max jitter {} ns).",
                metrics.nof_slots,
                metrics.nof_late_slots,
                metrics.max_jitter_ns);
  }

  // See interface for documentation.
  fapi_adaptor::phy_fapi_sector_adaptor& get_sector_adaptor(unsigned cell_id) override { return *this; }

  // See interface for documentation.
  fapi_adaptor::phy_fapi_p7_sector_adaptor& get_p7_sector_adaptor() override { return *this; }

  // See interface for documentation.
  fapi_adaptor::phy_fapi_p5_sector_adaptor& get_p5_sector_adaptor() override { return *this; }

  // See interface for documentation.
  fapi::p5_requests_gateway& get_p5_requests_gateway() override { return p5_gateway; }

  // See interface for documentation.
  void set_p5_responses_notifier(fapi::p5_responses_notifier& p5_notifier) override {}

  // See interface for documentation.
  fapi::p7_requests_gateway& get_p7_requests_gateway() override { return phy; }

  // See interface for documentation.
  fapi::p7_last_request_notifier& get_p7_last_request_notifier() override { return phy; }

  // See interface for documentation.
  void set_error_indication_notifier(fapi::error_indication_notifier& fapi_error_notifier) override {}

  /// \brief Takes the notifier the link reports uplink on.
  ///
  /// Held until the slot notifier arrives too: \c macemu_softue_phy wants both at once, and split 6 sets them in
  /// two separate calls.
  void set_p7_indications_notifier(fapi::p7_indications_notifier& fapi_notifier) override
  {
    indications = &fapi_notifier;
    connect_if_ready();
  }

  // See interface for documentation.
  void set_p7_slot_indication_notifier(fapi::p7_slot_indication_notifier& notifier) override
  {
    slot_notifier = &notifier;
    connect_if_ready();
  }

private:
  void connect_if_ready()
  {
    if (indications != nullptr and slot_notifier != nullptr) {
      phy.connect(*indications, *slot_notifier);
    }
  }

  ocudulog::basic_logger&        logger;
  p5_gateway_sink                p5_gateway;
  odu::macemu_softue_phy         phy;
  odu::mac_emu_slot_clock        clock;
  fapi::p7_indications_notifier* indications   = nullptr;
  fapi::p7_slot_indication_notifier* slot_notifier = nullptr;
};

} // namespace

void macemu_split6_plugin::on_parsing_configuration_registration(CLI::App& app)
{
  CLI::App* section = app.add_subcommand("macemu", "MAC emulator: serve software UEs instead of a radio")
                          ->configurable();
  section->add_option("--port_base", port_base, "Base of the UDP port block the UEs attach on")
      ->capture_default_str();
  section->add_option("--bler_curves", bler_curve_dir, "Directory of fitted BLER curves. Empty leaves the link lossless")
      ->capture_default_str();
  section->add_option("--pathloss_db", pathloss_db, "Path loss every UE starts at, in dB")->capture_default_str();
  section->add_option("--ssb_arfcn", ssb_arfcn, "absoluteFrequencySSB the cell broadcasts")->capture_default_str();
  section
      ->add_option("--channel_config",
                   channel_config,
                   "Channel scenario file: which radio conditions each UE stands in. Requires BLER curves")
      ->capture_default_str();
  section
      ->add_option("--log_level",
                   log_level,
                   "MAC-EMU log level. debug shows every measurement sent, for closing the CQI reporting loop")
      ->capture_default_str();
}

bool macemu_split6_plugin::is_ran_config_supported(const odu::du_high_ran_config& configuration) const
{
  if (not configuration.cells.empty()) {
    cell_nof_prbs = configuration.cells.front().ran.dl_cfg_common.init_dl_bwp.generic_params.crbs.length();
  }
  return true;
}

void macemu_split6_plugin::on_loggers_registration()
{
  auto level = ocudulog::str_to_basic_level(log_level);
  ocudulog::fetch_basic_logger("MAC-EMU").set_level(level.value_or(ocudulog::basic_levels::info));
}

std::unique_ptr<fapi_adaptor::phy_fapi_adaptor>
macemu_split6_plugin::create_fapi_adaptor(const fapi_adaptor::split6_o_du_low_fapi_adaptor_configuration& fapi_cfg,
                                          const o_du_unit_dependencies&                                   dependencies)
{
  report_error_if_not(fapi_cfg.cells.size() == 1,
                      "MAC emulator: one cell only, {} were configured",
                      fapi_cfg.cells.size());
  const subcarrier_spacing scs = fapi_cfg.cells.front().scs_common;

  odu::macemu_softue_phy_config phy_cfg;
  phy_cfg.scs                    = scs;
  phy_cfg.channel.scs            = scs;
  phy_cfg.channel.bler_curve_dir = bler_curve_dir;
  phy_cfg.ssb_arfcn              = ssb_arfcn;
  phy_cfg.port_base              = static_cast<uint16_t>(port_base);
  // This class is the PHY here, so it owns slot timing.
  phy_cfg.drives_slot_indication = true;
  phy_cfg.default_ue_channel.pathloss_db = static_cast<float>(pathloss_db);

  // The real carrier width, captured from the RAN config. Without it the DL budget spreads the cell's power over
  // the model's 273-PRB default, overstating a narrow cell's per-subcarrier SNR.
  if (cell_nof_prbs != 0) {
    phy_cfg.channel.nof_cell_prbs = cell_nof_prbs;
  }

  if (not channel_config.empty()) {
    const macemu_channel_scenario scenario = load_macemu_channel_scenario(channel_config);
    if (scenario.gnb_tx_power_dbm) {
      phy_cfg.channel.gnb_tx_power_dbm = *scenario.gnb_tx_power_dbm;
    }
    if (scenario.gnb_antenna_gain_dbi) {
      phy_cfg.channel.gnb_antenna_gain_dbi = *scenario.gnb_antenna_gain_dbi;
    }
    if (scenario.gnb_noise_figure_db) {
      phy_cfg.channel.gnb_noise_figure_db = *scenario.gnb_noise_figure_db;
    }
    if (scenario.ue_noise_figure_db) {
      phy_cfg.channel.ue_noise_figure_db = *scenario.ue_noise_figure_db;
    }
    if (scenario.error_floor) {
      phy_cfg.channel.error_floor = *scenario.error_floor;
    }
    if (scenario.bler_curve_dir) {
      phy_cfg.channel.bler_curve_dir = *scenario.bler_curve_dir;
    }
    if (scenario.pucch_dtx_window_ns) {
      phy_cfg.channel.pucch_dtx_window_ns = *scenario.pucch_dtx_window_ns;
    }
    if (scenario.pucch_dtx_sigma_ns) {
      phy_cfg.channel.pucch_dtx_sigma_ns = *scenario.pucch_dtx_sigma_ns;
    }
    if (scenario.pucch_dtx_tcorr_ms) {
      phy_cfg.channel.pucch_dtx_tcorr_ms = *scenario.pucch_dtx_tcorr_ms;
    }
    phy_cfg.default_ue_channel = scenario.ue_default;
    phy_cfg.ue_channels        = scenario.per_ue;

    // A scenario over a lossless link is not a scenario: with no curves, every transport block decodes and every
    // CQI reads maximal whatever the path loss says, so the file would change nothing while looking like it did.
    report_error_if_not(not phy_cfg.channel.bler_curve_dir.empty(),
                        "MAC emulator: --channel_config requires BLER curves (bler.curve_dir in the scenario, or "
                        "--bler_curves). Without them the link is lossless and the scenario has no effect.");
  }

  odu::mac_emu_slot_clock_config clock_cfg;
  clock_cfg.scs          = scs;
  clock_cfg.initial_slot = slot_point{scs, 0};

  return std::make_unique<macemu_fapi_adaptor>(phy_cfg, clock_cfg);
}

std::unique_ptr<split6_plugin> ocudu::create_split6_plugin(std::string_view app_name)
{
  return std::make_unique<macemu_split6_plugin>();
}

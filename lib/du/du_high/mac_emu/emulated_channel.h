// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#pragma once

#include "bler_curve_table.h"
#include "fading_process.h"
#include "ocudu/adt/flat_map.h"
#include "ocudu/ran/du_types.h"
#include "ocudu/ran/harq_id.h"
#include "ocudu/ran/pdsch/pdsch_mcs.h"
#include "ocudu/ran/rnti.h"
#include "ocudu/ran/subcarrier_spacing.h"
#include <array>
#include <string>

namespace ocudu::odu {

/// \brief Radio conditions of one emulated UE.
///
/// Path loss is what separates one UE's link from another's: with every UE on the same value the scheduler sees a
/// cell in which no policy can tell its users apart.
struct emulated_ue_channel {
  /// Path loss between the UE and the gNB.
  float pathloss_db = 90.0F;
  /// Gain of the UE's antenna.
  float antenna_gain_dbi = 0.0F;
  /// Power the UE transmits with. Uplink power control is not emulated, so it stays constant.
  float tx_power_dbm = 23.0F;
  /// \brief Small-scale fading, on top of the path loss. Absent means the flat channel this model started with.
  ///
  /// With it, the link is frequency-selective: each transport block is judged by the effective SNR (EESM) over
  /// the PRBs it actually occupied, so where the scheduler places a grant starts to matter.
  std::optional<fading_spec> fading;
  /// \brief Identity of the UE's random draws. Defaults to the RNTI when absent.
  ///
  /// The realization belongs to the UE, not to its current RNTI: a UE that reattaches under a new RNTI must
  /// stand back in the same channel, and a rerun of the same scenario must produce the same cell. Callers that
  /// know a stable identity (the wire ue_id) set it here.
  std::optional<uint32_t> seed_salt;
};

/// Cell-wide radio parameters, and the settings of the model itself.
struct emulated_channel_config {
  /// \brief Directory holding the fitted Richards curves.
  ///
  /// Leaving it empty gives a link that never fails, which is the behaviour the emulator had before the channel
  /// model existed.
  std::string bler_curve_dir;
  /// Subcarrier spacing, which sets the noise bandwidth of one subcarrier.
  subcarrier_spacing scs = subcarrier_spacing::kHz30;
  /// PRBs of the carrier, over which the gNB spreads its transmit power.
  unsigned nof_cell_prbs = 273;
  float    gnb_tx_power_dbm     = 46.0F;
  float    gnb_antenna_gain_dbi = 6.0F;
  float    gnb_noise_figure_db  = 3.0F;
  float    ue_noise_figure_db   = 9.0F;
  /// \brief Fraction of transport blocks that fail however good the link is.
  ///
  /// Fitted curves predict a vanishing BLER at high SNR, while real receivers settle on a floor. Without it a UE in
  /// good conditions never retransmits, and the HARQ paths above are never exercised.
  float error_floor = 1.2e-5F;
  /// BLER a reported CQI is allowed to imply. TS 38.214 Clause 5.2.2.1 puts the target at 10%.
  float cqi_bler_target = 0.1F;
  /// \brief PUCCH short-format missed detection: the receiver's delay window, in nanoseconds. Zero disables it.
  ///
  /// A sequence detector windows the delay domain; when the fading pushes the received energy's centroid past
  /// the window, detection is lost. The window and noise are properties of the receiver rig, not of any UE --
  /// per-channel miss rates emerge from each profile's delay spread. Values borrowed from the reference's fit
  /// (window 475 ns, noise 140 ns gave 0.07%/0.28%/5.4% on TDL-A30/B100/C300), carried with the same status as
  /// the error floor: documented, replaceable, honest about their origin.
  float pucch_dtx_window_ns = 0.0F;
  /// Timing-estimation noise of the detector, one sigma in nanoseconds.
  float pucch_dtx_sigma_ns = 0.0F;
  /// Correlation time of the timing error, in milliseconds. A tracking loop's error has memory; zero means an
  /// independent draw per occasion (the stationary miss rate is the same either way, only the burstiness moves).
  float pucch_dtx_tcorr_ms = 0.0F;
  /// MCS table the CQI report is derived against.
  pdsch_mcs_table dl_mcs_table = pdsch_mcs_table::qam64;
  /// Seed of the per-UE draw, so that a run can be repeated exactly.
  uint32_t seed = 0x1234ABCD;
};

/// \brief Decides how the radio treats each transport block, and what the gNB measures of it.
///
/// Replaces the consequences of waveform processing rather than the processing itself. For every transport block the
/// scheduler grants, a link budget gives the SNR, a fitted Richards curve turns that into an error probability, and
/// one draw decides the outcome. Retransmissions of the same block combine, so a block that failed narrowly succeeds
/// on the next attempt rather than repeating an independent coin flip.
///
/// \note The evaluation runs on the slot path: it allocates nothing, takes no lock and logs nothing.
class emulated_channel
{
public:
  /// \brief Builds the model, loading the curves named by the configuration.
  ///
  /// Returns what went wrong if a curve directory was named but holds nothing usable, rather than silently falling
  /// back to a lossless link.
  static expected<emulated_channel, std::string> create(const emulated_channel_config& cfg);

  /// Starts modelling a UE. Replaces the conditions of a UE that is already known.
  void add_ue(rnti_t rnti, const emulated_ue_channel& channel);

  void rem_ue(rnti_t rnti);

  /// Whether any curve was loaded. Without one every transport block decodes.
  bool has_curves() const { return not curves.empty(); }

  /// \brief SNR of an uplink reception spread over \c nof_prbs PRBs.
  ///
  /// The UE concentrates its transmit power into the allocation it was granted, so a narrow grant arrives at a
  /// higher SNR than a wide one.
  float ul_snr_db(rnti_t rnti, unsigned nof_prbs) const;

  /// \brief SNR the UE observes on the downlink.
  ///
  /// The gNB spreads a fixed transmit power over the whole carrier, so this does not depend on the allocation.
  float dl_snr_db(rnti_t rnti) const;

  /// \brief Decides whether a transport block failed to decode, and advances the UE's combining state.
  ///
  /// \param harq_round 0 for an initial transmission, which restarts the combining, and higher for a retransmission,
  ///                   whose effective SNR adds to what the earlier attempts already delivered.
  /// \return True when the block failed and the transmitter has to try again.
  /// \param rb_start   First PRB of the allocation. With fading, which PRBs the grant sits on decides which part
  ///                    of the frequency response judges it; without, only the count matters (power spreading).
  /// \param slot_count  Current slot, which is what lets a moving channel move.
  bool block_error(rnti_t   rnti,
                   bool     is_downlink,
                   unsigned mcs_table,
                   unsigned mcs,
                   unsigned rb_start,
                   unsigned nof_prbs,
                   unsigned harq_id,
                   unsigned harq_round,
                   uint64_t slot_count);

  /// \brief Whether this PUCCH occasion went undetected: the fading moved the received energy past the
  /// receiver's delay window.
  ///
  /// Only a fading channel can miss -- a flat channel has no delay structure to wander. The caller reports DTX
  /// to the cell, whose own machinery (the same that serves a deployed gNB) treats it as feedback that never
  /// arrived.
  bool pucch_dtx(rnti_t rnti, uint64_t slot_count);

  /// \brief Highest CQI index whose predicted BLER stays within the target, following TS 38.214 Clause 5.2.2.1.
  ///
  /// Derived from the same curves the error decision uses, so what the UE reports and what the link then delivers
  /// agree with each other. Under fading the candidate formats are judged by their wideband effective SNR, each
  /// with its own EESM calibration -- the report tracks the realization the transport blocks will actually meet.
  unsigned dl_cqi(rnti_t rnti, uint64_t slot_count = 0);

private:
  /// Downlink and uplink, in the order \c block_error indexes them.
  static constexpr unsigned NOF_DIRECTIONS = 2;

  struct ue_context {
    emulated_ue_channel channel;
    /// The UE's fading realization. Constructed at add_ue when the conditions ask for one; the construction
    /// allocates, which is why it happens there and never on the per-block path.
    std::optional<fading_process> fading;
    /// Effective SNR accumulated over the attempts of each HARQ process, in linear units.
    std::array<std::array<float, MAX_NOF_HARQS>, NOF_DIRECTIONS> harq_snr_acc{};
    /// Per-UE draw state, so that one UE's outcomes do not depend on how many other UEs the cell holds.
    uint32_t prng_state = 1;
    /// Gauss-Markov state of the PUCCH timing error, unit variance in the stationary limit.
    float  pucch_ou_state  = 0.0F;
    double pucch_ou_last_s = 0.0;
    bool   pucch_ou_init   = false;
  };

  emulated_channel(const emulated_channel_config& cfg_, bler_curve_table curves_);

  const ue_context* find_ue(rnti_t rnti) const;

  /// \brief Unwraps the slot counter into channel time that only moves forward.
  ///
  /// slot_point wraps every 1024 frames (10.24 s). Fed to the channel raw, the wrap turns time backwards: the
  /// fading's lazy refresh never fires again and every realization freezes on whatever the last cycle left --
  /// observed live as a 30 Hz channel that moved for exactly the first 8 seconds after attach. Messages arrive
  /// slightly out of slot order around the wrap, so a stale pre-wrap slot is placed in the period it came from
  /// rather than being allowed to advance the epoch twice.
  uint64_t monotonic_slot(uint64_t raw_slot_count);

  emulated_channel_config cfg;
  bler_curve_table        curves;
  /// Modulus of the raw slot counter: 1024 frames' worth of slots.
  uint64_t slot_wrap_period;
  /// How many times the raw counter has wrapped, and the furthest unwrapped slot seen.
  uint64_t slot_epochs    = 0;
  uint64_t last_mono_slot = 0;
  /// Noise power in one subcarrier, which the link budget subtracts from the received power.
  float thermal_noise_per_sc_dbm;

  flat_map<rnti_t, ue_context> ues;
};

} // namespace ocudu::odu

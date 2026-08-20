// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "channel_prng.h"
#include "emulated_channel.h"
#include "ocudu/ran/slot_point.h"
#include "lib/scheduler/support/mcs_calculator.h"
#include "ocudu/ran/resource_block.h"
#include "ocudu/support/ocudu_assert.h"
#include <cmath>

using namespace ocudu;
using namespace ocudu::odu;

/// Boltzmann constant, in J/K.
static constexpr double BOLTZMANN_CONSTANT = 1.380649e-23;
/// Reference temperature of the receiver's noise, in K.
static constexpr double NOISE_TEMPERATURE_K = 290.0;

/// SNR reported when the link budget leaves no usable signal, low enough that no MCS decodes.
static constexpr float MIN_SNR_DB = -50.0F;

/// Highest CQI index of the tables in TS 38.214 Clause 5.2.2.1.
static constexpr unsigned MAX_CQI = 15;

// The draws come from the shared xorshift core; a per-UE state keeps each UE's sequence independent of how
// many other UEs share the cell, so a run stays reproducible when the UE count changes.
using channel_prng::next_uniform_q32;

emulated_channel::emulated_channel(const emulated_channel_config& cfg_, bler_curve_table curves_) :
  cfg(cfg_),
  curves(std::move(curves_)),
  // 1024 frames of slots: the modulus of slot_point's count at this numerology.
  slot_wrap_period(static_cast<uint64_t>(NOF_SFNS * NOF_SUBFRAMES_PER_FRAME) * get_nof_slots_per_subframe(cfg_.scs))
{
  const double scs_hz      = scs_to_khz(cfg.scs) * 1000.0;
  thermal_noise_per_sc_dbm = static_cast<float>(
      10.0 * std::log10(BOLTZMANN_CONSTANT * NOISE_TEMPERATURE_K * scs_hz) + 30.0);
  ues.reserve(MAX_NOF_DU_UES);
}

expected<emulated_channel, std::string> emulated_channel::create(const emulated_channel_config& cfg)
{
  bler_curve_table curves;
  if (not cfg.bler_curve_dir.empty()) {
    auto loaded = bler_curve_table::load(cfg.bler_curve_dir);
    if (not loaded.has_value()) {
      return make_unexpected(loaded.error());
    }
    curves = std::move(loaded.value());
  }
  return emulated_channel(cfg, std::move(curves));
}

void emulated_channel::add_ue(rnti_t rnti, const emulated_ue_channel& channel)
{
  ue_context& ue = ues[rnti];
  ue.channel     = channel;
  ue.harq_snr_acc = {};
  ue.fading.reset();
  // The draws are keyed by the UE's stable identity when the caller knows one; the RNTI is only the fallback.
  // RNTIs change on every attach, and a realization keyed to one would put a reattaching UE into a different
  // channel and make no two runs of the same scenario alike.
  const uint32_t salt = channel.seed_salt.value_or(to_value(rnti));
  if (channel.fading.has_value()) {
    // Seeded per UE so a run repeats exactly, and two UEs on the same profile still see independent realizations.
    ue.fading.emplace(*channel.fading, cfg.scs, cfg.nof_cell_prbs, cfg.seed ^ (0x9E3779B9u * salt));
  }
  ue.prng_state = cfg.seed ^ (salt * 2654435761U);
  if (ue.prng_state == 0) {
    // xorshift never leaves zero.
    ue.prng_state = 1;
  }
}

void emulated_channel::rem_ue(rnti_t rnti)
{
  ues.erase(rnti);
}

const emulated_channel::ue_context* emulated_channel::find_ue(rnti_t rnti) const
{
  auto it = ues.find(rnti);
  return it != ues.end() ? &it->second : nullptr;
}

float emulated_channel::ul_snr_db(rnti_t rnti, unsigned nof_prbs) const
{
  const ue_context* ue = find_ue(rnti);
  if (ue == nullptr or nof_prbs == 0) {
    return MIN_SNR_DB;
  }
  const float nof_subcarriers = static_cast<float>(nof_prbs * NOF_SUBCARRIERS_PER_RB);
  return ue->channel.tx_power_dbm - 10.0F * std::log10(nof_subcarriers) + ue->channel.antenna_gain_dbi +
         cfg.gnb_antenna_gain_dbi - ue->channel.pathloss_db - thermal_noise_per_sc_dbm - cfg.gnb_noise_figure_db;
}

float emulated_channel::dl_snr_db(rnti_t rnti) const
{
  const ue_context* ue = find_ue(rnti);
  if (ue == nullptr or cfg.nof_cell_prbs == 0) {
    return MIN_SNR_DB;
  }
  const float nof_subcarriers = static_cast<float>(cfg.nof_cell_prbs * NOF_SUBCARRIERS_PER_RB);
  return cfg.gnb_tx_power_dbm - 10.0F * std::log10(nof_subcarriers) + cfg.gnb_antenna_gain_dbi +
         ue->channel.antenna_gain_dbi - ue->channel.pathloss_db - thermal_noise_per_sc_dbm - cfg.ue_noise_figure_db;
}

uint64_t emulated_channel::monotonic_slot(uint64_t raw_slot_count)
{
  uint64_t cand = slot_epochs * slot_wrap_period + raw_slot_count;
  if (cand + slot_wrap_period / 2 < last_mono_slot) {
    // The raw counter wrapped: this slot lives one period further on.
    ++slot_epochs;
    cand += slot_wrap_period;
  } else if (cand > last_mono_slot + slot_wrap_period / 2 and cand >= slot_wrap_period) {
    // A stale message from before the wrap: place it in the period it came from, without moving time forward,
    // or its arrival would make the next current-slot call count the same wrap twice.
    cand -= slot_wrap_period;
  }
  last_mono_slot = std::max(last_mono_slot, cand);
  return cand;
}

bool emulated_channel::pucch_dtx(rnti_t rnti, uint64_t slot_count)
{
  auto it = ues.find(rnti);
  if (it == ues.end() or cfg.pucch_dtx_window_ns <= 0.0F or not it->second.fading.has_value()) {
    return false;
  }
  ue_context& ue = it->second;
  slot_count     = monotonic_slot(slot_count);

  // One unit gaussian from the UE's own stream (Box-Muller, one branch is enough here).
  const float u1 = std::max(next_uniform_q32(ue.prng_state), 1e-7F);
  const float u2 = next_uniform_q32(ue.prng_state);
  float       noise = std::sqrt(-2.0F * std::log(u1)) * std::cos(2.0F * float(M_PI) * u2);

  if (cfg.pucch_dtx_tcorr_ms > 0.0F) {
    // The timing error is a tracking loop's output, so it has memory: an exact Gauss-Markov step over however
    // long since the last occasion. The stationary marginal stays N(0,1), so the miss rate does not depend on
    // the correlation time -- only the burst structure does.
    const double now_s = ue.fading->channel_time(slot_count);
    if (ue.pucch_ou_init) {
      const float rho = std::exp(-static_cast<float>(now_s - ue.pucch_ou_last_s) * 1e3F / cfg.pucch_dtx_tcorr_ms);
      noise           = rho * ue.pucch_ou_state + std::sqrt(std::max(1.0F - rho * rho, 0.0F)) * noise;
    }
    ue.pucch_ou_state  = noise;
    ue.pucch_ou_last_s = now_s;
    ue.pucch_ou_init   = true;
  }

  const float perceived_ns = ue.fading->delay_centroid_ns(slot_count) + cfg.pucch_dtx_sigma_ns * noise;
  return perceived_ns > cfg.pucch_dtx_window_ns;
}

bool emulated_channel::block_error(rnti_t   rnti,
                                   bool     is_downlink,
                                   unsigned mcs_table,
                                   unsigned mcs,
                                   unsigned rb_start,
                                   unsigned nof_prbs,
                                   unsigned harq_id,
                                   unsigned harq_round,
                                   uint64_t slot_count)
{
  auto it = ues.find(rnti);
  if (it == ues.end() or curves.empty() or harq_id >= MAX_NOF_HARQS) {
    // Nothing known about this transmission, so leave the link as it was before the model existed.
    return false;
  }
  ue_context& ue = it->second;
  slot_count     = monotonic_slot(slot_count);

  const unsigned dir    = is_downlink ? 0 : 1;
  float          snr_db = is_downlink ? dl_snr_db(rnti) : ul_snr_db(rnti, nof_prbs);
  if (ue.fading.has_value()) {
    // The budget gives the mean; the realization decides how that mean lands on the PRBs this grant occupies,
    // and EESM maps what landed back onto the AWGN axis the fitted curves live on.
    const span<const float> gains = ue.fading->prb_gains(slot_count);
    const unsigned          first = std::min(rb_start, ue.fading->nof_prbs() - 1);
    const unsigned          count = std::min(nof_prbs, ue.fading->nof_prbs() - first);
    snr_db                        = eesm_effective_snr_db(
        std::pow(10.0F, snr_db / 10.0F), gains.subspan(first, std::max(count, 1u)), eesm_beta(mcs));
  }
  const float snr_lin = std::pow(10.0F, snr_db / 10.0F);

  // Chase combining: every attempt at the same transport block delivers energy that adds to what came before, so the
  // decoder works from the sum rather than from this attempt alone. An initial transmission starts the sum over.
  float& accumulated = ue.harq_snr_acc[dir][harq_id];
  accumulated        = (harq_round == 0) ? snr_lin : accumulated + snr_lin;

  const float combined_snr_db = (accumulated > 0.0F) ? 10.0F * std::log10(accumulated) : MIN_SNR_DB;

  float bler = curves.bler(mcs_table, nof_prbs, mcs, combined_snr_db);
  // A real receiver fails a small fraction of blocks whatever the SNR, which is what keeps HARQ alive on a good link.
  bler = cfg.error_floor + (1.0F - cfg.error_floor) * bler;

  const bool failed = next_uniform_q32(ue.prng_state) < bler;
  if (not failed) {
    // The block is decoded; the next transmission on this process starts a new one.
    accumulated = 0.0F;
  }
  return failed;
}

unsigned emulated_channel::dl_cqi(rnti_t rnti, uint64_t slot_count)
{
  slot_count = monotonic_slot(slot_count);
  auto it = ues.find(rnti);
  if (curves.empty() or it == ues.end()) {
    return MAX_CQI;
  }

  const float       mean_snr_db  = dl_snr_db(rnti);
  const float       mean_snr_lin = std::pow(10.0F, mean_snr_db / 10.0F);
  span<const float> gains;
  if (it->second.fading.has_value()) {
    gains = it->second.fading->prb_gains(slot_count);
  }

  // TS 38.214 Clause 5.2.2.1: report the highest index whose transport format would still decode within the target.
  for (unsigned cqi = MAX_CQI; cqi >= 1; --cqi) {
    std::optional<sch_mcs_index> mcs = map_cqi_to_mcs(cqi, cfg.dl_mcs_table);
    if (not mcs.has_value()) {
      continue;
    }
    // An MCS nobody measured must not be reported as the best one available just because no curve contradicts it.
    if (not curves.has_curve(
            static_cast<unsigned>(cfg.dl_mcs_table), cfg.nof_cell_prbs, static_cast<unsigned>(mcs->value()))) {
      continue;
    }
    // Under fading each candidate format is judged by its own effective SNR: beta depends on the MCS, so a
    // selective realization can pass a robust format while failing a fragile one at the same mean.
    const float snr_db = gains.empty() ? mean_snr_db
                                       : eesm_effective_snr_db(mean_snr_lin, gains, eesm_beta(mcs->value()));
    const float bler =
        curves.bler(static_cast<unsigned>(cfg.dl_mcs_table), cfg.nof_cell_prbs, static_cast<unsigned>(mcs->value()), snr_db);
    if (bler <= cfg.cqi_bler_target) {
      return cqi;
    }
  }
  // Not even the most robust format decodes; CQI 0 is how a UE says the link is out of range.
  return 0;
}

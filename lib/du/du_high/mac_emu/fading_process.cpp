// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "channel_prng.h"
#include "fading_process.h"
#include "ocudu/support/ocudu_assert.h"
#include <algorithm>
#include <cmath>

using namespace ocudu;
using namespace ocudu::odu;

namespace {

/// One row of a TDL table: delay normalized to the delay spread (TR 38.901 eq. 7.7-1) and power in dB.
struct tdl_tap {
  float norm_delay;
  float power_db;
};

// TS 38.104 Table G.2.1.1-2 (TDL-A). Transcribed from the specification and cross-checked against two
// independent transcriptions of the same table before being written down here.
constexpr std::array<tdl_tap, 12> tdl_a_taps{{{0.0000F, -15.5F},
                                              {0.3333F, 0.0F},
                                              {0.5000F, -5.1F},
                                              {0.6667F, -5.1F},
                                              {0.8333F, -9.6F},
                                              {1.6667F, -8.2F},
                                              {2.1667F, -13.1F},
                                              {2.5000F, -11.5F},
                                              {3.5000F, -11.0F},
                                              {4.5000F, -16.2F},
                                              {5.0000F, -16.6F},
                                              {9.6667F, -26.2F}}};

// TS 38.104 Table G.2.1.1-3 (TDL-B).
constexpr std::array<tdl_tap, 12> tdl_b_taps{{{0.0000F, 0.0F},
                                              {0.1000F, -2.2F},
                                              {0.2000F, -0.6F},
                                              {0.3000F, -0.6F},
                                              {0.3500F, -0.3F},
                                              {0.4500F, -1.2F},
                                              {0.5500F, -5.9F},
                                              {1.2000F, -2.2F},
                                              {1.7000F, -0.8F},
                                              {2.4500F, -6.3F},
                                              {3.3000F, -7.5F},
                                              {4.8000F, -7.1F}}};

// TS 38.104 Table G.2.1.1-4 (TDL-C).
constexpr std::array<tdl_tap, 12> tdl_c_taps{{{0.0000F, -6.9F},
                                              {0.2167F, 0.0F},
                                              {0.2333F, -7.7F},
                                              {0.6333F, -2.5F},
                                              {0.6500F, -2.4F},
                                              {0.6667F, -9.9F},
                                              {0.8000F, -8.0F},
                                              {1.0833F, -6.6F},
                                              {1.7333F, -7.1F},
                                              {3.4833F, -13.0F},
                                              {5.0333F, -14.2F},
                                              {8.6500F, -16.0F}}};

span<const tdl_tap> taps_of(tdl_profile profile)
{
  switch (profile) {
    case tdl_profile::tdl_a:
      return tdl_a_taps;
    case tdl_profile::tdl_b:
      return tdl_b_taps;
    case tdl_profile::tdl_c:
    default:
      return tdl_c_taps;
  }
}

} // namespace

fading_process::fading_process(const fading_spec& spec, subcarrier_spacing scs, unsigned nof_prbs_, uint32_t seed) :
  doppler_hz(spec.doppler_hz),
  seconds_per_slot(0.001 / static_cast<double>(get_nof_slots_per_subframe(scs))),
  refresh_period_s(spec.doppler_hz > 0.0F ? 1.0 / (20.0 * spec.doppler_hz) : std::numeric_limits<double>::infinity())
{
  ocudu_assert(nof_prbs_ > 0, "fading_process needs the cell's PRB count");

  const span<const tdl_tap> table = taps_of(spec.profile);
  uint32_t                  state = seed != 0 ? seed : 1u;

  // Tap powers normalized to unit total, so the fading redistributes energy rather than adding or removing it:
  // the link budget stays the sole owner of the mean SNR.
  float total_power = 0.0F;
  for (const tdl_tap& t : table) {
    total_power += std::pow(10.0F, t.power_db / 10.0F);
  }

  taps.reserve(table.size());
  for (const tdl_tap& t : table) {
    tap out{};
    out.amplitude = std::sqrt(std::pow(10.0F, t.power_db / 10.0F) / total_power);
    for (unsigned n = 0; n != nof_sinusoids; ++n) {
      // Clarke's model: arrival angles spread over the circle with a random per-tap rotation, phases uniform.
      const float rotation = 2.0F * float(M_PI) * channel_prng::next_uniform_q24(state);
      out.cos_angle[n]     = std::cos((2.0F * float(M_PI) * (n + 0.5F)) / nof_sinusoids + rotation);
      out.phase[n]         = 2.0F * float(M_PI) * channel_prng::next_uniform_q24(state);
    }
    out.frozen_gain = channel_prng::next_cgauss(state);
    taps.push_back(out);
  }

  delays_ns.reserve(table.size());
  for (const tdl_tap& t : table) {
    delays_ns.push_back(t.norm_delay * spec.delay_spread_ns);
  }

  // The twiddles pair each tap's delay with each PRB's centre frequency once, so a refresh is nothing but
  // complex multiply-adds over this table.
  const double scs_hz = 15000.0 * (1u << to_numerology_value(scs));
  twiddle.resize(static_cast<size_t>(nof_prbs_) * table.size());
  for (unsigned p = 0; p != nof_prbs_; ++p) {
    // PRB centre offset from the carrier centre, in Hz.
    const double f_p = (static_cast<double>(p) - static_cast<double>(nof_prbs_ - 1) / 2.0) * 12.0 * scs_hz;
    for (unsigned l = 0; l != table.size(); ++l) {
      const double tau   = static_cast<double>(table[l].norm_delay) * static_cast<double>(spec.delay_spread_ns) * 1e-9;
      const double angle = -2.0 * M_PI * f_p * tau;
      twiddle[static_cast<size_t>(p) * table.size() + l] = {static_cast<float>(std::cos(angle)),
                                                            static_cast<float>(std::sin(angle))};
    }
  }

  gains.resize(nof_prbs_, 1.0F);

  if (spec.intermittent and spec.doppler_hz > 0.0F) {
    ocudu_assert(spec.pause_min_s > 0.0F and spec.pause_max_s > spec.pause_min_s and spec.move_mean_s > 0.0F,
                 "intermittent mobility needs 0 < pause_min_s < pause_max_s and a positive move_mean_s");
    pause_rate = spec.pause_doppler_hz > 0.0F ? spec.pause_doppler_hz / spec.doppler_hz : 0.0;

    // The schedule draws from its own stream, so switching mobility on does not re-deal the tap realization
    // the UE already had.
    uint32_t mstate = (seed != 0 ? seed : 1u) ^ 0xA5C3D700u;

    const double beta  = spec.pause_beta;
    const double pmin  = spec.pause_min_s;
    const double pmax  = spec.pause_max_s;
    const double mmean = spec.move_mean_s;
    // Pareto truncation constant: P(pause <= pmax) rescaled to one.
    const double trunc = std::pow(pmin / pmax, beta);

    double t      = 0.0;
    double tau    = 0.0;
    bool   moving = false; // A UE attaches while paused.
    // 2000 s outlasts any experiment run so far; past the table the last leg's rate simply continues.
    while (warp.size() < 256 and t < 2000.0) {
      warp.push_back({t, tau, moving});
      const double u = std::clamp(static_cast<double>(channel_prng::next_uniform_q24(mstate)), 1e-7, 1.0 - 1e-7);
      double       dur;
      if (moving) {
        dur = std::clamp(-mmean * std::log(u), 5.0, 600.0);
        tau += dur;
      } else {
        // Truncated Pareto by inverse CDF.
        dur = pmin * std::pow(1.0 - u * (1.0 - trunc), -1.0 / beta);
        tau += pause_rate * dur;
      }
      t += dur;
      moving = not moving;
    }
  }
}

double fading_process::channel_time(uint64_t slot_count) const
{
  const double t = static_cast<double>(slot_count) * seconds_per_slot;
  if (warp.empty()) {
    return t;
  }
  // Last leg starting at or before t. The first leg starts at zero, so the search always lands.
  const auto it = std::upper_bound(
      warp.begin(), warp.end(), t, [](double value, const warp_epoch& e) { return value < e.t; });
  const warp_epoch& leg = *std::prev(it);
  return leg.tau + (t - leg.t) * (leg.moving ? 1.0 : pause_rate);
}

void fading_process::refresh(double time_s)
{
  const unsigned nof_taps = static_cast<unsigned>(taps.size());

  // Current complex gain of each tap, kept for the delay centroid.
  std::array<std::complex<float>, 16>& g = tap_gains;
  ocudu_assert(nof_taps <= g.size(), "more TDL taps than the gain scratch holds");
  for (unsigned l = 0; l != nof_taps; ++l) {
    if (doppler_hz <= 0.0F) {
      g[l] = taps[l].frozen_gain;
      continue;
    }
    // Clarke's sum of sinusoids: each arrival direction contributes its Doppler-rotated phasor.
    std::complex<float> acc{0.0F, 0.0F};
    for (unsigned n = 0; n != nof_sinusoids; ++n) {
      const float arg = 2.0F * float(M_PI) * doppler_hz * static_cast<float>(time_s) * taps[l].cos_angle[n] +
                        taps[l].phase[n];
      acc += std::complex<float>{std::cos(arg), std::sin(arg)};
    }
    g[l] = acc * (1.0F / std::sqrt(static_cast<float>(nof_sinusoids)));
  }

  // Frequency response at each PRB: the taps' phased sum, power taken.
  const unsigned nof_prb = static_cast<unsigned>(gains.size());
  for (unsigned p = 0; p != nof_prb; ++p) {
    std::complex<float> h{0.0F, 0.0F};
    const std::complex<float>* w = &twiddle[static_cast<size_t>(p) * nof_taps];
    for (unsigned l = 0; l != nof_taps; ++l) {
      h += taps[l].amplitude * g[l] * w[l];
    }
    gains[p] = std::norm(h);
  }
}

span<const float> fading_process::prb_gains(uint64_t slot_count)
{
  const double now = channel_time(slot_count);
  if (not initialised or (now - last_refresh_s) >= refresh_period_s) {
    refresh(now);
    last_refresh_s = now;
    initialised    = true;
  }
  return gains;
}

float fading_process::delay_centroid_ns(uint64_t slot_count)
{
  // Reads the same realization the gains come from, refreshed at the same pace.
  prb_gains(slot_count);
  float power_sum = 0.0F, delay_sum = 0.0F;
  for (unsigned l = 0; l != taps.size(); ++l) {
    const float p = taps[l].amplitude * taps[l].amplitude * std::norm(tap_gains[l]);
    power_sum += p;
    delay_sum += p * delays_ns[l];
  }
  return power_sum > 1e-15F ? delay_sum / power_sum : 0.0F;
}

float ocudu::odu::eesm_effective_snr_db(float mean_snr_lin, span<const float> prb_gains, float beta)
{
  if (prb_gains.empty()) {
    return mean_snr_lin > 0.0F ? 10.0F * std::log10(mean_snr_lin) : -30.0F;
  }
  // gamma_eff = -beta ln( mean_p exp(-gamma_p / beta) ), gamma_p = gamma_bar * g_p, all linear.
  float acc = 0.0F;
  for (const float g : prb_gains) {
    acc += std::exp(-(mean_snr_lin * g) / beta);
  }
  const float eff_lin = -beta * std::log(std::max(acc / static_cast<float>(prb_gains.size()), 1e-20F));
  return eff_lin > 0.0F ? 10.0F * std::log10(eff_lin) : -30.0F;
}

float ocudu::odu::eesm_beta(unsigned mcs)
{
  // Borrowed literature calibration, by modulation order and code rate of TS 38.214 table 1 -- see the header's
  // note. QPSK sits near 1.5; 16QAM climbs with rate from ~3.5 to ~7; 64QAM from ~9 to ~28.
  static constexpr std::array<float, 29> beta_table{
      1.5F,  1.5F,  1.5F,  1.5F,  1.5F,  1.5F,  1.5F,  1.5F,  1.5F,  1.5F,  // MCS 0-9: QPSK
      3.5F,  4.2F,  4.9F,  5.7F,  6.4F,  7.0F,  7.3F,                       // MCS 10-16: 16QAM
      9.2F,  11.0F, 13.0F, 15.0F, 17.0F, 18.6F, 20.0F, 21.5F, 23.0F, 24.5F, 26.0F, 27.5F // MCS 17-28: 64QAM
  };
  return beta_table[std::min<unsigned>(mcs, beta_table.size() - 1)];
}

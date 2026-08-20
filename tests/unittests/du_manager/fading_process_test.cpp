// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "lib/du/du_high/mac_emu/fading_process.h"
#include <cmath>
#include <gtest/gtest.h>
#include <numeric>

using namespace ocudu;
using namespace ocudu::odu;

namespace {
constexpr unsigned           nof_prbs = 51;
constexpr subcarrier_spacing scs      = subcarrier_spacing::kHz30;

fading_spec tdl_c300(float doppler = 0.0F)
{
  return fading_spec{.profile = tdl_profile::tdl_c, .delay_spread_ns = 300.0F, .doppler_hz = doppler};
}

float mean_of(span<const float> v)
{
  return std::accumulate(v.begin(), v.end(), 0.0F) / static_cast<float>(v.size());
}
} // namespace

TEST(fading_process_test, the_fading_redistributes_energy_rather_than_creating_or_destroying_it)
{
  // Tap powers are normalized to unit total, so over many independent realizations the mean per-PRB gain must be
  // one: the link budget stays the sole owner of the mean SNR, and the fading only decides where it lands.
  double total = 0.0;
  constexpr unsigned nof_seeds = 400;
  for (unsigned seed = 1; seed <= nof_seeds; ++seed) {
    fading_process p{tdl_c300(), scs, nof_prbs, seed};
    total += mean_of(p.prb_gains(0));
  }
  EXPECT_NEAR(total / nof_seeds, 1.0, 0.05) << "the ensemble mean gain must be unity";
}

TEST(fading_process_test, a_long_delay_spread_is_frequency_selective_and_a_single_realization_is_uneven)
{
  fading_process p{tdl_c300(), scs, nof_prbs, 7};
  const span<const float> g = p.prb_gains(0);

  float lo = g[0], hi = g[0];
  for (const float v : g) {
    lo = std::min(lo, v);
    hi = std::max(hi, v);
  }
  // TDL-C at 300 ns has a coherence bandwidth well under this 20 MHz carrier, so one realization must show real
  // structure: peaks and fades PRBs apart, not a flat line with noise on it.
  EXPECT_GT(hi / std::max(lo, 1e-6F), 4.0F) << "lo=" << lo << " hi=" << hi;
}

TEST(fading_process_test, zero_doppler_freezes_the_realization)
{
  fading_process p{tdl_c300(0.0F), scs, nof_prbs, 7};
  std::vector<float> first(p.prb_gains(0).begin(), p.prb_gains(0).end());
  // Ten seconds of slots later, nothing may have moved: the channel was asked to stand still.
  const span<const float> later = p.prb_gains(20000);
  for (unsigned i = 0; i != nof_prbs; ++i) {
    EXPECT_EQ(first[i], later[i]) << "PRB " << i;
  }
}

TEST(fading_process_test, doppler_moves_the_realization_at_the_channels_own_pace)
{
  fading_process p{tdl_c300(50.0F), scs, nof_prbs, 7};
  std::vector<float> first(p.prb_gains(0).begin(), p.prb_gains(0).end());

  // Within a twentieth of a Doppler cycle nothing has refreshed yet -- the cache is the cost control.
  const span<const float> soon = p.prb_gains(1);
  EXPECT_EQ(first[0], soon[0]);

  // Half a Doppler cycle (10 ms = 200 slots at 30 kHz) later the realization must have genuinely changed.
  const span<const float> later = p.prb_gains(200);
  unsigned changed = 0;
  for (unsigned i = 0; i != nof_prbs; ++i) {
    changed += first[i] != later[i] ? 1 : 0;
  }
  EXPECT_GT(changed, nof_prbs / 2) << "a 50 Hz channel must not stand still for 10 ms";
}

TEST(fading_process_test, eesm_reduces_to_the_plain_snr_on_a_flat_channel)
{
  const std::array<float, 8> flat{1.0F, 1.0F, 1.0F, 1.0F, 1.0F, 1.0F, 1.0F, 1.0F};
  // gamma_eff of identical gains is the gain itself, whatever beta says: nothing to average away.
  EXPECT_NEAR(eesm_effective_snr_db(10.0F, flat, 1.5F), 10.0F, 0.01F);
  EXPECT_NEAR(eesm_effective_snr_db(10.0F, flat, 27.5F), 10.0F, 0.01F);
}

TEST(fading_process_test, eesm_punishes_selectivity_below_the_arithmetic_mean)
{
  // Half the allocation in a deep fade: the effective SNR must sit below the arithmetic mean, because the decoder
  // cannot borrow the good half's margin to pay for the bad half -- that is the entire point of EESM.
  const std::array<float, 8> uneven{0.05F, 0.05F, 0.05F, 0.05F, 1.95F, 1.95F, 1.95F, 1.95F};
  const float mean_lin = std::pow(10.0F, 10.0F / 10.0F);
  const float eff_db   = eesm_effective_snr_db(mean_lin, uneven, eesm_beta(14));
  EXPECT_LT(eff_db, 10.0F);
  // And a fragile format is punished harder than a robust one at the same realization.
  EXPECT_LT(eesm_effective_snr_db(mean_lin, uneven, eesm_beta(0)),
            eesm_effective_snr_db(mean_lin, uneven, eesm_beta(28)) + 0.001F);
}

TEST(fading_process_test, the_same_seed_reproduces_the_same_realization)
{
  fading_process a{tdl_c300(30.0F), scs, nof_prbs, 42};
  fading_process b{tdl_c300(30.0F), scs, nof_prbs, 42};
  const span<const float> ga = a.prb_gains(500);
  const span<const float> gb = b.prb_gains(500);
  for (unsigned i = 0; i != nof_prbs; ++i) {
    EXPECT_EQ(ga[i], gb[i]) << "PRB " << i << ": a repeated run must see the identical channel";
  }
}

namespace {

fading_spec intermittent_tdl_c300(float doppler = 50.0F, float pause_doppler = 0.0F)
{
  fading_spec spec    = tdl_c300(doppler);
  spec.intermittent   = true;
  spec.pause_doppler_hz = pause_doppler;
  return spec;
}

uint64_t slot_at(double seconds)
{
  // 30 kHz SCS: 2000 slots per second.
  return static_cast<uint64_t>(seconds * 2000.0);
}

} // namespace

TEST(fading_process_test, an_intermittent_ue_attaches_paused_and_its_channel_stands_still_with_it)
{
  fading_process p{intermittent_tdl_c300(), scs, nof_prbs, 7};

  // The schedule starts with a pause of at least pause_min_s = 30 s, during which channel time must not advance.
  EXPECT_DOUBLE_EQ(p.channel_time(0), 0.0);
  EXPECT_DOUBLE_EQ(p.channel_time(slot_at(20.0)), 0.0);

  // And the gains with it: at 50 Hz Doppler twenty wall seconds is a thousand coherence times, yet nothing may
  // have moved, because the UE has not.
  std::vector<float> first(p.prb_gains(0).begin(), p.prb_gains(0).end());
  const span<const float> later = p.prb_gains(slot_at(20.0));
  for (unsigned i = 0; i != nof_prbs; ++i) {
    EXPECT_EQ(first[i], later[i]) << "PRB " << i << " moved during a pause";
  }
}

TEST(fading_process_test, the_channel_moves_while_the_ue_moves_and_freezes_again_when_it_stops)
{
  fading_process p{intermittent_tdl_c300(), scs, nof_prbs, 7};

  // Walk the schedule: find the first move leg (channel time starts advancing) and the pause after it.
  double move_start_s = -1.0, move_end_s = -1.0;
  double prev_tau = 0.0;
  for (double t = 0.5; t < 2000.0; t += 0.5) {
    const double tau = p.channel_time(slot_at(t));
    if (move_start_s < 0.0 and tau > prev_tau) {
      move_start_s = t - 0.5;
    } else if (move_start_s >= 0.0 and tau == prev_tau) {
      move_end_s = t - 0.5;
      break;
    }
    prev_tau = tau;
  }
  ASSERT_GT(move_start_s, 0.0) << "the schedule never started moving";
  ASSERT_GT(move_end_s, move_start_s) << "the schedule never paused again";
  // Moves are clamped to at least 5 s, pauses to at least 30 s.
  ASSERT_GE(move_end_s - move_start_s, 4.0);

  // Across the move the realization must change: 5+ seconds at 50 Hz Doppler is far past coherence.
  std::vector<float> before(p.prb_gains(slot_at(move_start_s)).begin(), p.prb_gains(slot_at(move_start_s)).end());
  std::vector<float> after(p.prb_gains(slot_at(move_end_s)).begin(), p.prb_gains(slot_at(move_end_s)).end());
  unsigned changed = 0;
  for (unsigned i = 0; i != nof_prbs; ++i) {
    if (std::abs(after[i] - before[i]) > 1e-4F * std::max(before[i], 1e-3F)) {
      ++changed;
    }
  }
  EXPECT_GT(changed, nof_prbs / 2) << "the channel barely moved across a move leg";

  // And within the following pause it must stand still again.
  const span<const float> pause_later = p.prb_gains(slot_at(move_end_s + 20.0));
  for (unsigned i = 0; i != nof_prbs; ++i) {
    EXPECT_EQ(after[i], pause_later[i]) << "PRB " << i << " moved during the second pause";
  }
}

TEST(fading_process_test, a_pause_doppler_keeps_the_channel_drifting_slowly_through_pauses)
{
  // Pause Doppler a tenth of the move Doppler: channel time advances at rate 0.1 through the initial pause.
  fading_process p{intermittent_tdl_c300(50.0F, 5.0F), scs, nof_prbs, 7};
  EXPECT_NEAR(p.channel_time(slot_at(10.0)), 1.0, 1e-6);
  EXPECT_NEAR(p.channel_time(slot_at(20.0)), 2.0, 1e-6);
}

TEST(fading_process_test, the_mobility_schedule_is_reproducible_and_does_not_redeal_the_taps)
{
  // Same seed, same schedule, same gains.
  fading_process a{intermittent_tdl_c300(), scs, nof_prbs, 7};
  fading_process b{intermittent_tdl_c300(), scs, nof_prbs, 7};
  for (double t : {0.0, 100.0, 500.0, 1500.0}) {
    ASSERT_DOUBLE_EQ(a.channel_time(slot_at(t)), b.channel_time(slot_at(t))) << "t=" << t;
  }
  const span<const float> ga = a.prb_gains(slot_at(100.0));
  const span<const float> gb = b.prb_gains(slot_at(100.0));
  for (unsigned i = 0; i != nof_prbs; ++i) {
    ASSERT_EQ(ga[i], gb[i]);
  }

  // The mobility draw uses its own stream: at slot 0 (attach, paused) the realization must equal the one the
  // same seed produces without mobility -- switching mobility on must not re-deal the UE's taps.
  fading_process c{intermittent_tdl_c300(), scs, nof_prbs, 11};
  fading_process d{tdl_c300(50.0F), scs, nof_prbs, 11};
  const span<const float> gc = c.prb_gains(0);
  const span<const float> gd = d.prb_gains(0);
  for (unsigned i = 0; i != nof_prbs; ++i) {
    ASSERT_EQ(gc[i], gd[i]) << "mobility perturbed the tap realization at PRB " << i;
  }
}

TEST(fading_process_test, without_mobility_channel_time_is_wall_time)
{
  fading_process p{tdl_c300(50.0F), scs, nof_prbs, 7};
  EXPECT_DOUBLE_EQ(p.channel_time(slot_at(12.5)), 12.5);
}

TEST(fading_process_test, the_delay_centroid_is_bounded_by_the_profiles_delay_extent)
{
  // TDL-A at 30 ns puts its last tap at 290 ns: however the taps fade, the energy centroid cannot leave that
  // range. This is what makes PUCCH missed detection structurally rare on short-delay-spread channels.
  fading_spec a30{.profile = tdl_profile::tdl_a, .delay_spread_ns = 30.0F, .doppler_hz = 50.0F};
  for (uint32_t seed = 1; seed <= 50; ++seed) {
    fading_process p{a30, scs, nof_prbs, seed};
    for (uint64_t sl = 0; sl < 4000; sl += 400) {
      const float c = p.delay_centroid_ns(sl);
      ASSERT_GE(c, 0.0F);
      ASSERT_LT(c, 290.0F) << "seed=" << seed << " slot=" << sl;
    }
  }
}

TEST(fading_process_test, a_long_delay_spread_can_push_the_centroid_past_a_short_ones_reach)
{
  // TDL-C at 300 ns reaches to 2595 ns; across realizations and time some centroids must land beyond 475 ns
  // (the reference receiver's window), which is where its several-percent miss rate comes from.
  fading_spec c300{.profile = tdl_profile::tdl_c, .delay_spread_ns = 300.0F, .doppler_hz = 50.0F};
  unsigned    beyond = 0, total = 0;
  for (uint32_t seed = 1; seed <= 50; ++seed) {
    fading_process p{c300, scs, nof_prbs, seed};
    for (uint64_t sl = 0; sl < 4000; sl += 400) {
      ++total;
      if (p.delay_centroid_ns(sl) > 475.0F) {
        ++beyond;
      }
    }
  }
  EXPECT_GT(beyond, 0U) << "no realization ever crossed the window; the centroid is not moving";
  EXPECT_LT(beyond, total) << "every realization crossed it; the centroid is not an average any more";
}

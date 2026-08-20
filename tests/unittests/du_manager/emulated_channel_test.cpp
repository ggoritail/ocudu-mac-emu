// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "lib/du/du_high/mac_emu/emulated_channel.h"
#include "tests/test_doubles/du/scoped_bler_curve_dir.h"
#include <gtest/gtest.h>

using namespace ocudu;
using namespace ocudu::odu;

namespace {

using ocudu::odu::macemu::test::scoped_curve_dir;

/// Configuration with a link so strong that only the error floor can fail a block.
emulated_channel_config make_config(const std::string& curve_dir)
{
  emulated_channel_config cfg;
  cfg.bler_curve_dir = curve_dir;
  cfg.scs            = subcarrier_spacing::kHz30;
  cfg.nof_cell_prbs  = 106;
  return cfg;
}

emulated_channel make_channel(const emulated_channel_config& cfg)
{
  auto ch = emulated_channel::create(cfg);
  ocudu_assert(ch.has_value(), "Unable to build the emulated channel");
  return std::move(ch.value());
}

constexpr rnti_t TEST_RNTI = to_rnti(0x4601);

/// \brief SNR the link budget delivers for an uplink grant of this size.
///
/// Tests that need the link to fail sometimes have to place their waterfall on the operating point. Reading it back
/// from the model keeps them working if the link budget is ever reworked, which hardcoding a path loss would not.
float operating_point_db(const emulated_ue_channel& ue_channel, unsigned nof_prbs)
{
  emulated_channel ch = make_channel(emulated_channel_config{});
  ch.add_ue(TEST_RNTI, ue_channel);
  return ch.ul_snr_db(TEST_RNTI, nof_prbs);
}

/// Downlink counterpart of \c operating_point_db, which does not depend on any allocation.
float dl_operating_point_db(const emulated_channel_config& cfg, float pathloss_db)
{
  emulated_channel_config no_curves = cfg;
  no_curves.bler_curve_dir.clear();
  emulated_channel ch = make_channel(no_curves);
  ch.add_ue(TEST_RNTI, emulated_ue_channel{.pathloss_db = pathloss_db});
  return ch.dl_snr_db(TEST_RNTI);
}

} // namespace

TEST(richards_curve_test, bler_falls_monotonically_with_snr)
{
  const richards_curve curve{2.0F, 5.0F, 1.0F};

  // The curve saturates at both ends, so it is non-increasing rather than strictly decreasing everywhere.
  float previous = 1.0F;
  for (float snr_db = -20.0F; snr_db <= 30.0F; snr_db += 0.5F) {
    const float bler = richards_bler(snr_db, curve);
    EXPECT_LE(bler, previous) << "at snr=" << snr_db;
    EXPECT_GE(bler, 0.0F);
    EXPECT_LE(bler, 1.0F);
    previous = bler;
  }

  // It has to span the whole range, or a link adaptation loop reading it would never see a reason to change.
  EXPECT_GT(richards_bler(-20.0F, curve), 0.99F);
  EXPECT_LT(richards_bler(30.0F, curve), 0.01F);
}

TEST(richards_curve_test, the_waterfall_sits_where_b_places_it)
{
  // With c = 1 the curve passes through one half exactly at b, which is what makes b readable as the waterfall's
  // position rather than just a fitted number.
  const richards_curve curve{5.0F, 7.5F, 1.0F};
  EXPECT_NEAR(richards_bler(7.5F, curve), 0.5F, 1e-5F);
}

TEST(richards_curve_test, an_unfitted_curve_predicts_no_error)
{
  // A missing curve must not be read as a link that always fails.
  EXPECT_EQ(richards_bler(0.0F, richards_curve{}), 0.0F);
}

TEST(bler_curve_table_test, loading_a_directory_without_curves_fails)
{
  const scoped_curve_dir dir;
  auto                   table = bler_curve_table::load(dir.path());
  EXPECT_FALSE(table.has_value()) << "an empty directory must be reported, not silently accepted";
}

TEST(bler_curve_table_test, loading_a_missing_directory_fails)
{
  EXPECT_FALSE(bler_curve_table::load("/nonexistent/ocudu/bler/curves").has_value());
}

TEST(bler_curve_table_test, curves_are_looked_up_by_table_size_and_mcs)
{
  const scoped_curve_dir dir;
  dir.add(/* nof_prbs */ 10, /* mcs_table */ 0, /* mcs */ 5, 2.0F, 4.0F, 1.0F);
  dir.add(/* nof_prbs */ 10, /* mcs_table */ 1, /* mcs */ 5, 2.0F, 12.0F, 1.0F);

  auto table = bler_curve_table::load(dir.path());
  ASSERT_TRUE(table.has_value());

  // Same SNR, same MCS, different table: the 256QAM entry carries more bits and needs a stronger link.
  EXPECT_NEAR(table->bler(0, 10, 5, 4.0F), 0.5F, 1e-5F);
  EXPECT_NEAR(table->bler(1, 10, 5, 12.0F), 0.5F, 1e-5F);
  EXPECT_GT(table->bler(1, 10, 5, 4.0F), table->bler(0, 10, 5, 4.0F));

  // An MCS that was never measured leaves the caller with a link that does not fail.
  EXPECT_EQ(table->bler(0, 10, 6, 4.0F), 0.0F);
}

TEST(bler_curve_table_test, an_unmeasured_allocation_size_lands_between_its_neighbours)
{
  const scoped_curve_dir dir;
  dir.add(/* nof_prbs */ 10, 0, 5, 2.0F, 4.0F, 1.0F);
  dir.add(/* nof_prbs */ 20, 0, 5, 2.0F, 8.0F, 1.0F);

  auto table = bler_curve_table::load(dir.path());
  ASSERT_TRUE(table.has_value());
  ASSERT_EQ(table->measured_prb_sizes(), (std::vector<unsigned>{10, 20}));

  // At a size nobody measured, the prediction has to sit between the two that were: a scheduler that widens a grant
  // by one PRB must not see the error rate jump.
  const float at_10 = table->bler(0, 10, 5, 6.0F);
  const float at_15 = table->bler(0, 15, 5, 6.0F);
  const float at_20 = table->bler(0, 20, 5, 6.0F);
  EXPECT_LT(at_10, at_15);
  EXPECT_LT(at_15, at_20);
}

TEST(bler_curve_table_test, allocation_sizes_outside_the_measured_range_clamp)
{
  const scoped_curve_dir dir;
  dir.add(/* nof_prbs */ 10, 0, 5, 2.0F, 4.0F, 1.0F);
  dir.add(/* nof_prbs */ 20, 0, 5, 2.0F, 8.0F, 1.0F);

  auto table = bler_curve_table::load(dir.path());
  ASSERT_TRUE(table.has_value());

  EXPECT_EQ(table->bler(0, 1, 5, 6.0F), table->bler(0, 10, 5, 6.0F));
  EXPECT_EQ(table->bler(0, 273, 5, 6.0F), table->bler(0, 20, 5, 6.0F));
}

TEST(emulated_channel_test, without_curves_every_transport_block_decodes)
{
  emulated_channel_config cfg;
  cfg.bler_curve_dir = {};
  emulated_channel ch = make_channel(cfg);
  ASSERT_FALSE(ch.has_curves());
  ch.add_ue(TEST_RNTI, emulated_ue_channel{});

  for (unsigned i = 0; i != 1000; ++i) {
    EXPECT_FALSE(ch.block_error(TEST_RNTI, false, 0, 20, /* rb_start */ 0, 50, 0, 0, /* slot */ 0));
  }
}

TEST(emulated_channel_test, a_transmission_to_an_unknown_ue_is_not_an_error)
{
  const scoped_curve_dir dir;
  dir.add(106, 0, 20, 2.0F, 40.0F, 1.0F); // A curve that would fail almost anything.
  emulated_channel ch = make_channel(make_config(dir.path()));

  EXPECT_FALSE(ch.block_error(TEST_RNTI, false, 0, 20, /* rb_start */ 0, 106, 0, 0, /* slot */ 0))
      << "the emulator must not invent errors for a UE it was never told about";
}

TEST(emulated_channel_test, a_closer_ue_sees_a_stronger_link)
{
  emulated_channel ch = make_channel(emulated_channel_config{});

  const rnti_t near_rnti = to_rnti(0x4601);
  const rnti_t far_rnti  = to_rnti(0x4602);
  ch.add_ue(near_rnti, emulated_ue_channel{.pathloss_db = 80.0F});
  ch.add_ue(far_rnti, emulated_ue_channel{.pathloss_db = 110.0F});

  // The 30 dB of extra path loss has to arrive intact at both ends of the link.
  EXPECT_NEAR(ch.ul_snr_db(near_rnti, 50) - ch.ul_snr_db(far_rnti, 50), 30.0F, 1e-3F);
  EXPECT_NEAR(ch.dl_snr_db(near_rnti) - ch.dl_snr_db(far_rnti), 30.0F, 1e-3F);
}

TEST(emulated_channel_test, a_narrow_uplink_grant_arrives_at_a_higher_snr)
{
  emulated_channel ch = make_channel(emulated_channel_config{});
  ch.add_ue(TEST_RNTI, emulated_ue_channel{});

  // The UE spends the same power on fewer subcarriers, so halving the allocation buys 3 dB.
  EXPECT_NEAR(ch.ul_snr_db(TEST_RNTI, 25) - ch.ul_snr_db(TEST_RNTI, 50), 3.0103F, 1e-3F);
}

TEST(emulated_channel_test, the_downlink_snr_does_not_depend_on_the_grant)
{
  // The gNB spreads a fixed power over the carrier whether or not it uses all of it, unlike the UE.
  emulated_channel_config cfg;
  cfg.nof_cell_prbs   = 106;
  emulated_channel ch = make_channel(cfg);
  ch.add_ue(TEST_RNTI, emulated_ue_channel{});

  const float snr = ch.dl_snr_db(TEST_RNTI);
  EXPECT_GT(snr, -50.0F);
  EXPECT_EQ(ch.dl_snr_db(TEST_RNTI), snr);
}

TEST(emulated_channel_test, a_good_link_still_fails_at_the_error_floor)
{
  const scoped_curve_dir dir;
  // A waterfall far below the operating point, so the fitted curve contributes nothing and only the floor is left.
  dir.add(50, 0, 10, 2.0F, -40.0F, 1.0F);

  emulated_channel_config cfg = make_config(dir.path());
  cfg.error_floor             = 0.05F;
  emulated_channel ch         = make_channel(cfg);
  ch.add_ue(TEST_RNTI, emulated_ue_channel{.pathloss_db = 70.0F});

  constexpr unsigned NOF_BLOCKS = 20000;
  unsigned           failures   = 0;
  for (unsigned i = 0; i != NOF_BLOCKS; ++i) {
    failures += ch.block_error(TEST_RNTI, false, 0, 10, /* rb_start */ 0, 50, 0, 0, /* slot */ 0) ? 1 : 0;
  }
  const double observed = static_cast<double>(failures) / NOF_BLOCKS;
  EXPECT_NEAR(observed, 0.05, 0.01) << "a perfect link that never retransmits leaves HARQ untested";
}

TEST(emulated_channel_test, a_hopeless_link_fails_every_block)
{
  const scoped_curve_dir dir;
  dir.add(50, 0, 10, 2.0F, 60.0F, 1.0F); // Waterfall far above anything the link budget can reach.
  emulated_channel ch = make_channel(make_config(dir.path()));
  ch.add_ue(TEST_RNTI, emulated_ue_channel{.pathloss_db = 130.0F});

  for (unsigned i = 0; i != 200; ++i) {
    EXPECT_TRUE(ch.block_error(TEST_RNTI, false, 0, 10, /* rb_start */ 0, 50, 0, 0, /* slot */ 0));
  }
}

TEST(emulated_channel_test, retransmissions_combine_instead_of_repeating_the_same_gamble)
{
  const emulated_ue_channel ue_channel;
  const scoped_curve_dir    dir;
  // Place the waterfall right on the operating point, where combining makes the clearest difference.
  dir.add(50, 0, 10, 2.0F, operating_point_db(ue_channel, 50), 1.0F);

  emulated_channel_config cfg = make_config(dir.path());
  cfg.error_floor             = 0.0F;
  emulated_channel ch         = make_channel(cfg);
  ch.add_ue(TEST_RNTI, ue_channel);

  // Two attempts at the same SNR double the accumulated energy, which is 3 dB. Compare the error probability the
  // model uses on a first attempt against the one it uses on the second.
  constexpr unsigned NOF_BLOCKS   = 20000;
  unsigned           first_fails  = 0;
  unsigned           second_fails = 0;
  for (unsigned i = 0; i != NOF_BLOCKS; ++i) {
    if (ch.block_error(TEST_RNTI, false, 0, 10, /* rb_start */ 0, 50, 0, 0, /* slot */ 0)) {
      ++first_fails;
      if (ch.block_error(TEST_RNTI, false, 0, 10, /* rb_start */ 0, 50, 0, 1, /* slot */ 0)) {
        ++second_fails;
      }
    }
  }
  ASSERT_GT(first_fails, 100U) << "the link has to fail sometimes for the retransmission to be exercised";
  const double first_rate  = static_cast<double>(first_fails) / NOF_BLOCKS;
  const double second_rate = static_cast<double>(second_fails) / first_fails;
  EXPECT_LT(second_rate, first_rate) << "a retransmission that ignored the earlier attempt would fail as often";
}

TEST(emulated_channel_test, an_initial_transmission_forgets_the_previous_block)
{
  const emulated_ue_channel ue_channel;
  const scoped_curve_dir    dir;
  dir.add(50, 0, 10, 2.0F, operating_point_db(ue_channel, 50), 1.0F);

  emulated_channel_config cfg = make_config(dir.path());
  cfg.error_floor             = 0.0F;
  emulated_channel ch         = make_channel(cfg);
  ch.add_ue(TEST_RNTI, ue_channel);

  // Round 0 restarts the combining, so a long run of them must not accumulate into a link that cannot fail.
  unsigned failures = 0;
  for (unsigned i = 0; i != 5000; ++i) {
    failures += ch.block_error(TEST_RNTI, false, 0, 10, /* rb_start */ 0, 50, /* harq_id */ 3, /* harq_round */ 0, /* slot */ 0) ? 1 : 0;
  }
  EXPECT_GT(failures, 0U) << "an accumulator that is never reset would make every later block succeed";
}

TEST(emulated_channel_test, harq_processes_do_not_share_their_combining_state)
{
  const emulated_ue_channel ue_channel;
  const scoped_curve_dir    dir;
  dir.add(50, 0, 10, 2.0F, operating_point_db(ue_channel, 50), 1.0F);

  emulated_channel_config cfg = make_config(dir.path());
  cfg.error_floor             = 0.0F;
  emulated_channel ch         = make_channel(cfg);
  ch.add_ue(TEST_RNTI, ue_channel);

  // Interleave two processes the way the scheduler does. If they shared an accumulator, a retransmission on one would
  // be credited with the energy the other spent.
  unsigned failures = 0;
  for (unsigned i = 0; i != 2000; ++i) {
    failures += ch.block_error(TEST_RNTI, false, 0, 10, /* rb_start */ 0, 50, /* harq_id */ 0, 0, /* slot */ 0) ? 1 : 0;
    failures += ch.block_error(TEST_RNTI, false, 0, 10, /* rb_start */ 0, 50, /* harq_id */ 1, 0, /* slot */ 0) ? 1 : 0;
  }
  EXPECT_GT(failures, 0U);
  EXPECT_LT(failures, 4000U);
}

TEST(emulated_channel_test, the_same_seed_replays_the_same_outcomes)
{
  const emulated_ue_channel ue_channel;
  const scoped_curve_dir    dir;
  dir.add(50, 0, 10, 2.0F, operating_point_db(ue_channel, 50), 1.0F);
  const emulated_channel_config cfg = make_config(dir.path());

  auto run = [&cfg]() {
    emulated_channel ch = make_channel(cfg);
    ch.add_ue(TEST_RNTI, emulated_ue_channel{});
    std::vector<bool> outcomes;
    for (unsigned i = 0; i != 200; ++i) {
      outcomes.push_back(ch.block_error(TEST_RNTI, false, 0, 10, /* rb_start */ 0, 50, 0, 0, /* slot */ 0));
    }
    return outcomes;
  };

  EXPECT_EQ(run(), run()) << "an experiment that cannot be replayed cannot be debugged";
}

TEST(emulated_channel_test, ues_draw_independently_of_each_other)
{
  const scoped_curve_dir dir;
  dir.add(50, 0, 10, 2.0F, operating_point_db(emulated_ue_channel{}, 50), 1.0F);
  emulated_channel ch = make_channel(make_config(dir.path()));

  const rnti_t first  = to_rnti(0x4601);
  const rnti_t second = to_rnti(0x4602);
  ch.add_ue(first, emulated_ue_channel{});
  ch.add_ue(second, emulated_ue_channel{});

  std::vector<bool> first_outcomes;
  std::vector<bool> second_outcomes;
  for (unsigned i = 0; i != 200; ++i) {
    first_outcomes.push_back(ch.block_error(first, false, 0, 10, /* rb_start */ 0, 50, 0, 0, /* slot */ 0));
    second_outcomes.push_back(ch.block_error(second, false, 0, 10, /* rb_start */ 0, 50, 0, 0, /* slot */ 0));
  }
  EXPECT_NE(first_outcomes, second_outcomes) << "two UEs sharing a draw would fail in lockstep";
}

TEST(emulated_channel_test, the_reported_cqi_falls_as_the_ue_moves_away)
{
  constexpr float NEAR_PATHLOSS_DB = 120.0F;
  constexpr float MID_PATHLOSS_DB   = 130.0F;
  constexpr float FAR_PATHLOSS_DB   = 140.0F;

  emulated_channel_config cfg = make_config({});
  cfg.nof_cell_prbs           = 106;

  // Spread the waterfalls one dB apart starting at the weakest UE's operating point, so that all three UEs land
  // inside the range the curves cover and their reports have room to differ.
  const float           weakest_snr_db = dl_operating_point_db(cfg, FAR_PATHLOSS_DB);
  const scoped_curve_dir dir;
  for (unsigned mcs = 0; mcs != bler_curve_table::MAX_MCS; ++mcs) {
    dir.add(106, 0, mcs, 2.0F, weakest_snr_db + static_cast<float>(mcs), 1.0F);
  }
  cfg.bler_curve_dir  = dir.path();
  emulated_channel ch = make_channel(cfg);

  const rnti_t near_rnti = to_rnti(0x4601);
  const rnti_t mid_rnti  = to_rnti(0x4602);
  const rnti_t far_rnti  = to_rnti(0x4603);
  ch.add_ue(near_rnti, emulated_ue_channel{.pathloss_db = NEAR_PATHLOSS_DB});
  ch.add_ue(mid_rnti, emulated_ue_channel{.pathloss_db = MID_PATHLOSS_DB});
  ch.add_ue(far_rnti, emulated_ue_channel{.pathloss_db = FAR_PATHLOSS_DB});

  const unsigned near_cqi = ch.dl_cqi(near_rnti);
  const unsigned mid_cqi  = ch.dl_cqi(mid_rnti);
  const unsigned far_cqi  = ch.dl_cqi(far_rnti);

  EXPECT_GT(near_cqi, mid_cqi) << "with every UE reporting the same CQI no policy can tell them apart";
  EXPECT_GT(mid_cqi, far_cqi);
  EXPECT_LE(near_cqi, 15U);
}

TEST(emulated_channel_test, without_curves_the_cqi_stays_at_its_maximum)
{
  // The behaviour the emulator had before the model existed, kept so that a run without curves is unchanged.
  emulated_channel ch = make_channel(emulated_channel_config{});
  ch.add_ue(TEST_RNTI, emulated_ue_channel{.pathloss_db = 130.0F});
  EXPECT_EQ(ch.dl_cqi(TEST_RNTI), 15U);
}

TEST(emulated_channel_test, a_removed_ue_is_forgotten)
{
  emulated_channel ch = make_channel(emulated_channel_config{});
  ch.add_ue(TEST_RNTI, emulated_ue_channel{.pathloss_db = 80.0F});
  const float snr = ch.ul_snr_db(TEST_RNTI, 50);
  EXPECT_GT(snr, -50.0F);

  ch.rem_ue(TEST_RNTI);
  EXPECT_EQ(ch.ul_snr_db(TEST_RNTI, 50), -50.0F);
}

TEST(emulated_channel_fading_test, a_fading_ue_reports_less_cqi_than_a_flat_ue_at_the_same_pathloss)
{
  // The mean SNR is identical by construction (same budget, unit-mean fading). What differs is that the fading
  // UE's formats are judged by the effective SNR over a selective realization, which EESM places below the mean --
  // and the CQI must tell the scheduler so, or link adaptation would overshoot on every fading UE.
  emulated_channel_config cfg = make_config({});
  cfg.nof_cell_prbs           = 51;
  cfg.scs                     = subcarrier_spacing::kHz30;

  constexpr float        pathloss_db = 125.0F;
  const float            op_snr_db   = dl_operating_point_db(cfg, pathloss_db);
  const scoped_curve_dir dir;
  // Waterfalls one dB apart. The ladder starts 16 dB below the mean because a wideband EESM over TDL-C at 300 ns
  // genuinely sits around ten dB under it -- a deep null dominates the exponential average at QPSK's small beta.
  // The ladder has to reach below that, or the fading UE reads CQI 0 and the comparison collapses.
  for (unsigned mcs = 0; mcs != bler_curve_table::MAX_MCS; ++mcs) {
    dir.add(51, 0, mcs, 2.0F, op_snr_db - 16.0F + static_cast<float>(mcs), 1.0F);
  }
  cfg.bler_curve_dir  = dir.path();
  emulated_channel ch = make_channel(cfg);

  const rnti_t              flat_rnti   = to_rnti(0x4601);
  const rnti_t              fading_rnti = to_rnti(0x4602);
  const emulated_ue_channel base{.pathloss_db = pathloss_db};
  ch.add_ue(flat_rnti, base);
  emulated_ue_channel faded = base;
  faded.fading = fading_spec{.profile = tdl_profile::tdl_c, .delay_spread_ns = 300.0F, .doppler_hz = 0.0F};
  ch.add_ue(fading_rnti, faded);

  const unsigned flat_cqi   = ch.dl_cqi(flat_rnti, 0);
  const unsigned fading_cqi = ch.dl_cqi(fading_rnti, 0);
  EXPECT_LT(fading_cqi, flat_cqi) << "flat=" << flat_cqi << " fading=" << fading_cqi;
  EXPECT_GT(fading_cqi, 0U) << "the realization is selective, not dead";
}

TEST(emulated_channel_fading_test, where_the_grant_sits_decides_its_fate_under_fading)
{
  // The property that makes frequency selectivity worth having: the same transport format over the same number of
  // PRBs must fare differently depending on WHERE the allocation lands on the realization. A flat model cannot
  // express frequency-selective scheduling at all.
  emulated_channel_config cfg = make_config({});
  cfg.nof_cell_prbs           = 51;
  cfg.scs                     = subcarrier_spacing::kHz30;

  constexpr float        pathloss_db = 125.0F;
  const float            op_snr_db   = dl_operating_point_db(cfg, pathloss_db);
  const scoped_curve_dir dir;
  // One format, its waterfall centred on the mean: a stretch above the mean decodes, a stretch in a fade does not.
  dir.add(12, 0, 15, 2.0F, op_snr_db, 1.0F);
  cfg.bler_curve_dir  = dir.path();
  emulated_channel ch = make_channel(cfg);

  const rnti_t        rnti = to_rnti(0x4603);
  emulated_ue_channel ue{.pathloss_db = pathloss_db};
  ue.fading = fading_spec{.profile = tdl_profile::tdl_c, .delay_spread_ns = 300.0F, .doppler_hz = 0.0F};
  ch.add_ue(rnti, ue);

  unsigned fails_low = 0, fails_high = 0;
  for (unsigned i = 0; i != 400; ++i) {
    // Downlink, because the waterfall was centred on the DOWNLINK operating point -- judging an uplink
    // transmission against it would put every island below the knee and prove nothing.
    fails_low += ch.block_error(rnti, true, 0, 15, /* rb_start */ 0, 12, 0, 0, 0) ? 1 : 0;
    fails_high += ch.block_error(rnti, true, 0, 15, /* rb_start */ 39, 12, 1, 0, 0) ? 1 : 0;
  }
  EXPECT_NE(fails_low, fails_high) << "low=" << fails_low << " high=" << fails_high
                                   << " -- two different stretches of a selective channel behaved identically";
}

// ---- PUCCH missed detection: the fading pushes the received energy past the receiver's delay window. ----

namespace {

emulated_channel make_dtx_channel(float window_ns, float sigma_ns, float tcorr_ms, std::optional<fading_spec> fading)
{
  emulated_channel_config cfg;
  cfg.pucch_dtx_window_ns = window_ns;
  cfg.pucch_dtx_sigma_ns  = sigma_ns;
  cfg.pucch_dtx_tcorr_ms  = tcorr_ms;
  auto built              = emulated_channel::create(cfg);
  report_fatal_error_if_not(built.has_value(), "could not build the channel");
  emulated_ue_channel ue{};
  ue.fading = fading;
  built->add_ue(to_rnti(0x4601), ue);
  return std::move(built.value());
}

constexpr fading_spec tdl_a30_moving{.profile = tdl_profile::tdl_a, .delay_spread_ns = 30.0F, .doppler_hz = 50.0F};
constexpr fading_spec tdl_c300_moving{.profile = tdl_profile::tdl_c, .delay_spread_ns = 300.0F, .doppler_hz = 50.0F};

} // namespace

TEST(emulated_channel_pucch_dtx_test, a_flat_channel_never_misses)
{
  // No delay structure, nothing to wander: missed detection is a property of the fading.
  emulated_channel ch = make_dtx_channel(475.0F, 140.0F, 0.0F, std::nullopt);
  for (uint64_t sl = 0; sl != 200; ++sl) {
    ASSERT_FALSE(ch.pucch_dtx(to_rnti(0x4601), sl));
  }
}

TEST(emulated_channel_pucch_dtx_test, the_window_decides_between_never_and_always)
{
  emulated_channel wide = make_dtx_channel(1e9F, 0.0F, 0.0F, tdl_c300_moving);
  emulated_channel none = make_dtx_channel(1e-3F, 0.0F, 0.0F, tdl_c300_moving);
  for (uint64_t sl = 0; sl < 4000; sl += 40) {
    ASSERT_FALSE(wide.pucch_dtx(to_rnti(0x4601), sl)) << "no centroid reaches past a kilometre-wide window";
    ASSERT_TRUE(none.pucch_dtx(to_rnti(0x4601), sl)) << "every centroid clears a window narrower than one tap";
  }
}

TEST(emulated_channel_pucch_dtx_test, the_miss_rate_orders_the_profiles_by_their_delay_spread)
{
  // The whole point of the mechanism: one receiver (window 475 ns, noise 140 ns -- the reference's fit), and the
  // per-channel miss rates emerge from each profile's own delay extent. TDL-A30 must be structurally rare,
  // TDL-C300 must miss a visible fraction.
  emulated_channel a30  = make_dtx_channel(475.0F, 140.0F, 0.0F, tdl_a30_moving);
  emulated_channel c300 = make_dtx_channel(475.0F, 140.0F, 0.0F, tdl_c300_moving);

  unsigned           misses_a30 = 0, misses_c300 = 0;
  constexpr unsigned nof_occasions = 4000;
  for (unsigned i = 0; i != nof_occasions; ++i) {
    // One occasion every 2 ms, a plausible feedback cadence.
    const uint64_t sl = static_cast<uint64_t>(i) * 4;
    misses_a30 += a30.pucch_dtx(to_rnti(0x4601), sl) ? 1 : 0;
    misses_c300 += c300.pucch_dtx(to_rnti(0x4601), sl) ? 1 : 0;
  }
  EXPECT_LT(misses_a30, nof_occasions / 100) << "TDL-A30 misses must stay below 1%";
  EXPECT_GT(misses_c300, nof_occasions / 100) << "TDL-C300 must miss more than 1%";
  EXPECT_LT(misses_c300, nof_occasions / 4) << "TDL-C300 misses a fraction, not most";
  EXPECT_GT(misses_c300, misses_a30) << "delay spread must order the miss rates";
}

TEST(emulated_channel_pucch_dtx_test, correlated_timing_noise_repeats_run_to_run)
{
  // The Gauss-Markov memory must not cost reproducibility: same configuration, same decisions.
  emulated_channel first  = make_dtx_channel(475.0F, 140.0F, 20.0F, tdl_c300_moving);
  emulated_channel second = make_dtx_channel(475.0F, 140.0F, 20.0F, tdl_c300_moving);
  for (uint64_t sl = 0; sl < 4000; sl += 4) {
    ASSERT_EQ(first.pucch_dtx(to_rnti(0x4601), sl), second.pucch_dtx(to_rnti(0x4601), sl)) << "slot " << sl;
  }
}

TEST(emulated_channel_fading_test, the_realization_follows_the_identity_not_the_rnti)
{
  // A UE that reattaches gets a fresh RNTI. Its channel must not change with it: the realization is keyed by
  // the caller-supplied identity, so the same scenario produces the same cell run after run, attach after attach.
  // The dB-apart ladder makes the CQI a fingerprint of the realization.
  emulated_channel_config cfg = make_config({});
  cfg.nof_cell_prbs           = 51;
  cfg.scs                     = subcarrier_spacing::kHz30;
  constexpr float        pathloss_db = 125.0F;
  const float            op_snr_db   = dl_operating_point_db(cfg, pathloss_db);
  const scoped_curve_dir dir;
  for (unsigned mcs = 0; mcs != bler_curve_table::MAX_MCS; ++mcs) {
    dir.add(51, 0, mcs, 2.0F, op_snr_db - 16.0F + static_cast<float>(mcs), 1.0F);
  }
  cfg.bler_curve_dir  = dir.path();
  emulated_channel ch = make_channel(cfg);

  emulated_ue_channel conditions{};
  conditions.pathloss_db = pathloss_db;
  conditions.fading = fading_spec{.profile = tdl_profile::tdl_c, .delay_spread_ns = 300.0F, .doppler_hz = 0.0F};
  conditions.seed_salt = 2;

  ch.add_ue(to_rnti(0x4601), conditions);
  const unsigned cqi_first = ch.dl_cqi(to_rnti(0x4601), 0);

  // The same UE comes back under a different RNTI.
  ch.rem_ue(to_rnti(0x4601));
  ch.add_ue(to_rnti(0xbeef), conditions);
  EXPECT_EQ(ch.dl_cqi(to_rnti(0xbeef), 0), cqi_first) << "a reattach moved the UE into a different channel";

  // A different identity on the same profile still gets its own realization; the frozen wideband realizations
  // of salts 2 and 3 differing in CQI is a property of these seeds, checked here so a regression to
  // everyone-shares-one-channel cannot pass.
  conditions.seed_salt = 3;
  ch.add_ue(to_rnti(0x4602), conditions);
  EXPECT_NE(ch.dl_cqi(to_rnti(0x4602), 0), cqi_first);
}

TEST(emulated_channel_fading_test, the_channel_keeps_moving_when_the_slot_counter_wraps)
{
  // slot_point wraps every 1024 frames (20480 slots at 30 kHz). Fed raw, the wrap turns the channel's time
  // backwards and the lazy refresh never fires again: observed live as a 30 Hz channel that moved for exactly
  // the first seconds after attach and then froze on one realization. The channel unwraps the counter itself.
  emulated_channel_config cfg = make_config({});
  cfg.nof_cell_prbs           = 51;
  cfg.scs                     = subcarrier_spacing::kHz30;
  constexpr float        pathloss_db = 125.0F;
  const float            op_snr_db   = dl_operating_point_db(cfg, pathloss_db);
  const scoped_curve_dir dir;
  for (unsigned mcs = 0; mcs != bler_curve_table::MAX_MCS; ++mcs) {
    dir.add(51, 0, mcs, 2.0F, op_snr_db - 16.0F + static_cast<float>(mcs), 1.0F);
  }
  cfg.bler_curve_dir  = dir.path();
  emulated_channel ch = make_channel(cfg);

  emulated_ue_channel ue{};
  ue.pathloss_db = pathloss_db;
  ue.fading      = fading_spec{.profile = tdl_profile::tdl_c, .delay_spread_ns = 300.0F, .doppler_hz = 50.0F};
  ch.add_ue(to_rnti(0x4601), ue);

  constexpr uint64_t wrap = 20480; // 1024 frames at 30 kHz.
  // Walk one full period so the raw counter wraps...
  for (uint64_t sl = 0; sl < wrap; sl += 40) {
    ch.dl_cqi(to_rnti(0x4601), sl);
  }
  // ...then sample the second period: past the wrap, the channel must still be alive.
  unsigned first = ch.dl_cqi(to_rnti(0x4601), 0), changes = 0;
  for (uint64_t sl = 40; sl < wrap; sl += 40) {
    if (ch.dl_cqi(to_rnti(0x4601), sl) != first) {
      ++changes;
    }
  }
  EXPECT_GT(changes, 0U) << "the realization froze after the slot counter wrapped";

  // A stale pre-wrap slot arriving after the wrap must not count the wrap twice and leap time forward.
  ch.dl_cqi(to_rnti(0x4601), wrap - 8);
  first   = ch.dl_cqi(to_rnti(0x4601), 0);
  changes = 0;
  for (uint64_t sl = 40; sl < wrap; sl += 40) {
    if (ch.dl_cqi(to_rnti(0x4601), sl) != first) {
      ++changes;
    }
  }
  EXPECT_GT(changes, 0U) << "a stale slot from before the wrap froze the channel";
}

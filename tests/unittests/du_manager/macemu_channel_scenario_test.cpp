// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "apps/units/flexible_o_du/split_6/o_du_high/macemu/macemu_channel_scenario.h"
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <unistd.h>

using namespace ocudu;

namespace {

/// A scenario file living only as long as the test does.
class scoped_scenario
{
public:
  explicit scoped_scenario(const std::string& yaml) :
    file(std::filesystem::temp_directory_path() /
         ("ocudu_scenario_" + std::to_string(::getpid()) + "_" + std::to_string(next_id()) + ".yaml"))
  {
    std::ofstream out(file);
    out << yaml;
  }

  ~scoped_scenario()
  {
    std::error_code ec;
    std::filesystem::remove(file, ec);
  }

  std::string path() const { return file.string(); }

private:
  static unsigned next_id()
  {
    static unsigned counter = 0;
    return counter++;
  }

  std::filesystem::path file;
};

} // namespace

TEST(macemu_channel_scenario_test, shadowing_separates_ues_of_the_same_group_and_repeats_run_to_run)
{
  const scoped_scenario yaml(R"(
pathloss_models:
  edge: { type: fixed, fixed_db: 100 }
ues:
  - ue_ids: [1, 2]
    pathloss_model: edge
    shadow_std_db: 8
)");

  const macemu_channel_scenario first = load_macemu_channel_scenario(yaml.path());
  ASSERT_EQ(first.per_ue.size(), 2U);
  const float pl1 = first.per_ue.find(1)->second.pathloss_db;
  const float pl2 = first.per_ue.find(2)->second.pathloss_db;

  // Two UEs behind the same model stand behind different obstacles: each gets its own draw.
  EXPECT_NE(pl1, pl2);
  EXPECT_NE(pl1, 100.0F);
  // A gaussian tail beyond 5 sigma would mean the draw is broken, not unlucky.
  EXPECT_NEAR(pl1, 100.0F, 5.0F * 8.0F);
  EXPECT_NEAR(pl2, 100.0F, 5.0F * 8.0F);

  // The draw is seeded by the ue_id alone, so the same file gives the same cell on every run.
  const macemu_channel_scenario second = load_macemu_channel_scenario(yaml.path());
  EXPECT_EQ(second.per_ue.find(1)->second.pathloss_db, pl1);
  EXPECT_EQ(second.per_ue.find(2)->second.pathloss_db, pl2);
}

TEST(macemu_channel_scenario_test, without_shadowing_the_pathloss_is_exactly_the_models)
{
  const scoped_scenario yaml(R"(
pathloss_models:
  near: { type: fixed, fixed_db: 85 }
ues:
  - ue_ids: [3]
    pathloss_model: near
)");

  const macemu_channel_scenario out = load_macemu_channel_scenario(yaml.path());
  EXPECT_EQ(out.per_ue.find(3)->second.pathloss_db, 85.0F);
}

TEST(macemu_channel_scenario_test, an_intermittent_fading_profile_carries_its_mobility_into_the_spec)
{
  const scoped_scenario yaml(R"(
fading_profiles:
  pedestrian:
    type: tdl
    tdl_profile: A
    delay_spread_ns: 30
    doppler_hz: 10
    intermittent: true
    pause_min_s: 20
    pause_max_s: 200
    move_mean_s: 45
    pause_doppler_hz: 1
ues:
  - ue_ids: [1]
    fading_profile: pedestrian
)");

  const macemu_channel_scenario out    = load_macemu_channel_scenario(yaml.path());
  const auto&                   fading = out.per_ue.find(1)->second.fading;
  ASSERT_TRUE(fading.has_value());
  EXPECT_EQ(fading->profile, odu::tdl_profile::tdl_a);
  EXPECT_EQ(fading->delay_spread_ns, 30.0F);
  EXPECT_EQ(fading->doppler_hz, 10.0F);
  EXPECT_TRUE(fading->intermittent);
  EXPECT_EQ(fading->pause_min_s, 20.0F);
  EXPECT_EQ(fading->pause_max_s, 200.0F);
  EXPECT_EQ(fading->move_mean_s, 45.0F);
  EXPECT_EQ(fading->pause_doppler_hz, 1.0F);
}

TEST(macemu_channel_scenario_test, a_group_inherits_the_defaults_and_overrides_what_it_names)
{
  const scoped_scenario yaml(R"(
pathloss_models:
  near: { type: fixed, fixed_db: 85 }
ue_defaults:
  tx_power_dbm: 20
  pathloss_model: near
ues:
  - ue_ids: [1]
    antenna_gain_dbi: 3
)");

  const macemu_channel_scenario out = load_macemu_channel_scenario(yaml.path());
  EXPECT_EQ(out.ue_default.pathloss_db, 85.0F);
  const auto& ue = out.per_ue.find(1)->second;
  EXPECT_EQ(ue.tx_power_dbm, 20.0F);
  EXPECT_EQ(ue.antenna_gain_dbi, 3.0F);
  EXPECT_EQ(ue.pathloss_db, 85.0F);
}

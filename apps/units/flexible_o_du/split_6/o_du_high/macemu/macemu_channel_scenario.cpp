// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "lib/du/du_high/mac_emu/channel_prng.h"
#include "macemu_channel_scenario.h"
#include "ocudu/support/error_handling.h"
#include <cmath>
#include <yaml-cpp/yaml.h>

using namespace ocudu;

namespace {

/// One named path-loss model. Only the fixed kind exists yet; naming any other kind is a stated refusal.
struct pathloss_model {
  float fixed_db;
};

float require_float(const YAML::Node& node, const char* section, const char* key)
{
  report_error_if_not(node[key].IsDefined(), "macemu channel scenario: '{}' needs a '{}'", section, key);
  return node[key].as<float>();
}

/// \brief One log-normal shadowing draw: N(0, std^2) in dB, folded into the UE's static path loss.
///
/// Drawn once per ue_id at load time -- the UEs of this emulation do not move across the map, so their shadowing
/// is as static as their path loss, and both belong in the same number. Seeded by the ue_id alone (the
/// reference's convention), so the same scenario file gives the same cell on every run and on both ends.
float shadow_draw(uint32_t ue_id, float std_db)
{
  using namespace odu::channel_prng;
  uint32_t    state = 0xABCD0000u + ue_id;
  const float u1    = std::max(next_uniform_q24(state), 1e-7F);
  const float u2    = next_uniform_q24(state);
  return std_db * std::sqrt(-2.0F * std::log(u1)) * std::cos(2.0F * float(M_PI) * u2);
}

} // namespace

macemu_channel_scenario ocudu::load_macemu_channel_scenario(const std::string& path)
{
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const std::exception& e) {
    report_error("macemu channel scenario: could not read '{}': {}", path, e.what());
  }

  // Refuse what is not implemented, by name, before reading anything else. A scenario written for the reference
  // implementation may carry these sections; running it with them silently dropped would report results from a
  // channel the experimenter did not configure.
  for (const char* unimplemented : {"radio_profiles", "mobility"}) {
    report_error_if_not(not root[unimplemented].IsDefined(),
                        "macemu channel scenario: '{}' is not implemented. Refusing to run the scenario without "
                        "it rather than silently substituting a static channel.",
                        unimplemented);
  }

  macemu_channel_scenario out;

  if (const YAML::Node gnb = root["gnb"]; gnb.IsDefined()) {
    if (gnb["tx_power_dbm"].IsDefined()) {
      out.gnb_tx_power_dbm = gnb["tx_power_dbm"].as<float>();
    }
    if (gnb["antenna_gain_dbi"].IsDefined()) {
      out.gnb_antenna_gain_dbi = gnb["antenna_gain_dbi"].as<float>();
    }
    if (gnb["noise_figure_db"].IsDefined()) {
      out.gnb_noise_figure_db = gnb["noise_figure_db"].as<float>();
    }
  }

  if (const YAML::Node bler = root["bler"]; bler.IsDefined()) {
    if (bler["curve_dir"].IsDefined()) {
      out.bler_curve_dir = bler["curve_dir"].as<std::string>();
    }
    if (bler["error_floor"].IsDefined()) {
      out.error_floor = bler["error_floor"].as<float>();
    }
  }

  if (const YAML::Node dtx = root["pucch_dtx"]; dtx.IsDefined()) {
    out.pucch_dtx_window_ns = require_float(dtx, "pucch_dtx", "window_ns");
    report_error_if_not(*out.pucch_dtx_window_ns > 0.0F,
                        "macemu channel scenario: pucch_dtx needs a positive window_ns (omit the section to "
                        "disable missed detection)");
    if (dtx["sigma_ns"].IsDefined()) {
      out.pucch_dtx_sigma_ns = dtx["sigma_ns"].as<float>();
      report_error_if_not(*out.pucch_dtx_sigma_ns >= 0.0F,
                          "macemu channel scenario: pucch_dtx has a negative sigma_ns");
    }
    if (dtx["tcorr_ms"].IsDefined()) {
      out.pucch_dtx_tcorr_ms = dtx["tcorr_ms"].as<float>();
      report_error_if_not(*out.pucch_dtx_tcorr_ms >= 0.0F,
                          "macemu channel scenario: pucch_dtx has a negative tcorr_ms");
    }
  }

  // Named path-loss models, then the groups that reference them. Two passes so a group can name a model defined
  // after it in the file.
  // Named fading profiles: TDL per TS 38.104 Annex G, with the delay spread and Doppler the scenario names.
  flat_map<std::string, odu::fading_spec> fadings;
  if (const YAML::Node section = root["fading_profiles"]; section.IsDefined()) {
    for (const auto& entry : section) {
      const std::string name = entry.first.as<std::string>();
      const YAML::Node  body = entry.second;
      const std::string type = body["type"].IsDefined() ? body["type"].as<std::string>() : "tdl";
      report_error_if_not(type == "tdl",
                          "macemu channel scenario: fading profile '{}' has type '{}'; only 'tdl' is implemented "
                          "(CDL needs the spatial model, which does not exist yet)",
                          name,
                          type);
      report_error_if_not(body["tdl_profile"].IsDefined(),
                          "macemu channel scenario: fading profile '{}' needs a 'tdl_profile' of A, B or C",
                          name);
      const std::string profile = body["tdl_profile"].as<std::string>();
      odu::fading_spec  spec;
      if (profile == "A" or profile == "a") {
        spec.profile = odu::tdl_profile::tdl_a;
      } else if (profile == "B" or profile == "b") {
        spec.profile = odu::tdl_profile::tdl_b;
      } else if (profile == "C" or profile == "c") {
        spec.profile = odu::tdl_profile::tdl_c;
      } else {
        report_error("macemu channel scenario: fading profile '{}' names tdl_profile '{}'; A, B or C exist", name, profile);
      }
      spec.delay_spread_ns = require_float(body, name.c_str(), "delay_spread_ns");
      if (body["doppler_hz"].IsDefined()) {
        spec.doppler_hz = body["doppler_hz"].as<float>();
      }
      // Intermittent mobility, under the reference emulator's key names so its scenarios run unchanged.
      if (body["intermittent"].IsDefined() and body["intermittent"].as<bool>()) {
        report_error_if_not(spec.doppler_hz > 0.0F,
                            "macemu channel scenario: fading profile '{}' asks for intermittent mobility with "
                            "doppler_hz 0; a channel that never moves has nothing to pause",
                            name);
        spec.intermittent = true;
        if (body["pause_beta"].IsDefined()) {
          spec.pause_beta = body["pause_beta"].as<float>();
        }
        if (body["pause_min_s"].IsDefined()) {
          spec.pause_min_s = body["pause_min_s"].as<float>();
        }
        if (body["pause_max_s"].IsDefined()) {
          spec.pause_max_s = body["pause_max_s"].as<float>();
        }
        if (body["move_mean_s"].IsDefined()) {
          spec.move_mean_s = body["move_mean_s"].as<float>();
        }
        if (body["pause_doppler_hz"].IsDefined()) {
          spec.pause_doppler_hz = body["pause_doppler_hz"].as<float>();
        }
        report_error_if_not(spec.pause_min_s > 0.0F and spec.pause_max_s > spec.pause_min_s,
                            "macemu channel scenario: fading profile '{}' needs 0 < pause_min_s < pause_max_s",
                            name);
        report_error_if_not(spec.move_mean_s > 0.0F,
                            "macemu channel scenario: fading profile '{}' needs a positive move_mean_s",
                            name);
        report_error_if_not(spec.pause_doppler_hz >= 0.0F and spec.pause_doppler_hz <= spec.doppler_hz,
                            "macemu channel scenario: fading profile '{}' has pause_doppler_hz outside "
                            "[0, doppler_hz]; a pause cannot move the channel faster than motion does",
                            name);
      }
      fadings[name] = spec;
    }
  }

  flat_map<std::string, pathloss_model> models;
  if (const YAML::Node section = root["pathloss_models"]; section.IsDefined()) {
    for (const auto& entry : section) {
      const std::string name = entry.first.as<std::string>();
      const YAML::Node  body = entry.second;
      const std::string type = body["type"].IsDefined() ? body["type"].as<std::string>() : "fixed";
      report_error_if_not(type == "fixed",
                          "macemu channel scenario: pathloss model '{}' has type '{}'; only 'fixed' is implemented",
                          name,
                          type);
      models[name] = pathloss_model{.fixed_db = require_float(body, name.c_str(), "fixed_db")};
    }
  }

  const auto resolve = [&](const YAML::Node& node, const char* who) -> float {
    const std::string name = node.as<std::string>();
    const auto        it   = models.find(name);
    report_error_if_not(it != models.end(),
                        "macemu channel scenario: {} references pathloss model '{}', which is not defined",
                        who,
                        name);
    return it->second.fixed_db;
  };

  if (const YAML::Node defaults = root["ue_defaults"]; defaults.IsDefined()) {
    if (defaults["noise_figure_db"].IsDefined()) {
      out.ue_noise_figure_db = defaults["noise_figure_db"].as<float>();
    }
    if (defaults["tx_power_dbm"].IsDefined()) {
      out.ue_default.tx_power_dbm = defaults["tx_power_dbm"].as<float>();
    }
    if (defaults["antenna_gain_dbi"].IsDefined()) {
      out.ue_default.antenna_gain_dbi = defaults["antenna_gain_dbi"].as<float>();
    }
    if (defaults["pathloss_model"].IsDefined()) {
      out.ue_default.pathloss_db = resolve(defaults["pathloss_model"], "ue_defaults");
    }
  }

  if (const YAML::Node ues = root["ues"]; ues.IsDefined()) {
    for (const auto& group : ues) {
      // The group inherits the defaults and overrides what it names, so a scenario states only what varies.
      odu::emulated_ue_channel conditions = out.ue_default;
      report_error_if_not(not group["radio_profile"].IsDefined(),
                          "macemu channel scenario: a ues entry names 'radio_profile', which is not implemented");
      if (group["fading_profile"].IsDefined()) {
        const std::string name = group["fading_profile"].as<std::string>();
        const auto        it   = fadings.find(name);
        report_error_if_not(it != fadings.end(),
                            "macemu channel scenario: a ues entry references fading profile '{}', which is not "
                            "defined",
                            name);
        conditions.fading = it->second;
      }
      if (group["pathloss_model"].IsDefined()) {
        conditions.pathloss_db = resolve(group["pathloss_model"], "a ues entry");
      }
      if (group["tx_power_dbm"].IsDefined()) {
        conditions.tx_power_dbm = group["tx_power_dbm"].as<float>();
      }
      if (group["antenna_gain_dbi"].IsDefined()) {
        conditions.antenna_gain_dbi = group["antenna_gain_dbi"].as<float>();
      }
      // Keys of the reference's UE entries this parser does not implement yet; dropping them silently would run
      // a different link than the one configured.
      for (const char* unimplemented : {"o2i", "distance_m"}) {
        report_error_if_not(not group[unimplemented].IsDefined(),
                            "macemu channel scenario: a ues entry names '{}', which is not implemented",
                            unimplemented);
      }
      float shadow_std_db = 0.0F;
      if (group["shadow_std_db"].IsDefined()) {
        shadow_std_db = group["shadow_std_db"].as<float>();
        report_error_if_not(shadow_std_db >= 0.0F,
                            "macemu channel scenario: a ues entry has a negative shadow_std_db");
      }

      report_error_if_not(group["ue_ids"].IsDefined() and group["ue_ids"].IsSequence(),
                          "macemu channel scenario: every ues entry needs a 'ue_ids' list");
      for (const auto& id_node : group["ue_ids"]) {
        const int id = id_node.as<int>();
        report_error_if_not(id >= 0 and id < 128, "macemu channel scenario: ue id {} is outside [0, 128)", id);
        report_error_if_not(out.per_ue.find(static_cast<uint8_t>(id)) == out.per_ue.end(),
                            "macemu channel scenario: ue id {} appears in more than one group",
                            id);
        // The draw is per UE, not per group: two UEs sharing a model stand behind different obstacles.
        odu::emulated_ue_channel ue_conditions = conditions;
        if (shadow_std_db > 0.0F) {
          ue_conditions.pathloss_db += shadow_draw(static_cast<uint32_t>(id), shadow_std_db);
        }
        out.per_ue[static_cast<uint8_t>(id)] = ue_conditions;
      }
    }
  }

  return out;
}

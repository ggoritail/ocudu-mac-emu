// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "bler_curve_table.h"
#include "ocudu/support/format/fmt_to_c_str.h"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>

using namespace ocudu;
using namespace ocudu::odu;

/// Keeps the exponent inside the range where \c expf is finite; beyond it the curve has already saturated.
static constexpr float MAX_ABS_EXPONENT = 60.0F;

float ocudu::odu::richards_bler(float snr_db, const richards_curve& curve)
{
  if (not curve.valid()) {
    return 0.0F;
  }
  const float x = std::min(std::max(curve.a * (snr_db - curve.b), -MAX_ABS_EXPONENT), MAX_ABS_EXPONENT);
  return std::pow(1.0F + std::exp(x), -curve.c);
}

namespace {

/// Splits one \c mcs;a;b;c;log_rmse row. Returns false if the row is not a curve, header included.
bool parse_params_row(const std::string& line, unsigned& mcs, richards_curve& curve)
{
  std::istringstream row(line);
  std::string        field;
  auto               next_float = [&row, &field](float& out) {
    if (not std::getline(row, field, ';')) {
      return false;
    }
    char* end = nullptr;
    out       = std::strtof(field.c_str(), &end);
    return end != field.c_str();
  };

  if (not std::getline(row, field, ';')) {
    return false;
  }
  char* end     = nullptr;
  const long id = std::strtol(field.c_str(), &end, 10);
  if (end == field.c_str() or id < 0 or id >= static_cast<long>(bler_curve_table::MAX_MCS)) {
    return false;
  }
  mcs = static_cast<unsigned>(id);

  return next_float(curve.a) and next_float(curve.b) and next_float(curve.c);
}

/// Extracts N from a "rb<N>" directory name.
bool parse_prb_dir(const std::string& name, unsigned& nof_prbs)
{
  if (name.rfind("rb", 0) != 0 or name.size() <= 2) {
    return false;
  }
  char*      end = nullptr;
  const long n   = std::strtol(name.c_str() + 2, &end, 10);
  if (*end != '\0' or n <= 0) {
    return false;
  }
  nof_prbs = static_cast<unsigned>(n);
  return true;
}

/// Extracts T from a "table<T>_params.csv" file name.
bool parse_table_file(const std::string& name, unsigned& mcs_table)
{
  if (name.rfind("table", 0) != 0) {
    return false;
  }
  char*      end = nullptr;
  const long t   = std::strtol(name.c_str() + 5, &end, 10);
  if (std::string(end) != "_params.csv" or t < 0 or t >= static_cast<long>(bler_curve_table::MAX_MCS_TABLES)) {
    return false;
  }
  mcs_table = static_cast<unsigned>(t);
  return true;
}

} // namespace

expected<bler_curve_table, std::string> bler_curve_table::load(const std::string& dir)
{
  std::error_code ec;
  if (not std::filesystem::is_directory(dir, ec)) {
    return make_unexpected(fmt::format("'{}' is not a directory holding BLER curves", dir));
  }

  bler_curve_table table;
  unsigned         nof_curves = 0;

  for (const auto& prb_dir : std::filesystem::directory_iterator(dir, ec)) {
    unsigned nof_prbs = 0;
    if (not prb_dir.is_directory() or not parse_prb_dir(prb_dir.path().filename().string(), nof_prbs)) {
      continue;
    }

    prb_entry entry;
    entry.nof_prbs = nof_prbs;

    for (const auto& params_file : std::filesystem::directory_iterator(prb_dir.path(), ec)) {
      unsigned mcs_table = 0;
      if (not parse_table_file(params_file.path().filename().string(), mcs_table)) {
        continue;
      }

      std::ifstream in(params_file.path());
      std::string   line;
      while (std::getline(in, line)) {
        unsigned       mcs = 0;
        richards_curve curve;
        if (parse_params_row(line, mcs, curve) and curve.valid()) {
          entry.curves[mcs_table][mcs] = curve;
          ++nof_curves;
        }
      }
    }

    table.entries.push_back(entry);
  }

  if (nof_curves == 0) {
    return make_unexpected(fmt::format("No BLER curve found under '{}'", dir));
  }

  std::sort(table.entries.begin(), table.entries.end(), [](const prb_entry& lhs, const prb_entry& rhs) {
    return lhs.nof_prbs < rhs.nof_prbs;
  });

  return table;
}

std::vector<unsigned> bler_curve_table::measured_prb_sizes() const
{
  std::vector<unsigned> sizes;
  sizes.reserve(entries.size());
  for (const prb_entry& entry : entries) {
    sizes.push_back(entry.nof_prbs);
  }
  return sizes;
}

bool bler_curve_table::has_curve(unsigned mcs_table, unsigned nof_prbs, unsigned mcs) const
{
  if (entries.empty() or mcs_table >= MAX_MCS_TABLES or mcs >= MAX_MCS) {
    return false;
  }
  const auto upper = std::lower_bound(
      entries.begin(), entries.end(), nof_prbs, [](const prb_entry& entry, unsigned target) {
        return entry.nof_prbs < target;
      });
  // Report on the entry that would actually be consulted, clamping the same way the lookup does.
  const prb_entry& entry = (upper == entries.end()) ? entries.back() : *upper;
  return entry.curves[mcs_table][mcs].valid();
}

float bler_curve_table::bler(unsigned mcs_table, unsigned nof_prbs, unsigned mcs, float snr_db) const
{
  if (entries.empty() or mcs_table >= MAX_MCS_TABLES or mcs >= MAX_MCS) {
    return 0.0F;
  }

  // First entry whose allocation size reaches the requested one.
  const auto upper = std::lower_bound(
      entries.begin(), entries.end(), nof_prbs, [](const prb_entry& entry, unsigned target) {
        return entry.nof_prbs < target;
      });

  // Outside the measured range there is nothing to interpolate against, so clamp to the nearest measured size.
  if (upper == entries.end()) {
    return richards_bler(snr_db, entries.back().curves[mcs_table][mcs]);
  }
  if (upper == entries.begin() or upper->nof_prbs == nof_prbs) {
    return richards_bler(snr_db, upper->curves[mcs_table][mcs]);
  }

  const prb_entry& hi = *upper;
  const prb_entry& lo = *std::prev(upper);

  const richards_curve& curve_lo = lo.curves[mcs_table][mcs];
  const richards_curve& curve_hi = hi.curves[mcs_table][mcs];
  if (not curve_lo.valid()) {
    return richards_bler(snr_db, curve_hi);
  }
  if (not curve_hi.valid()) {
    return richards_bler(snr_db, curve_lo);
  }

  const float bler_lo = richards_bler(snr_db, curve_lo);
  const float bler_hi = richards_bler(snr_db, curve_hi);
  if (bler_lo <= 0.0F or bler_hi <= 0.0F) {
    // One side predicts a flawless link; interpolating its logarithm is not defined, and the linear interpolation
    // below would misplace the result by orders of magnitude anyway.
    return std::min(bler_lo, bler_hi);
  }

  const float weight = static_cast<float>(nof_prbs - lo.nof_prbs) / static_cast<float>(hi.nof_prbs - lo.nof_prbs);
  return std::exp((1.0F - weight) * std::log(bler_lo) + weight * std::log(bler_hi));
}

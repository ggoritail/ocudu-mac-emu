// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#pragma once

#include <filesystem>
#include <fstream>
#include <string>
#include <unistd.h>

namespace ocudu::odu::macemu::test {

/// Curve directory laid out the way the fitting script writes it, removed again when the test ends.
class scoped_curve_dir
{
public:
  scoped_curve_dir() :
    root(std::filesystem::temp_directory_path() /
         ("ocudu_bler_curves_" + std::to_string(::getpid()) + "_" + std::to_string(next_id())))
  {
    std::filesystem::create_directories(root);
  }

  ~scoped_curve_dir()
  {
    std::error_code ec;
    std::filesystem::remove_all(root, ec);
  }

  /// Writes one curve, giving every MCS of the table the same parameters unless overridden.
  void add(unsigned nof_prbs, unsigned mcs_table, unsigned mcs, float a, float b, float c) const
  {
    const std::filesystem::path dir = root / ("rb" + std::to_string(nof_prbs));
    std::filesystem::create_directories(dir);
    const std::filesystem::path file = dir / ("table" + std::to_string(mcs_table) + "_params.csv");

    const bool is_new = not std::filesystem::exists(file);
    std::ofstream out(file, std::ios::app);
    if (is_new) {
      out << "mcs;a;b;c;log_rmse\n";
    }
    out << mcs << ';' << a << ';' << b << ';' << c << ";0.01\n";
  }

  std::string path() const { return root.string(); }

private:
  static unsigned next_id()
  {
    static unsigned counter = 0;
    return counter++;
  }

  std::filesystem::path root;
};

} // namespace ocudu::odu::macemu::test

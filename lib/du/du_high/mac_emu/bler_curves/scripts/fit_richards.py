#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
# SPDX-License-Identifier: BSD-3-Clause-Open-MPI
"""Fit Richards curves to the waterfalls measured by ``sweep_bler.py``.

The MAC emulator needs a closed-form BLER for an arbitrary effective SNR, which
the three-parameter Richards curve provides,

    BLER(g) = (1 + exp(a * (g - b))) ** -c

where ``b`` places the waterfall, ``a`` sets its steepness and ``c`` its
asymmetry. The fit runs on log10(BLER) because the emulator cares about the
whole decade range, not just the visible part near BLER 0.5, and each point is
weighted by the precision its trial count actually supports.

Writes ``rb<N>/table<T>_params.csv`` with one ``mcs;a;b;c;log_rmse`` row per
MCS, so a whole directory can be loaded as the emulator's curve library.
"""

import argparse
import csv
import re
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import curve_fit

# MCS table names as ``pxsch_bler_test`` spells them, in the order the 3GPP
# tables are indexed by ``pusch_mcs_table`` and by the emulator's curve library.
TABLE_INDEX = {"qam64": 0, "qam256": 1, "qam64LowSe": 2}

CURVE_RE = re.compile(r"^(?P<table>[A-Za-z0-9]+)_mcs(?P<mcs>\d+)\.csv$")


def richards_log10(snr_db, a, b, c):
    """log10 of the Richards curve, evaluated without overflowing.

    ``exp(a*(g-b))`` reaches inf well inside the SNR range of interest, so the
    logarithm is taken through log1p on the shifted exponent instead.
    """
    x = a * (snr_db - b)
    # log(1 + e^x) = max(x, 0) + log1p(e^-|x|), which stays finite for any x.
    log1p_exp = np.maximum(x, 0.0) + np.log1p(np.exp(-np.abs(x)))
    return -c * log1p_exp / np.log(10.0)


def load_waterfall(path):
    snr, trials, errors, bler = [], [], [], []
    with path.open(newline="") as f:
        for row in csv.DictReader(f, delimiter=";"):
            snr.append(float(row["snr_db"]))
            trials.append(int(row["nof_trials"]))
            errors.append(int(row["nof_errors"]))
            bler.append(float(row["bler"]))
    return (np.array(snr), np.array(trials), np.array(errors), np.array(bler))


def fit_one(snr, trials, errors, bler):
    """Return (a, b, c, log_rmse) for one waterfall, or None if it cannot be fit."""
    # A point with no errors puts no bound on the curve: its log is undefined and
    # the trial count only says the BLER is somewhere below 1/n.
    keep = errors > 0
    snr, trials, errors, bler = snr[keep], trials[keep], errors[keep], bler[keep]
    if snr.size < 4:
        return None

    log_bler = np.log10(bler)

    # Delta-method standard deviation of log10(p) for a binomial estimate. With
    # n trials the distance of p from 1 cannot be resolved below 1/n, so clamp
    # there: without it a saturated point would carry unbounded weight.
    one_minus_p = np.maximum(1.0 - bler, 1.0 / trials)
    sigma = np.sqrt(one_minus_p / (trials * bler)) / np.log(10.0)

    # Start from the measured crossing of BLER 0.5 and a slope read off the data,
    # which keeps the optimizer away from the flat regions at either end.
    b0 = float(np.interp(-np.log10(2.0), log_bler[::-1], snr[::-1]))
    span = snr.max() - snr.min()
    a0 = 10.0 / span if span > 0 else 1.0

    try:
        popt, _ = curve_fit(
            richards_log10, snr, log_bler,
            p0=[a0, b0, 1.0],
            sigma=sigma,
            bounds=([1e-3, snr.min() - 10.0, 0.05], [200.0, snr.max() + 10.0, 50.0]),
            maxfev=20000,
        )
    except RuntimeError:
        return None

    residual = richards_log10(snr, *popt) - log_bler
    log_rmse = float(np.sqrt(np.mean(residual ** 2)))
    return float(popt[0]), float(popt[1]), float(popt[2]), log_rmse


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--in-dir", type=Path, required=True,
                   help="directory of rb<N>/<table>_mcs<M>.csv waterfalls")
    p.add_argument("--out-dir", type=Path, required=True,
                   help="directory to write rb<N>/table<T>_params.csv into")
    p.add_argument("--warn-rmse", type=float, default=0.3,
                   help="report fits whose log-domain RMSE exceeds this")
    args = p.parse_args()

    nof_fitted = 0
    nof_failed = 0
    for rb_dir in sorted(args.in_dir.glob("rb*"), key=lambda d: int(d.name[2:])):
        # table index -> {mcs: (a, b, c, log_rmse)}
        per_table = {}
        for curve in sorted(rb_dir.glob("*.csv")):
            m = CURVE_RE.match(curve.name)
            if m is None:
                continue
            table = m.group("table")
            if table not in TABLE_INDEX:
                print(f"Skipping unknown MCS table in {curve}", file=sys.stderr)
                continue
            mcs = int(m.group("mcs"))

            result = fit_one(*load_waterfall(curve))
            if result is None:
                print(f"FAILED  {curve}: too few usable points", file=sys.stderr)
                nof_failed += 1
                continue
            a, b, c, log_rmse = result
            if log_rmse > args.warn_rmse:
                print(f"POOR    {curve}: log_rmse={log_rmse:.3f}", file=sys.stderr)
            per_table.setdefault(TABLE_INDEX[table], {})[mcs] = (a, b, c, log_rmse)
            nof_fitted += 1

        for table_idx, entries in per_table.items():
            out = args.out_dir / rb_dir.name / f"table{table_idx}_params.csv"
            out.parent.mkdir(parents=True, exist_ok=True)
            with out.open("w", newline="") as f:
                w = csv.writer(f, delimiter=";")
                w.writerow(["mcs", "a", "b", "c", "log_rmse"])
                for mcs in sorted(entries):
                    a, b, c, log_rmse = entries[mcs]
                    w.writerow([mcs, f"{a:.6f}", f"{b:.6f}", f"{c:.6f}", f"{log_rmse:.6f}"])
            print(f"{out}: {len(entries)} MCS", file=sys.stderr)

    print(f"Fitted {nof_fitted} curves, {nof_failed} failed", file=sys.stderr)
    return 1 if nof_failed else 0


if __name__ == "__main__":
    sys.exit(main())

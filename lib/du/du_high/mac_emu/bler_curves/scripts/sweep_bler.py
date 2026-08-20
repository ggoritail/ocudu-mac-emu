#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
# SPDX-License-Identifier: BSD-3-Clause-Open-MPI
"""Measure BLER waterfalls with OCUDU's own shared-channel receiver.

Drives ``pxsch_bler_test``, which encodes a transport block with the PDSCH
processor, passes it through an AWGN channel emulator and decodes it with the
PUSCH processor. Sweeping its SINR for one (MCS table, MCS, allocated PRBs)
combination traces the waterfall that ``fit_richards.py`` turns into the three
Richards parameters the MAC emulator evaluates per transport block.

The waterfall of a large transport block is narrow -- 106 PRBs at MCS 8 falls
from BLER 1 to 0 inside 0.6 dB -- so the sweep first brackets the midpoint by
bisection and only then spends trials on a fine grid around it.

Only the uplink receiver exists in this codebase: the downlink side has an
encoder but no decoder, since OCUDU is a gNB. One measured curve set therefore
stands for both directions, and the downlink inherits the uplink's receiver
behaviour. Regenerate the downlink separately if a UE receiver ever lands here.
"""

import argparse
import csv
import re
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

# The test prints progress with a carriage return, so the whole output is one
# line and the last match is the final result.
BLER_RE = re.compile(r"BLER=([0-9.]+)/([0-9.]+)")

# Widest SINR bracket the bisection may search, in dB. MCS 0 decodes below
# -5 dB and MCS 28 needs a little over 30 dB.
SINR_MIN_DB = -12.0
SINR_MAX_DB = 36.0


def measure(binary, mcs_table, mcs, nprb, sinr_db, nof_trials):
    """Return the fraction of transport blocks that failed the CRC."""
    cmd = [
        str(binary),
        "-C", "single-tap",       # AWGN: the Richards curve is a flat-channel abstraction.
        "-F", "uniform-phase",
        "-P", "1",                # One receive port, so no array gain is baked into the curve.
        "-L", "1",
        "-B", str(nprb),
        "-M", mcs_table,
        "-m", str(mcs),
        "-S", f"{sinr_db:.3f}",
        "-R", str(nof_trials),
    ]
    out = subprocess.run(cmd, capture_output=True, text=True, check=True).stdout
    matches = BLER_RE.findall(out)
    if not matches:
        raise RuntimeError(f"No BLER in output of: {' '.join(cmd)}")
    return float(matches[-1][0])


def find_midpoint(binary, mcs_table, mcs, nprb, probe_trials):
    """Bisect for the SINR at which half the transport blocks fail.

    BLER decreases monotonically with SINR, so a handful of probes localizes the
    waterfall far more cheaply than scanning the whole range.
    """
    lo, hi = SINR_MIN_DB, SINR_MAX_DB
    if measure(binary, mcs_table, mcs, nprb, lo, probe_trials) < 0.5:
        return lo
    if measure(binary, mcs_table, mcs, nprb, hi, probe_trials) > 0.5:
        return hi
    # 10 halvings take the 48 dB bracket below 0.05 dB, finer than the fine grid.
    for _ in range(10):
        mid = 0.5 * (lo + hi)
        if measure(binary, mcs_table, mcs, nprb, mid, probe_trials) > 0.5:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def trials_for(estimate, min_trials, max_trials, target_events):
    """Scale the trial count so that a point carries enough error events.

    A BLER of 1e-3 measured over 1000 blocks is one event, which says nothing.
    Spending trials in proportion to 1/BLER keeps the relative uncertainty of
    every point on the curve roughly constant.
    """
    if estimate <= 0.0:
        return max_trials
    return int(min(max_trials, max(min_trials, target_events / estimate)))


def sweep_one(binary, mcs_table, mcs, nprb, args):
    """Trace one waterfall and return its (sinr_db, trials, errors, bler) rows."""
    midpoint = find_midpoint(binary, mcs_table, mcs, nprb, args.probe_trials)

    rows = []
    sinr = midpoint - args.span_below_db
    while sinr <= midpoint + args.span_above_db + 1e-9:
        # A cheap probe sizes the real measurement, so that trials go where the
        # errors are rare rather than being spread evenly across the grid.
        probe = measure(binary, mcs_table, mcs, nprb, sinr, args.probe_trials)
        if probe >= 0.995:
            # Saturated: the fit learns nothing from further trials here, and
            # every point below the waterfall would cost the same as one inside it.
            rows.append((sinr, args.probe_trials, int(round(probe * args.probe_trials)), probe))
        else:
            nof_trials = trials_for(probe, args.min_trials, args.max_trials, args.target_events)
            bler = measure(binary, mcs_table, mcs, nprb, sinr, nof_trials)
            rows.append((sinr, nof_trials, int(round(bler * nof_trials)), bler))
            # Below the floor the curve carries no more information, and the
            # trials needed to resolve it grow without bound. The emulator's
            # error floor takes over from here anyway.
            if bler < args.bler_floor and sinr > midpoint:
                break
        sinr += args.step_db
    return rows


def sweep_and_write(job):
    binary, out_dir, mcs_table, mcs, nprb, args = job
    rows = sweep_one(binary, mcs_table, mcs, nprb, args)

    path = out_dir / f"rb{nprb}" / f"{mcs_table}_mcs{mcs}.csv"
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        w = csv.writer(f, delimiter=";")
        w.writerow(["snr_db", "nof_trials", "nof_errors", "bler"])
        for sinr, nof_trials, nof_errors, bler in rows:
            w.writerow([f"{sinr:.3f}", nof_trials, nof_errors, f"{bler:.10f}"])
    return f"{mcs_table} mcs={mcs} rb={nprb}: {len(rows)} points -> {path}"


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--binary", type=Path, required=True, help="path to pxsch_bler_test")
    p.add_argument("--out-dir", type=Path, required=True, help="directory to write waterfalls into")
    p.add_argument("--mcs-table", default="qam64", choices=["qam64", "qam256", "qam64LowSe"])
    p.add_argument("--mcs", default="0-28", help="MCS index or inclusive range, e.g. 0-28")
    p.add_argument("--prbs", default="106", help="comma-separated allocation sizes in PRBs")
    p.add_argument("--jobs", type=int, default=1, help="curves to measure concurrently")
    # A 106-PRB transport block falls from BLER 1 to 0 inside roughly 0.6 dB, so
    # the grid has to be fine enough to place several points inside the fall.
    p.add_argument("--step-db", type=float, default=0.05)
    p.add_argument("--span-below-db", type=float, default=0.6,
                   help="how far below the midpoint to start, in dB")
    p.add_argument("--span-above-db", type=float, default=1.5,
                   help="how far above the midpoint to stop, in dB")
    p.add_argument("--probe-trials", type=int, default=200)
    p.add_argument("--min-trials", type=int, default=1000)
    p.add_argument("--max-trials", type=int, default=30000)
    p.add_argument("--target-events", type=int, default=80,
                   help="error events a point aims to collect")
    p.add_argument("--bler-floor", type=float, default=2e-3,
                   help="stop a curve once it drops below this above the midpoint")
    args = p.parse_args()

    if "-" in args.mcs:
        first, last = (int(v) for v in args.mcs.split("-"))
        mcs_list = list(range(first, last + 1))
    else:
        mcs_list = [int(args.mcs)]
    prb_list = [int(v) for v in args.prbs.split(",")]

    jobs = [(args.binary, args.out_dir, args.mcs_table, mcs, nprb, args)
            for nprb in prb_list for mcs in mcs_list]
    print(f"Measuring {len(jobs)} curves with {args.jobs} workers", file=sys.stderr)

    if args.jobs > 1:
        with ProcessPoolExecutor(max_workers=args.jobs) as pool:
            for msg in pool.map(sweep_and_write, jobs):
                print(msg, file=sys.stderr)
    else:
        for job in jobs:
            print(sweep_and_write(job), file=sys.stderr)


if __name__ == "__main__":
    main()

<!--
SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
SPDX-License-Identifier: BSD-3-Clause-Open-MPI
-->

# BLER curves for the MAC emulator

The emulator replaces waveform processing but must reproduce its consequences: for every transport
block the scheduler grants, something has to decide whether it decoded. These curves are that
decision, reduced to three numbers per transport block configuration.

```
BLER(g) = (1 + exp(a * (g - b))) ** -c
```

`b` places the waterfall in SNR, `a` sets how steeply it falls, `c` how asymmetric the fall is.

## Layout

```
waterfalls/rb<N>/<table>_mcs<M>.csv    measured points: snr_db;nof_trials;nof_errors;bler
rb<N>/table<T>_params.csv              fitted curves:   mcs;a;b;c;log_rmse
```

`<N>` is the number of allocated PRBs, `<T>` the MCS table index — 0 for qam64, 1 for qam256, 2 for
qam64LowSe, matching `pusch_mcs_table`. A curve per allocation size is needed because the size fixes
the transport block size and therefore the LDPC code-block segmentation, which moves both the
position and the steepness of the waterfall.

The raw waterfalls are kept alongside the fits: a fit cannot be checked, improved or refitted with a
different model without the points it came from.

## Generating them

```sh
python3 scripts/sweep_bler.py \
  --binary <build>/tests/integrationtests/phy/upper/channel_processors/pxsch_bler_test \
  --out-dir waterfalls --mcs-table qam64 --mcs 0-28 \
  --prbs 1,2,4,8,16,32,64,106,160,216,273 --jobs 6

python3 scripts/fit_richards.py --in-dir waterfalls --out-dir .
```

`pxsch_bler_test` encodes a transport block with the PDSCH processor, passes it through an AWGN
channel emulator and decodes it with the PUSCH processor, so the curves describe **this codebase's
own receiver**. That is the point of measuring them here rather than importing someone else's: the
emulator has to agree with the stack it stands in for.

The sweep brackets each waterfall by bisection before spending trials on it, because the fall is
narrow — 106 PRBs at MCS 8 goes from BLER 1 to 0 inside 0.6 dB — and scanning a wide grid at that
resolution would waste almost all of its trials outside the transition. Trials are then scaled per
point so that each collects a comparable number of error events.

## What these curves do not cover

- **One direction, used for both.** Only the uplink receiver exists here: this is a gNB, so there is
  a PDSCH encoder but no PDSCH decoder to measure. The downlink therefore inherits the uplink's
  receiver behaviour. Regenerate the downlink separately if a UE receiver ever lands in this tree.
- **Flat channel.** Measured over AWGN with one receive port and one layer, so no array gain and no
  frequency selectivity is baked in. The emulator's link budget supplies the SNR, and with a flat
  channel that SNR is already the effective one. Frequency-selective fading needs a per-subcarrier
  channel and an effective-SNR mapping over it, neither of which exists yet.
- **A subset of allocation sizes.** Sizes in between are interpolated and sizes outside the measured
  range are clamped. Densify the `--prbs` list if an experiment depends on a size far from a
  measured one.
- **No error floor.** The curves are fitted from simulation, which has none. The floor is a separate
  configured term in the emulator, since it comes from hardware impairments these curves cannot see.

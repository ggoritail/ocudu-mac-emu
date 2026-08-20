// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#pragma once

#include "ocudu/adt/span.h"
#include "ocudu/ran/subcarrier_spacing.h"
#include <complex>
#include <cstdint>
#include <vector>

namespace ocudu::odu {

/// TDL profile, per the delay/power tables of TS 38.104 Annex G (the conformance form of TR 38.901's models).
enum class tdl_profile : uint8_t {
  /// TS 38.104 Table G.2.1.1-2. Short delay spread, NLOS.
  tdl_a,
  /// TS 38.104 Table G.2.1.1-3. Moderate delay spread, NLOS.
  tdl_b,
  /// TS 38.104 Table G.2.1.1-4. Long delay spread, NLOS.
  tdl_c,
};

/// \brief The small-scale fading a UE stands in, on top of its path loss.
struct fading_spec {
  tdl_profile profile = tdl_profile::tdl_c;
  /// Delay spread the profile's normalized tap delays are scaled by (TR 38.901 eq. 7.7-1). The conformance
  /// shorthand names bake this in: TDL-A30 is tdl_a at 30 ns, TDL-C300 is tdl_c at 300 ns.
  float delay_spread_ns = 300.0F;
  /// Maximum Doppler shift. Zero freezes the realization: frequency-selective but time-invariant.
  float doppler_hz = 0.0F;
  /// \brief Intermittent mobility: the UE alternates pausing and moving, and the channel evolves only while it
  /// moves.
  ///
  /// Pause durations follow a truncated Pareto and move durations an exponential -- the pedestrian pattern of
  /// Rhee et al. (ToN'11) / Song et al. (Nat. Phys. '10) that the reference emulator uses. The schedule is drawn
  /// once, deterministically from the UE's seed, so a run repeats exactly. Meaningless without a Doppler:
  /// a channel that never moves has nothing to pause.
  bool intermittent = false;
  /// Pareto exponent of the pause durations.
  float pause_beta = 0.8F;
  /// Truncation bounds of a pause, in seconds.
  float pause_min_s = 30.0F;
  float pause_max_s = 300.0F;
  /// Mean of the exponential move duration, clamped to [5, 600] s when drawn.
  float move_mean_s = 60.0F;
  /// Doppler while paused. Zero freezes the channel during pauses; positive keeps it drifting, slower.
  float pause_doppler_hz = 0.0F;
};

/// \brief One UE's fading realization: per-PRB power gains that evolve with time.
///
/// The model is a tapped delay line whose tap amplitudes evolve by Clarke's model (a sum of sinusoids -- the
/// textbook Jakes fader). The frequency response at each PRB's centre is the taps' phased sum, so a long delay
/// spread produces the frequency selectivity the profile calls for, and a non-zero Doppler makes it move.
///
/// \note Cost is kept off the slot path in two ways. The per-tap/per-PRB phase twiddles are precomputed at
/// construction, so an update is plain complex multiply-adds. And updates happen at the channel's own pace: the
/// realization is refreshed only when enough time has passed for the Doppler to have moved it, so a slow channel
/// costs almost nothing however often it is asked.
///
/// \note Construction allocates (the twiddle table is nof_prbs x taps). It happens once, when the cell first
/// learns of the UE -- the same moment the channel model itself adds the UE -- not per slot.
class fading_process
{
public:
  /// \param seed Deterministic seed: the same seed reproduces the same realization, which is what makes an
  ///             experiment repeatable run to run.
  fading_process(const fading_spec& spec, subcarrier_spacing scs, unsigned nof_prbs, uint32_t seed);

  /// \brief Per-PRB linear power gains at the given slot, mean 1 over the ensemble.
  ///
  /// Lazily advances the realization when the elapsed time warrants it (see class note), then returns the cached
  /// gains. The same gains serve both directions: the cell is TDD, so the channel is reciprocal.
  span<const float> prb_gains(uint64_t slot_count);

  /// Number of PRBs the process models.
  unsigned nof_prbs() const { return static_cast<unsigned>(gains.size()); }

  /// \brief Channel time at the given slot: wall time warped by the mobility schedule.
  ///
  /// Identity without intermittent mobility. During a pause it advances at the pause rate (zero by default, so
  /// the channel stands still exactly as its UE does), during a move at rate one.
  double channel_time(uint64_t slot_count) const;

  /// \brief Power-weighted delay centroid of the instantaneous channel impulse response, in nanoseconds.
  ///
  /// Where the received energy sits in the delay domain, which is what a sequence detector's timing window sees.
  /// Bounded by the profile's delay extent, so a short-delay-spread channel can never push it far -- the reason
  /// PUCCH missed detection is structurally rare on TDL-A30 and common on TDL-C300.
  float delay_centroid_ns(uint64_t slot_count);

private:
  /// Draws the per-tap complex amplitudes at the current time and rebuilds the per-PRB gains.
  void refresh(double time_s);

  /// Sinusoids per tap in the Clarke sum. More is smoother statistics; 16 is the textbook sweet spot.
  static constexpr unsigned nof_sinusoids = 16;

  struct tap {
    /// Amplitude (sqrt of the tap's share of unit power).
    float amplitude;
    /// Per-sinusoid arrival angles and phases, drawn once per tap at construction.
    std::array<float, nof_sinusoids> cos_angle;
    std::array<float, nof_sinusoids> phase;
    /// Static complex gain used when Doppler is zero.
    std::complex<float> frozen_gain;
  };

  float  doppler_hz;
  double seconds_per_slot;
  /// Seconds between refreshes: a twentieth of a Doppler cycle, so the evolution is smooth. Infinite at zero
  /// Doppler -- the frozen realization never changes.
  double refresh_period_s;

  std::vector<tap> taps;
  /// Absolute tap delays in nanoseconds (normalized delay times delay spread), for the centroid.
  std::vector<float> delays_ns;
  /// Complex tap gains of the last refresh, kept for the centroid the PUCCH detector model reads.
  std::array<std::complex<float>, 16> tap_gains{};
  /// Phase twiddle e^{-j 2 pi f_p tau_l} per (PRB, tap), fixed by the profile geometry, precomputed once.
  std::vector<std::complex<float>> twiddle;
  /// Cached per-PRB linear power gains.
  std::vector<float> gains;

  double   last_refresh_s = -1.0;
  bool     initialised    = false;

  /// One leg of the mobility schedule: from wall time \c t the channel time is \c tau plus the elapsed wall
  /// time scaled by the leg's rate (one moving, \c pause_rate paused).
  struct warp_epoch {
    double t;
    double tau;
    bool   moving;
  };
  /// The whole schedule, drawn at construction. Empty when the UE moves continuously.
  std::vector<warp_epoch> warp;
  /// Channel-time rate while paused: pause Doppler over move Doppler.
  double pause_rate = 0.0;
};

/// \brief Exponential Effective SINR Mapping: compresses per-PRB SNRs into the one number an AWGN curve accepts.
///
/// \param mean_snr_lin  Mean linear SNR (the link budget's gamma-bar).
/// \param prb_gains     Per-PRB linear power gains over the allocation.
/// \param beta          Calibration constant for the MCS in use.
/// \return Effective SNR in dB: -beta * ln( mean( exp(-gamma_p / beta) ) ).
float eesm_effective_snr_db(float mean_snr_lin, span<const float> prb_gains, float beta);

/// \brief EESM beta for an MCS of TS 38.214 table 1.
///
/// \note Borrowed calibration constants, and marked as such deliberately: beta comes from link-level calibration
/// campaigns in the literature (by modulation order and code rate), not from measurements against this project's
/// own receiver. Self-calibration -- sweeping the OCUDU receiver over frequency-selective realizations the way
/// the AWGN curves were swept -- replaces these when it happens. Until then they carry the same status as the
/// error floor: documented, replaceable, and honest about their origin.
float eesm_beta(unsigned mcs);

} // namespace ocudu::odu

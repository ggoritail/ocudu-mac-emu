// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#pragma once

#include "ocudu/ran/slot_point.h"
#include "ocudu/ran/subcarrier_spacing.h"
#include "ocudu/support/executors/unique_thread.h"
#include <atomic>
#include <chrono>
#include <functional>

namespace ocudu::odu {

/// Configuration of the MAC emulator slot clock.
struct mac_emu_slot_clock_config {
  /// Subcarrier spacing, which fixes the slot duration.
  subcarrier_spacing scs = subcarrier_spacing::kHz30;
  /// \brief How long before the slot boundary the clock stops sleeping and starts busy-spinning.
  ///
  /// Sleeping all the way to the deadline exposes the clock to wake-up jitter of the OS scheduler, which at a 500 us
  /// slot is a large fraction of the budget. Spinning over the last stretch trades a busy core for a tight boundary.
  std::chrono::microseconds spin_margin{50};
  /// Real-time priority of the clock thread. The channel model and every other worker must stay below it.
  os_thread_realtime_priority priority = os_thread_realtime_priority::max();
  /// CPU set the clock thread is pinned to. Pin it to an isolated core to keep the boundary tight.
  os_sched_affinity_bitmask cpu_mask = {};
  /// Slot the clock starts counting from.
  slot_point initial_slot;
};

/// Timing statistics of the slot clock, sampled without disturbing it.
struct mac_emu_slot_clock_metrics {
  /// Slots produced since the clock started.
  uint64_t nof_slots = 0;
  /// Slots whose tick handler returned after the following slot boundary had already passed.
  uint64_t nof_late_slots = 0;
  /// Largest observed delay between the slot deadline and the actual tick, in nanoseconds.
  uint64_t max_jitter_ns = 0;
  /// Sum of the tick delays, in nanoseconds. Divided by \c nof_slots it gives the average jitter.
  uint64_t sum_jitter_ns = 0;
  /// Largest observed duration of the tick handler itself, in nanoseconds.
  uint64_t max_handler_ns = 0;
};

/// \brief Paces the MAC emulator at the real-time slot rate.
///
/// Replaces the timing role that the radio unit plays in a deployed gNB. The emulator has no radio, so something has to
/// decide when a slot begins; doing it here, rather than reusing a dummy radio unit, keeps the emulator independent of
/// the PHY and fronthaul stack it exists to remove.
///
/// The clock paces itself on absolute deadlines rather than on sleep durations, so a late tick does not push all
/// subsequent slots back. Each slot it sleeps until \c spin_margin before the deadline and then busy-spins, which keeps
/// the boundary far tighter than a plain sleep would.
///
/// The tick handler runs on the clock thread and must therefore respect the slot budget. Anything expensive, the
/// channel model above all, belongs on a lower priority worker that cannot preempt this thread.
class mac_emu_slot_clock
{
public:
  /// Called once per slot, on the clock thread.
  using tick_handler = std::function<void(slot_point)>;

  explicit mac_emu_slot_clock(const mac_emu_slot_clock_config& cfg_);
  ~mac_emu_slot_clock();

  mac_emu_slot_clock(const mac_emu_slot_clock&)            = delete;
  mac_emu_slot_clock& operator=(const mac_emu_slot_clock&) = delete;

  /// \brief Starts ticking.
  /// \param handler Invoked once per slot on the clock thread. Must return within the slot duration.
  void start(tick_handler handler);

  /// Stops ticking and joins the clock thread. Safe to call more than once.
  void stop();

  /// Whether the clock is currently ticking.
  bool is_running() const { return running.load(std::memory_order_relaxed); }

  /// Duration of one slot at the configured subcarrier spacing.
  std::chrono::nanoseconds slot_duration() const { return slot_dur; }

  /// Reads the timing statistics accumulated so far.
  mac_emu_slot_clock_metrics get_metrics() const;

private:
  void run(const tick_handler& handler);

  const mac_emu_slot_clock_config cfg;
  const std::chrono::nanoseconds  slot_dur;

  std::atomic<bool> running{false};
  unique_thread     clock_thread;

  /// Written by the clock thread only, read by any thread. Relaxed ordering is enough for statistics.
  std::atomic<uint64_t> nof_slots{0};
  std::atomic<uint64_t> nof_late_slots{0};
  std::atomic<uint64_t> max_jitter_ns{0};
  std::atomic<uint64_t> sum_jitter_ns{0};
  std::atomic<uint64_t> max_handler_ns{0};
};

} // namespace ocudu::odu

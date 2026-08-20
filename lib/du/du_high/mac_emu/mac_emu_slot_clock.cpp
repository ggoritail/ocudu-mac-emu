// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "mac_emu_slot_clock.h"
#include "ocudu/ocudulog/ocudulog.h"
#include <thread>

using namespace ocudu;
using namespace ocudu::odu;

/// One subframe lasts 1 ms regardless of the numerology; the slot duration follows from the slots per subframe.
static std::chrono::nanoseconds slot_duration_from_scs(subcarrier_spacing scs)
{
  return std::chrono::nanoseconds{std::chrono::milliseconds{1}} / get_nof_slots_per_subframe(scs);
}

mac_emu_slot_clock::mac_emu_slot_clock(const mac_emu_slot_clock_config& cfg_) :
  cfg(cfg_), slot_dur(slot_duration_from_scs(cfg_.scs))
{
}

mac_emu_slot_clock::~mac_emu_slot_clock()
{
  stop();
}

void mac_emu_slot_clock::start(tick_handler handler)
{
  if (running.exchange(true, std::memory_order_acq_rel)) {
    return;
  }

  clock_thread = unique_thread{
      "mac_emu_clock", cfg.priority, cfg.cpu_mask, [this, handler = std::move(handler)]() { run(handler); }};
}

void mac_emu_slot_clock::stop()
{
  if (not running.exchange(false, std::memory_order_acq_rel)) {
    return;
  }
  if (clock_thread.running()) {
    clock_thread.join();
  }
}

void mac_emu_slot_clock::run(const tick_handler& handler)
{
  auto& logger = ocudulog::fetch_basic_logger("MAC");
  logger.info("MAC emulator slot clock started. slot_duration={}us spin_margin={}us",
              std::chrono::duration_cast<std::chrono::microseconds>(slot_dur).count(),
              cfg.spin_margin.count());

  slot_point sl = cfg.initial_slot;

  // Absolute deadline of the slot about to be produced. Advancing it by exactly one slot duration each iteration, and
  // never from the current time, is what keeps the clock free of accumulated drift.
  auto deadline = std::chrono::steady_clock::now() + slot_dur;

  while (running.load(std::memory_order_relaxed)) {
    // Sleep until shortly before the deadline, then spin. Sleeping all the way through would expose every slot to the
    // wake-up jitter of the OS scheduler, which at these durations is a large fraction of the budget.
    const auto spin_start = deadline - cfg.spin_margin;
    if (std::chrono::steady_clock::now() < spin_start) {
      std::this_thread::sleep_until(spin_start);
    }
    while (std::chrono::steady_clock::now() < deadline) {
      // Busy-wait over the last stretch. A pause hint keeps the spin cheap on the shared core.
#if defined(__x86_64__) || defined(__i386__)
      __builtin_ia32_pause();
#elif defined(__aarch64__)
      asm volatile("yield" ::: "memory");
#endif
    }

    const auto tick_tp = std::chrono::steady_clock::now();
    const auto jitter  = std::chrono::duration_cast<std::chrono::nanoseconds>(tick_tp - deadline).count();

    handler(sl);

    const auto handler_dur =
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - tick_tp).count();

    // Statistics are written from this thread only; readers tolerate a torn view between fields.
    nof_slots.fetch_add(1, std::memory_order_relaxed);
    sum_jitter_ns.fetch_add(static_cast<uint64_t>(jitter > 0 ? jitter : 0), std::memory_order_relaxed);
    if (static_cast<uint64_t>(jitter > 0 ? jitter : 0) > max_jitter_ns.load(std::memory_order_relaxed)) {
      max_jitter_ns.store(static_cast<uint64_t>(jitter), std::memory_order_relaxed);
    }
    if (static_cast<uint64_t>(handler_dur) > max_handler_ns.load(std::memory_order_relaxed)) {
      max_handler_ns.store(static_cast<uint64_t>(handler_dur), std::memory_order_relaxed);
    }

    ++sl;
    deadline += slot_dur;

    // The handler overran its budget. Skipping ahead keeps the clock aligned with wall time rather than letting the
    // emulation silently fall behind, at the cost of losing the slots that were missed.
    const auto now = std::chrono::steady_clock::now();
    if (now > deadline) {
      const auto missed = (now - deadline) / slot_dur + 1;
      nof_late_slots.fetch_add(static_cast<uint64_t>(missed), std::memory_order_relaxed);
      sl += static_cast<unsigned>(missed);
      deadline += missed * slot_dur;
    }
  }

  logger.info("MAC emulator slot clock stopped. nof_slots={} late={}",
              nof_slots.load(std::memory_order_relaxed),
              nof_late_slots.load(std::memory_order_relaxed));
}

mac_emu_slot_clock_metrics mac_emu_slot_clock::get_metrics() const
{
  mac_emu_slot_clock_metrics m;
  m.nof_slots      = nof_slots.load(std::memory_order_relaxed);
  m.nof_late_slots = nof_late_slots.load(std::memory_order_relaxed);
  m.max_jitter_ns  = max_jitter_ns.load(std::memory_order_relaxed);
  m.sum_jitter_ns  = sum_jitter_ns.load(std::memory_order_relaxed);
  m.max_handler_ns = max_handler_ns.load(std::memory_order_relaxed);
  return m;
}

// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "lib/du/du_high/mac_emu/mac_emu_slot_clock.h"
#include "fmt/format.h"
#include <gtest/gtest.h>
#include <mutex>
#include <vector>

using namespace ocudu;
using namespace ocudu::odu;

namespace {

/// Builds a clock configuration usable without elevated privileges. Real-time priority and CPU pinning are deployment
/// concerns and would make the test depend on how the machine running it is provisioned.
mac_emu_slot_clock_config make_test_cfg(subcarrier_spacing scs = subcarrier_spacing::kHz30)
{
  mac_emu_slot_clock_config cfg;
  cfg.scs          = scs;
  cfg.priority     = os_thread_realtime_priority::no_realtime();
  cfg.initial_slot = slot_point{to_numerology_value(scs), 0};
  return cfg;
}

/// Collects the slots produced by a clock and releases the test once a target count is reached.
class slot_collector
{
public:
  explicit slot_collector(unsigned target_) : target(target_) { slots.reserve(target_); }

  void on_slot(slot_point sl)
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (slots.size() < target) {
      slots.push_back(sl);
    }
  }

  bool reached_target() const
  {
    std::lock_guard<std::mutex> lock(mutex);
    return slots.size() >= target;
  }

  std::vector<slot_point> take() const
  {
    std::lock_guard<std::mutex> lock(mutex);
    return slots;
  }

private:
  mutable std::mutex      mutex;
  const unsigned          target;
  std::vector<slot_point> slots;
};

/// Spins until the collector has enough slots or the deadline expires.
bool wait_for_slots(const slot_collector& collector, std::chrono::milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (collector.reached_target()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds{1});
  }
  return collector.reached_target();
}

} // namespace

TEST(mac_emu_slot_clock_test, slot_duration_follows_the_numerology)
{
  EXPECT_EQ(mac_emu_slot_clock{make_test_cfg(subcarrier_spacing::kHz15)}.slot_duration(),
            std::chrono::microseconds{1000});
  EXPECT_EQ(mac_emu_slot_clock{make_test_cfg(subcarrier_spacing::kHz30)}.slot_duration(),
            std::chrono::microseconds{500});
  EXPECT_EQ(mac_emu_slot_clock{make_test_cfg(subcarrier_spacing::kHz60)}.slot_duration(),
            std::chrono::microseconds{250});
}

TEST(mac_emu_slot_clock_test, produces_consecutive_slots)
{
  constexpr unsigned nof_slots = 100;

  mac_emu_slot_clock clock{make_test_cfg()};
  slot_collector     collector{nof_slots};

  clock.start([&collector](slot_point sl) { collector.on_slot(sl); });
  ASSERT_TRUE(wait_for_slots(collector, std::chrono::milliseconds{2000}));
  clock.stop();

  const auto slots   = collector.take();
  const auto metrics = clock.get_metrics();
  ASSERT_GE(slots.size(), nof_slots);

  // Always true, whatever the host is doing: time only moves forward, so a repeated or reordered slot is a real
  // defect and is caught unconditionally.
  for (unsigned i = 1; i != nof_slots; ++i) {
    ASSERT_GT(slots[i], slots[i - 1]) << "slots must advance, at index " << i;
  }

  // Consecutive is a stronger claim, and only meaningful when the clock never had to resync. It skips ahead
  // deliberately when wall time has passed the deadline (mac_emu_slot_clock.cpp:98-105), which happens under host
  // contention even though the handler kept up -- and that is the machine, not the clock. The clock counts those
  // events itself, so ask it rather than inferring from the gaps.
  if (metrics.nof_late_slots > 0) {
    GTEST_SKIP() << "the clock resynced past " << metrics.nof_late_slots
                 << " slots because the host did not run it on time, so consecutiveness cannot be judged here. "
                    "Slots did advance monotonically, which was checked.";
  }

  for (unsigned i = 1; i != nof_slots; ++i) {
    ASSERT_EQ(slots[i], slots[i - 1] + 1) << "the clock must not skip slots when the handler keeps up, at index " << i;
  }
}

TEST(mac_emu_slot_clock_test, paces_on_absolute_deadlines_so_the_rate_does_not_drift)
{
  // A handler with a jittery cost would push every subsequent slot back if the clock paced itself on sleep durations
  // rather than on absolute deadlines.
  constexpr unsigned nof_slots = 200;

  mac_emu_slot_clock clock{make_test_cfg()};
  slot_collector     collector{nof_slots};

  unsigned   call_count = 0;
  const auto start_tp   = std::chrono::steady_clock::now();

  clock.start([&](slot_point sl) {
    collector.on_slot(sl);
    // Alternate a cheap and a costlier handler to exercise the deadline recovery.
    if (++call_count % 2 == 0) {
      const auto busy_until = std::chrono::steady_clock::now() + std::chrono::microseconds{100};
      while (std::chrono::steady_clock::now() < busy_until) {
      }
    }
  });
  ASSERT_TRUE(wait_for_slots(collector, std::chrono::milliseconds{2000}));
  const auto elapsed = std::chrono::steady_clock::now() - start_tp;
  clock.stop();

  const auto expected = clock.slot_duration() * nof_slots;
  // A generous bound: the point is that the error does not grow with the handler cost, not that the clock is exact.
  EXPECT_LT(elapsed, expected * 2) << "the elapsed time must track the slot rate rather than accumulate handler cost";
}

TEST(mac_emu_slot_clock_test, an_overrunning_handler_skips_slots_instead_of_falling_behind)
{
  // If the handler blows the slot budget, the emulation cannot keep real time. Skipping the missed slots keeps the
  // clock aligned with wall time and makes the loss visible in the metrics, rather than silently stretching time.
  constexpr unsigned nof_slots = 20;

  mac_emu_slot_clock clock{make_test_cfg()};
  slot_collector     collector{nof_slots};

  clock.start([&collector, &clock](slot_point sl) {
    collector.on_slot(sl);
    const auto busy_until = std::chrono::steady_clock::now() + clock.slot_duration() * 3;
    while (std::chrono::steady_clock::now() < busy_until) {
    }
  });
  ASSERT_TRUE(wait_for_slots(collector, std::chrono::milliseconds{2000}));
  clock.stop();

  const auto metrics = clock.get_metrics();
  EXPECT_GT(metrics.nof_late_slots, 0U) << "an overrunning handler must be reported as late slots";

  const auto slots = collector.take();
  ASSERT_GE(slots.size(), 2U);
  EXPECT_GT(slots[1] - slots[0], 1) << "slots missed while the handler ran must be skipped, not replayed";
}

TEST(mac_emu_slot_clock_test, metrics_report_the_handler_cost)
{
  constexpr unsigned nof_slots = 50;

  mac_emu_slot_clock clock{make_test_cfg()};
  slot_collector     collector{nof_slots};

  clock.start([&collector](slot_point sl) {
    collector.on_slot(sl);
    const auto busy_until = std::chrono::steady_clock::now() + std::chrono::microseconds{50};
    while (std::chrono::steady_clock::now() < busy_until) {
    }
  });
  ASSERT_TRUE(wait_for_slots(collector, std::chrono::milliseconds{2000}));
  clock.stop();

  const auto metrics = clock.get_metrics();
  EXPECT_GE(metrics.nof_slots, nof_slots);
  EXPECT_GT(metrics.max_handler_ns, 40000U) << "the measured handler cost must reflect the work it did";
}

TEST(mac_emu_slot_clock_test, stop_is_idempotent_and_start_is_not_reentrant)
{
  mac_emu_slot_clock clock{make_test_cfg()};
  slot_collector     collector{5};

  clock.start([&collector](slot_point sl) { collector.on_slot(sl); });
  EXPECT_TRUE(clock.is_running());

  // A second start must not spawn a second clock thread over the first.
  clock.start([](slot_point) { FAIL() << "the second handler must never be installed"; });

  ASSERT_TRUE(wait_for_slots(collector, std::chrono::milliseconds{2000}));

  clock.stop();
  EXPECT_FALSE(clock.is_running());
  clock.stop();
}

TEST(mac_emu_slot_clock_test, jitter_stays_a_small_fraction_of_the_slot)
{
  // The reason the clock spins over the last stretch instead of sleeping to the deadline. Reported so a regression in
  // the pacing shows up as a number rather than as a vague timing failure.
  constexpr unsigned nof_slots = 400;

  mac_emu_slot_clock clock{make_test_cfg()};
  slot_collector     collector{nof_slots};

  clock.start([&collector](slot_point sl) { collector.on_slot(sl); });
  ASSERT_TRUE(wait_for_slots(collector, std::chrono::milliseconds{3000}));
  clock.stop();

  const auto     metrics = clock.get_metrics();
  const uint64_t slot_ns = static_cast<uint64_t>(clock.slot_duration().count());
  const uint64_t avg_ns  = metrics.nof_slots > 0 ? metrics.sum_jitter_ns / metrics.nof_slots : 0;

  fmt::print("slot clock jitter: avg={}ns max={}ns over {} slots (slot={}ns, late={})\n",
             avg_ns,
             metrics.max_jitter_ns,
             metrics.nof_slots,
             slot_ns,
             metrics.nof_late_slots);

  // This measures the host as much as the clock. The thread runs at ordinary priority, so a busy machine
  // deschedules it and the average climbs for reasons that have nothing to do with pacing.
  //
  // The signal that separates the two is the worst excursion, not the count of late slots. The clock paces to
  // absolute deadlines, so pacing error cannot exceed a slot: a max jitter of a whole slot or more means the
  // thread simply was not running. Measured on this host: quiet, max is 57 us and the average 3.4 us; with 20
  // busy processes, max 200 us and average 2.9 us -- still nowhere near the bound. Under `ctest -j16` the runs
  // that failed showed max jitter of 3.6 to 8.8 ms, i.e. the thread lost seven to seventeen slots at a stretch,
  // and a single such stall is enough to drag a 400-slot average past the bound on its own.
  // Both conditions are needed. A large worst excursion alone does not prove descheduling: a systematic pacing
  // regression -- sleeping to the deadline instead of to the spin margin, say -- would produce one too, and
  // skipping on that would hide exactly what this test exists to catch. The two are told apart by how many slots
  // were late: descheduling stalls the thread a few times (measured here at 6-15% of slots), while a broken pacing
  // loop is late on nearly every one.
  const bool host_stall     = metrics.max_jitter_ns >= slot_ns;
  const bool only_sometimes = metrics.nof_slots > 0 and metrics.nof_late_slots * 2 < metrics.nof_slots;
  if (host_stall and only_sometimes) {
    GTEST_SKIP() << "the host descheduled the clock thread for " << metrics.max_jitter_ns << " ns, longer than the "
                 << slot_ns << " ns slot, on " << metrics.nof_late_slots << " of " << metrics.nof_slots
                 << " slots. What this run measured is the machine and not the pacing; the numbers above still "
                    "stand.";
  }

  EXPECT_LT(avg_ns, slot_ns / 10) << "average jitter must stay well inside the slot budget";
}

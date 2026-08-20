// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#pragma once

#include "macemu_protocol.h"
#include "ocudu/adt/flat_map.h"
#include "ocudu/adt/span.h"
#include "ocudu/adt/static_vector.h"
#include "ocudu/ran/du_types.h"
#include "ocudu/ran/rnti.h"
#include <optional>

namespace ocudu::odu::macemu {

/// \brief What the cell knows about which software UE is which.
///
/// Shared by both directions, because the two halves each hold a piece the other needs: the uplink learns an RNTI
/// belongs to a UE when that UE's Msg3 arrives, and the downlink needs that to stop broadcasting to it. Likewise a
/// preamble is seen on the uplink and its answer goes out on the downlink.
class ue_registry
{
public:
  /// Reserves for the cell's full UE count, so learning a route never allocates in the slot path.
  ue_registry()
  {
    routes.reserve(MAX_NOF_DU_UES);
    dl_outcomes.reserve(MAX_NOF_DU_UES);
  }

  /// \brief Records that \c rnti now addresses the UE at \c ue_id.
  void map_rnti(rnti_t rnti, uint8_t ue_id) { routes[rnti] = ue_id; }

  /// Forgets an RNTI, e.g. when its context is released. Downlink for it goes back to being broadcast.
  void unmap_rnti(rnti_t rnti) { routes.erase(rnti); }

  /// The UE an RNTI belongs to, if the cell has been told.
  [[nodiscard]] std::optional<uint8_t> route_of(rnti_t rnti) const
  {
    const auto it = routes.find(rnti);
    return it != routes.end() ? std::optional<uint8_t>{it->second} : std::nullopt;
  }

  /// \brief Queues one DL transport-block outcome the model decided, for the UCI that will carry it.
  ///
  /// The gNB side owns DL HARQ here, as the reference does: the channel model decides each block's fate when it
  /// is scheduled, and the feedback the scheduler later reads is built from these outcomes -- not from whatever
  /// the UE's stack happened to acknowledge, which with no PHY of its own acknowledges everything.
  void push_dl_outcome(rnti_t rnti, bool ack)
  {
    outcome_fifo& fifo = dl_outcomes[rnti];
    if (fifo.count >= 64) {
      // Nothing is draining the queue -- feedback occasions have stopped -- so the oldest outcomes can no longer
      // be delivered to anyone. Keep the newest.
      fifo.bits >>= 1;
      --fifo.count;
    }
    fifo.bits |= static_cast<uint64_t>(ack ? 1u : 0u) << fifo.count;
    ++fifo.count;
  }

  /// The oldest undelivered outcome, or nothing if the model has not decided any.
  std::optional<bool> pop_dl_outcome(rnti_t rnti)
  {
    const auto it = dl_outcomes.find(rnti);
    if (it == dl_outcomes.end() or it->second.count == 0) {
      return std::nullopt;
    }
    const bool ack = (it->second.bits & 1u) != 0;
    it->second.bits >>= 1;
    --it->second.count;
    return ack;
  }

  /// Calls \c fn with every RNTI the cell has mapped and the UE it belongs to.
  template <typename Fn>
  void for_each_route(Fn&& fn) const
  {
    for (const auto& [rnti, ue_id] : routes) {
      fn(rnti, ue_id);
    }
  }

  /// \brief Remembers which UE sent a preamble, so the answer can go back to it alone.
  ///
  /// Several UEs share a random-access occasion, and the cell answers with a RAR addressed to an RA-RNTI they all
  /// recognise. Without this, every one of them would decode the first RAR that arrives and fail contention
  /// resolution against a preamble it never sent.
  void note_preamble(uint8_t preamble_index, uint8_t ue_id);

  /// The UE that sent \c preamble_index, if one recently did.
  [[nodiscard]] std::optional<uint8_t> preamble_origin(uint8_t preamble_index) const;

  /// \brief Reads the RAPID out of a Random Access Response, or nothing if the PDU carries none.
  ///
  /// Walks the subPDU headers of TS 38.321 Section 6.2.2: a backoff-indicator subheader carries no payload and is
  /// skipped, and the first RAPID subheader answers the question. The E bit ends the walk.
  [[nodiscard]] static std::optional<uint8_t> rar_rapid(span<const uint8_t> mac_pdu);

private:
  /// How many recent preambles are remembered. One occasion carries at most this many distinct indices.
  static constexpr unsigned max_tracked_preambles = 64;

  struct preamble_origin_entry {
    uint8_t preamble_index;
    uint8_t ue_id;
  };

  /// Bit-packed FIFO of pending DL outcomes: bit 0 is the oldest, \c count how many are queued.
  struct outcome_fifo {
    uint64_t bits  = 0;
    uint8_t  count = 0;
  };

  flat_map<rnti_t, uint8_t>                                        routes;
  flat_map<rnti_t, outcome_fifo>                                   dl_outcomes;
  static_vector<preamble_origin_entry, max_tracked_preambles>      preambles;
};

} // namespace ocudu::odu::macemu

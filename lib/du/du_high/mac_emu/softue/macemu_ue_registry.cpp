// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "macemu_ue_registry.h"

using namespace ocudu;
using namespace ocudu::odu::macemu;

void ue_registry::note_preamble(uint8_t preamble_index, uint8_t ue_id)
{
  for (preamble_origin_entry& entry : preambles) {
    if (entry.preamble_index == preamble_index) {
      // Last writer wins. A repeated preamble means a newer attempt, and the RAR that is coming answers that one.
      entry.ue_id = ue_id;
      return;
    }
  }
  if (preambles.full()) {
    // Every index is spoken for, which can only mean stale entries. Drop the oldest rather than lose the newest:
    // the attempt still in flight is the one whose answer has to be routed.
    preambles.erase(preambles.begin());
  }
  preambles.push_back(preamble_origin_entry{.preamble_index = preamble_index, .ue_id = ue_id});
}

std::optional<uint8_t> ue_registry::preamble_origin(uint8_t preamble_index) const
{
  for (const preamble_origin_entry& entry : preambles) {
    if (entry.preamble_index == preamble_index) {
      return entry.ue_id;
    }
  }
  return std::nullopt;
}

std::optional<uint8_t> ue_registry::rar_rapid(span<const uint8_t> mac_pdu)
{
  for (unsigned off = 0; off < mac_pdu.size();) {
    const uint8_t header = mac_pdu[off];
    // T=1 marks a RAPID subheader, which is the one being looked for; its RAPID is the low six bits.
    if (((header >> 6) & 1U) != 0) {
      return static_cast<uint8_t>(header & 0x3FU);
    }
    // Otherwise it is a backoff indicator, which is a header and nothing else.
    ++off;
    // E=0 says this was the last subheader, so there is no RAPID in this PDU.
    if (((header >> 7) & 1U) == 0) {
      break;
    }
  }
  return std::nullopt;
}

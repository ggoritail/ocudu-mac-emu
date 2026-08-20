// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#pragma once

#include "../emulated_channel.h"
#include "macemu_transport.h"
#include "macemu_ue_registry.h"
#include "ocudu/adt/flat_map.h"
#include "ocudu/ran/harq_id.h"
#include "ocudu/adt/static_vector.h"
#include "ocudu/fapi/p7/messages/dl_tti_request.h"
#include "ocudu/fapi/p7/messages/tx_data_request.h"
#include "ocudu/fapi/p7/messages/ul_dci_request.h"
#include "ocudu/ocudulog/ocudulog.h"
#include "ocudu/ran/rnti.h"

namespace ocudu::odu::macemu {

/// \brief Turns a cell's downlink FAPI requests into the messages its software UEs expect.
///
/// This is the transmit half of the link to real UE stacks: everything the cell would have radiated in a slot --
/// the SSB, each DCI, and each transport block -- is written to the wire instead, and a UE's own MAC decodes it as
/// if a receiver had handed it over.
///
/// \note The DCIs are sent as encoded bits, and the transport blocks as the MAC PDUs they are. Nothing here
/// interprets the content; that is the point, and it is what keeps the UE's stack unmodified.
class downlink_translator
{
public:
  downlink_translator(gnb_transport&    transport_,
                      ue_registry&      registry_,
                      emulated_channel& channel_,
                      uint32_t          ssb_arfcn_) :
    transport(transport_), registry(registry_), channel(channel_), ssb_arfcn(ssb_arfcn_)
  {
    dl_harq_rounds.reserve(MAX_NOF_DU_UES);
  }

  /// \brief Sends the SSB and every DCI of the slot, and remembers the slot's PDSCH allocations.
  ///
  /// The transport blocks are not here -- FAPI carries them in the separate request that follows -- so the PDSCH
  /// PDUs are held until \ref handle_tx_data can pair each with its block.
  void handle_dl_tti(const fapi::dl_tti_request& msg);

  /// Sends every uplink grant of the slot as a DCI.
  void handle_ul_dci(const fapi::ul_dci_request& msg);

  /// \brief Sends each transport block, paired with the PDSCH allocation \ref handle_dl_tti recorded for it.
  ///
  /// \remark The pairing is positional: a transport block's \c pdu_index counts PDSCH PDUs in the order the
  /// downlink request listed them (`mac_to_fapi_fastpath_translator.cpp:189`). A block whose index names no
  /// recorded allocation is dropped and counted, because sending it with invented modulation and resources would
  /// make the UE decode against parameters the cell never scheduled.
  void handle_tx_data(const fapi::tx_data_request& msg);

  /// Channel-state reports sent to UEs, one per UE each time the cell sounds the channel.
  [[nodiscard]] uint64_t nof_channel_state_reports() const { return channel_state_reports; }

  /// Transport blocks the channel model failed, and therefore withheld from the wire.
  [[nodiscard]] uint64_t nof_dl_block_errors() const { return dl_block_errors; }

  /// Initial DL transmissions and how many of them failed. Their ratio is the initial-transmission BLER --
  /// at high SNR it must converge to the configured error floor, which is what the floor benchmark measures.
  [[nodiscard]] uint64_t nof_dl_initial_blocks() const { return dl_initial_blocks; }
  [[nodiscard]] uint64_t nof_dl_initial_errors() const { return dl_initial_errors; }

  /// Transport blocks dropped because no PDSCH allocation of that slot claimed them.
  [[nodiscard]] uint64_t nof_unpaired_blocks() const { return unpaired_blocks; }

  /// Messages that could not be written because the transport refused them.
  [[nodiscard]] uint64_t nof_send_failures() const { return send_failures; }

private:
  /// \brief What \ref handle_dl_tti has to remember about a PDSCH so \ref handle_tx_data can describe it.
  ///
  /// \c sendable is false for a PDSCH this translator could not record. The entry is kept anyway, because a
  /// transport block's index counts *positions* in the downlink request: dropping one would shift every later
  /// index and hand a UE someone else's block described by its own allocation.
  struct pending_pdsch {
    bool     sendable = false;
    /// False when the channel model failed this block: the transport block is then withheld from the wire, so the
    /// UE never sees an attempt that did not decode -- consistent with the NACK the scheduler will read.
    bool     deliver = true;
    rnti_t   rnti;
    uint8_t  mcs;
    uint8_t  mcs_table;
    uint16_t rb_start;
    uint16_t rb_size;
  };

  /// Reconstructs each DL HARQ process's retransmission round from the context's new-data flag, exactly as the
  /// uplink side reconstructs it from the grant's.
  unsigned advance_dl_harq_round(rnti_t rnti, unsigned harq_id, bool new_data);

  /// \brief Tells every known UE what channel state to report back.
  ///
  /// With the waveform gone there is nothing for a UE to measure, so the measurement it would have made is decided
  /// here, by the same model that decides whether its transport blocks decode. The UE injects it into its ordinary
  /// measurement path and its own reporting machinery carries it back at the configured instance -- so the report
  /// the scheduler eventually reads has travelled the UE's real code, and agrees with the link it will then get.
  ///
  /// \remark Paced per UE, not per CSI-RS occasion. The cell may transmit the reference every few slots -- that
  /// is its business and is not touched -- but the UE-side adapter raises one RRC-bound message per report it
  /// receives, and a report per occasion floods the UE's RRC queue during attach (observed: queue at 172 of ~200,
  /// RRC procedures timing out, the UE cycling through re-attach). A real UE's measurement process does not hand
  /// its RRC a message every occasion either: it measures, stores, and the stored value feeds the configured
  /// reporting instant. So a UE is told again only when its value changes, or after \ref meas_refresh_slots as a
  /// keep-fresh -- the pacing of the measurement process this emulation replaces, not of anything OCUDU decides.
  void send_channel_state(slot_point slot);

  /// Sends one DCI, routed by its RNTI.
  void send_dci(const fapi::dl_pdcch_pdu& pdu, slot_point slot, bool is_ul);

  /// \brief Where a message for \c rnti goes.
  ///
  /// SI-RNTI and P-RNTI are broadcast by definition. A mapped RNTI is unicast. An unmapped one is broadcast too,
  /// since during random access the cell is addressing a UE it cannot yet name.
  [[nodiscard]] uint8_t destination_for(rnti_t rnti) const;

  /// \brief Where a transport block for an unmapped RNTI goes.
  ///
  /// Almost always a Random Access Response, whose RAPID names the preamble that earned it -- and the registry
  /// knows which UE sent that. Unicasting it keeps the other UEs at the same occasion from decoding an answer to a
  /// preamble they never transmitted and failing contention resolution on the mismatch. Falls back to broadcast
  /// when the PDU carries no RAPID or no attempt matches it, so nothing is black-holed.
  [[nodiscard]] uint8_t destination_for_block(rnti_t rnti, span<const uint8_t> mac_pdu) const;

  /// \brief Slots between measurement reports per UE: 20 ms at 30 kHz.
  ///
  /// Strictly periodic, like the periodic CSI report of a real UE, and NOT change-triggered: under a fading
  /// channel the value changes at every occasion, and a change trigger degenerates into one RRC-bound message
  /// per CSI-RS occasion -- observed drowning a real UE's RRC queue at 140k messages before this became
  /// periodic. The staleness this cadence leaves relative to the channel's coherence time is not a defect;
  /// it is the imperfection a real reporting loop has, and what gives HARQ something to do.
  static constexpr unsigned meas_refresh_slots = 40;

  gnb_transport&    transport;
  ue_registry&      registry;
  emulated_channel& channel;
  ocudulog::basic_logger& logger = ocudulog::fetch_basic_logger("MAC-EMU");
  /// When each UE was last told its measurement. See \ref send_channel_state.
  flat_map<uint8_t, slot_point> meas_sent;
  /// absoluteFrequencySSB, which the UE's RRC needs verbatim: it derives security keys from it.
  uint32_t ssb_arfcn;

  /// This slot's PDSCH allocations, indexed by the position that becomes a transport block's \c pdu_index.
  static_vector<pending_pdsch, MAX_PDSCH_PDUS_PER_SLOT> slot_pdschs;

  /// \brief Scratch for the datagram being built.
  ///
  /// One message at a time, so one buffer is enough. An \c std::array rather than a vector, so the absence of
  /// allocation on the slot path is visible in the type.
  std::array<uint8_t, max_msg_size> tx_buf{};

  /// DL retransmission round per UE and HARQ process. Reserved up front; see the uplink twin.
  flat_map<rnti_t, std::array<unsigned, MAX_NOF_HARQS>> dl_harq_rounds;

  uint64_t unpaired_blocks       = 0;
  uint64_t send_failures         = 0;
  uint64_t channel_state_reports = 0;
  uint64_t dl_block_errors       = 0;
  uint64_t dl_initial_blocks     = 0;
  uint64_t dl_initial_errors     = 0;
};

} // namespace ocudu::odu::macemu

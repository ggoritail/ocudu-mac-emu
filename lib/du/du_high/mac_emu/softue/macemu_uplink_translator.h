// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#pragma once

#include "../emulated_channel.h"
#include "macemu_protocol.h"
#include "macemu_ue_registry.h"
#include "ocudu/fapi/p7/messages/ul_tti_request.h"
#include "ocudu/fapi/p7/p7_indications_notifier.h"
#include "ocudu/ran/slot_point.h"

namespace ocudu::odu::macemu {

/// \brief Turns what the software UEs transmit into the indications the cell's FAPI layer expects.
///
/// This is the receive half. A real receiver is given a waveform and a description of what it was told to expect,
/// and produces indications; so is this. The UEs send raw content -- a preamble, a transport block, the bits a
/// PUCCH carried -- and this class decodes it against the grants the scheduler issued, then asks the channel model
/// what the radio would have done to it.
///
/// \note Nothing here trusts the UE's account of what it meant. The UCI in particular arrives unlabelled, exactly
/// as a PUCCH arrives at a receiver, and its meaning comes from the occasion the cell scheduled. Doing it the
/// other way would let a UE decide what the cell's own decoder concluded, which is not an emulation of anything.
class uplink_translator
{
public:
  /// \param scs_ Subcarrier spacing of the cell, which is what turns the frame and slot a message carries back
  ///             into the slot the indications are reported for.
  /// \param default_ue_channel_ Radio conditions a UE gets when the cell first learns of it from the wire. In a
  ///                            deployment that is the only chance to place it: the UE arrives through random
  ///                            access, so nothing knew its RNTI beforehand.
  /// \param ue_channels_ Per-UE conditions keyed by the wire's ue_id, consulted before the default. May be null.
  ///                     Held by reference: it belongs to the owning PHY's config, which outlives this object.
  uplink_translator(ue_registry&                                  registry_,
                    emulated_channel&                             channel_,
                    subcarrier_spacing                            scs_,
                    const emulated_ue_channel&                    default_ue_channel_ = {},
                    const flat_map<uint8_t, emulated_ue_channel>* ue_channels_        = nullptr) :
    registry(registry_),
    channel(channel_),
    scs(scs_),
    default_ue_channel(default_ue_channel_),
    ue_channels(ue_channels_)
  {
    harq_rounds.reserve(MAX_NOF_DU_UES);
  }

  /// Points the translator at the FAPI layer it reports to. Called once the adaptor exists.
  void connect(fapi::p7_indications_notifier& notifier) { indications = &notifier; }

  /// \brief Records what the cell scheduled for a slot, which is what its transmissions are then decoded against.
  ///
  /// Mirrors what a receiver is configured with ahead of a slot: which PUCCH occasions exist and what each is
  /// expected to carry, and which PUSCH grants were issued with what modulation and redundancy.
  void note_ul_tti(const fapi::ul_tti_request& msg);

  /// \brief Decodes one datagram from a UE and reports it upwards.
  ///
  /// \return True if the datagram was a message this half understands and it was acted on.
  bool handle_datagram(span<const uint8_t> datagram);

  /// Datagrams dropped because the frame and slot they carried could not name a slot of this cell.
  [[nodiscard]] uint64_t nof_unusable_timestamps() const { return unusable_timestamps; }

  /// Transport blocks that arrived without a matching grant, and so could not be decoded against anything.
  [[nodiscard]] uint64_t nof_ungranted_blocks() const { return ungranted_blocks; }

  /// PUCCH content that arrived on an occasion the cell had not scheduled, and so could not be given a meaning.
  [[nodiscard]] uint64_t nof_unexpected_uci() const { return unexpected_uci; }

  /// HARQ bits that had to default to ACK because the model had no outcome queued for them.
  [[nodiscard]] uint64_t nof_harq_underruns() const { return harq_underruns; }

  /// PUCCH occasions the modelled receiver missed, reported to the cell as DTX.
  [[nodiscard]] uint64_t nof_pucch_dtxs() const { return pucch_dtxs; }

  /// Short-format PUCCH occasions and misses of one UE, for measuring per-channel miss rates.
  struct pucch_ue_stats {
    uint64_t occasions = 0;
    uint64_t misses    = 0;
  };

  /// Per-UE occasion/miss counts, keyed by RNTI. The miss RATE is what calibrates against the reference's
  /// per-profile numbers; the global counter alone cannot attribute misses to a channel.
  [[nodiscard]] const flat_map<rnti_t, pucch_ue_stats>& pucch_stats_per_ue() const { return pucch_stats; }

  /// Transport blocks the channel model decided had failed to decode.
  [[nodiscard]] uint64_t nof_crc_failures() const { return crc_failures; }

private:
  /// \brief A PUCCH occasion the cell scheduled, and what it told the UE to put in it.
  ///
  /// The receiver's side of the contract: without it, a payload of packed bits has no meaning at all.
  ///
  /// \note No slot of its own. Occasions live in the bucket for the slot they belong to, which is what makes a
  /// stale entry unrepresentable rather than merely unlikely.
  struct expected_pucch {
    bool     valid = false;
    rnti_t   rnti;
    /// PUCCH format, numbered as the wire numbers it. A UE can be given two occasions in one slot -- separate
    /// scheduling-request and acknowledgement resources -- and the format is what tells them apart.
    uint8_t  format;
    /// Whether the occasion carried a scheduling request opportunity.
    bool     sr_present;
    /// HARQ-ACK bits the occasion was to carry.
    unsigned nof_harq_bits;
    /// CSI Part 1 bits the occasion was to carry.
    unsigned nof_csi_part1_bits;
  };

  /// A PUSCH grant the cell issued, which a transport block from that UE is decoded against.
  struct expected_pusch {
    bool     valid = false;
    rnti_t   rnti;
    uint8_t  harq_id;
    /// True for an initial transmission, which restarts the channel model's combining.
    bool     new_data;
    unsigned mcs_table;
    unsigned mcs_index;
    unsigned rb_start;
    unsigned nof_prbs;
    /// UCI the cell multiplexed onto this grant. When HARQ bits ride the PUSCH there is no PUCCH occasion at all,
    /// so the feedback must be reported from here or the scheduler starves waiting for it.
    unsigned nof_harq_bits;
    unsigned nof_csi_part1_bits;
  };

  /// \brief Everything the cell scheduled for one slot.
  ///
  /// \c slot names which slot the bucket currently holds. A bucket found holding a different slot is stale by
  /// construction and is cleared before use, so nothing from an earlier pass through the ring can be matched --
  /// which is the property a flat array of occasions could not offer: there, an entry the UE never transmitted on
  /// survived until something physically overwrote it, and could shadow a live one once the frame number wrapped.
  struct slot_occasions {
    slot_point                                                   slot;
    static_vector<expected_pucch, MAX_PUCCH_PDUS_PER_SLOT>       pucchs;
    static_vector<expected_pusch, MAX_PUSCH_PDUS_PER_SLOT>       puschs;
  };

  /// The bucket for a slot, cleared first if it was still holding an older one.
  slot_occasions& bucket_for(slot_point sl);

  /// The bucket for a slot, or nullptr if the ring no longer holds it.
  slot_occasions* find_bucket(slot_point sl);

  /// One DL HARQ bit, from the model's queued outcome for this UE -- ACK if the model never queued one.
  bool next_harq_bit(rnti_t rnti);

  void handle_prach(const ul_prach_msg& msg, slot_point sl);
  void handle_ul_data(const ul_data_msg& msg, span<const uint8_t> mac_pdu, slot_point sl);
  void handle_uci(const ul_uci_msg& msg, slot_point sl);

  /// Reports the UCI the cell multiplexed onto a PUSCH grant, which has no PUCCH occasion behind it.
  void emit_pusch_uci(const expected_pusch& grant, rnti_t rnti, slot_point sl);

  /// \brief Takes the occasion this transmission was scheduled on, so one occasion decodes one transmission.
  ///
  /// Only the occasions of that slot are examined -- a handful -- rather than every occasion the cell has ever
  /// scheduled.
  expected_pucch* claim_pucch(rnti_t rnti, slot_point sl, uint8_t format);
  expected_pusch* claim_pusch(rnti_t rnti, slot_point sl, uint8_t harq_id);

  /// \brief Reconstructs the retransmission round, since the wire carries no round counter.
  ///
  /// The grant does say whether it is new data, so the round is counted here: reset when the scheduler starts a
  /// transport block afresh, advanced when it asks for another try. The channel model needs it to combine.
  unsigned advance_harq_round(rnti_t rnti, uint8_t harq_id, bool new_data);

  /// \brief Whether a format 0 PUCCH carried a positive scheduling request.
  ///
  /// Format 0 has no payload: the whole message is which cyclic shift the UE chose. Recovering the request means
  /// inverting the shift tables of TS 38.213 Sections 9.2.3 and 9.2.5 against what the occasion was to carry,
  /// which is what a real format 0 detector does.
  [[nodiscard]] static bool decode_format_0_sr(unsigned nof_harq_bits, bool sr_present, uint8_t cyclic_shift);

  /// \brief Rebuilds the slot a message was sent in, or nothing if the wire fields cannot name one.
  ///
  /// The frame and slot arrive from the network as a \c uint16_t and a \c uint8_t, whose ranges are far wider
  /// than a \c slot_point accepts. Handing them over unchecked aborts the cell on a malformed datagram -- a peer
  /// that disagrees about the format, or simply a stray packet -- so they are validated first and the datagram
  /// dropped if they are impossible.
  [[nodiscard]] std::optional<slot_point> slot_of(const msg_hdr& hdr) const;

  ue_registry&                   registry;
  emulated_channel&              channel;
  subcarrier_spacing             scs;
  emulated_ue_channel            default_ue_channel;
  const flat_map<uint8_t, emulated_ue_channel>* ue_channels;
  fapi::p7_indications_notifier* indications = nullptr;

  /// \brief How many slots of scheduled occasions are remembered.
  ///
  /// A UE's transmission arrives a few slots after the occasion was scheduled, so the ring only has to span that
  /// round trip -- generously here, since a bucket costs little and losing one loses a whole slot's feedback.
  static constexpr unsigned slot_ring_size = 64;

  std::array<slot_occasions, slot_ring_size> ring{};

  /// \brief Retransmission round per UE and HARQ process, keyed by RNTI.
  ///
  /// Reserved for the cell's full UE count at construction: an insert grows this in the slot path otherwise, and
  /// the slot path must not allocate.
  flat_map<rnti_t, std::array<unsigned, MAX_NOF_HARQS>> harq_rounds;

  /// Datagrams whose frame and slot could not name a real slot.
  uint64_t unusable_timestamps = 0;

  uint64_t ungranted_blocks     = 0;
  uint64_t unexpected_uci       = 0;
  uint64_t harq_underruns       = 0;
  uint64_t pucch_dtxs           = 0;
  flat_map<rnti_t, pucch_ue_stats> pucch_stats;
  uint64_t crc_failures         = 0;
};

} // namespace ocudu::odu::macemu

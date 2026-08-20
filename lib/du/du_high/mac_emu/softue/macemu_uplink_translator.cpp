// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "macemu_uplink_translator.h"
#include "ocudu/fapi/p7/messages/crc_indication.h"
#include "ocudu/fapi/p7/messages/rach_indication.h"
#include "ocudu/fapi/p7/messages/rx_data_indication.h"
#include "ocudu/fapi/p7/messages/uci_indication.h"

using namespace ocudu;
using namespace ocudu::odu::macemu;

namespace {

/// Converts a link SNR in dB into the FAPI SINR metric, whose unit is 0.002 dB (SCF-222 v4.0 sections 3.4.8/3.4.9).
int16_t to_fapi_sinr(float sinr_db)
{
  return static_cast<int16_t>(sinr_db / 0.002F);
}

/// SINR reported when no curves were loaded, i.e. a link with no impairment to report.
constexpr float perfect_ul_sinr_db = 100.0F;

} // namespace

std::optional<slot_point> uplink_translator::slot_of(const msg_hdr& hdr) const
{
  if (hdr.frame >= NOF_SFNS or hdr.slot >= get_nof_slots_per_subframe(scs) * NOF_SUBFRAMES_PER_FRAME) {
    return std::nullopt;
  }
  return slot_point{scs, hdr.frame, hdr.slot};
}

uplink_translator::slot_occasions& uplink_translator::bucket_for(slot_point sl)
{
  slot_occasions& bucket = ring[sl.count() % slot_ring_size];
  if (bucket.slot != sl) {
    // The ring came round. Whatever this bucket held belongs to an earlier slot and must not be matched against
    // anything arriving now.
    bucket.slot = sl;
    bucket.pucchs.clear();
    bucket.puschs.clear();
  }
  return bucket;
}

uplink_translator::slot_occasions* uplink_translator::find_bucket(slot_point sl)
{
  slot_occasions& bucket = ring[sl.count() % slot_ring_size];
  return bucket.slot == sl ? &bucket : nullptr;
}

void uplink_translator::note_ul_tti(const fapi::ul_tti_request& msg)
{
  slot_occasions& bucket = bucket_for(msg.slot);

  for (const fapi::ul_tti_request_pdu& pdu : msg.pdus) {
    if (const auto* pucch = std::get_if<fapi::ul_pucch_pdu>(&pdu.pdu)) {
      expected_pucch entry{};
      entry.valid = true;
      entry.rnti  = pucch->rnti;

      // The three formats differ in how they say the same thing: how many HARQ bits, whether a scheduling request
      // rides along, and how much channel state. Flattening them here is what lets one decoder handle all of them.
      if (const auto* f0 = std::get_if<fapi::ul_pucch_pdu_format_0>(&pucch->format)) {
        entry.format        = 0;
        entry.sr_present    = f0->sr_present;
        entry.nof_harq_bits = f0->bit_len_harq.value();
      } else if (const auto* f1 = std::get_if<fapi::ul_pucch_pdu_format_1>(&pucch->format)) {
        entry.format        = 1;
        entry.sr_present    = f1->sr_present;
        entry.nof_harq_bits = f1->bit_len_harq.value();
      } else if (const auto* f2 = std::get_if<fapi::ul_pucch_pdu_format_2>(&pucch->format)) {
        entry.format             = 2;
        entry.sr_present         = f2->sr_bit_len != sr_nof_bits::no_sr;
        entry.nof_harq_bits      = f2->bit_len_harq.value();
        entry.nof_csi_part1_bits = f2->csi_part1_bit_length.value();
      } else if (const auto* f3 = std::get_if<fapi::ul_pucch_pdu_format_3>(&pucch->format)) {
        entry.format             = 3;
        entry.sr_present         = f3->sr_bit_len != sr_nof_bits::no_sr;
        entry.nof_harq_bits      = f3->bit_len_harq.value();
        entry.nof_csi_part1_bits = f3->csi_part1_bit_length.value();
      } else if (const auto* f4 = std::get_if<fapi::ul_pucch_pdu_format_4>(&pucch->format)) {
        entry.format             = 4;
        entry.sr_present         = f4->sr_bit_len != sr_nof_bits::no_sr;
        entry.nof_harq_bits      = f4->bit_len_harq.value();
        entry.nof_csi_part1_bits = f4->csi_part1_bit_length.value();
      } else {
        continue;
      }

      if (not bucket.pucchs.full()) {
        bucket.pucchs.push_back(entry);
      }
      continue;
    }

    if (const auto* pusch = std::get_if<fapi::ul_pusch_pdu>(&pdu.pdu)) {
      if (not pusch->pusch_data.has_value()) {
        continue;
      }
      const fapi::ul_pusch_data& data = *pusch->pusch_data;

      expected_pusch entry{};
      entry.valid     = true;
      entry.rnti      = pusch->rnti;
      entry.harq_id   = static_cast<uint8_t>(data.harq_process_id);
      entry.new_data  = data.new_data;
      entry.mcs_table = static_cast<unsigned>(pusch->mcs_table);
      entry.mcs_index = pusch->mcs_index;
      entry.rb_start  = pusch->resource_allocation_1.vrbs.start();
      entry.nof_prbs  = pusch->resource_allocation_1.vrbs.length();
      if (pusch->pusch_uci.has_value()) {
        entry.nof_harq_bits      = pusch->pusch_uci->harq_ack_bit.value();
        entry.nof_csi_part1_bits = pusch->pusch_uci->csi_part1_bit.value();
      }

      if (not bucket.puschs.full()) {
        bucket.puschs.push_back(entry);
      }
      continue;
    }

    // PRACH occasions need no record: a preamble carries everything the indication needs, and the occasion it was
    // sent in is named by the message's own frame and slot. Sounding is not modelled here.
  }
}

uplink_translator::expected_pucch* uplink_translator::claim_pucch(rnti_t rnti, slot_point sl, uint8_t format)
{
  slot_occasions* bucket = find_bucket(sl);
  if (bucket == nullptr) {
    return nullptr;
  }
  for (expected_pucch& entry : bucket->pucchs) {
    if (entry.valid and entry.rnti == rnti and entry.format == format) {
      // One occasion, one transmission.
      entry.valid = false;
      return &entry;
    }
  }
  return nullptr;
}

uplink_translator::expected_pusch* uplink_translator::claim_pusch(rnti_t rnti, slot_point sl, uint8_t harq_id)
{
  slot_occasions* bucket = find_bucket(sl);
  if (bucket == nullptr) {
    return nullptr;
  }
  for (expected_pusch& entry : bucket->puschs) {
    if (entry.valid and entry.rnti == rnti and entry.harq_id == harq_id) {
      entry.valid = false;
      return &entry;
    }
  }
  return nullptr;
}

unsigned uplink_translator::advance_harq_round(rnti_t rnti, uint8_t harq_id, bool new_data)
{
  auto& rounds = harq_rounds[rnti];
  if (harq_id >= rounds.size()) {
    return 0;
  }
  if (new_data) {
    rounds[harq_id] = 0;
  } else {
    ++rounds[harq_id];
  }
  return rounds[harq_id];
}

bool uplink_translator::next_harq_bit(rnti_t rnti)
{
  const std::optional<bool> outcome = registry.pop_dl_outcome(rnti);
  if (not outcome.has_value()) {
    // The scheduler asked for a bit the model never decided -- a transmission from before the UE entered the
    // model, or an ordering the FIFO approximation did not capture. ACK preserves the pre-DL-model behaviour and
    // the counter keeps the approximation honest.
    ++harq_underruns;
    return true;
  }
  return *outcome;
}

bool uplink_translator::decode_format_0_sr(unsigned nof_harq_bits, bool sr_present, uint8_t cyclic_shift)
{
  if (not sr_present) {
    return false;
  }
  if (nof_harq_bits == 0) {
    // Nothing but the request could have been sent, so the transmission itself is the positive request.
    return true;
  }

  // TS 38.213 Tables 9.2.3-3 and 9.2.5-1: the shift encodes the HARQ-ACK value, and a positive request shifts it
  // again. Inverting the tables is how a receiver tells the two apart.
  static constexpr std::array<uint8_t, 2> one_bit{0, 6};
  static constexpr std::array<uint8_t, 2> one_bit_with_sr{3, 9};
  static constexpr std::array<uint8_t, 4> two_bit{0, 3, 9, 6};
  static constexpr std::array<uint8_t, 4> two_bit_with_sr{1, 4, 10, 7};

  const bool     single      = nof_harq_bits == 1;
  span<const uint8_t> plain  = single ? span<const uint8_t>{one_bit} : span<const uint8_t>{two_bit};
  span<const uint8_t> with_sr = single ? span<const uint8_t>{one_bit_with_sr} : span<const uint8_t>{two_bit_with_sr};

  for (unsigned i = 0, sz = plain.size(); i != sz; ++i) {
    if (with_sr[i] == cyclic_shift) {
      return true;
    }
    if (plain[i] == cyclic_shift) {
      return false;
    }
  }
  // A shift belonging to no entry of either table is not something this occasion could have carried.
  return false;
}

void uplink_translator::handle_prach(const ul_prach_msg& msg, slot_point sl)
{
  // Remember who transmitted it, so the Random Access Response can be unicast back rather than broadcast to every
  // UE sharing the occasion.
  registry.note_preamble(msg.preamble_index, msg.hdr.ue_id);

  fapi::rach_indication ind{};
  ind.slot             = sl;
  ind.pdu.symbol_index = msg.start_symbol;
  ind.pdu.slot_index   = 0;
  ind.pdu.ra_index     = msg.freq_index;
  // Received power is not modelled: the link budget lives in the channel model, and nothing upstream reads these.
  ind.pdu.avg_rssi = std::numeric_limits<uint32_t>::max();
  ind.pdu.avg_snr  = std::numeric_limits<uint8_t>::max();

  fapi::rach_indication_pdu_preamble& preamble = ind.pdu.preambles.emplace_back();
  preamble.preamble_index                      = msg.preamble_index;
  preamble.timing_advance_offset               = phy_time_unit::from_units_of_kappa(msg.timing_advance);
  preamble.preamble_pwr                        = msg.preamble_power;
  preamble.preamble_snr                        = std::numeric_limits<uint8_t>::max();

  indications->on_rach_indication(ind);
}

void uplink_translator::handle_ul_data(const ul_data_msg& msg, span<const uint8_t> mac_pdu, slot_point sl)
{
  const rnti_t rnti = to_rnti(msg.rnti);

  // A transport block on a transmission the cell scheduled is the point at which the emulator learns which UE an
  // RNTI belongs to: it is the first time the two are seen together. It is also the only chance to place that UE
  // in the channel model -- it arrived through random access, so nothing knew its RNTI beforehand, and a UE the
  // model does not know decodes everything perfectly however the link was configured.
  if (not registry.route_of(rnti).has_value()) {
    // Only when new: add_ue replaces a known UE's state, which would reset its HARQ combining mid-flight.
    // The conditions come from the per-UE table when the wire's ue_id has an entry, so two UEs attaching through
    // the same random-access procedure can still stand in different radio conditions.
    emulated_ue_channel conditions = default_ue_channel;
    if (ue_channels != nullptr) {
      if (const auto it = ue_channels->find(msg.hdr.ue_id); it != ue_channels->end()) {
        conditions = it->second;
      }
    }
    // The wire ue_id is the UE's stable identity: it keys the draws, so a reattach under a fresh RNTI puts the
    // UE back into the channel it was in.
    conditions.seed_salt = msg.hdr.ue_id;
    channel.add_ue(rnti, conditions);
  }
  registry.map_rnti(rnti, msg.hdr.ue_id);

  const expected_pusch* grant = claim_pusch(rnti, sl, msg.harq_id);
  if (grant == nullptr) {
    // Nothing scheduled this. There is no modulation or redundancy to decide an outcome against, and reporting a
    // decode the cell never asked for would create a HARQ process out of nothing.
    ++ungranted_blocks;
    return;
  }

  const unsigned round = advance_harq_round(rnti, msg.harq_id, grant->new_data);
  const bool     error = channel.block_error(rnti,
                                         /* is_downlink */ false,
                                         grant->mcs_table,
                                         grant->mcs_index,
                                         grant->rb_start,
                                         grant->nof_prbs,
                                         msg.harq_id,
                                         round,
                                         sl.count());

  fapi::crc_indication crc{};
  crc.slot                 = sl;
  crc.pdu.rnti             = rnti;
  crc.pdu.harq_id          = to_harq_id(msg.harq_id);
  crc.pdu.tb_crc_status_ok = not error;
  crc.pdu.ul_sinr_metric   = to_fapi_sinr(channel.has_curves() ? channel.ul_snr_db(rnti, grant->nof_prbs)
                                                               : perfect_ul_sinr_db);
  indications->on_crc_indication(crc);

  if (grant->nof_harq_bits > 0 or grant->nof_csi_part1_bits > 0) {
    emit_pusch_uci(*grant, rnti, sl);
  }

  if (error) {
    // The UE keeps the block and the stock HARQ machinery asks for it again; nothing is handed upwards.
    ++crc_failures;
    return;
  }

  fapi::rx_data_indication rx{};
  rx.slot                = sl;
  rx.pdu.rnti            = rnti;
  rx.pdu.harq_id         = to_harq_id(msg.harq_id);
  rx.pdu.transport_block = mac_pdu;
  indications->on_rx_data_indication(rx);
}

void uplink_translator::emit_pusch_uci(const expected_pusch& grant, rnti_t rnti, slot_point sl)
{
  // HARQ feedback multiplexed onto a PUSCH has no PUCCH occasion behind it: if it is not reported from here, the
  // scheduler waits out its timeout for every one of these bits and DL HARQ stalls whenever UL data and DL
  // feedback share a slot.
  fapi::uci_pusch_pdu pdu{};
  pdu.rnti           = rnti;
  pdu.ul_sinr_metric = 0;
  if (grant.nof_harq_bits > 0) {
    pdu.harq.emplace();
    pdu.harq->detection_status    = uci_pusch_or_pucch_f2_3_4_detection_status::no_dtx;
    pdu.harq->expected_bit_length = units::bits(grant.nof_harq_bits);
    pdu.harq->payload.resize(grant.nof_harq_bits);
    for (unsigned i = 0; i != grant.nof_harq_bits; ++i) {
      if (next_harq_bit(rnti)) {
        pdu.harq->payload.set(i);
      }
    }
  }
  if (grant.nof_csi_part1_bits > 0) {
    // The channel state the model would have the UE report, in the minimal wideband packing.
    pdu.csi_part1.emplace();
    pdu.csi_part1->detection_status    = uci_pusch_or_pucch_f2_3_4_detection_status::no_dtx;
    pdu.csi_part1->expected_bit_length = units::bits(grant.nof_csi_part1_bits);
    pdu.csi_part1->payload.resize(0);
    pdu.csi_part1->payload.push_back(channel.dl_cqi(rnti, sl.count()),
                                     std::min(4u, grant.nof_csi_part1_bits));
  }

  fapi::uci_indication ind{};
  ind.slot = sl;
  ind.pdu  = pdu;
  indications->on_uci_indication(ind);
}

void uplink_translator::handle_uci(const ul_uci_msg& msg, slot_point sl)
{
  const rnti_t rnti = to_rnti(msg.rnti);

  if (msg.pucch_format == uci_on_pusch) {
    // Multiplexed onto a transmission, so there was no PUCCH occasion and nothing to decode here. The transport
    // block's own message carries what the cell needs.
    return;
  }

  const expected_pucch* occasion = claim_pucch(rnti, sl, msg.pucch_format);
  if (occasion == nullptr) {
    // Content with no occasion cannot be given a meaning: how many bits are HARQ and where the request sits are
    // both properties of what the cell scheduled, not of what arrived.
    ++unexpected_uci;
    return;
  }

  fapi::uci_indication ind{};
  ind.slot = sl;

  if (msg.pucch_format <= 1) {
    fapi::uci_pucch_pdu_format_0_1 pdu{};
    pdu.rnti         = rnti;
    pdu.pucch_format = msg.pucch_format == 0 ? fapi::uci_pucch_pdu_format_0_1::format_type::format_0
                                             : fapi::uci_pucch_pdu_format_0_1::format_type::format_1;
    pdu.ul_sinr_metric = to_fapi_sinr(perfect_ul_sinr_db);

    pucch_ue_stats& ue_pucch = pucch_stats[rnti];
    ++ue_pucch.occasions;

    if (channel.pucch_dtx(rnti, sl.count())) {
      // The receiver looked at this occasion and found nothing: the fading pushed the sequence out of its delay
      // window. Report exactly that -- DTX on every acknowledgement, no request -- and let the cell's own DTX
      // machinery do what it does over the air. The queued outcomes are consumed: this PDSCH's feedback
      // opportunity is gone, and its retransmission (the DTX path schedules one) will queue a fresh one.
      ++pucch_dtxs;
      ++ue_pucch.misses;
      if (occasion->sr_present) {
        pdu.sr.emplace();
        pdu.sr->sr_detected = false;
      }
      if (occasion->nof_harq_bits > 0) {
        pdu.harq.emplace();
        pdu.harq->harq_values.resize(occasion->nof_harq_bits);
        for (unsigned i = 0; i != occasion->nof_harq_bits; ++i) {
          next_harq_bit(rnti);
          pdu.harq->harq_values[i] = uci_pucch_f0_or_f1_harq_values::dtx;
        }
      }
      ind.pdu = pdu;
      indications->on_uci_indication(ind);
      return;
    }

    if (occasion->sr_present) {
      pdu.sr.emplace();
      // Format 1 carries its request by which resource was used rather than in a payload, and the configurations
      // this targets put requests on format 0; treating a lone format 1 transmission as positive matches that.
      pdu.sr->sr_detected = msg.pucch_format == 0
                                ? decode_format_0_sr(occasion->nof_harq_bits, true, msg.fmt0_mcs)
                                : occasion->nof_harq_bits == 0;
    }
    if (occasion->nof_harq_bits > 0) {
      // The bits come from the model's own per-block decisions, not from the UE: with no PHY the UE decodes
      // everything it is handed, so its acknowledgements carry no information about the channel.
      pdu.harq.emplace();
      pdu.harq->harq_values.resize(occasion->nof_harq_bits);
      for (unsigned i = 0; i != occasion->nof_harq_bits; ++i) {
        pdu.harq->harq_values[i] =
            next_harq_bit(rnti) ? uci_pucch_f0_or_f1_harq_values::ack : uci_pucch_f0_or_f1_harq_values::nack;
      }
    }
    ind.pdu = pdu;
    indications->on_uci_indication(ind);
    return;
  }

  fapi::uci_pucch_pdu_format_2_3_4 pdu{};
  pdu.rnti = rnti;
  // The wire numbers the formats 2 to 4; FAPI numbers the same three from zero.
  pdu.pucch_format   = static_cast<fapi::uci_pucch_pdu_format_2_3_4::format_type>(msg.pucch_format - 2);
  pdu.ul_sinr_metric = to_fapi_sinr(perfect_ul_sinr_db);

  // Formats 2 and above carry a packed word: HARQ in the low bits, then the request, then channel state.
  if (occasion->nof_harq_bits > 0) {
    // Model-owned, like the short formats: the UE's transmitted HARQ bits are position markers, not information.
    pdu.harq.emplace();
    pdu.harq->detection_status    = uci_pusch_or_pucch_f2_3_4_detection_status::no_dtx;
    pdu.harq->expected_bit_length = units::bits(occasion->nof_harq_bits);
    pdu.harq->payload.resize(occasion->nof_harq_bits);
    for (unsigned i = 0; i != occasion->nof_harq_bits; ++i) {
      if (next_harq_bit(rnti)) {
        pdu.harq->payload.set(i);
      }
    }
  }
  if (occasion->sr_present) {
    pdu.sr.emplace();
    pdu.sr->sr_payload.resize(1);
    if (((msg.payload >> occasion->nof_harq_bits) & 1U) != 0) {
      pdu.sr->sr_payload.set(0);
    }
  }
  if (occasion->nof_csi_part1_bits > 0) {
    // Channel state is the tail of what was transmitted. Deriving its start from the UE's own bit count rather
    // than from the scheduled lengths matters: a negative request can be left out of the transmission even when
    // the occasion offered one, and assuming otherwise shifts the whole report by a bit.
    const unsigned csi_bits = occasion->nof_csi_part1_bits;
    if (msg.n_bit >= csi_bits) {
      const unsigned offset = msg.n_bit - csi_bits;
      pdu.csi_part1.emplace();
      pdu.csi_part1->detection_status    = uci_pusch_or_pucch_f2_3_4_detection_status::no_dtx;
      pdu.csi_part1->expected_bit_length = units::bits(csi_bits);
      pdu.csi_part1->payload.resize(csi_bits);
      for (unsigned i = 0; i != csi_bits; ++i) {
        if (((msg.payload >> (offset + i)) & 1U) != 0) {
          pdu.csi_part1->payload.set(i);
        }
      }
    }
  }

  ind.pdu = pdu;
  indications->on_uci_indication(ind);
}

bool uplink_translator::handle_datagram(span<const uint8_t> datagram)
{
  const auto hdr = peek_hdr(datagram);
  if (not hdr.has_value() or indications == nullptr) {
    return false;
  }

  // Every message this half acts on is stamped with a slot, and every stamp comes off the wire. Validating once
  // here keeps the check off each individual path, and keeps a malformed datagram from reaching slot_point's
  // assertions -- which would abort the cell rather than drop the packet.
  const std::optional<slot_point> sl = slot_of(*hdr);
  if (not sl.has_value()) {
    ++unusable_timestamps;
    // Reported as handled: the datagram was understood well enough to be rejected for a stated reason, and
    // counting it a second time as "no half of the link understood it" would double-count one event.
    return true;
  }

  switch (static_cast<msg_type>(hdr->type)) {
    case msg_type::ul_prach: {
      const auto msg = parse<ul_prach_msg>(datagram);
      if (not msg.has_value()) {
        return false;
      }
      handle_prach(*msg, *sl);
      return true;
    }
    case msg_type::ul_data: {
      const auto msg = parse<ul_data_msg>(datagram);
      if (not msg.has_value()) {
        return false;
      }
      const span<const uint8_t> tb = ul_data_payload(datagram, *msg);
      if (tb.size() != msg->pdu_length) {
        // The datagram promised more than it carried, so the block is incomplete. Reporting a successful decode of
        // a truncated block would hand the stack a malformed PDU.
        return false;
      }
      handle_ul_data(*msg, tb, *sl);
      return true;
    }
    case msg_type::ul_uci: {
      const auto msg = parse<ul_uci_msg>(datagram);
      if (not msg.has_value()) {
        return false;
      }
      handle_uci(*msg, *sl);
      return true;
    }
    default:
      // Sounding, and anything a newer peer invents, are not acted on here.
      return false;
  }
}

// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "macemu_downlink_translator.h"
#include "ocudu/ran/pdcch/aggregation_level.h"

using namespace ocudu;
using namespace ocudu::odu::macemu;

namespace {

/// \brief Packs a DCI payload into the eight bytes the wire carries.
///
/// The bit order is the one both stacks already agree on, which is why this is a copy rather than a conversion:
/// OCUDU's \c dci_payload is an MSB-first bitset whose \c to_uint64 right-aligns information bit 0 at the most
/// significant end of the payload, and the receiving stack reads those same bytes back as a little-endian 64-bit
/// word. Writing the word out on a little-endian host therefore reproduces the layout exactly.
///
/// \return False if the DCI does not fit, in which case nothing is written. Formats in use are well under 64 bits;
/// the wire has no room for more, so a longer one has to be refused rather than silently truncated.
bool pack_dci_payload(const dci_payload& payload, std::array<uint8_t, 8>& out)
{
  if (payload.size() > 64) {
    return false;
  }
  const uint64_t word = payload.to_uint64();
  std::memcpy(out.data(), &word, sizeof(word));
  return true;
}

/// \brief First CRB of the CORESET.
///
/// The frequency-domain resource is a bitmap of six-RB groups counted from the start of the CORESET's BWP, so the
/// first group that is set gives the offset. The UE needs the absolute value to place the PDCCH.
uint16_t coreset_start_crb(const fapi::dl_pdcch_pdu& pdu)
{
  unsigned first_group = 0;
  for (unsigned i = 0, sz = pdu.freq_domain_resource.size(); i != sz; ++i) {
    if (pdu.freq_domain_resource.test(i)) {
      first_group = i;
      break;
    }
  }
  return static_cast<uint16_t>(pdu.coreset_bwp.start() + 6 * first_group);
}

/// \brief Search space type, in the enumeration the receiving stack uses: 1 common, 2 UE-specific.
///
/// CORESET 0 comes from the MIB and is always common; a CORESET set up over RRC is UE-specific. That is the same
/// rule the reference implementation applies, and it holds for the configurations this emulation targets.
int32_t wire_search_space_type(bool is_coreset_0)
{
  return is_coreset_0 ? 1 : 2;
}

} // namespace

unsigned downlink_translator::advance_dl_harq_round(rnti_t rnti, unsigned harq_id, bool new_data)
{
  auto& rounds = dl_harq_rounds[rnti];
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

uint8_t downlink_translator::destination_for(rnti_t rnti) const
{
  if (rnti == rnti_t::SI_RNTI or rnti == rnti_t::P_RNTI) {
    return ue_id_broadcast;
  }
  // An RNTI the cell has not mapped yet is almost always a RA-RNTI or a TC-RNTI mid-attach. Broadcasting lets the
  // UE that is expecting it pick it up; the others discard it on the RNTI check their own MAC already performs.
  return registry.route_of(rnti).value_or(ue_id_broadcast);
}

uint8_t downlink_translator::destination_for_block(rnti_t rnti, span<const uint8_t> mac_pdu) const
{
  if (rnti == rnti_t::SI_RNTI or rnti == rnti_t::P_RNTI) {
    return ue_id_broadcast;
  }
  if (const auto mapped = registry.route_of(rnti); mapped.has_value()) {
    return *mapped;
  }
  // Unmapped: this is a RAR, and the RAPID inside names the preamble it answers.
  if (const auto rapid = ue_registry::rar_rapid(mac_pdu); rapid.has_value()) {
    if (const auto origin = registry.preamble_origin(*rapid); origin.has_value()) {
      return *origin;
    }
  }
  return ue_id_broadcast;
}

void downlink_translator::send_dci(const fapi::dl_pdcch_pdu& pdu, slot_point slot, bool is_ul)
{
  const bool is_coreset_0 = std::holds_alternative<fapi::dl_pdcch_pdu::mapping_coreset_0>(pdu.mapping);

  dl_dci_msg msg{};
  msg.hdr = make_hdr(msg_type::dl_dci,
                     destination_for(pdu.dl_dci.rnti),
                     slot.sfn(),
                     slot.slot_index(),
                     sizeof(msg) - sizeof(msg_hdr));
  msg.rnti              = to_value(pdu.dl_dci.rnti);
  msg.payload_size_bits = static_cast<uint8_t>(pdu.dl_dci.payload.size());
  if (not pack_dci_payload(pdu.dl_dci.payload, msg.payload)) {
    ++send_failures;
    return;
  }
  msg.n_cce = pdu.dl_dci.cce_index;
  // The field is named for the CORESET's CCE count but carries the aggregation level, because that is what the
  // receiving stack was built to read out of it. Matching the reference is what interoperability means here.
  msg.aggregation_level = static_cast<uint16_t>(to_nof_cces(pdu.dl_dci.dci_aggregation_level));
  msg.coreset_type      = is_coreset_0 ? 0 : 1;
  msg.ss_type           = wire_search_space_type(is_coreset_0);
  msg.cset_start        = coreset_start_crb(pdu);
  msg.is_ul             = is_ul ? 1 : 0;
  // CORESET 0 carries the fallback formats; a CORESET configured over RRC carries the non-fallback ones.
  msg.dci_format = is_coreset_0 ? 0 : 1;

  const unsigned len = write(msg, tx_buf);
  if (not transport.send(msg.hdr.ue_id, {tx_buf.data(), len})) {
    ++send_failures;
  }
}

void downlink_translator::handle_dl_tti(const fapi::dl_tti_request& msg)
{
  slot_pdschs.clear();

  for (const fapi::dl_tti_request_pdu& pdu : msg.pdus) {
    if (const auto* ssb = std::get_if<fapi::dl_ssb_pdu>(&pdu.pdu)) {
      dl_ssb_msg ssb_msg{};
      ssb_msg.hdr = make_hdr(msg_type::dl_ssb,
                             ue_id_broadcast,
                             msg.slot.sfn(),
                             msg.slot.slot_index(),
                             sizeof(ssb_msg) - sizeof(msg_hdr));
      ssb_msg.cell_id              = ssb->phys_cell_id;
      ssb_msg.ssb_index            = static_cast<uint8_t>(ssb->ssb_block_index);
      ssb_msg.ssb_start_subcarrier = static_cast<uint16_t>(ssb->subcarrier_offset.value());
      ssb_msg.ssb_offset_point_a   = static_cast<int16_t>(ssb->ssb_offset_pointA.value());
      // Byte order, not a copy. OCUDU carries the MIB with its first bit as the most significant of the 24
      // (`dl_ssb_pdu.h`: "0,...,0,a0,a1,...,a23"), while the receiving stack unpacks the field as three
      // little-endian bytes -- MIB[0] = payload & 0xFF (`macemu_ue.c:336-340`). Handing it over unswapped
      // delivers a reversed MIB: the UE reads pdcch-ConfigSIB1 out of what were the frame-number bits and
      // derives a CORESET 0 that starts below point A, which its own assertion then rejects.
      const uint32_t mib           = ssb->bch_payload & 0xFFFFFFU;
      ssb_msg.bch_payload          = ((mib >> 16) & 0xFFU) | (mib & 0xFF00U) | ((mib & 0xFFU) << 16U);
      ssb_msg.arfcn_ssb            = ssb_arfcn;

      const unsigned len = write(ssb_msg, tx_buf);
      if (not transport.send(ue_id_broadcast, {tx_buf.data(), len})) {
        ++send_failures;
      }
      continue;
    }

    if (const auto* pdcch = std::get_if<fapi::dl_pdcch_pdu>(&pdu.pdu)) {
      send_dci(*pdcch, msg.slot, /* is_ul */ false);
      continue;
    }

    if (const auto* pdsch = std::get_if<fapi::dl_pdsch_pdu>(&pdu.pdu)) {
      // Recorded, not sent: the transport block arrives in the request that follows. The position in this vector
      // is the index that request will use to name it, so a PDSCH that cannot be described still takes its place.
      // Dropping one instead would shift every later index and hand a UE another PDSCH's block, described by its
      // own allocation -- decodable, and wrong.
      if (slot_pdschs.full()) {
        // No room even for a placeholder, so every later index is already unusable. handle_tx_data drops those
        // blocks rather than misattributing them.
        continue;
      }
      if (pdsch->cws.empty()) {
        slot_pdschs.push_back(pending_pdsch{});
        continue;
      }
      pending_pdsch rec{.sendable  = true,
                        .deliver   = true,
                        .rnti      = pdsch->rnti,
                        .mcs       = static_cast<uint8_t>(pdsch->cws.front().mcs_index),
                        .mcs_table = static_cast<uint8_t>(pdsch->cws.front().mcs_table),
                        .rb_start  = static_cast<uint16_t>(pdsch->resource_alloc.vrbs.start()),
                        .rb_size   = static_cast<uint16_t>(pdsch->resource_alloc.vrbs.length())};

      // The block's fate is decided here, at scheduling time: everything the model needs -- format, allocation,
      // HARQ round -- is in this PDU, and deciding before the payload arrives means an undeliverable payload can
      // never desynchronise the feedback. Only UE grants carry the vendor context; broadcast (SIB, RAR, paging)
      // has no UE HARQ feedback and is always delivered.
      if (pdsch->context.has_value()) {
        const unsigned round =
            advance_dl_harq_round(pdsch->rnti,
                                  static_cast<unsigned>(pdsch->context->get_h_id()),
                                  pdsch->context->is_new_data());
        const bool failed = channel.block_error(pdsch->rnti,
                                                /* is_downlink */ true,
                                                rec.mcs_table,
                                                rec.mcs,
                                                rec.rb_start,
                                                rec.rb_size,
                                                static_cast<unsigned>(pdsch->context->get_h_id()),
                                                round,
                                                msg.slot.count());
        // The scheduler reads this outcome from the UCI that answers this PDSCH, in scheduling order -- the gNB
        // side owns DL HARQ, as the reference does, because a UE with no PHY acknowledges everything.
        registry.push_dl_outcome(pdsch->rnti, not failed);
        if (round == 0) {
          // Initial transmissions counted separately: their error ratio is the initial-transmission BLER, the
          // quantity the error-floor benchmark compares against the configured floor.
          ++dl_initial_blocks;
          if (failed) {
            ++dl_initial_errors;
          }
        }
        if (failed) {
          rec.deliver = false;
          ++dl_block_errors;
        }
      }

      slot_pdschs.push_back(rec);
      continue;
    }

    if (const auto* csi_rs = std::get_if<fapi::dl_csi_rs_pdu>(&pdu.pdu)) {
      // A sounding reference exists so the UE can measure the channel. There is no waveform to measure, so the
      // measurement is supplied instead -- see send_channel_state.
      //
      // Only a non-zero-power reference, though. A zero-power one reserves resources for someone else's
      // measurement and carries nothing; the default cell config emits both in the same slot, so treating them
      // alike would report the channel state twice per sounding.
      if (csi_rs->type == csi_rs_type::CSI_RS_NZP) {
        send_channel_state(msg.slot);
      }
      continue;
    }

    // Positioning references shape the radio, which this emulation replaces with the channel model, so they carry
    // nothing a software UE could act on.
  }
}

void downlink_translator::send_channel_state(slot_point slot)
{
  registry.for_each_route([&](rnti_t rnti, uint8_t ue_id) {
    // One report per period, whatever the channel does in between -- the cadence of a real UE's periodic CSI
    // report. Every send becomes an RRC-bound message inside the UE, and the occasions come far faster than the
    // reporting period; sending on change floods a fading UE's RRC with one message per occasion.
    const auto it = meas_sent.find(ue_id);
    if (it != meas_sent.end() and it->second.valid() and slot.valid() and
        (slot - it->second) < static_cast<int>(meas_refresh_slots)) {
      return;
    }

    const uint8_t cqi  = static_cast<uint8_t>(channel.dl_cqi(rnti, slot.count()));
    const int16_t rsrp = static_cast<int16_t>(channel.dl_snr_db(rnti));

    dl_meas_ind_msg meas{};
    meas.hdr = make_hdr(
        msg_type::dl_meas_ind, ue_id, slot.sfn(), slot.slot_index(), sizeof(meas) - sizeof(msg_hdr));
    meas.cqi = cqi;
    // A single-port bandwidth part, so rank one -- reported zero-based -- and the identity precoder.
    meas.ri        = 0;
    meas.rsrp_dbm  = rsrp;
    meas.cqi_table = 0;
    meas.pmi_x1    = 0;
    meas.pmi_x2    = 0;

    const unsigned len = write(meas, tx_buf);
    if (transport.send(ue_id, {tx_buf.data(), len})) {
      ++channel_state_reports;
      meas_sent[ue_id] = slot;
      // What the model told this UE, for comparing against the CQI the scheduler later decodes from the UE's
      // report -- the two ends of the reporting loop.
      logger.debug("ue={} rnti={:#x}: meas sent. cqi={} rsrp={}dBm", ue_id, to_value(rnti), cqi, rsrp);
    } else {
      ++send_failures;
    }
  });
}

void downlink_translator::handle_ul_dci(const fapi::ul_dci_request& msg)
{
  for (const fapi::ul_dci_pdu& pdu : msg.pdus) {
    send_dci(pdu.pdu, msg.slot, /* is_ul */ true);
  }
}

void downlink_translator::handle_tx_data(const fapi::tx_data_request& msg)
{
  for (const fapi::tx_data_req_pdu& pdu : msg.pdus) {
    // Only the first codeword carries a transport block this protocol can describe; a second one would need its
    // own modulation and resources, which the wire has no room for.
    if (pdu.cw_index != 0) {
      continue;
    }
    if (pdu.pdu_index >= slot_pdschs.size()) {
      ++unpaired_blocks;
      continue;
    }
    const pending_pdsch& alloc = slot_pdschs[pdu.pdu_index];
    if (not alloc.sendable) {
      // The allocation at this position could not be described on the wire, so the block cannot be either.
      ++unpaired_blocks;
      continue;
    }
    if (not alloc.deliver) {
      // The model failed this block. Withholding it keeps the real UE consistent with the NACK the scheduler
      // will read: the UE never saw an attempt that did not decode, and receives the block once, on the attempt
      // that does.
      continue;
    }
    const span<const uint8_t> tb = pdu.pdu.get_buffer();

    dl_data_msg data_msg{};
    data_msg.hdr = make_hdr(msg_type::dl_data,
                            destination_for_block(alloc.rnti, tb),
                            msg.slot.sfn(),
                            msg.slot.slot_index(),
                            0);
    data_msg.rnti      = to_value(alloc.rnti);
    data_msg.pdu_index = pdu.pdu_index;
    data_msg.tb_size   = static_cast<uint32_t>(tb.size());
    data_msg.mcs       = alloc.mcs;
    data_msg.mcs_table = alloc.mcs_table;
    data_msg.rb_start  = alloc.rb_start;
    data_msg.rb_size   = alloc.rb_size;

    const unsigned len = write_with_payload(data_msg, tb, tx_buf);
    if (len == 0 or not transport.send(data_msg.hdr.ue_id, {tx_buf.data(), len})) {
      ++send_failures;
    }
  }
}

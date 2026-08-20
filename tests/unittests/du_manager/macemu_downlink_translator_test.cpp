// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "lib/du/du_high/mac_emu/softue/macemu_downlink_translator.h"
#include "tests/test_doubles/du/macemu_wire_peer.h"
#include "tests/test_doubles/du/scoped_bler_curve_dir.h"
#include <gtest/gtest.h>

using namespace ocudu;
using namespace ocudu::odu;
using ocudu::odu::macemu::test::fake_ue_socket;

namespace {

constexpr uint32_t test_ssb_arfcn = 641280;
constexpr uint8_t  test_ue_id     = 0;
/// rief A block of its own, 400 ports wide -- enough for the 2 + 2*128 a full cell would use.
///
/// Deliberately below 32768. The kernel's ephemeral range on Linux starts there, so a block inside it can be
/// handed to any outbound socket on the host at any moment: the bind then either fails or, worse, loses the race
/// and the datagrams go somewhere else. ctest also holds a RESOURCE_LOCK per binary, because
/// gtest_discover_tests runs each case as its own process and they would otherwise contend for this same block.
constexpr uint16_t test_port_base  = 21400;
/// Mirrors downlink_translator::meas_refresh_slots, which is private. If the period changes, this fails loudly.
constexpr unsigned meas_refresh_slots_for_test = 40;

/// Builds the minimum of a PDCCH PDU that the translator reads, so a test states only what it is about.
fapi::dl_pdcch_pdu make_pdcch(rnti_t rnti, bool coreset_0, unsigned cce_index, aggregation_level al, uint64_t dci_bits, unsigned dci_size)
{
  fapi::dl_pdcch_pdu pdu{};
  pdu.coreset_bwp = crb_interval{1, 25};
  pdu.freq_domain_resource.resize(45);
  pdu.freq_domain_resource.set(0);
  if (coreset_0) {
    pdu.mapping.emplace<fapi::dl_pdcch_pdu::mapping_coreset_0>();
  } else {
    pdu.mapping.emplace<fapi::dl_pdcch_pdu::mapping_non_interleaved>();
  }
  pdu.dl_dci.rnti                  = rnti;
  pdu.dl_dci.cce_index             = cce_index;
  pdu.dl_dci.dci_aggregation_level = al;
  pdu.dl_dci.payload.resize(dci_size);
  pdu.dl_dci.payload.from_uint64(dci_bits);
  return pdu;
}

/// Builds the minimum of a PDSCH PDU that the translator reads.
fapi::dl_pdsch_pdu make_pdsch(rnti_t rnti, unsigned mcs, pdsch_mcs_table table, unsigned rb_start, unsigned rb_size)
{
  fapi::dl_pdsch_pdu pdu{};
  pdu.rnti = rnti;
  fapi::dl_pdsch_codeword& cw = pdu.cws.emplace_back();
  cw.mcs_index                = mcs;
  cw.mcs_table                = table;
  pdu.resource_alloc.vrbs     = vrb_interval{rb_start, rb_start + rb_size};
  return pdu;
}

class macemu_downlink_translator_test : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (not transport.open(true, test_port_base)) {
      GTEST_SKIP() << "could not bind the cell's port; another emulator may be running on this host";
    }
    if (not ue.open()) {
      GTEST_SKIP() << "could not bind the UE's ports or join the broadcast group";
    }
  }

  /// Reads the one message expected on the UE's own port.
  template <typename Msg>
  std::optional<Msg> expect_unicast()
  {
    const int n = ue.recv_unicast(rx_buf);
    if (n <= 0) {
      return std::nullopt;
    }
    last_len = n;
    return macemu::parse<Msg>({rx_buf.data(), static_cast<size_t>(n)});
  }

  /// Reads the one message expected on the broadcast group.
  template <typename Msg>
  std::optional<Msg> expect_broadcast()
  {
    const int n = ue.recv_broadcast(rx_buf);
    if (n <= 0) {
      return std::nullopt;
    }
    last_len = n;
    return macemu::parse<Msg>({rx_buf.data(), static_cast<size_t>(n)});
  }

  static emulated_channel make_channel()
  {
    auto built = emulated_channel::create(emulated_channel_config{});
    report_fatal_error_if_not(built.has_value(), "could not build the channel model");
    return std::move(built.value());
  }

  macemu::gnb_transport       transport;
  macemu::ue_registry         registry;
  emulated_channel            channel = make_channel();
  macemu::downlink_translator translator{transport, registry, channel, test_ssb_arfcn};
  fake_ue_socket              ue{test_ue_id, test_port_base};

  std::array<uint8_t, macemu::max_msg_size> rx_buf{};
  int                                       last_len = 0;

  const slot_point slot{subcarrier_spacing::kHz15, 517 * 10 + 7};
};

} // namespace

TEST_F(macemu_downlink_translator_test, an_ssb_is_broadcast_with_the_frequency_the_ue_derives_keys_from)
{
  // arfcn_ssb is not decoration: the UE's RRC feeds it into KgNB derivation, so a cell that reports the wrong one
  // completes attach and then fails security.
  fapi::dl_tti_request req;
  req.slot                 = slot;
  fapi::dl_ssb_pdu& ssb    = req.pdus.emplace_back().pdu.emplace<fapi::dl_ssb_pdu>();
  ssb.phys_cell_id         = 1;
  ssb.ssb_block_index      = 0;
  ssb.subcarrier_offset    = 2;
  ssb.ssb_offset_pointA    = 14;
  ssb.bch_payload          = 0x8134916;

  translator.handle_dl_tti(req);

  const auto msg = expect_broadcast<macemu::dl_ssb_msg>();
  ASSERT_TRUE(msg.has_value());
  EXPECT_EQ(msg->hdr.ue_id, macemu::ue_id_broadcast);
  EXPECT_EQ(msg->hdr.frame, 517);
  EXPECT_EQ(msg->hdr.slot, 7);
  EXPECT_EQ(msg->cell_id, 1);
  // The wire carries the MIB as three little-endian bytes -- MIB[0] in the low byte -- while OCUDU's own field
  // puts the first MIB bit at the most significant end of the 24. The translator swaps deliberately (a real OAI
  // UE decodes garbage otherwise; found the hard way during E2E bring-up), so the expectation here is the swapped
  // form of the 24-bit payload: 0x134916 -> 0x164913. Anything above bit 23 is not MIB and is masked.
  EXPECT_EQ(msg->bch_payload, 0x164913U);
  EXPECT_EQ(msg->arfcn_ssb, test_ssb_arfcn);
}

TEST_F(macemu_downlink_translator_test, a_dci_for_a_known_ue_is_unicast_and_carries_its_bits_unchanged)
{
  registry.map_rnti(to_rnti(0x4601), test_ue_id);

  constexpr uint64_t dci_bits = 0x1234'5678ULL;
  constexpr unsigned dci_size = 39;
  fapi::dl_tti_request req;
  req.slot = slot;
  req.pdus.emplace_back().pdu.emplace<fapi::dl_pdcch_pdu>(
      make_pdcch(to_rnti(0x4601), /* coreset_0 */ false, 12, aggregation_level::n4, dci_bits, dci_size));

  translator.handle_dl_tti(req);

  const auto msg = expect_unicast<macemu::dl_dci_msg>();
  ASSERT_TRUE(msg.has_value());
  EXPECT_EQ(msg->rnti, 0x4601);
  EXPECT_EQ(msg->payload_size_bits, dci_size);
  EXPECT_EQ(msg->n_cce, 12);
  EXPECT_EQ(msg->aggregation_level, 4) << "the wire carries the number of CCEs, not the enumerator";
  EXPECT_EQ(msg->coreset_type, 1);
  EXPECT_EQ(msg->ss_type, 2) << "a CORESET configured over RRC is searched UE-specifically";
  EXPECT_EQ(msg->dci_format, 1) << "and carries the non-fallback formats";
  EXPECT_EQ(msg->is_ul, 0);

  // The bits are the interoperability contract: the receiver reads these eight bytes back as one little-endian
  // word, so they must be the payload right-aligned with information bit 0 at the top of the DCI's own field.
  uint64_t received_word = 0;
  std::memcpy(&received_word, msg->payload.data(), sizeof(received_word));
  EXPECT_EQ(received_word, dci_bits);
}

TEST_F(macemu_downlink_translator_test, a_dci_over_coreset_zero_is_marked_as_the_fallback_search)
{
  registry.map_rnti(to_rnti(0x4601), test_ue_id);

  fapi::dl_tti_request req;
  req.slot = slot;
  req.pdus.emplace_back().pdu.emplace<fapi::dl_pdcch_pdu>(
      make_pdcch(to_rnti(0x4601), /* coreset_0 */ true, 0, aggregation_level::n8, 0x2A, 39));

  translator.handle_dl_tti(req);

  const auto msg = expect_unicast<macemu::dl_dci_msg>();
  ASSERT_TRUE(msg.has_value());
  EXPECT_EQ(msg->coreset_type, 0);
  EXPECT_EQ(msg->ss_type, 1) << "CORESET 0 comes from the MIB and is always searched in common";
  EXPECT_EQ(msg->dci_format, 0);
  EXPECT_EQ(msg->aggregation_level, 8);
  EXPECT_EQ(msg->cset_start, 1) << "the first set group of the bitmap sits at the start of the CORESET's BWP";
}

TEST_F(macemu_downlink_translator_test, a_dci_for_an_unmapped_rnti_is_broadcast_so_random_access_can_work)
{
  // Before a UE has a context the cell is addressing something it cannot name -- an RA-RNTI, or a TC-RNTI mid
  // attach. Broadcasting is what lets the UE expecting it pick it up; the rest discard on their own RNTI check.
  fapi::dl_tti_request req;
  req.slot = slot;
  req.pdus.emplace_back().pdu.emplace<fapi::dl_pdcch_pdu>(
      make_pdcch(to_rnti(0x0002), /* coreset_0 */ true, 0, aggregation_level::n4, 0x11, 39));

  translator.handle_dl_tti(req);

  const auto msg = expect_broadcast<macemu::dl_dci_msg>();
  ASSERT_TRUE(msg.has_value());
  EXPECT_EQ(msg->rnti, 0x0002);
  EXPECT_EQ(msg->hdr.ue_id, macemu::ue_id_broadcast);
}

TEST_F(macemu_downlink_translator_test, a_transport_block_is_paired_with_the_allocation_that_scheduled_it)
{
  registry.map_rnti(to_rnti(0x4601), test_ue_id);

  fapi::dl_tti_request dl_tti;
  dl_tti.slot = slot;
  dl_tti.pdus.emplace_back().pdu.emplace<fapi::dl_pdsch_pdu>(
      make_pdsch(to_rnti(0x4601), 9, pdsch_mcs_table::qam256, 6, 30));
  translator.handle_dl_tti(dl_tti);

  const std::array<uint8_t, 5> tb{0xde, 0xad, 0xbe, 0xef, 0x42};
  fapi::tx_data_request        tx;
  tx.slot = slot;
  tx.pdus.emplace_back(0, 0, shared_transport_block{tb});
  translator.handle_tx_data(tx);

  const auto msg = expect_unicast<macemu::dl_data_msg>();
  ASSERT_TRUE(msg.has_value());
  EXPECT_EQ(msg->rnti, 0x4601);
  EXPECT_EQ(msg->tb_size, tb.size());
  EXPECT_EQ(msg->mcs, 9) << "the modulation comes from the PDSCH, which arrived in the earlier request";
  EXPECT_EQ(msg->mcs_table, static_cast<uint8_t>(pdsch_mcs_table::qam256));
  EXPECT_EQ(msg->rb_start, 6);
  EXPECT_EQ(msg->rb_size, 30);

  const span<const uint8_t> payload =
      macemu::dl_data_payload({rx_buf.data(), static_cast<size_t>(last_len)}, *msg);
  ASSERT_EQ(payload.size(), tb.size());
  EXPECT_TRUE(std::equal(payload.begin(), payload.end(), tb.begin()));
}

TEST_F(macemu_downlink_translator_test, transport_blocks_are_paired_by_position_across_several_allocations)
{
  // The index a transport block carries counts PDSCH PDUs in the order the downlink request listed them. Getting
  // this wrong would hand a UE someone else's block described by its own allocation -- decodable, and wrong.
  registry.map_rnti(to_rnti(0x4601), test_ue_id);

  fapi::dl_tti_request dl_tti;
  dl_tti.slot = slot;
  dl_tti.pdus.emplace_back().pdu.emplace<fapi::dl_pdsch_pdu>(
      make_pdsch(to_rnti(0x4602), 3, pdsch_mcs_table::qam64, 0, 4));
  dl_tti.pdus.emplace_back().pdu.emplace<fapi::dl_pdsch_pdu>(
      make_pdsch(to_rnti(0x4601), 20, pdsch_mcs_table::qam64, 40, 12));
  translator.handle_dl_tti(dl_tti);

  const std::array<uint8_t, 2> second_tb{0x01, 0x02};
  fapi::tx_data_request        tx;
  tx.slot = slot;
  tx.pdus.emplace_back(1, 0, shared_transport_block{second_tb});
  translator.handle_tx_data(tx);

  const auto msg = expect_unicast<macemu::dl_data_msg>();
  ASSERT_TRUE(msg.has_value());
  EXPECT_EQ(msg->rnti, 0x4601) << "index 1 must name the second allocation, not the first";
  EXPECT_EQ(msg->mcs, 20);
  EXPECT_EQ(msg->rb_start, 40);
}

TEST_F(macemu_downlink_translator_test, an_allocation_that_cannot_be_described_still_holds_its_place_in_the_order)
{
  // A transport block's index counts positions in the downlink request. If a PDSCH this translator cannot
  // describe were simply skipped, every later index would shift by one and a UE would be handed another PDSCH's
  // block described by its own allocation -- decodable, and wrong. The placeholder keeps the count honest.
  registry.map_rnti(to_rnti(0x4601), test_ue_id);

  fapi::dl_tti_request dl_tti;
  dl_tti.slot = slot;
  // First: a PDSCH with no codeword, which carries nothing this wire format can express.
  fapi::dl_pdsch_pdu& undescribable = dl_tti.pdus.emplace_back().pdu.emplace<fapi::dl_pdsch_pdu>();
  undescribable.rnti                = to_rnti(0x4602);
  // Second: a normal one, which the block below belongs to.
  dl_tti.pdus.emplace_back().pdu.emplace<fapi::dl_pdsch_pdu>(
      make_pdsch(to_rnti(0x4601), 20, pdsch_mcs_table::qam64, 40, 12));
  translator.handle_dl_tti(dl_tti);

  const std::array<uint8_t, 2> tb{0x01, 0x02};
  fapi::tx_data_request        tx;
  tx.slot = slot;
  tx.pdus.emplace_back(1, 0, shared_transport_block{tb});
  translator.handle_tx_data(tx);

  const auto msg = expect_unicast<macemu::dl_data_msg>();
  ASSERT_TRUE(msg.has_value());
  EXPECT_EQ(msg->rnti, 0x4601) << "index 1 must still name the second allocation, not the first";
  EXPECT_EQ(msg->mcs, 20);
  EXPECT_EQ(msg->rb_start, 40);
}

TEST_F(macemu_downlink_translator_test, a_block_for_an_allocation_that_cannot_be_described_is_dropped)
{
  registry.map_rnti(to_rnti(0x4602), test_ue_id);

  fapi::dl_tti_request dl_tti;
  dl_tti.slot                       = slot;
  fapi::dl_pdsch_pdu& undescribable = dl_tti.pdus.emplace_back().pdu.emplace<fapi::dl_pdsch_pdu>();
  undescribable.rnti                = to_rnti(0x4602);
  translator.handle_dl_tti(dl_tti);

  const std::array<uint8_t, 2> tb{0x01, 0x02};
  fapi::tx_data_request        tx;
  tx.slot = slot;
  tx.pdus.emplace_back(0, 0, shared_transport_block{tb});
  translator.handle_tx_data(tx);

  EXPECT_EQ(translator.nof_unpaired_blocks(), 1U);
  EXPECT_EQ(ue.poll_unicast_once(rx_buf), 0);
}

TEST_F(macemu_downlink_translator_test, only_a_non_zero_power_reference_asks_for_a_channel_state_report)
{
  // The default cell config emits a zero-power and a non-zero-power reference in the same slot. A zero-power one
  // reserves resources for someone else's measurement and carries nothing, so treating them alike would report
  // the channel state twice per sounding.
  registry.map_rnti(to_rnti(0x4601), test_ue_id);
  channel.add_ue(to_rnti(0x4601), emulated_ue_channel{});

  fapi::dl_tti_request req;
  req.slot                      = slot;
  fapi::dl_csi_rs_pdu& zp       = req.pdus.emplace_back().pdu.emplace<fapi::dl_csi_rs_pdu>();
  zp.type                       = csi_rs_type::CSI_RS_ZP;
  fapi::dl_csi_rs_pdu& nzp      = req.pdus.emplace_back().pdu.emplace<fapi::dl_csi_rs_pdu>();
  nzp.type                      = csi_rs_type::CSI_RS_NZP;
  translator.handle_dl_tti(req);

  EXPECT_EQ(translator.nof_channel_state_reports(), 1U) << "one sounding, one report";
}

TEST_F(macemu_downlink_translator_test, a_transport_block_no_allocation_claims_is_dropped_rather_than_invented)
{
  fapi::dl_tti_request dl_tti;
  dl_tti.slot = slot;
  translator.handle_dl_tti(dl_tti);

  const std::array<uint8_t, 3> tb{1, 2, 3};
  fapi::tx_data_request        tx;
  tx.slot = slot;
  tx.pdus.emplace_back(0, 0, shared_transport_block{tb});
  translator.handle_tx_data(tx);

  EXPECT_EQ(translator.nof_unpaired_blocks(), 1U);
  EXPECT_EQ(ue.poll_unicast_once(rx_buf), 0)
      << "describing a block with modulation the cell never scheduled would be worse than dropping it";
}

TEST_F(macemu_downlink_translator_test, an_uplink_grant_is_marked_so_the_ue_builds_a_transmission_from_it)
{
  registry.map_rnti(to_rnti(0x4601), test_ue_id);

  fapi::ul_dci_request req;
  req.slot = slot;
  req.pdus.emplace_back().pdu =
      make_pdcch(to_rnti(0x4601), /* coreset_0 */ false, 4, aggregation_level::n2, 0x7F, 41);

  translator.handle_ul_dci(req);

  const auto msg = expect_unicast<macemu::dl_dci_msg>();
  ASSERT_TRUE(msg.has_value());
  EXPECT_EQ(msg->is_ul, 1) << "without this the UE would treat the grant as a downlink assignment";
  EXPECT_EQ(msg->rnti, 0x4601);
  EXPECT_EQ(msg->aggregation_level, 2);
}

TEST_F(macemu_downlink_translator_test, a_random_access_response_is_unicast_to_the_ue_whose_preamble_earned_it)
{
  // The RAR is addressed to an RA-RNTI every UE at the occasion recognises. Routing it by the RAPID inside keeps
  // the others from decoding an answer to a preamble they never sent and failing contention resolution on it.
  registry.note_preamble(/* preamble */ 17, test_ue_id);

  fapi::dl_tti_request dl_tti;
  dl_tti.slot = slot;
  dl_tti.pdus.emplace_back().pdu.emplace<fapi::dl_pdsch_pdu>(
      make_pdsch(to_rnti(0x0002), 0, pdsch_mcs_table::qam64, 0, 8));
  translator.handle_dl_tti(dl_tti);

  // A RAR MAC PDU: E=0, T=1, RAPID=17, then the payload the UE reads.
  const std::array<uint8_t, 8> rar{0x40 | 17, 0, 0, 0, 0, 0, 0, 0};
  fapi::tx_data_request        tx;
  tx.slot = slot;
  tx.pdus.emplace_back(0, 0, shared_transport_block{rar});
  translator.handle_tx_data(tx);

  const auto msg = expect_unicast<macemu::dl_data_msg>();
  ASSERT_TRUE(msg.has_value());
  EXPECT_EQ(msg->hdr.ue_id, test_ue_id);
  EXPECT_EQ(msg->rnti, 0x0002);
}

TEST_F(macemu_downlink_translator_test, a_response_whose_preamble_nobody_claims_is_broadcast_rather_than_lost)
{
  fapi::dl_tti_request dl_tti;
  dl_tti.slot = slot;
  dl_tti.pdus.emplace_back().pdu.emplace<fapi::dl_pdsch_pdu>(
      make_pdsch(to_rnti(0x0002), 0, pdsch_mcs_table::qam64, 0, 8));
  translator.handle_dl_tti(dl_tti);

  const std::array<uint8_t, 8> rar{0x40 | 5, 0, 0, 0, 0, 0, 0, 0};
  fapi::tx_data_request        tx;
  tx.slot = slot;
  tx.pdus.emplace_back(0, 0, shared_transport_block{rar});
  translator.handle_tx_data(tx);

  EXPECT_TRUE(expect_broadcast<macemu::dl_data_msg>().has_value());
}

TEST_F(macemu_downlink_translator_test, sounding_the_channel_tells_each_ue_what_state_to_report)
{
  // There is no waveform for a UE to measure, so the measurement is decided by the same model that decides whether
  // its transport blocks decode -- and then travels the UE's own reporting code back to the scheduler.
  registry.map_rnti(to_rnti(0x4601), test_ue_id);
  channel.add_ue(to_rnti(0x4601), emulated_ue_channel{});

  fapi::dl_tti_request req;
  req.slot = slot;
  req.pdus.emplace_back().pdu.emplace<fapi::dl_csi_rs_pdu>().type = csi_rs_type::CSI_RS_NZP;
  translator.handle_dl_tti(req);

  EXPECT_EQ(translator.nof_channel_state_reports(), 1U);
  const auto msg = expect_unicast<macemu::dl_meas_ind_msg>();
  ASSERT_TRUE(msg.has_value());
  EXPECT_EQ(msg->cqi_table, 0) << "the receiving stack accepts table 1 only";
  EXPECT_EQ(msg->ri, 0) << "a single-port bandwidth part is rank one, reported zero-based";
  EXPECT_EQ(msg->pmi_x1, 0);
}

TEST_F(macemu_downlink_translator_test, an_unchanged_measurement_is_not_resent_every_occasion)
{
  // Every report becomes an RRC-bound message inside the UE, and the cell may transmit the reference every few
  // slots. One report per occasion flooded a real UE's RRC queue (observed at 3152 messages) and broke its
  // attach; a real UE's measurement process stores the value and feeds the reporting instant instead.
  registry.map_rnti(to_rnti(0x4601), test_ue_id);
  channel.add_ue(to_rnti(0x4601), emulated_ue_channel{});

  for (unsigned i = 0; i != 10; ++i) {
    fapi::dl_tti_request req;
    req.slot = slot_point{subcarrier_spacing::kHz15, 517, 7} + i;
    req.pdus.emplace_back().pdu.emplace<fapi::dl_csi_rs_pdu>().type = csi_rs_type::CSI_RS_NZP;
    translator.handle_dl_tti(req);
  }

  EXPECT_EQ(translator.nof_channel_state_reports(), 1U)
      << "ten occasions in ten slots with an unchanged channel must produce one report";
}

TEST_F(macemu_downlink_translator_test, an_unchanged_measurement_is_refreshed_after_the_keepfresh_interval)
{
  registry.map_rnti(to_rnti(0x4601), test_ue_id);
  channel.add_ue(to_rnti(0x4601), emulated_ue_channel{});

  const slot_point first{subcarrier_spacing::kHz15, 100, 0};
  fapi::dl_tti_request req;
  req.slot = first;
  req.pdus.emplace_back().pdu.emplace<fapi::dl_csi_rs_pdu>().type = csi_rs_type::CSI_RS_NZP;
  translator.handle_dl_tti(req);
  ASSERT_EQ(translator.nof_channel_state_reports(), 1U);

  // 41 slots later the keep-fresh interval (40) has passed; the same value goes out again so the UE's stored
  // measurement cannot silently age out.
  fapi::dl_tti_request later;
  later.slot = first + 41;
  later.pdus.emplace_back().pdu.emplace<fapi::dl_csi_rs_pdu>().type = csi_rs_type::CSI_RS_NZP;
  translator.handle_dl_tti(later);
  EXPECT_EQ(translator.nof_channel_state_reports(), 2U);
}

TEST_F(macemu_downlink_translator_test, a_changed_measurement_waits_for_the_reporting_period)
{
  registry.map_rnti(to_rnti(0x4601), test_ue_id);
  channel.add_ue(to_rnti(0x4601), emulated_ue_channel{.pathloss_db = 85.0F});

  const slot_point first{subcarrier_spacing::kHz15, 100, 0};
  fapi::dl_tti_request req;
  req.slot = first;
  req.pdus.emplace_back().pdu.emplace<fapi::dl_csi_rs_pdu>().type = csi_rs_type::CSI_RS_NZP;
  translator.handle_dl_tti(req);
  ASSERT_EQ(translator.nof_channel_state_reports(), 1U);

  // The UE moves, but a real UE's periodic CSI report fires at its period, not at the channel's own pace. A
  // change trigger degenerates under fading into one RRC-bound message per occasion -- observed drowning a
  // real UE's RRC queue at 140k messages -- so a change waits like everything else, and the report that does
  // go out carries the value current at that moment.
  channel.add_ue(to_rnti(0x4601), emulated_ue_channel{.pathloss_db = 130.0F});
  fapi::dl_tti_request next;
  next.slot = first + 1;
  next.pdus.emplace_back().pdu.emplace<fapi::dl_csi_rs_pdu>().type = csi_rs_type::CSI_RS_NZP;
  translator.handle_dl_tti(next);
  EXPECT_EQ(translator.nof_channel_state_reports(), 1U) << "one slot after a report, the period has not passed";

  fapi::dl_tti_request later;
  later.slot = first + meas_refresh_slots_for_test;
  later.pdus.emplace_back().pdu.emplace<fapi::dl_csi_rs_pdu>().type = csi_rs_type::CSI_RS_NZP;
  translator.handle_dl_tti(later);
  ASSERT_EQ(translator.nof_channel_state_reports(), 2U);
  const auto msg = expect_unicast<macemu::dl_meas_ind_msg>();
  ASSERT_TRUE(msg.has_value());
  // Both reports went to the same buffer; the one read here is the first. Drain to reach the fresh one.
  const auto fresh = expect_unicast<macemu::dl_meas_ind_msg>();
  ASSERT_TRUE(fresh.has_value());
  EXPECT_LT(fresh->rsrp_dbm, msg->rsrp_dbm) << "the periodic report must carry the current value, not the stored one";
}

TEST_F(macemu_downlink_translator_test, a_released_rnti_stops_being_unicast)
{
  registry.map_rnti(to_rnti(0x4601), test_ue_id);
  ASSERT_TRUE(registry.route_of(to_rnti(0x4601)).has_value());

  registry.unmap_rnti(to_rnti(0x4601));
  EXPECT_FALSE(registry.route_of(to_rnti(0x4601)).has_value());

  fapi::dl_tti_request req;
  req.slot = slot;
  req.pdus.emplace_back().pdu.emplace<fapi::dl_pdcch_pdu>(
      make_pdcch(to_rnti(0x4601), true, 0, aggregation_level::n4, 0x5, 39));
  translator.handle_dl_tti(req);

  EXPECT_TRUE(expect_broadcast<macemu::dl_dci_msg>().has_value());
}

// ---- The downlink error chain: the model decides each UE block's fate at scheduling time, withholds what ----
// ---- failed, and queues the acknowledgement the UE's feedback will later carry.                          ----

namespace {

using ocudu::odu::macemu::test::scoped_curve_dir;

constexpr unsigned chain_mcs     = 9;
constexpr unsigned chain_rb_size = 30;

/// A PDSCH carrying the scheduler's vendor context, which is what marks it as a UE grant with HARQ behind it.
fapi::dl_pdsch_pdu make_ue_pdsch(rnti_t rnti, unsigned h_id, unsigned nof_retxs)
{
  fapi::dl_pdsch_pdu pdu = make_pdsch(rnti, chain_mcs, pdsch_mcs_table::qam64, 6, chain_rb_size);
  pdu.context.emplace(to_harq_id(h_id), /* k1 */ 4, nof_retxs);
  return pdu;
}

/// Channel whose only curve makes the fate of every block a foregone conclusion: b far above the operating
/// point fails everything, far below passes everything. error_floor 0 keeps the outcome deterministic.
emulated_channel make_forced_channel(const scoped_curve_dir& dir, rnti_t rnti)
{
  emulated_channel_config cfg;
  cfg.bler_curve_dir = dir.path();
  cfg.error_floor    = 0.0F;
  auto built         = emulated_channel::create(cfg);
  report_fatal_error_if_not(built.has_value(), "could not build the forced channel");
  built->add_ue(rnti, emulated_ue_channel{});
  return std::move(built.value());
}

} // namespace

TEST_F(macemu_downlink_translator_test, a_block_the_model_fails_is_withheld_and_its_nack_queued)
{
  const rnti_t     rnti = to_rnti(0x4601);
  scoped_curve_dir dir;
  dir.add(chain_rb_size, static_cast<unsigned>(pdsch_mcs_table::qam64), chain_mcs, 8.0F, 500.0F, 1.0F);
  emulated_channel            forced = make_forced_channel(dir, rnti);
  macemu::downlink_translator failing{transport, registry, forced, test_ssb_arfcn};
  registry.map_rnti(rnti, test_ue_id);

  fapi::dl_tti_request dl_tti;
  dl_tti.slot = slot;
  dl_tti.pdus.emplace_back().pdu.emplace<fapi::dl_pdsch_pdu>(make_ue_pdsch(rnti, 0, 0));
  failing.handle_dl_tti(dl_tti);

  // The fate was decided at scheduling time, before any payload arrived.
  EXPECT_EQ(failing.nof_dl_block_errors(), 1U);
  const std::optional<bool> outcome = registry.pop_dl_outcome(rnti);
  ASSERT_TRUE(outcome.has_value()) << "the model must queue the acknowledgement the UE's feedback will carry";
  EXPECT_FALSE(*outcome) << "a failed block answers with NACK";

  // And the payload never reaches the UE: a real UE would not have decoded it either.
  const std::array<uint8_t, 4> tb{1, 2, 3, 4};
  fapi::tx_data_request        tx;
  tx.slot = slot;
  tx.pdus.emplace_back(0, 0, shared_transport_block{tb});
  failing.handle_tx_data(tx);
  EXPECT_EQ(ue.poll_unicast_once(rx_buf), 0) << "a block the channel failed must not appear on the wire";
}

TEST_F(macemu_downlink_translator_test, a_block_the_model_passes_is_delivered_and_its_ack_queued)
{
  const rnti_t     rnti = to_rnti(0x4601);
  scoped_curve_dir dir;
  dir.add(chain_rb_size, static_cast<unsigned>(pdsch_mcs_table::qam64), chain_mcs, 8.0F, -500.0F, 1.0F);
  emulated_channel            forced = make_forced_channel(dir, rnti);
  macemu::downlink_translator passing{transport, registry, forced, test_ssb_arfcn};
  registry.map_rnti(rnti, test_ue_id);

  fapi::dl_tti_request dl_tti;
  dl_tti.slot = slot;
  dl_tti.pdus.emplace_back().pdu.emplace<fapi::dl_pdsch_pdu>(make_ue_pdsch(rnti, 0, 0));
  passing.handle_dl_tti(dl_tti);

  EXPECT_EQ(passing.nof_dl_block_errors(), 0U);
  const std::optional<bool> outcome = registry.pop_dl_outcome(rnti);
  ASSERT_TRUE(outcome.has_value());
  EXPECT_TRUE(*outcome) << "a decoded block answers with ACK";

  const std::array<uint8_t, 4> tb{1, 2, 3, 4};
  fapi::tx_data_request        tx;
  tx.slot = slot;
  tx.pdus.emplace_back(0, 0, shared_transport_block{tb});
  passing.handle_tx_data(tx);
  EXPECT_TRUE(expect_unicast<macemu::dl_data_msg>().has_value()) << "a decoded block must reach the UE";
}

TEST_F(macemu_downlink_translator_test, a_retransmission_combines_with_the_failed_attempt_and_gets_through)
{
  // Chase combining is what separates HARQ from a repeated coin flip: the retransmission adds its energy to the
  // failed attempt, so a curve placed 1.5 dB above the operating point fails the first round and passes the
  // second (two attempts double the linear SNR: +3 dB).
  const rnti_t rnti = to_rnti(0x4601);

  // The operating point comes from the same budget the real channel will use; a curveless probe reads it.
  emulated_channel probe = make_channel();
  probe.add_ue(rnti, emulated_ue_channel{});
  const float op_db = probe.dl_snr_db(rnti);

  scoped_curve_dir dir;
  dir.add(chain_rb_size, static_cast<unsigned>(pdsch_mcs_table::qam64), chain_mcs, 8.0F, op_db + 1.5F, 1.0F);
  emulated_channel            forced = make_forced_channel(dir, rnti);
  macemu::downlink_translator chase{transport, registry, forced, test_ssb_arfcn};
  registry.map_rnti(rnti, test_ue_id);

  fapi::dl_tti_request first;
  first.slot = slot;
  first.pdus.emplace_back().pdu.emplace<fapi::dl_pdsch_pdu>(make_ue_pdsch(rnti, 0, /* nof_retxs */ 0));
  chase.handle_dl_tti(first);
  EXPECT_EQ(chase.nof_dl_block_errors(), 1U) << "1.5 dB short, the first attempt must fail";
  EXPECT_FALSE(registry.pop_dl_outcome(rnti).value_or(true));

  fapi::dl_tti_request second;
  second.slot = slot + 8;
  second.pdus.emplace_back().pdu.emplace<fapi::dl_pdsch_pdu>(make_ue_pdsch(rnti, 0, /* nof_retxs */ 1));
  chase.handle_dl_tti(second);
  EXPECT_EQ(chase.nof_dl_block_errors(), 1U) << "combined 1.5 dB over, the retransmission must decode";
  EXPECT_TRUE(registry.pop_dl_outcome(rnti).value_or(false));
}

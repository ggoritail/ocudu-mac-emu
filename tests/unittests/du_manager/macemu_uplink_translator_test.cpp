// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "lib/du/du_high/mac_emu/softue/macemu_uplink_translator.h"
#include "ocudu/fapi/p7/messages/crc_indication.h"
#include "ocudu/fapi/p7/messages/rach_indication.h"
#include "ocudu/fapi/p7/messages/rx_data_indication.h"
#include "ocudu/fapi/p7/messages/srs_indication.h"
#include "ocudu/fapi/p7/messages/uci_indication.h"
#include <gtest/gtest.h>

using namespace ocudu;
using namespace ocudu::odu;

namespace {

constexpr subcarrier_spacing test_scs   = subcarrier_spacing::kHz15;
constexpr uint8_t            test_ue_id = 3;
constexpr uint16_t           test_rnti  = 0x4601;
constexpr uint16_t           test_frame = 517;
constexpr uint8_t            test_slot  = 7;

/// Records every indication so a test can state what the cell should have concluded.
class recording_notifier : public fapi::p7_indications_notifier
{
public:
  std::vector<fapi::rach_indication>    rach;
  std::vector<fapi::crc_indication>     crc;
  std::vector<fapi::uci_indication>     uci;
  /// The transport block is a non-owning span over the caller's datagram, so it is copied out here.
  std::vector<std::pair<fapi::rx_data_indication, std::vector<uint8_t>>> rx_data;

  void on_rach_indication(const fapi::rach_indication& msg) override { rach.push_back(msg); }
  void on_crc_indication(const fapi::crc_indication& msg) override { crc.push_back(msg); }
  void on_uci_indication(const fapi::uci_indication& msg) override { uci.push_back(msg); }
  void on_srs_indication(const fapi::srs_indication& msg) override {}
  void on_rx_data_indication(const fapi::rx_data_indication& msg) override
  {
    rx_data.emplace_back(msg,
                         std::vector<uint8_t>(msg.pdu.transport_block.begin(), msg.pdu.transport_block.end()));
  }
};

class macemu_uplink_translator_test : public ::testing::Test
{
protected:
  macemu_uplink_translator_test()
  {
    auto built = emulated_channel::create(emulated_channel_config{});
    report_fatal_error_if_not(built.has_value(), "could not build the channel model");
    channel.emplace(std::move(built.value()));
    channel->add_ue(to_rnti(test_rnti), emulated_ue_channel{});
    translator.emplace(registry, *channel, test_scs);
    translator->connect(notifier);
  }

  /// Tells the translator the cell scheduled a transmission on this PUSCH.
  void schedule_pusch(bool     new_data          = true,
                      uint8_t  harq_id           = 0,
                      unsigned nof_prbs          = 10,
                      unsigned mcs               = 9,
                      unsigned nof_uci_harq_bits = 0,
                      unsigned nof_uci_csi_bits  = 0)
  {
    fapi::ul_tti_request     req;
    req.slot                    = slot_point{test_scs, test_frame, test_slot};
    fapi::ul_pusch_pdu& pusch   = req.pdus.emplace_back().pdu.emplace<fapi::ul_pusch_pdu>();
    pusch.rnti                  = to_rnti(test_rnti);
    pusch.mcs_index             = mcs;
    pusch.mcs_table             = pusch_mcs_table::qam64;
    pusch.resource_allocation_1.vrbs = vrb_interval{0, nof_prbs};
    fapi::ul_pusch_data& data   = pusch.pusch_data.emplace();
    data.harq_process_id        = to_harq_id(harq_id);
    data.new_data               = new_data;
    data.tb_size                = units::bytes{100};
    if (nof_uci_harq_bits > 0 or nof_uci_csi_bits > 0) {
      fapi::ul_pusch_uci& uci = pusch.pusch_uci.emplace();
      uci.harq_ack_bit        = units::bits(nof_uci_harq_bits);
      uci.csi_part1_bit       = units::bits(nof_uci_csi_bits);
    }
    translator->note_ul_tti(req);
  }

  /// Tells the translator the cell scheduled a format 0 PUCCH occasion.
  void schedule_pucch_f0(bool sr_present, unsigned nof_harq_bits)
  {
    fapi::ul_tti_request     req;
    req.slot                  = slot_point{test_scs, test_frame, test_slot};
    fapi::ul_pucch_pdu& pucch = req.pdus.emplace_back().pdu.emplace<fapi::ul_pucch_pdu>();
    pucch.rnti                = to_rnti(test_rnti);
    fapi::ul_pucch_pdu_format_0& f0 = pucch.format.emplace<fapi::ul_pucch_pdu_format_0>();
    f0.sr_present                   = sr_present;
    f0.bit_len_harq                 = units::bits(nof_harq_bits);
    translator->note_ul_tti(req);
  }

  /// Tells the translator the cell scheduled a format 2 PUCCH occasion.
  void schedule_pucch_f2(sr_nof_bits sr_bits, unsigned nof_harq_bits, unsigned nof_csi_bits)
  {
    fapi::ul_tti_request     req;
    req.slot                  = slot_point{test_scs, test_frame, test_slot};
    fapi::ul_pucch_pdu& pucch = req.pdus.emplace_back().pdu.emplace<fapi::ul_pucch_pdu>();
    pucch.rnti                = to_rnti(test_rnti);
    fapi::ul_pucch_pdu_format_2& f2 = pucch.format.emplace<fapi::ul_pucch_pdu_format_2>();
    f2.sr_bit_len                   = sr_bits;
    f2.bit_len_harq                 = units::bits(nof_harq_bits);
    f2.csi_part1_bit_length         = units::bits(nof_csi_bits);
    translator->note_ul_tti(req);
  }

  /// Builds the datagram a UE would send carrying a transport block.
  std::vector<uint8_t> make_ul_data(span<const uint8_t> tb, uint8_t harq_id = 0)
  {
    macemu::ul_data_msg msg{};
    msg.hdr        = macemu::make_hdr(macemu::msg_type::ul_data, test_ue_id, test_frame, test_slot, 0);
    msg.rnti       = test_rnti;
    msg.harq_id    = harq_id;
    msg.mcs        = 9;
    msg.rb_start   = 0;
    msg.rb_size    = 10;
    msg.tx_power   = 23;
    msg.pdu_length = static_cast<uint32_t>(tb.size());

    std::vector<uint8_t> buf(macemu::max_msg_size);
    const unsigned       len = macemu::write_with_payload(msg, tb, buf);
    buf.resize(len);
    return buf;
  }

  /// Builds the datagram a UE would send carrying PUCCH content.
  std::vector<uint8_t> make_uci(uint8_t format, uint8_t fmt0_shift, unsigned n_bit, uint64_t payload)
  {
    macemu::ul_uci_msg msg{};
    msg.hdr = macemu::make_hdr(
        macemu::msg_type::ul_uci, test_ue_id, test_frame, test_slot, sizeof(msg) - sizeof(macemu::msg_hdr));
    msg.rnti         = test_rnti;
    msg.pucch_format = format;
    msg.fmt0_mcs     = fmt0_shift;
    msg.n_bit        = static_cast<uint16_t>(n_bit);
    msg.payload      = payload;

    std::vector<uint8_t> buf(sizeof(msg));
    macemu::write(msg, buf);
    return buf;
  }

  macemu::ue_registry                      registry;
  std::optional<emulated_channel>          channel;
  recording_notifier                       notifier;
  std::optional<macemu::uplink_translator> translator;
};

} // namespace

TEST_F(macemu_uplink_translator_test, a_preamble_becomes_a_rach_indication_in_the_slot_it_was_sent)
{
  macemu::ul_prach_msg msg{};
  msg.hdr = macemu::make_hdr(
      macemu::msg_type::ul_prach, test_ue_id, test_frame, test_slot, sizeof(msg) - sizeof(macemu::msg_hdr));
  msg.preamble_index = 17;
  msg.start_symbol   = 2;
  msg.freq_index     = 1;
  msg.timing_advance = 31;
  msg.preamble_power = 170000;

  std::vector<uint8_t> buf(sizeof(msg));
  macemu::write(msg, buf);
  ASSERT_TRUE(translator->handle_datagram(buf));

  ASSERT_EQ(notifier.rach.size(), 1U);
  const fapi::rach_indication& ind = notifier.rach.front();
  EXPECT_EQ(ind.slot, (slot_point{test_scs, test_frame, test_slot}));
  EXPECT_EQ(ind.pdu.symbol_index, 2);
  EXPECT_EQ(ind.pdu.ra_index, 1);
  ASSERT_EQ(ind.pdu.preambles.size(), 1U);
  EXPECT_EQ(ind.pdu.preambles.front().preamble_index, 17);
}

TEST_F(macemu_uplink_translator_test, a_preamble_is_remembered_so_its_answer_can_be_sent_back_to_one_ue)
{
  // Several UEs share a random-access occasion and all recognise the RA-RNTI the answer is addressed to. Without
  // this, each would decode the first response and fail contention resolution against a preamble it never sent.
  macemu::ul_prach_msg msg{};
  msg.hdr = macemu::make_hdr(
      macemu::msg_type::ul_prach, test_ue_id, test_frame, test_slot, sizeof(msg) - sizeof(macemu::msg_hdr));
  msg.preamble_index = 42;

  std::vector<uint8_t> buf(sizeof(msg));
  macemu::write(msg, buf);
  ASSERT_TRUE(translator->handle_datagram(buf));

  EXPECT_EQ(registry.preamble_origin(42), std::optional<uint8_t>{test_ue_id});
  EXPECT_FALSE(registry.preamble_origin(43).has_value());
}

TEST_F(macemu_uplink_translator_test, a_granted_transport_block_is_acknowledged_and_handed_up_intact)
{
  schedule_pusch();

  const std::array<uint8_t, 6> tb{0x3f, 0x00, 0x81, 0xaa, 0xbb, 0xcc};
  ASSERT_TRUE(translator->handle_datagram(make_ul_data(tb)));

  ASSERT_EQ(notifier.crc.size(), 1U);
  EXPECT_TRUE(notifier.crc.front().pdu.tb_crc_status_ok);
  EXPECT_EQ(notifier.crc.front().pdu.rnti, to_rnti(test_rnti));
  EXPECT_EQ(notifier.crc.front().slot, (slot_point{test_scs, test_frame, test_slot}));

  ASSERT_EQ(notifier.rx_data.size(), 1U);
  EXPECT_EQ(notifier.rx_data.front().second,
            std::vector<uint8_t>(tb.begin(), tb.end()));
}

TEST_F(macemu_uplink_translator_test, a_transport_block_teaches_the_cell_which_ue_the_rnti_belongs_to)
{
  // This is the moment an RNTI and a UE are first seen together, and it is what stops the downlink broadcasting
  // to that UE from here on.
  EXPECT_FALSE(registry.route_of(to_rnti(test_rnti)).has_value());

  schedule_pusch();
  const std::array<uint8_t, 2> tb{1, 2};
  ASSERT_TRUE(translator->handle_datagram(make_ul_data(tb)));

  EXPECT_EQ(registry.route_of(to_rnti(test_rnti)), std::optional<uint8_t>{test_ue_id});
}

TEST_F(macemu_uplink_translator_test, a_transport_block_no_grant_asked_for_is_dropped_rather_than_decoded)
{
  const std::array<uint8_t, 2> tb{1, 2};
  translator->handle_datagram(make_ul_data(tb));

  EXPECT_EQ(translator->nof_ungranted_blocks(), 1U);
  EXPECT_TRUE(notifier.crc.empty()) << "reporting a decode the cell never asked for would invent a HARQ process";
  EXPECT_TRUE(notifier.rx_data.empty());
}

TEST_F(macemu_uplink_translator_test, a_grant_is_consumed_so_one_occasion_cannot_decode_two_transmissions)
{
  schedule_pusch();
  const std::array<uint8_t, 2> tb{1, 2};
  ASSERT_TRUE(translator->handle_datagram(make_ul_data(tb)));
  ASSERT_EQ(notifier.crc.size(), 1U);

  translator->handle_datagram(make_ul_data(tb));
  EXPECT_EQ(notifier.crc.size(), 1U) << "the second transmission had no occasion left to be decoded against";
  EXPECT_EQ(translator->nof_ungranted_blocks(), 1U);
}

TEST_F(macemu_uplink_translator_test, a_retransmission_is_accepted_against_its_own_grant)
{
  schedule_pusch(/* new_data */ true);
  const std::array<uint8_t, 2> tb{1, 2};
  ASSERT_TRUE(translator->handle_datagram(make_ul_data(tb)));

  schedule_pusch(/* new_data */ false);
  ASSERT_TRUE(translator->handle_datagram(make_ul_data(tb)));

  EXPECT_EQ(notifier.crc.size(), 2U);
  EXPECT_EQ(translator->nof_ungranted_blocks(), 0U);
}

TEST_F(macemu_uplink_translator_test, a_datagram_promising_more_block_than_it_carries_is_refused)
{
  schedule_pusch();

  const std::array<uint8_t, 4> tb{1, 2, 3, 4};
  std::vector<uint8_t>         datagram = make_ul_data(tb);
  datagram.pop_back();

  EXPECT_FALSE(translator->handle_datagram(datagram));
  EXPECT_TRUE(notifier.rx_data.empty()) << "a truncated block must not be reported as a successful decode";
}

TEST_F(macemu_uplink_translator_test, a_lone_format_0_transmission_on_a_request_occasion_is_a_positive_request)
{
  // Format 0 has no payload at all: the whole message is that the UE transmitted. On an occasion carrying nothing
  // but a request opportunity, that transmission is the request.
  schedule_pucch_f0(/* sr_present */ true, /* nof_harq_bits */ 0);
  ASSERT_TRUE(translator->handle_datagram(make_uci(0, /* shift */ 0, 0, 0)));

  ASSERT_EQ(notifier.uci.size(), 1U);
  const auto* pdu = std::get_if<fapi::uci_pucch_pdu_format_0_1>(&notifier.uci.front().pdu);
  ASSERT_NE(pdu, nullptr);
  ASSERT_TRUE(pdu->sr.has_value());
  EXPECT_TRUE(pdu->sr->sr_detected);
}

TEST_F(macemu_uplink_translator_test, a_format_0_request_is_recovered_from_the_cyclic_shift_the_ue_chose)
{
  // With an acknowledgement also on the occasion, the request is not a separate bit: it moves the shift. Telling
  // the two apart means inverting the shift tables, which is what a real detector does.
  schedule_pucch_f0(/* sr_present */ true, /* nof_harq_bits */ 1);
  ASSERT_TRUE(translator->handle_datagram(make_uci(0, /* shift */ 0, 0, 0)));
  ASSERT_EQ(notifier.uci.size(), 1U);
  {
    const auto* pdu = std::get_if<fapi::uci_pucch_pdu_format_0_1>(&notifier.uci.front().pdu);
    ASSERT_NE(pdu, nullptr);
    ASSERT_TRUE(pdu->sr.has_value());
    EXPECT_FALSE(pdu->sr->sr_detected) << "shift 0 is the plain acknowledgement";
    ASSERT_TRUE(pdu->harq.has_value());
    EXPECT_EQ(pdu->harq->harq_values.size(), 1U);
  }

  schedule_pucch_f0(/* sr_present */ true, /* nof_harq_bits */ 1);
  ASSERT_TRUE(translator->handle_datagram(make_uci(0, /* shift */ 3, 0, 0)));
  ASSERT_EQ(notifier.uci.size(), 2U);
  {
    const auto* pdu = std::get_if<fapi::uci_pucch_pdu_format_0_1>(&notifier.uci.back().pdu);
    ASSERT_NE(pdu, nullptr);
    ASSERT_TRUE(pdu->sr.has_value());
    EXPECT_TRUE(pdu->sr->sr_detected) << "shift 3 is the same acknowledgement with a request on top";
  }
}

TEST_F(macemu_uplink_translator_test, format_two_content_is_unpacked_in_the_order_the_occasion_defined)
{
  // The payload is one word; only what the cell scheduled says which bits are acknowledgement, which is the
  // request, and which are channel state. Getting the boundaries wrong reads a CQI out of a HARQ bit.
  constexpr unsigned harq_bits = 2;
  constexpr unsigned csi_bits  = 4;
  schedule_pucch_f2(sr_nof_bits::one, harq_bits, csi_bits);

  // The acknowledgement values come from the channel model's downlink outcomes, not the UE's bits: a PHY-less
  // UE acknowledges everything, so its bits mark positions only. Queue ACK then NACK for the model to report.
  registry.push_dl_outcome(to_rnti(test_rnti), true);
  registry.push_dl_outcome(to_rnti(test_rnti), false);

  // HARQ = 0b01 in the UE payload (position markers), SR = 1, CSI = 0b1010, transmitted as HARQ | SR | CSI from
  // the low bits up.
  const uint64_t payload = 0b1 | (0b0 << 1) | (0b1 << 2) | (0b1010ULL << 3);
  ASSERT_TRUE(translator->handle_datagram(make_uci(2, 0, harq_bits + 1 + csi_bits, payload)));

  ASSERT_EQ(notifier.uci.size(), 1U);
  const auto* pdu = std::get_if<fapi::uci_pucch_pdu_format_2_3_4>(&notifier.uci.front().pdu);
  ASSERT_NE(pdu, nullptr);

  ASSERT_TRUE(pdu->harq.has_value());
  ASSERT_EQ(pdu->harq->payload.size(), harq_bits);
  EXPECT_TRUE(pdu->harq->payload.test(0));
  EXPECT_FALSE(pdu->harq->payload.test(1));

  ASSERT_TRUE(pdu->sr.has_value());
  EXPECT_TRUE(pdu->sr->sr_payload.test(0));

  ASSERT_TRUE(pdu->csi_part1.has_value());
  ASSERT_EQ(pdu->csi_part1->payload.size(), csi_bits);
  EXPECT_FALSE(pdu->csi_part1->payload.test(0));
  EXPECT_TRUE(pdu->csi_part1->payload.test(1));
  EXPECT_FALSE(pdu->csi_part1->payload.test(2));
  EXPECT_TRUE(pdu->csi_part1->payload.test(3));
}

TEST_F(macemu_uplink_translator_test, channel_state_is_found_from_the_bits_actually_sent_not_the_bits_offered)
{
  // A UE may leave a negative request out of the transmission even when the occasion offered one. Deriving the
  // channel state's position from the scheduled lengths rather than the transmitted count shifts it by a bit.
  constexpr unsigned harq_bits = 1;
  constexpr unsigned csi_bits  = 4;
  schedule_pucch_f2(sr_nof_bits::one, harq_bits, csi_bits);

  // The UE sent HARQ + CSI only: five bits, no request.
  const uint64_t payload = 0b1 | (0b1100ULL << 1);
  ASSERT_TRUE(translator->handle_datagram(make_uci(2, 0, harq_bits + csi_bits, payload)));

  ASSERT_EQ(notifier.uci.size(), 1U);
  const auto* pdu = std::get_if<fapi::uci_pucch_pdu_format_2_3_4>(&notifier.uci.front().pdu);
  ASSERT_NE(pdu, nullptr);
  ASSERT_TRUE(pdu->csi_part1.has_value());
  ASSERT_EQ(pdu->csi_part1->payload.size(), csi_bits);
  EXPECT_FALSE(pdu->csi_part1->payload.test(0));
  EXPECT_FALSE(pdu->csi_part1->payload.test(1));
  EXPECT_TRUE(pdu->csi_part1->payload.test(2));
  EXPECT_TRUE(pdu->csi_part1->payload.test(3));
}

TEST_F(macemu_uplink_translator_test, content_on_an_occasion_the_cell_never_scheduled_is_dropped)
{
  ASSERT_FALSE(notifier.uci.size());
  translator->handle_datagram(make_uci(0, 0, 0, 0));

  EXPECT_EQ(translator->nof_unexpected_uci(), 1U);
  EXPECT_TRUE(notifier.uci.empty())
      << "without the occasion there is nothing to say how many bits are acknowledgement and where the request is";
}

TEST_F(macemu_uplink_translator_test, an_occasion_decodes_one_transmission_and_no_more)
{
  schedule_pucch_f0(true, 0);
  ASSERT_TRUE(translator->handle_datagram(make_uci(0, 0, 0, 0)));
  ASSERT_EQ(notifier.uci.size(), 1U);

  translator->handle_datagram(make_uci(0, 0, 0, 0));
  EXPECT_EQ(notifier.uci.size(), 1U);
  EXPECT_EQ(translator->nof_unexpected_uci(), 1U);
}

TEST_F(macemu_uplink_translator_test, content_multiplexed_onto_a_transmission_carries_no_pucch_to_decode)
{
  schedule_pucch_f0(true, 1);
  EXPECT_TRUE(translator->handle_datagram(make_uci(macemu::uci_on_pusch, 0, 0, 0)));
  EXPECT_TRUE(notifier.uci.empty());
  EXPECT_EQ(translator->nof_unexpected_uci(), 0U) << "there was no PUCCH occasion involved, so nothing is missing";
}

TEST_F(macemu_uplink_translator_test, a_timestamp_no_slot_could_have_is_dropped_rather_than_aborting_the_cell)
{
  // The frame and slot arrive as a uint16_t and a uint8_t, whose ranges are far wider than a slot_point accepts.
  // A peer that disagrees about the format, or a stray packet, would otherwise trip slot_point's own assertions
  // and take the cell down -- an attacker-reachable abort, from unvalidated network input.
  for (const auto& [frame, slot] : {std::pair<uint16_t, uint8_t>{1024, 0},
                                   std::pair<uint16_t, uint8_t>{65535, 0},
                                   std::pair<uint16_t, uint8_t>{0, 10},
                                   std::pair<uint16_t, uint8_t>{0, 255}}) {
    macemu::ul_prach_msg msg{};
    msg.hdr = macemu::make_hdr(
        macemu::msg_type::ul_prach, test_ue_id, frame, slot, sizeof(msg) - sizeof(macemu::msg_hdr));
    msg.preamble_index = 3;

    std::vector<uint8_t> buf(sizeof(msg));
    macemu::write(msg, buf);
    // Reported as handled: it was understood well enough to be rejected for a stated reason.
    EXPECT_TRUE(translator->handle_datagram(buf)) << "frame=" << frame << " slot=" << unsigned(slot);
  }

  EXPECT_EQ(translator->nof_unusable_timestamps(), 4U);
  EXPECT_TRUE(notifier.rach.empty()) << "none of these could name a slot, so none may reach the scheduler";
}

TEST_F(macemu_uplink_translator_test, an_occasion_the_ring_has_moved_past_cannot_be_matched_any_more)
{
  // Occasions live in the bucket for their own slot, and a bucket is cleared when the ring brings a newer slot to
  // it. Without that, an occasion a UE never transmitted on would sit there until something physically overwrote
  // it, and could still be matched -- against a transmission from a different pass through the ring entirely.
  schedule_pusch();

  // Reach the same bucket with a later slot. The ring holds 64 slots and this cell has 10 per frame, so the same
  // bucket comes round every 32 frames -- the assertion below keeps that arithmetic honest if either changes.
  fapi::ul_tti_request later;
  later.slot                       = slot_point{test_scs, test_frame + 32, test_slot};
  fapi::ul_pusch_pdu& pusch        = later.pdus.emplace_back().pdu.emplace<fapi::ul_pusch_pdu>();
  pusch.rnti                       = to_rnti(test_rnti);
  pusch.mcs_index                  = 9;
  pusch.mcs_table                  = pusch_mcs_table::qam64;
  pusch.resource_allocation_1.vrbs = vrb_interval{0, 10};
  fapi::ul_pusch_data& data        = pusch.pusch_data.emplace();
  data.harq_process_id             = to_harq_id(0);
  data.new_data                    = true;
  data.tb_size                     = units::bytes{100};
  ASSERT_EQ((later.slot.count() % 64), (slot_point{test_scs, test_frame, test_slot}.count() % 64))
      << "this test only means anything if the two slots share a bucket";
  translator->note_ul_tti(later);

  // A block for the original slot now has nothing to be decoded against.
  const std::array<uint8_t, 2> tb{1, 2};
  translator->handle_datagram(make_ul_data(tb));

  EXPECT_EQ(translator->nof_ungranted_blocks(), 1U);
  EXPECT_TRUE(notifier.crc.empty());
}

TEST(macemu_uplink_translator_channel_test, a_wire_discovered_ue_gets_the_conditions_registered_for_its_id)
{
  // The whole point of the per-UE table: two UEs arriving through the same random-access procedure must be able
  // to stand in different radio conditions, or the population is homogeneous and no scheduling policy can be told
  // apart from round-robin. The lookup key is the wire's ue_id -- the only name a UE has before it has an RNTI.
  auto built = emulated_channel::create(emulated_channel_config{});
  ASSERT_TRUE(built.has_value());
  emulated_channel    channel = std::move(built.value());
  macemu::ue_registry registry;
  recording_notifier  notifier;

  flat_map<uint8_t, emulated_ue_channel> table;
  table[1] = emulated_ue_channel{.pathloss_db = 80.0F};
  table[2] = emulated_ue_channel{.pathloss_db = 115.0F};

  macemu::uplink_translator translator{registry, channel, test_scs, emulated_ue_channel{}, &table};
  translator.connect(notifier);

  // Grant one PUSCH per UE, then let each "transmit" its Msg3 -- the moment the RNTI and the ue_id first meet.
  const auto grant = [&](uint16_t rnti, uint8_t harq) {
    fapi::ul_tti_request req;
    req.slot                         = slot_point{test_scs, test_frame, test_slot};
    fapi::ul_pusch_pdu& pusch        = req.pdus.emplace_back().pdu.emplace<fapi::ul_pusch_pdu>();
    pusch.rnti                       = to_rnti(rnti);
    pusch.mcs_index                  = 9;
    pusch.mcs_table                  = pusch_mcs_table::qam64;
    pusch.resource_allocation_1.vrbs = vrb_interval{0, 10};
    fapi::ul_pusch_data& data        = pusch.pusch_data.emplace();
    data.harq_process_id             = to_harq_id(harq);
    data.new_data                    = true;
    data.tb_size                     = units::bytes{100};
    translator.note_ul_tti(req);
  };
  const auto transmit = [&](uint8_t ue_id, uint16_t rnti, uint8_t harq) {
    macemu::ul_data_msg msg{};
    msg.hdr        = macemu::make_hdr(macemu::msg_type::ul_data, ue_id, test_frame, test_slot, 0);
    msg.rnti       = rnti;
    msg.harq_id    = harq;
    msg.rb_size    = 10;
    msg.pdu_length = 2;
    const std::array<uint8_t, 2> tb{1, 2};
    std::vector<uint8_t>         buf(macemu::max_msg_size);
    const unsigned               len = macemu::write_with_payload(msg, tb, buf);
    ASSERT_TRUE(translator.handle_datagram({buf.data(), len}));
  };

  grant(0x4601, 0);
  grant(0x4602, 1);
  transmit(1, 0x4601, 0);
  transmit(2, 0x4602, 1);

  // The link budget is pure arithmetic over the per-UE conditions, so the 35 dB of extra path loss must show up
  // as exactly that much less uplink SNR.
  const float near = channel.ul_snr_db(to_rnti(0x4601), 10);
  const float edge = channel.ul_snr_db(to_rnti(0x4602), 10);
  EXPECT_NEAR(near - edge, 35.0F, 0.01F) << "near=" << near << " edge=" << edge;
}

TEST(macemu_uplink_translator_channel_test, an_id_without_an_entry_falls_back_to_the_default)
{
  auto built = emulated_channel::create(emulated_channel_config{});
  ASSERT_TRUE(built.has_value());
  emulated_channel    channel = std::move(built.value());
  macemu::ue_registry registry;
  recording_notifier  notifier;

  flat_map<uint8_t, emulated_ue_channel> table;
  table[7] = emulated_ue_channel{.pathloss_db = 60.0F};

  macemu::uplink_translator translator{
      registry, channel, test_scs, emulated_ue_channel{.pathloss_db = 100.0F}, &table};
  translator.connect(notifier);

  fapi::ul_tti_request req;
  req.slot                         = slot_point{test_scs, test_frame, test_slot};
  fapi::ul_pusch_pdu& pusch        = req.pdus.emplace_back().pdu.emplace<fapi::ul_pusch_pdu>();
  pusch.rnti                       = to_rnti(0x4601);
  pusch.mcs_index                  = 9;
  pusch.mcs_table                  = pusch_mcs_table::qam64;
  pusch.resource_allocation_1.vrbs = vrb_interval{0, 10};
  fapi::ul_pusch_data& data        = pusch.pusch_data.emplace();
  data.harq_process_id             = to_harq_id(0);
  data.new_data                    = true;
  data.tb_size                     = units::bytes{100};
  translator.note_ul_tti(req);

  macemu::ul_data_msg msg{};
  msg.hdr        = macemu::make_hdr(macemu::msg_type::ul_data, /* ue_id without entry */ 3, test_frame, test_slot, 0);
  msg.rnti       = 0x4601;
  msg.pdu_length = 2;
  msg.rb_size    = 10;
  const std::array<uint8_t, 2> tb{1, 2};
  std::vector<uint8_t>         buf(macemu::max_msg_size);
  const unsigned               len = macemu::write_with_payload(msg, tb, buf);
  ASSERT_TRUE(translator.handle_datagram({buf.data(), len}));

  // Default is 100 dB; the table's 60 dB entry belongs to a different id and must not leak onto this UE.
  const float with_default  = channel.ul_snr_db(to_rnti(0x4601), 10);
  emulated_ue_channel probe{.pathloss_db = 100.0F};
  channel.add_ue(to_rnti(0x4bbb), probe);
  EXPECT_NEAR(with_default, channel.ul_snr_db(to_rnti(0x4bbb), 10), 0.01F);
}

TEST(macemu_uplink_translator_scs_test, the_slot_bound_follows_the_numerology_rather_than_a_fixed_number)
{
  // The number of slots in a frame doubles with each numerology, so a bound written for 15 kHz would reject
  // perfectly valid slots at 30 kHz and above. Checked against slot_point's own rule for every spacing a cell can
  // be configured with, so the two cannot drift apart.
  for (const subcarrier_spacing scs : {subcarrier_spacing::kHz15,
                                       subcarrier_spacing::kHz30,
                                       subcarrier_spacing::kHz60,
                                       subcarrier_spacing::kHz120,
                                       subcarrier_spacing::kHz240}) {
    auto built = emulated_channel::create(emulated_channel_config{});
    ASSERT_TRUE(built.has_value());
    emulated_channel                channel = std::move(built.value());
    macemu::ue_registry             registry;
    recording_notifier              notifier;
    macemu::uplink_translator       translator{registry, channel, scs};
    translator.connect(notifier);

    const unsigned last_slot = get_nof_slots_per_subframe(scs) * NOF_SUBFRAMES_PER_FRAME - 1;

    auto send_preamble = [&](uint16_t frame, uint8_t slot) {
      macemu::ul_prach_msg msg{};
      msg.hdr = macemu::make_hdr(
          macemu::msg_type::ul_prach, 0, frame, slot, sizeof(msg) - sizeof(macemu::msg_hdr));
      msg.preamble_index = 1;
      std::vector<uint8_t> buf(sizeof(msg));
      macemu::write(msg, buf);
      return translator.handle_datagram(buf);
    };

    send_preamble(1023, static_cast<uint8_t>(last_slot));
    EXPECT_EQ(translator.nof_unusable_timestamps(), 0U)
        << "the last slot of the last frame is valid at scs=" << to_string(scs);
    send_preamble(1023, static_cast<uint8_t>(last_slot + 1));
    EXPECT_EQ(translator.nof_unusable_timestamps(), 1U) << "one past it is not, at scs=" << to_string(scs);
  }
}

TEST_F(macemu_uplink_translator_test, a_message_this_half_does_not_handle_is_reported_as_unhandled)
{
  macemu::msg_hdr hdr = macemu::make_hdr(macemu::msg_type::ul_srs, test_ue_id, test_frame, test_slot, 0);
  std::vector<uint8_t> buf(sizeof(hdr));
  std::memcpy(buf.data(), &hdr, sizeof(hdr));
  EXPECT_FALSE(translator->handle_datagram(buf));
}

// ---- The downlink error chain, feedback half: every HARQ bit the cell reads comes from the channel model's ----
// ---- queued outcomes, because a UE with no PHY decodes everything and its own bits carry no information.  ----

TEST_F(macemu_uplink_translator_test, short_format_acknowledgements_come_from_the_models_outcomes)
{
  // The model failed a downlink block; the UE's feedback occasion must carry that NACK whatever the UE sent.
  registry.push_dl_outcome(to_rnti(test_rnti), false);

  schedule_pucch_f0(/* sr_present */ false, /* nof_harq_bits */ 1);
  ASSERT_TRUE(translator->handle_datagram(make_uci(0, /* shift: the UE says ACK */ 0, 0, 0)));

  ASSERT_EQ(notifier.uci.size(), 1U);
  const auto* pdu = std::get_if<fapi::uci_pucch_pdu_format_0_1>(&notifier.uci.front().pdu);
  ASSERT_NE(pdu, nullptr);
  ASSERT_TRUE(pdu->harq.has_value());
  ASSERT_EQ(pdu->harq->harq_values.size(), 1U);
  EXPECT_EQ(pdu->harq->harq_values.front(), uci_pucch_f0_or_f1_harq_values::nack)
      << "the scheduler must see the model's NACK, or the failed block is never retransmitted";
  EXPECT_EQ(translator->nof_harq_underruns(), 0U);
}

TEST_F(macemu_uplink_translator_test, feedback_with_no_queued_outcome_defaults_to_ack_and_is_counted)
{
  // Nothing queued: the occasion answers something the model never judged (a lost datagram, a restart). ACK is
  // the do-no-harm default -- a spurious NACK would trigger retransmissions of blocks that were delivered --
  // and the counter is what makes the drift visible instead of silent.
  schedule_pucch_f0(/* sr_present */ false, /* nof_harq_bits */ 1);
  ASSERT_TRUE(translator->handle_datagram(make_uci(0, 0, 0, 0)));

  ASSERT_EQ(notifier.uci.size(), 1U);
  const auto* pdu = std::get_if<fapi::uci_pucch_pdu_format_0_1>(&notifier.uci.front().pdu);
  ASSERT_NE(pdu, nullptr);
  ASSERT_TRUE(pdu->harq.has_value());
  EXPECT_EQ(pdu->harq->harq_values.front(), uci_pucch_f0_or_f1_harq_values::ack);
  EXPECT_EQ(translator->nof_harq_underruns(), 1U);
}

TEST_F(macemu_uplink_translator_test, harq_multiplexed_on_pusch_is_reported_from_the_models_outcomes)
{
  // UCI multiplexed onto a PUSCH has no PUCCH occasion behind it: if nothing reports it, the scheduler waits out
  // its timeout for every one of these bits and DL HARQ stalls whenever UL data and DL feedback share a slot.
  registry.push_dl_outcome(to_rnti(test_rnti), false);
  schedule_pusch(/* new_data */ true, 0, 10, 9, /* nof_uci_harq_bits */ 1, /* nof_uci_csi_bits */ 4);

  const std::array<uint8_t, 8> tb{1, 2, 3, 4, 5, 6, 7, 8};
  ASSERT_TRUE(translator->handle_datagram(make_ul_data(tb)));

  // The transport block itself still arrives, with its CRC.
  ASSERT_EQ(notifier.crc.size(), 1U);
  ASSERT_EQ(notifier.rx_data.size(), 1U);

  ASSERT_EQ(notifier.uci.size(), 1U) << "the multiplexed UCI must be reported alongside the data";
  const auto* pdu = std::get_if<fapi::uci_pusch_pdu>(&notifier.uci.front().pdu);
  ASSERT_NE(pdu, nullptr);
  ASSERT_TRUE(pdu->harq.has_value());
  ASSERT_EQ(pdu->harq->payload.size(), 1U);
  EXPECT_FALSE(pdu->harq->payload.test(0)) << "the model's NACK, not the blanket ACK a PHY-less UE would give";
  ASSERT_TRUE(pdu->csi_part1.has_value());
  EXPECT_EQ(pdu->csi_part1->payload.size(), 4U);
}

TEST_F(macemu_uplink_translator_test, a_pusch_without_multiplexed_uci_reports_none)
{
  schedule_pusch();
  const std::array<uint8_t, 8> tb{1, 2, 3, 4, 5, 6, 7, 8};
  ASSERT_TRUE(translator->handle_datagram(make_ul_data(tb)));
  EXPECT_TRUE(notifier.uci.empty()) << "inventing UCI the cell never scheduled would confuse the scheduler";
}

TEST_F(macemu_uplink_translator_test, a_missed_pucch_reports_dtx_and_consumes_the_queued_outcomes)
{
  // A receiver whose delay window is narrower than one tap misses every fading UE's PUCCH: deterministic DTX.
  {
    emulated_channel_config cfg;
    cfg.pucch_dtx_window_ns = 1e-3F;
    auto built              = emulated_channel::create(cfg);
    report_fatal_error_if_not(built.has_value(), "could not build the channel");
    channel.emplace(std::move(built.value()));
    emulated_ue_channel conditions{};
    conditions.fading =
        fading_spec{.profile = tdl_profile::tdl_c, .delay_spread_ns = 300.0F, .doppler_hz = 0.0F};
    channel->add_ue(to_rnti(test_rnti), conditions);
    translator.emplace(registry, *channel, test_scs);
    translator->connect(notifier);
  }

  registry.push_dl_outcome(to_rnti(test_rnti), false);
  schedule_pucch_f0(/* sr_present */ true, /* nof_harq_bits */ 1);
  ASSERT_TRUE(translator->handle_datagram(make_uci(0, 0, 0, 0)));

  EXPECT_EQ(translator->nof_pucch_dtxs(), 1U);
  ASSERT_EQ(notifier.uci.size(), 1U);
  const auto* pdu = std::get_if<fapi::uci_pucch_pdu_format_0_1>(&notifier.uci.front().pdu);
  ASSERT_NE(pdu, nullptr);
  ASSERT_TRUE(pdu->harq.has_value());
  EXPECT_EQ(pdu->harq->harq_values.front(), uci_pucch_f0_or_f1_harq_values::dtx)
      << "the cell must see what a real receiver reports of an occasion it could not detect";
  ASSERT_TRUE(pdu->sr.has_value());
  EXPECT_FALSE(pdu->sr->sr_detected) << "a request on a missed occasion was never heard";

  // The feedback opportunity is gone; keeping its outcome queued would shift every later occasion by one bit.
  EXPECT_FALSE(registry.pop_dl_outcome(to_rnti(test_rnti)).has_value());
}

// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "lib/du/du_high/mac_emu/softue/macemu_softue_phy.h"
#include "tests/test_doubles/du/macemu_wire_peer.h"
#include "ocudu/fapi/p7/messages/crc_indication.h"
#include "ocudu/fapi/p7/messages/rach_indication.h"
#include "ocudu/fapi/p7/messages/rx_data_indication.h"
#include "ocudu/fapi/p7/messages/slot_indication.h"
#include "ocudu/fapi/p7/messages/srs_indication.h"
#include "ocudu/fapi/p7/messages/uci_indication.h"
#include <gtest/gtest.h>

using namespace ocudu;
using namespace ocudu::odu;
using ocudu::odu::macemu::test::fake_ue_socket;

namespace {

/// rief A block of its own, 400 ports wide -- enough for the 2 + 2*128 a full cell would use.
///
/// Deliberately below 32768. The kernel's ephemeral range on Linux starts there, so a block inside it can be
/// handed to any outbound socket on the host at any moment: the bind then either fails or, worse, loses the race
/// and the datagrams go somewhere else. ctest also holds a RESOURCE_LOCK per binary, because
/// gtest_discover_tests runs each case as its own process and they would otherwise contend for this same block.
constexpr uint16_t test_port_base = 21800;
constexpr uint8_t  test_ue_id     = 0;
constexpr uint16_t test_rnti      = 0x4601;
constexpr uint32_t test_ssb_arfcn = 641280;

/// Records what reached the cell, and in which order relative to the slot boundary.
class recording_notifier : public fapi::p7_indications_notifier, public fapi::p7_slot_indication_notifier
{
public:
  /// Every event in arrival order, so an ordering claim can be checked rather than assumed.
  enum class event { rach, crc, rx_data, uci, slot };
  std::vector<event> order;

  std::vector<fapi::rach_indication> rach;
  std::vector<fapi::crc_indication>  crc;
  std::vector<std::vector<uint8_t>>  rx_blocks;

  void on_rach_indication(const fapi::rach_indication& msg) override
  {
    rach.push_back(msg);
    order.push_back(event::rach);
  }
  void on_crc_indication(const fapi::crc_indication& msg) override
  {
    crc.push_back(msg);
    order.push_back(event::crc);
  }
  void on_rx_data_indication(const fapi::rx_data_indication& msg) override
  {
    rx_blocks.emplace_back(msg.pdu.transport_block.begin(), msg.pdu.transport_block.end());
    order.push_back(event::rx_data);
  }
  void on_uci_indication(const fapi::uci_indication& msg) override { order.push_back(event::uci); }
  void on_srs_indication(const fapi::srs_indication& msg) override {}
  void on_slot_indication(const fapi::slot_indication& msg) override { order.push_back(event::slot); }
};

class macemu_softue_phy_test : public ::testing::Test
{
protected:
  macemu_softue_phy_test()
  {
    macemu_softue_phy_config cfg;
    cfg.scs                    = subcarrier_spacing::kHz15;
    cfg.ssb_arfcn              = test_ssb_arfcn;
    cfg.port_base              = test_port_base;
    cfg.drives_slot_indication = true;
    phy.emplace(cfg);
  }

  void SetUp() override
  {
    if (not phy->start()) {
      GTEST_SKIP() << "could not bind the cell's port; another emulator may be running on this host";
    }
    if (not ue.open()) {
      GTEST_SKIP() << "could not bind the UE's ports or join the broadcast group";
    }
    phy->connect(notifier, notifier);
    phy->add_ue(to_rnti(test_rnti), test_ue_id, emulated_ue_channel{});
  }

  /// Tells the cell it granted this uplink transmission, which is what any block arriving is decoded against.
  void grant_pusch(uint8_t harq_id = 0)
  {
    fapi::ul_tti_request req;
    req.slot                         = slot;
    fapi::ul_pusch_pdu& pusch        = req.pdus.emplace_back().pdu.emplace<fapi::ul_pusch_pdu>();
    pusch.rnti                       = to_rnti(test_rnti);
    pusch.mcs_index                  = 9;
    pusch.mcs_table                  = pusch_mcs_table::qam64;
    pusch.resource_allocation_1.vrbs = vrb_interval{0, 10};
    fapi::ul_pusch_data& data        = pusch.pusch_data.emplace();
    data.harq_process_id             = to_harq_id(harq_id);
    data.new_data                    = true;
    data.tb_size                     = units::bytes{100};
    phy->send_ul_tti_request(req);
  }

  /// Builds and sends, from the UE's own socket, a transport block on the granted transmission.
  void peer_sends_block(span<const uint8_t> tb, uint8_t harq_id = 0)
  {
    macemu::ul_data_msg msg{};
    msg.hdr = macemu::make_hdr(macemu::msg_type::ul_data, test_ue_id, slot.sfn(), slot.slot_index(), 0);
    msg.rnti       = test_rnti;
    msg.harq_id    = harq_id;
    msg.mcs        = 9;
    msg.rb_size    = 10;
    msg.tx_power   = 23;
    msg.pdu_length = static_cast<uint32_t>(tb.size());

    std::vector<uint8_t> buf(macemu::max_msg_size);
    const unsigned       len = macemu::write_with_payload(msg, tb, buf);
    ASSERT_TRUE(ue.send_to_cell({buf.data(), len}));
  }

  /// Drives slots until the cell has taken the peer's datagram off the socket, or gives up.
  void run_slots_until(const std::function<bool()>& done, unsigned max_slots = 200)
  {
    for (unsigned i = 0; i != max_slots and not done(); ++i) {
      phy->on_slot(slot);
      std::this_thread::sleep_for(std::chrono::milliseconds{1});
    }
  }

  recording_notifier                 notifier;
  std::optional<macemu_softue_phy>   phy;
  fake_ue_socket                     ue{test_ue_id, test_port_base};

  std::array<uint8_t, macemu::max_msg_size> rx_buf{};

  const slot_point slot{subcarrier_spacing::kHz15, 517, 7};
};

} // namespace

TEST_F(macemu_softue_phy_test, a_downlink_request_reaches_the_peer_over_the_socket)
{
  fapi::dl_tti_request req;
  req.slot              = slot;
  fapi::dl_ssb_pdu& ssb = req.pdus.emplace_back().pdu.emplace<fapi::dl_ssb_pdu>();
  ssb.phys_cell_id      = 1;
  ssb.bch_payload       = 0x8134916;

  phy->send_dl_tti_request(req);

  const int n = ue.recv_broadcast(rx_buf);
  ASSERT_GT(n, 0);
  const auto msg = macemu::parse<macemu::dl_ssb_msg>({rx_buf.data(), static_cast<size_t>(n)});
  ASSERT_TRUE(msg.has_value());
  // The wire's MIB is little-endian bytes; OCUDU's field is MSB-first, and the translator swaps deliberately
  // (a real OAI UE decodes garbage otherwise). 0x134916 -> 0x164913; bits above 23 are not MIB and are masked.
  EXPECT_EQ(msg->bch_payload, 0x164913U);
  EXPECT_EQ(msg->arfcn_ssb, test_ssb_arfcn) << "the UE's RRC derives keys from this, so it must be the cell's own";
}

TEST_F(macemu_softue_phy_test, the_slot_is_announced_to_the_ues_only_once_its_downlink_has_gone_out)
{
  // The tick is sent from on_last_message, which FAPI calls once every downlink request for the slot has been
  // sent. A UE woken by it therefore finds the slot's DCIs and transport blocks already in its buffer. Waking it
  // from on_slot instead -- before the SLOT.indication that makes the MAC produce any of them -- costs it a slot,
  // which the reference implementation warns is exactly what random access does not tolerate.
  phy->on_slot(slot);
  // A bounded wait that expects nothing throughout, rather than one poll. A single non-blocking read would pass
  // whether the tick was absent or merely not delivered yet, which would let a regression that put the tick back
  // in on_slot slip through.
  for (unsigned attempt = 0; attempt != 50; ++attempt) {
    ASSERT_EQ(ue.recv_broadcast_once(rx_buf), 0) << "nothing may be announced before the slot's downlink is out";
    std::this_thread::sleep_for(std::chrono::milliseconds{1});
  }

  phy->on_last_message(slot);

  const int n = ue.recv_broadcast(rx_buf);
  ASSERT_EQ(n, static_cast<int>(sizeof(macemu::msg_hdr)))
      << "the tick is a header and nothing else -- the frame and slot it carries are the whole message";

  const auto hdr = macemu::peek_hdr({rx_buf.data(), static_cast<size_t>(n)});
  ASSERT_TRUE(hdr.has_value());
  EXPECT_EQ(hdr->type, static_cast<uint8_t>(macemu::msg_type::slot_tick));
  EXPECT_EQ(hdr->ue_id, macemu::ue_id_broadcast) << "one send has to reach every UE, or ticking costs O(UEs)";
  EXPECT_EQ(hdr->frame, 517);
  EXPECT_EQ(hdr->slot, 7);
}

TEST_F(macemu_softue_phy_test, a_preamble_from_a_peer_becomes_a_random_access_indication)
{
  macemu::ul_prach_msg msg{};
  msg.hdr = macemu::make_hdr(
      macemu::msg_type::ul_prach, test_ue_id, slot.sfn(), slot.slot_index(), sizeof(msg) - sizeof(macemu::msg_hdr));
  msg.preamble_index = 17;
  msg.start_symbol   = 2;
  msg.freq_index     = 1;

  std::vector<uint8_t> buf(sizeof(msg));
  macemu::write(msg, buf);
  ASSERT_TRUE(ue.send_to_cell(buf));

  run_slots_until([this]() { return not notifier.rach.empty(); });

  ASSERT_EQ(notifier.rach.size(), 1U);
  ASSERT_EQ(notifier.rach.front().pdu.preambles.size(), 1U);
  EXPECT_EQ(notifier.rach.front().pdu.preambles.front().preamble_index, 17);
  EXPECT_EQ(notifier.rach.front().slot, slot);
}

TEST_F(macemu_softue_phy_test, a_granted_transport_block_is_acknowledged_and_handed_up_intact)
{
  grant_pusch();

  const std::array<uint8_t, 5> tb{0x3f, 0x00, 0x81, 0xaa, 0xbb};
  peer_sends_block(tb);

  run_slots_until([this]() { return not notifier.rx_blocks.empty(); });

  ASSERT_EQ(notifier.crc.size(), 1U);
  EXPECT_TRUE(notifier.crc.front().pdu.tb_crc_status_ok);
  ASSERT_EQ(notifier.rx_blocks.size(), 1U);
  EXPECT_EQ(notifier.rx_blocks.front(), std::vector<uint8_t>(tb.begin(), tb.end()));
}

TEST_F(macemu_softue_phy_test, feedback_reaches_the_cell_before_the_slot_it_would_be_scheduled_against)
{
  // The whole point of draining first: a scheduler that sees this slot's acknowledgements only after being told
  // the slot began has already made its decisions without them.
  grant_pusch();
  const std::array<uint8_t, 2> tb{1, 2};
  peer_sends_block(tb);

  run_slots_until([this]() { return not notifier.rx_blocks.empty(); });
  ASSERT_FALSE(notifier.rx_blocks.empty());

  const auto first_crc = std::find(notifier.order.begin(), notifier.order.end(), recording_notifier::event::crc);
  ASSERT_NE(first_crc, notifier.order.end());
  const auto slot_after_crc = std::find(first_crc, notifier.order.end(), recording_notifier::event::slot);
  ASSERT_NE(slot_after_crc, notifier.order.end())
      << "the acknowledgement must be followed by a slot indication in the same call";
}

TEST_F(macemu_softue_phy_test, a_datagram_too_short_to_be_a_message_is_counted_and_does_not_end_the_drain)
{
  // Two datagrams, the bad one first. If a runt ended the drain the good one would sit on the socket until the
  // next slot, which is feedback reported a slot late -- silently, since only the counter would show it.
  const std::array<uint8_t, 4> runt{1, 2, 3, 4};
  ASSERT_TRUE(ue.send_to_cell(runt));

  macemu::ul_prach_msg msg{};
  msg.hdr = macemu::make_hdr(
      macemu::msg_type::ul_prach, test_ue_id, slot.sfn(), slot.slot_index(), sizeof(msg) - sizeof(macemu::msg_hdr));
  msg.preamble_index = 21;
  std::vector<uint8_t> buf(sizeof(msg));
  macemu::write(msg, buf);
  ASSERT_TRUE(ue.send_to_cell(buf));

  run_slots_until([this]() { return not notifier.rach.empty(); });

  ASSERT_EQ(notifier.rach.size(), 1U) << "the preamble was lost behind the runt";
  EXPECT_EQ(notifier.rach.front().pdu.preambles.front().preamble_index, 21);
  EXPECT_EQ(phy->nof_malformed_datagrams(), 1U);
}

TEST_F(macemu_softue_phy_test, a_datagram_no_half_of_the_link_understands_is_counted_rather_than_ignored)
{
  // Sounding is not modelled. Counting it makes an unimplemented message visible instead of silently absent.
  const macemu::msg_hdr hdr =
      macemu::make_hdr(macemu::msg_type::ul_srs, test_ue_id, slot.sfn(), slot.slot_index(), 0);
  std::vector<uint8_t> buf(sizeof(hdr));
  std::memcpy(buf.data(), &hdr, sizeof(hdr));
  ASSERT_TRUE(ue.send_to_cell(buf));

  run_slots_until([this]() { return phy->nof_unhandled_datagrams() > 0; });
  EXPECT_EQ(phy->nof_unhandled_datagrams(), 1U);
}

TEST_F(macemu_softue_phy_test, an_uplink_grant_is_recorded_rather_than_sent_to_the_ues)
{
  // The UE learns its grant from the DCI, as it would over the air. The uplink request is the cell's own record of
  // what it expects, so nothing should go out on the wire for it.
  grant_pusch();
  EXPECT_EQ(ue.poll_unicast_once(rx_buf), 0);
  EXPECT_EQ(ue.recv_broadcast_once(rx_buf), 0);
}

// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "tests/test_doubles/du/macemu_wire_peer.h"
#include <arpa/inet.h>
#include <fcntl.h>
#include <gtest/gtest.h>
#include <chrono>
#include <thread>
#include <unistd.h>

using namespace ocudu;
using namespace ocudu::odu;
using ocudu::odu::macemu::test::fake_ue_socket;

/// rief A block of its own, 400 ports wide -- enough for the 2 + 2*128 a full cell would use.
///
/// Deliberately below 32768. The kernel's ephemeral range on Linux starts there, so a block inside it can be
/// handed to any outbound socket on the host at any moment: the bind then either fails or, worse, loses the race
/// and the datagrams go somewhere else. ctest also holds a RESOURCE_LOCK per binary, because
/// gtest_discover_tests runs each case as its own process and they would otherwise contend for this same block.
constexpr uint16_t test_port_base = 21000;

namespace {

class macemu_transport_test : public ::testing::Test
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

  macemu::gnb_transport transport;
  fake_ue_socket        ue{0, test_port_base};

  std::array<uint8_t, macemu::max_msg_size> rx_buf{};
};

} // namespace

TEST_F(macemu_transport_test, a_downlink_message_reaches_the_addressed_ue)
{
  macemu::dl_dci_msg msg{};
  msg.hdr  = macemu::make_hdr(macemu::msg_type::dl_dci, 0, 100, 3, sizeof(msg) - sizeof(macemu::msg_hdr));
  msg.rnti = 0x4601;
  msg.payload_size_bits = 39;

  std::array<uint8_t, macemu::max_msg_size> tx_buf{};
  const unsigned                            len = macemu::write(msg, tx_buf);
  ASSERT_TRUE(transport.send(0, {tx_buf.data(), len}));

  const int received = ue.recv_unicast(rx_buf);
  ASSERT_EQ(received, static_cast<int>(len));

  const auto parsed = macemu::parse<macemu::dl_dci_msg>({rx_buf.data(), static_cast<size_t>(received)});
  ASSERT_TRUE(parsed.has_value());
  EXPECT_EQ(parsed->rnti, 0x4601);
  EXPECT_EQ(parsed->hdr.frame, 100);
  EXPECT_EQ(parsed->hdr.slot, 3);
}

TEST_F(macemu_transport_test, a_broadcast_reaches_a_ue_over_the_group_rather_than_its_own_port)
{
  // The point of the group is that an SSB costs one send however many UEs are attached. Checking that it does not
  // also arrive on the unicast port is what distinguishes a real broadcast from a fan-out loop.
  macemu::dl_ssb_msg msg{};
  msg.hdr = macemu::make_hdr(
      macemu::msg_type::dl_ssb, macemu::ue_id_broadcast, 8, 0, sizeof(msg) - sizeof(macemu::msg_hdr));
  msg.cell_id     = 1;
  msg.bch_payload = 0x8134916;

  std::array<uint8_t, macemu::max_msg_size> tx_buf{};
  const unsigned                            len = macemu::write(msg, tx_buf);
  ASSERT_TRUE(transport.send(macemu::ue_id_broadcast, {tx_buf.data(), len}));

  const int received = ue.recv_broadcast(rx_buf);
  ASSERT_EQ(received, static_cast<int>(len));
  const auto parsed = macemu::parse<macemu::dl_ssb_msg>({rx_buf.data(), static_cast<size_t>(received)});
  ASSERT_TRUE(parsed.has_value());
  EXPECT_EQ(parsed->bch_payload, 0x8134916U);

  std::array<uint8_t, macemu::max_msg_size> unicast_buf{};
  EXPECT_EQ(ue.poll_unicast_once(unicast_buf), 0)
      << "the broadcast must not also have been unicast; that would be a fan-out loop wearing a group address";
}

TEST_F(macemu_transport_test, an_uplink_message_from_a_ue_reaches_the_cell)
{
  macemu::ul_prach_msg msg{};
  msg.hdr = macemu::make_hdr(macemu::msg_type::ul_prach, 0, 42, 1, sizeof(msg) - sizeof(macemu::msg_hdr));
  msg.preamble_index = 17;
  msg.timing_advance = 31;

  std::array<uint8_t, macemu::max_msg_size> tx_buf{};
  const unsigned                            len = macemu::write(msg, tx_buf);
  ASSERT_TRUE(ue.send_to_cell({tx_buf.data(), len}));

  macemu::gnb_transport::received got{};
  for (unsigned attempt = 0; attempt != 200 and got.result != macemu::gnb_transport::read_result::message;
       ++attempt) {
    got = transport.receive(rx_buf);
    if (got.result != macemu::gnb_transport::read_result::message) {
      std::this_thread::sleep_for(std::chrono::milliseconds{1});
    }
  }
  ASSERT_EQ(got.result, macemu::gnb_transport::read_result::message);
  ASSERT_EQ(got.data.size(), len);

  const auto parsed = macemu::parse<macemu::ul_prach_msg>(got.data);
  ASSERT_TRUE(parsed.has_value());
  EXPECT_EQ(parsed->preamble_index, 17);
  EXPECT_EQ(parsed->timing_advance, 31);
}

TEST_F(macemu_transport_test, a_slot_with_nothing_waiting_costs_a_single_failed_read)
{
  // The cell drains this socket on every slot, so the empty case is by far the common one and must not be an error.
  EXPECT_EQ(transport.receive(rx_buf).result, macemu::gnb_transport::read_result::empty);
  EXPECT_EQ(transport.nof_malformed(), 0U);
}

TEST_F(macemu_transport_test, a_datagram_too_short_to_hold_a_header_is_reported_as_malformed_not_as_empty)
{
  // The distinction is what lets a caller keep draining. Reported as empty, one runt would look like a drained
  // socket and leave the rest of the slot's burst queued until the next slot.
  const std::array<uint8_t, 4> runt{1, 2, 3, 4};
  ASSERT_TRUE(ue.send_to_cell(runt));

  macemu::gnb_transport::received got{};
  for (unsigned attempt = 0; attempt != 200 and transport.nof_malformed() == 0; ++attempt) {
    got = transport.receive(rx_buf);
    EXPECT_TRUE(got.data.empty()) << "a runt must never be handed on as a message";
    std::this_thread::sleep_for(std::chrono::milliseconds{1});
  }
  EXPECT_EQ(transport.nof_malformed(), 1U);
  EXPECT_EQ(got.result, macemu::gnb_transport::read_result::malformed);
}

TEST_F(macemu_transport_test, a_runt_does_not_hide_the_messages_queued_behind_it)
{
  // The regression the tri-state exists for: a caller draining until empty must still see the good datagram.
  const std::array<uint8_t, 4> runt{1, 2, 3, 4};
  ASSERT_TRUE(ue.send_to_cell(runt));

  macemu::ul_prach_msg msg{};
  msg.hdr = macemu::make_hdr(macemu::msg_type::ul_prach, 0, 42, 1, sizeof(msg) - sizeof(macemu::msg_hdr));
  msg.preamble_index = 9;
  std::array<uint8_t, macemu::max_msg_size> tx_buf{};
  const unsigned                            len = macemu::write(msg, tx_buf);
  ASSERT_TRUE(ue.send_to_cell({tx_buf.data(), len}));

  bool saw_message = false;
  for (unsigned attempt = 0; attempt != 400 and not saw_message; ++attempt) {
    const auto got = transport.receive(rx_buf);
    if (got.result == macemu::gnb_transport::read_result::message) {
      const auto parsed = macemu::parse<macemu::ul_prach_msg>(got.data);
      saw_message       = parsed.has_value() and parsed->preamble_index == 9;
    } else if (got.result == macemu::gnb_transport::read_result::empty) {
      std::this_thread::sleep_for(std::chrono::milliseconds{1});
    }
  }
  EXPECT_TRUE(saw_message) << "the good datagram was lost behind the runt";
  EXPECT_EQ(transport.nof_malformed(), 1U);
}

TEST_F(macemu_transport_test, an_unaddressable_ue_is_refused_rather_than_sent_somewhere_else)
{
  const std::array<uint8_t, 8> datagram{};
  EXPECT_FALSE(transport.send(macemu::max_ues, datagram));
  EXPECT_FALSE(transport.send(200, datagram));
}

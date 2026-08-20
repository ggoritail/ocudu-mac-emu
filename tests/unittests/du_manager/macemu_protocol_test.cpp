// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "lib/du/du_high/mac_emu/softue/macemu_protocol.h"
#include <gtest/gtest.h>

using namespace ocudu;
using namespace ocudu::odu;

namespace {

/// \brief Datagrams produced by MAC-Gyver's own structs, for the field values each test below sets.
///
/// These are not a transcription of the reference headers -- they are the bytes its structs actually put on the
/// wire, captured by compiling against `openair2/MAC_EMULATOR/macemu_common.h` and dumping the result. Comparing
/// against them is the only check that catches a layout mistake this side would otherwise describe to itself
/// consistently and get wrong on the wire.
///
/// Regenerate with a program that fills the reference struct with the same values and hexdumps it.
const uint8_t golden_dl_dci[] = {0x01, 0x03, 0x05, 0x02, 0x07, 0x00, 0x18, 0x00, 0x01, 0x46, 0x27,
                                 0xa0, 0xa1, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7, 0x0c, 0x00, 0x04,
                                 0x00, 0x01, 0x02, 0x00, 0x00, 0x00, 0x19, 0x00, 0x01, 0x01};

const uint8_t golden_dl_data[] = {0x02, 0x01, 0xff, 0x03, 0x13, 0x00, 0x13, 0x00, 0x02, 0x46, 0x02, 0x00, 0x05, 0x00,
                                  0x00, 0x00, 0x09, 0x01, 0x06, 0x00, 0x1e, 0x00, 0xde, 0xad, 0xbe, 0xef, 0x42};

const uint8_t golden_ul_prach[] = {0x03, 0x05, 0x2a, 0x00, 0x01, 0x00, 0x09, 0x00, 0x11,
                                   0x02, 0x01, 0x1f, 0x00, 0x10, 0x98, 0x02, 0x00};

const uint8_t golden_ul_data[] = {0x04, 0x02, 0x2c, 0x01, 0x0b, 0x00, 0x13, 0x00, 0x03, 0x46, 0x06, 0x0f, 0x0a, 0x00,
                                  0x28, 0x00, 0xf9, 0xff, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x3f, 0x00, 0x81};

const uint8_t golden_ul_uci[] = {0x05, 0x04, 0x78, 0x03, 0x03, 0x00, 0x0e, 0x00, 0x04, 0x46, 0x02,
                                 0x09, 0x0b, 0x00, 0xa3, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

const uint8_t golden_dl_meas_ind[] = {0x09, 0x00, 0x40, 0x00, 0x00, 0x00, 0x08, 0x00,
                                      0x0b, 0x00, 0xa1, 0xff, 0x00, 0x00, 0x00, 0x00};

const uint8_t golden_dl_ssb[] = {0x00, 0xff, 0x08, 0x00, 0x00, 0x00, 0x0f, 0x00, 0x01, 0x00, 0x00, 0x02,
                                 0x00, 0xf2, 0xff, 0x16, 0x49, 0x13, 0x08, 0x00, 0xc9, 0x09, 0x00};

/// Reports the first differing byte rather than "the arrays differ", which is useless for a layout bug.
::testing::AssertionResult bytes_match(span<const uint8_t> produced, span<const uint8_t> expected)
{
  if (produced.size() != expected.size()) {
    return ::testing::AssertionFailure() << "length " << produced.size() << ", reference has " << expected.size();
  }
  for (unsigned i = 0, sz = produced.size(); i != sz; ++i) {
    if (produced[i] != expected[i]) {
      return ::testing::AssertionFailure()
             << "byte " << i << " is " << fmt::format("{:#04x}", produced[i]) << ", reference has "
             << fmt::format("{:#04x}", expected[i]);
    }
  }
  return ::testing::AssertionSuccess();
}

} // namespace

TEST(macemu_protocol_test, a_downlink_dci_is_byte_identical_to_the_reference)
{
  macemu::dl_dci_msg msg{};
  msg.hdr               = macemu::make_hdr(macemu::msg_type::dl_dci, 3, 517, 7, sizeof(msg) - sizeof(macemu::msg_hdr));
  msg.rnti              = 0x4601;
  msg.payload_size_bits = 39;
  for (unsigned i = 0; i != msg.payload.size(); ++i) {
    msg.payload[i] = static_cast<uint8_t>(0xA0 + i);
  }
  msg.n_cce             = 12;
  msg.aggregation_level = 4;
  msg.coreset_type      = 1;
  msg.ss_type           = 2;
  msg.cset_start        = 25;
  msg.is_ul             = 1;
  msg.dci_format        = 1;

  std::array<uint8_t, macemu::max_msg_size> buf{};
  const unsigned                            len = macemu::write(msg, buf);
  EXPECT_TRUE(bytes_match({buf.data(), len}, golden_dl_dci));
}

TEST(macemu_protocol_test, a_downlink_transport_block_is_byte_identical_to_the_reference)
{
  macemu::dl_data_msg msg{};
  msg.hdr       = macemu::make_hdr(macemu::msg_type::dl_data, 1, 1023, 19, 0);
  msg.rnti      = 0x4602;
  msg.pdu_index = 2;
  msg.tb_size   = 5;
  msg.mcs       = 9;
  msg.mcs_table = 1;
  msg.rb_start  = 6;
  msg.rb_size   = 30;

  const std::array<uint8_t, 5>              tb{0xde, 0xad, 0xbe, 0xef, 0x42};
  std::array<uint8_t, macemu::max_msg_size> buf{};
  const unsigned                            len = macemu::write_with_payload(msg, tb, buf);
  EXPECT_TRUE(bytes_match({buf.data(), len}, golden_dl_data));
  EXPECT_EQ(msg.hdr.payload_len, sizeof(macemu::dl_data_msg) + tb.size() - sizeof(macemu::msg_hdr))
      << "the length field must count the transport block, not just the fixed part";
}

TEST(macemu_protocol_test, an_ssb_is_byte_identical_to_the_reference)
{
  macemu::dl_ssb_msg msg{};
  msg.hdr = macemu::make_hdr(
      macemu::msg_type::dl_ssb, macemu::ue_id_broadcast, 8, 0, sizeof(msg) - sizeof(macemu::msg_hdr));
  msg.cell_id              = 1;
  msg.ssb_index            = 0;
  msg.ssb_start_subcarrier = 2;
  msg.ssb_offset_point_a   = -14;
  msg.bch_payload          = 0x8134916;
  msg.arfcn_ssb            = 641280;

  std::array<uint8_t, macemu::max_msg_size> buf{};
  const unsigned                            len = macemu::write(msg, buf);
  EXPECT_TRUE(bytes_match({buf.data(), len}, golden_dl_ssb));
}

TEST(macemu_protocol_test, a_channel_state_report_is_byte_identical_to_the_reference)
{
  macemu::dl_meas_ind_msg msg{};
  msg.hdr =
      macemu::make_hdr(macemu::msg_type::dl_meas_ind, 0, 64, 0, sizeof(msg) - sizeof(macemu::msg_hdr));
  msg.cqi       = 11;
  msg.ri        = 0;
  msg.rsrp_dbm  = -95;
  msg.cqi_table = 0;

  std::array<uint8_t, macemu::max_msg_size> buf{};
  const unsigned                            len = macemu::write(msg, buf);
  EXPECT_TRUE(bytes_match({buf.data(), len}, golden_dl_meas_ind));
}

TEST(macemu_protocol_test, a_preamble_report_parses_back_to_what_the_reference_sent)
{
  const auto msg = macemu::parse<macemu::ul_prach_msg>(golden_ul_prach);
  ASSERT_TRUE(msg.has_value());
  EXPECT_EQ(msg->hdr.type, static_cast<uint8_t>(macemu::msg_type::ul_prach));
  EXPECT_EQ(msg->hdr.ue_id, 5);
  EXPECT_EQ(msg->hdr.frame, 42);
  EXPECT_EQ(msg->hdr.slot, 1);
  EXPECT_EQ(msg->preamble_index, 17);
  EXPECT_EQ(msg->start_symbol, 2);
  EXPECT_EQ(msg->freq_index, 1);
  EXPECT_EQ(msg->timing_advance, 31);
  EXPECT_EQ(msg->preamble_power, 170000U);
}

TEST(macemu_protocol_test, an_uplink_transport_block_parses_back_to_what_the_reference_sent)
{
  const auto msg = macemu::parse<macemu::ul_data_msg>(golden_ul_data);
  ASSERT_TRUE(msg.has_value());
  EXPECT_EQ(msg->rnti, 0x4603);
  EXPECT_EQ(msg->harq_id, 6);
  EXPECT_EQ(msg->mcs, 15);
  EXPECT_EQ(msg->rb_start, 10);
  EXPECT_EQ(msg->rb_size, 40);
  EXPECT_EQ(msg->tx_power, -7) << "transmit power is signed on the wire";
  EXPECT_EQ(msg->pdu_length, 3U);

  const span<const uint8_t> tb = macemu::ul_data_payload(golden_ul_data, *msg);
  ASSERT_EQ(tb.size(), 3U);
  EXPECT_EQ(tb[0], 0x3f);
  EXPECT_EQ(tb[1], 0x00);
  EXPECT_EQ(tb[2], 0x81);
}

TEST(macemu_protocol_test, raw_pucch_content_parses_back_to_what_the_reference_sent)
{
  const auto msg = macemu::parse<macemu::ul_uci_msg>(golden_ul_uci);
  ASSERT_TRUE(msg.has_value());
  EXPECT_EQ(msg->rnti, 0x4604);
  EXPECT_EQ(msg->pucch_format, 2);
  EXPECT_EQ(msg->fmt0_mcs, 9);
  EXPECT_EQ(msg->n_bit, 11);
  EXPECT_EQ(msg->payload, 0x5A3ULL) << "the 64-bit UCI word must not be split by padding";
}

TEST(macemu_protocol_test, a_downlink_transport_block_parses_back_to_what_the_reference_sent)
{
  const auto msg = macemu::parse<macemu::dl_data_msg>(golden_dl_data);
  ASSERT_TRUE(msg.has_value());
  EXPECT_EQ(msg->rnti, 0x4602);
  EXPECT_EQ(msg->tb_size, 5U);
  EXPECT_EQ(msg->mcs_table, 1);

  const span<const uint8_t> tb = macemu::dl_data_payload(golden_dl_data, *msg);
  ASSERT_EQ(tb.size(), 5U);
  EXPECT_EQ(tb[0], 0xde);
  EXPECT_EQ(tb[4], 0x42);
}

TEST(macemu_protocol_test, a_truncated_datagram_is_rejected_rather_than_read_past_its_end)
{
  // UDP delivers whole datagrams, but a peer that disagrees about the layout -- the exact failure this file exists
  // to prevent -- shows up as a short one. Parsing must fail rather than read whatever follows in the buffer.
  const span<const uint8_t> full{golden_ul_data};
  for (unsigned len = 0; len != sizeof(macemu::ul_data_msg); ++len) {
    EXPECT_FALSE(macemu::parse<macemu::ul_data_msg>(full.subspan(0, len)).has_value()) << "accepted " << len << " bytes";
  }
  EXPECT_TRUE(macemu::parse<macemu::ul_data_msg>(full.subspan(0, sizeof(macemu::ul_data_msg))).has_value());

  // A header that promises more transport block than the datagram carries must yield nothing, not a short read.
  const auto msg = macemu::parse<macemu::ul_data_msg>(full);
  ASSERT_TRUE(msg.has_value());
  EXPECT_TRUE(macemu::ul_data_payload(full.subspan(0, full.size() - 1), *msg).empty());
}

TEST(macemu_protocol_test, a_header_shorter_than_a_header_is_rejected)
{
  const std::array<uint8_t, 7> runt{};
  EXPECT_FALSE(macemu::peek_hdr(runt).has_value());
  EXPECT_TRUE(macemu::peek_hdr(golden_ul_uci).has_value());
}

TEST(macemu_protocol_test, a_transport_block_larger_than_a_datagram_is_refused)
{
  macemu::dl_data_msg msg{};
  msg.hdr     = macemu::make_hdr(macemu::msg_type::dl_data, 0, 0, 0, 0);
  msg.tb_size = macemu::max_msg_size;

  std::vector<uint8_t>                      oversized(macemu::max_msg_size, 0);
  std::vector<uint8_t>                      buf(macemu::max_msg_size * 2, 0);
  EXPECT_EQ(macemu::write_with_payload(msg, oversized, buf), 0U)
      << "a block that cannot fit a datagram must be refused, not silently truncated";
}

TEST(macemu_protocol_test, ports_follow_the_reference_assignment)
{
  // These are the reference's numbers, and a UE built against it will not look anywhere else.
  EXPECT_EQ(macemu::mcast_port(), 3609);
  EXPECT_EQ(macemu::gnb_rx_port(), 3610);
  EXPECT_EQ(macemu::ue_rx_port(0), 3611);
  EXPECT_EQ(macemu::ue_tx_port(0), 3612);
  EXPECT_EQ(macemu::ue_rx_port(1), 3613);
  EXPECT_EQ(macemu::ue_tx_port(1), 3614);
  EXPECT_EQ(macemu::ue_rx_port(127), 3611 + 254);
}

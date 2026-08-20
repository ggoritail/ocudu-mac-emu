// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#pragma once

#include "ocudu/adt/span.h"
#include <array>
#include <cstdint>
#include <cstring>
#include <optional>

/// \file
/// \brief Wire format spoken between an emulated DU cell and the software UEs attached to it.
///
/// This is an independent implementation of the protocol MAC-Gyver's MAC emulator uses between its gNB and UE sides
/// (`openair2/MAC_EMULATOR/macemu_common.h`). Speaking it lets an unmodified OAI `nr-uesoftmodem`, carrying that
/// project's UE-side adapter, attach to an OCUDU cell whose PHY is the channel model.
///
/// \note This file contains no code from that project; only the layout it puts on the wire, which is what
/// interoperability requires. The layout is asserted field by field against a dump taken from the reference
/// headers, so a silent divergence is a build failure rather than a debugging session.
///
/// \note **Host byte order, no padding.** The reference writes its structs to the socket verbatim, with no
/// endianness conversion, so this does the same. Both endpoints must therefore agree on endianness -- true for the
/// single-host and same-architecture-cluster deployments this targets, and the only arrangement that can
/// interoperate with the reference at all.

namespace ocudu::odu::macemu {

/// Message types, in the numbering the wire uses.
enum class msg_type : uint8_t {
  /// gNB -> UE. SSB carrying the MIB, for cell acquisition.
  dl_ssb = 0,
  /// gNB -> UE. One DCI lifted from a PDCCH, as encoded bits.
  dl_dci = 1,
  /// gNB -> UE. One PDSCH transport block.
  dl_data = 2,
  /// UE -> gNB. A random-access preamble.
  ul_prach = 3,
  /// UE -> gNB. One PUSCH transport block.
  ul_data = 4,
  /// UE -> gNB. Raw PUCCH content, for the receiver to decode.
  ul_uci = 5,
  /// gNB -> UE. Slot timing, for UEs driven by the cell's clock.
  slot_tick = 6,
  /// gNB -> UE. SRS parameters for the instance about to be sounded.
  dl_srs_config = 7,
  /// UE -> gNB. The sounded channel matrix.
  ul_srs = 8,
  /// gNB -> UE. The CSI the UE is to report. See \ref dl_meas_ind_msg for why the gNB decides it.
  dl_meas_ind = 9,
};

/// UE id addressing every UE of the cell at once.
constexpr uint8_t ue_id_broadcast = 0xFF;
/// Largest UE id the protocol can address, chosen by the reference to match OAI's own per-cell UE cap.
constexpr unsigned max_ues = 128;
/// Largest datagram, sized by the reference to hold a rank-4 256QAM PUSCH over 106 PRBs.
constexpr unsigned max_msg_size = 65000;

/// \brief Base of the port block, which the reference fixes at 3609.
///
/// Configurable only so that two emulated cells -- or two tests -- can share a host. Interoperating with a UE
/// built against the reference means leaving it at the default.
constexpr uint16_t default_port_base = 3609;

/// Port the broadcast group is addressed on.
constexpr uint16_t mcast_port(uint16_t port_base = default_port_base)
{
  return port_base;
}
/// Port the cell receives on.
constexpr uint16_t gnb_rx_port(uint16_t port_base = default_port_base)
{
  return static_cast<uint16_t>(port_base + 1);
}
/// Port a UE receives on.
constexpr uint16_t ue_rx_port(uint8_t ue_id, uint16_t port_base = default_port_base)
{
  return static_cast<uint16_t>(port_base + 2 + 2 * ue_id);
}
/// Port a UE transmits from.
constexpr uint16_t ue_tx_port(uint8_t ue_id, uint16_t port_base = default_port_base)
{
  return static_cast<uint16_t>(port_base + 2 + 2 * ue_id + 1);
}
/// Group broadcast messages go to, so one send reaches every UE.
constexpr const char* mcast_group = "239.0.77.1";

/// \brief Marks the UCI as having been multiplexed onto a PUSCH, so no PUCCH was transmitted.
constexpr uint8_t uci_on_pusch = 0xFF;

#pragma pack(push, 1)

/// Header every message starts with.
struct msg_hdr {
  uint8_t  type;
  uint8_t  ue_id;
  uint16_t frame;
  uint8_t  slot;
  uint8_t  reserved;
  /// Bytes following this header. For the two variable-length messages this covers the trailing payload too.
  uint16_t payload_len;
};

/// SSB carrying the MIB.
struct dl_ssb_msg {
  msg_hdr  hdr;
  uint16_t cell_id;
  uint8_t  ssb_index;
  uint16_t ssb_start_subcarrier;
  int16_t  ssb_offset_point_a;
  uint32_t bch_payload;
  /// absoluteFrequencySSB. Must match the cell's, because the UE's RRC feeds it into KgNB derivation.
  uint32_t arfcn_ssb;
};

/// One DCI, as the bits a PDCCH would carry.
struct dl_dci_msg {
  msg_hdr hdr;
  uint16_t rnti;
  uint8_t  payload_size_bits;
  std::array<uint8_t, 8> payload;
  /// CCE index the DCI starts at.
  uint16_t n_cce;
  /// \brief Aggregation level, despite the name.
  ///
  /// The reference calls this \c N_CCE and documents it as the CORESET's CCE count, but assigns the PDCCH's
  /// aggregation level to it. The UE side reads it as the aggregation level, so that is what it is.
  uint16_t aggregation_level;
  /// 0 = CORESET 0 (from the MIB), 1 = a CORESET configured over RRC.
  uint8_t  coreset_type;
  /// Search space type, in OAI's ASN.1 enumeration: 1 = common, 2 = UE-specific.
  int32_t  ss_type;
  /// First CRB of the CORESET, absolute.
  uint16_t cset_start;
  /// 1 if this DCI carries an uplink grant.
  uint8_t  is_ul;
  /// 0 = formats 0_0/1_0, 1 = formats 0_1/1_1.
  uint8_t  dci_format;
};

/// One downlink transport block. \c tb_size bytes of MAC PDU follow the struct.
struct dl_data_msg {
  msg_hdr  hdr;
  uint16_t rnti;
  /// Matches the PDSCH's index in the DL_TTI request, so the UE can pair the two.
  uint16_t pdu_index;
  uint32_t tb_size;
  uint8_t  mcs;
  uint8_t  mcs_table;
  uint16_t rb_start;
  uint16_t rb_size;
};

/// \brief The channel state the UE is to report.
///
/// With no PHY there is nothing for the UE to measure, so the cell's own channel model computes the CSI and tells
/// the UE what to report; the UE injects it into its ordinary measurement path and its stock CSI reporting picks it
/// up at the configured instance.
struct dl_meas_ind_msg {
  msg_hdr hdr;
  /// Wideband CQI, table 1.
  uint8_t cqi;
  /// Rank indicator, zero-based.
  uint8_t ri;
  int16_t rsrp_dbm;
  /// Must be 0: the UE side accepts table 1 only.
  uint8_t cqi_table;
  /// Wideband PMI i1, in OAI's packing. 0 is the identity, which is what a single-port BWP needs.
  uint8_t pmi_x1;
  /// Wideband PMI i2.
  uint8_t pmi_x2;
  uint8_t reserved1;
};

/// A random-access preamble.
struct ul_prach_msg {
  msg_hdr  hdr;
  uint8_t  preamble_index;
  /// Start symbol of the occasion; the s_id of the RA-RNTI.
  uint8_t  start_symbol;
  /// FDM index of the occasion; the f_id of the RA-RNTI.
  uint8_t  freq_index;
  uint16_t timing_advance;
  uint32_t preamble_power;
};

/// One uplink transport block. \c pdu_length bytes of MAC PDU follow the struct.
struct ul_data_msg {
  msg_hdr  hdr;
  uint16_t rnti;
  uint8_t  harq_id;
  uint8_t  mcs;
  uint16_t rb_start;
  uint16_t rb_size;
  /// The UE's PUSCH transmit power in dBm, after its own power control.
  int16_t  tx_power;
  uint16_t reserved2;
  uint32_t pdu_length;
};

/// \brief PUCCH content exactly as transmitted, for the cell to decode.
///
/// The UE does not say what its UCI means. The cell decodes it the way a real PUCCH receiver does: against the
/// content it scheduled on that occasion. Format 0 carries everything in the cyclic shift (\ref fmt0_mcs); formats
/// 2 to 4 carry packed HARQ, then SR, then CSI Part 1 in \ref payload.
struct ul_uci_msg {
  msg_hdr  hdr;
  uint16_t rnti;
  /// 0 to 4, or \ref uci_on_pusch.
  uint8_t  pucch_format;
  /// Format 0 only: the cyclic shift the UE transmitted.
  uint8_t  fmt0_mcs;
  /// Total UCI bits in \ref payload. Formats 2 and above.
  uint16_t n_bit;
  uint64_t payload;
};

#pragma pack(pop)

// The layouts below are the interoperability contract. They were taken from the reference headers on the target
// architecture; a divergence here means datagrams that parse into silent nonsense, so it must fail the build.
static_assert(sizeof(msg_hdr) == 8, "macemu header must stay 8 bytes on the wire");
static_assert(offsetof(msg_hdr, frame) == 2, "");
static_assert(offsetof(msg_hdr, slot) == 4, "");
static_assert(offsetof(msg_hdr, payload_len) == 6, "");

static_assert(sizeof(dl_ssb_msg) == 23, "");
static_assert(offsetof(dl_ssb_msg, ssb_start_subcarrier) == 11, "");
static_assert(offsetof(dl_ssb_msg, bch_payload) == 15, "");
static_assert(offsetof(dl_ssb_msg, arfcn_ssb) == 19, "");

static_assert(sizeof(dl_dci_msg) == 32, "");
static_assert(offsetof(dl_dci_msg, payload) == 11, "");
static_assert(offsetof(dl_dci_msg, n_cce) == 19, "");
static_assert(offsetof(dl_dci_msg, aggregation_level) == 21, "");
static_assert(offsetof(dl_dci_msg, coreset_type) == 23, "");
static_assert(offsetof(dl_dci_msg, ss_type) == 24, "");
static_assert(offsetof(dl_dci_msg, cset_start) == 28, "");
static_assert(offsetof(dl_dci_msg, dci_format) == 31, "");

static_assert(sizeof(dl_data_msg) == 22, "");
static_assert(offsetof(dl_data_msg, tb_size) == 12, "");
static_assert(offsetof(dl_data_msg, rb_start) == 18, "");

static_assert(sizeof(dl_meas_ind_msg) == 16, "");
static_assert(offsetof(dl_meas_ind_msg, rsrp_dbm) == 10, "");
static_assert(offsetof(dl_meas_ind_msg, pmi_x1) == 13, "");

static_assert(sizeof(ul_prach_msg) == 17, "");
static_assert(offsetof(ul_prach_msg, timing_advance) == 11, "");
static_assert(offsetof(ul_prach_msg, preamble_power) == 13, "");

static_assert(sizeof(ul_data_msg) == 24, "");
static_assert(offsetof(ul_data_msg, tx_power) == 16, "");
static_assert(offsetof(ul_data_msg, pdu_length) == 20, "");

static_assert(sizeof(ul_uci_msg) == 22, "");
static_assert(offsetof(ul_uci_msg, n_bit) == 12, "");
static_assert(offsetof(ul_uci_msg, payload) == 14, "");

/// \brief Fills in a header.
///
/// \param payload_len Bytes after the header, which for a variable-length message includes its trailing payload.
inline msg_hdr make_hdr(msg_type type, uint8_t ue_id, unsigned frame, unsigned slot, unsigned payload_len)
{
  msg_hdr hdr{};
  hdr.type        = static_cast<uint8_t>(type);
  hdr.ue_id       = ue_id;
  hdr.frame       = static_cast<uint16_t>(frame);
  hdr.slot        = static_cast<uint8_t>(slot);
  hdr.reserved    = 0;
  hdr.payload_len = static_cast<uint16_t>(payload_len);
  return hdr;
}

/// \brief Reads the header of a received datagram, or nothing if it is too short to hold one.
inline std::optional<msg_hdr> peek_hdr(span<const uint8_t> datagram)
{
  if (datagram.size() < sizeof(msg_hdr)) {
    return std::nullopt;
  }
  msg_hdr hdr{};
  std::memcpy(&hdr, datagram.data(), sizeof(hdr));
  return hdr;
}

/// \brief Reads a fixed-length message out of a datagram, or nothing if the datagram cannot hold one.
///
/// \remark The wire structs are packed, so the datagram is copied into an aligned object rather than reinterpreted
/// in place: a pointer cast would be an unaligned access, which is undefined and traps on some targets.
template <typename Msg>
std::optional<Msg> parse(span<const uint8_t> datagram)
{
  if (datagram.size() < sizeof(Msg)) {
    return std::nullopt;
  }
  Msg msg{};
  std::memcpy(&msg, datagram.data(), sizeof(Msg));
  return msg;
}

/// \brief Returns the transport block trailing a \ref dl_data_msg, or an empty span if the datagram is short.
inline span<const uint8_t> dl_data_payload(span<const uint8_t> datagram, const dl_data_msg& msg)
{
  if (datagram.size() < sizeof(dl_data_msg) + msg.tb_size) {
    return {};
  }
  return datagram.subspan(sizeof(dl_data_msg), msg.tb_size);
}

/// \brief Returns the transport block trailing a \ref ul_data_msg, or an empty span if the datagram is short.
inline span<const uint8_t> ul_data_payload(span<const uint8_t> datagram, const ul_data_msg& msg)
{
  if (datagram.size() < sizeof(ul_data_msg) + msg.pdu_length) {
    return {};
  }
  return datagram.subspan(sizeof(ul_data_msg), msg.pdu_length);
}

/// \brief Serialises a fixed-length message into \c buffer, returning the bytes written.
template <typename Msg>
unsigned write(const Msg& msg, span<uint8_t> buffer)
{
  if (buffer.size() < sizeof(Msg)) {
    return 0;
  }
  std::memcpy(buffer.data(), &msg, sizeof(Msg));
  return sizeof(Msg);
}

/// \brief Serialises a variable-length message and the transport block that follows it.
///
/// Also fixes up \c payload_len, which must count the trailing block, so a caller cannot forget it.
template <typename Msg>
unsigned write_with_payload(Msg& msg, span<const uint8_t> tb, span<uint8_t> buffer)
{
  const unsigned total = sizeof(Msg) + tb.size();
  if (buffer.size() < total or total > max_msg_size) {
    return 0;
  }
  msg.hdr.payload_len = static_cast<uint16_t>(total - sizeof(msg_hdr));
  std::memcpy(buffer.data(), &msg, sizeof(Msg));
  std::memcpy(buffer.data() + sizeof(Msg), tb.data(), tb.size());
  return total;
}

} // namespace ocudu::odu::macemu

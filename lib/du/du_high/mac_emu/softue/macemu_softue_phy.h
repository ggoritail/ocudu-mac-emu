// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#pragma once

#include "macemu_downlink_translator.h"
#include "ocudu/adt/flat_map.h"
#include "macemu_transport.h"
#include "macemu_ue_registry.h"
#include "macemu_uplink_translator.h"
#include "ocudu/fapi/p7/p7_indications_notifier.h"
#include "ocudu/ran/slot_point_extended.h"
#include "ocudu/fapi/p7/p7_last_request_notifier.h"
#include "ocudu/fapi/p7/p7_requests_gateway.h"
#include "ocudu/fapi/p7/p7_slot_indication_notifier.h"
#include "ocudu/ran/du_types.h"

namespace ocudu::odu {

/// Behaviour of a cell whose PHY is a link to software UEs.
struct macemu_softue_phy_config {
  /// Cell this stands in for.
  du_cell_index_t cell_index = to_du_cell_index(0);
  /// Subcarrier spacing, which turns the frame and slot on the wire back into the slot an indication belongs to.
  subcarrier_spacing scs = subcarrier_spacing::kHz30;
  /// Radio the UEs transmit and receive over.
  emulated_channel_config channel;
  /// absoluteFrequencySSB the cell broadcasts. The UEs' RRC derives security keys from it, so it must be the
  /// cell's real value.
  uint32_t ssb_arfcn = 0;
  /// \brief Whether \ref on_slot delivers the SLOT.indication.
  ///
  /// True in a deployment, where this class *is* the PHY and owns slot timing. A harness that drives the DU's slot
  /// handler itself must set this false, or the MAC is ticked twice per slot.
  bool drives_slot_indication = true;
  /// Base of the UDP port block. Leave at the default to interoperate with a UE built against the reference.
  uint16_t port_base = macemu::default_port_base;
  /// Whether to bind and route over loopback, which is the single-host arrangement.
  bool loopback_only = true;
  /// Radio conditions a UE gets when the cell first learns of it from the wire, i.e. every UE that attaches
  /// through random access rather than being placed by a harness.
  emulated_ue_channel default_ue_channel;
  /// \brief Radio conditions per UE, keyed by the protocol's UE id (the softmodem's node number).
  ///
  /// Keyed by ue_id rather than RNTI because the RNTI does not exist until the cell assigns one during random
  /// access, while the ue_id arrives in every datagram header -- it is the only name a UE has before it attaches.
  /// A UE with no entry here gets \ref default_ue_channel. This is what makes the population heterogeneous: give
  /// different ids different path loss and the scheduler sees genuinely different links.
  flat_map<uint8_t, emulated_ue_channel> ue_channels;
};

/// \brief Stands in for the PHY of a DU cell, with real software UE stacks on the other side.
///
/// Where the retired built-in emulator answered the cell's requests from a synthetic traffic model, this class carries
/// them to UEs that run their own MAC, RLC, PDCP and RRC, and reports back what those UEs actually transmit. The
/// cell keeps its deployed FAPI translation layer; the UEs keep theirs; only the waveform between them is replaced,
/// by the channel model and a UDP link.
///
/// \note Single cell, P7 only. P5 (cell configuration) is untouched.
class macemu_softue_phy : public fapi::p7_requests_gateway, public fapi::p7_last_request_notifier
{
public:
  explicit macemu_softue_phy(const macemu_softue_phy_config& cfg_);

  /// \brief Opens the link the UEs attach over.
  ///
  /// Separate from construction because it can fail -- a port already taken, usually another cell on the host --
  /// and a cell that cannot reach its UEs should say so rather than run silently deaf.
  ///
  /// \note Deliberately a different policy from the channel model, which is fatal at construction. The two are
  /// different kinds of failure: a curve library that cannot be read means every result of the run would be wrong
  /// in a way nothing reports, whereas a taken port is an ordinary environment problem the caller can act on.
  [[nodiscard]] bool start();

  /// \brief Starts serving the UE at \c ue_id, in the given radio conditions.
  ///
  /// The UE's RNTI is not known yet: the cell assigns it during random access, and the link learns the pairing
  /// from the UE's own Msg3. Only the channel needs naming up front, and it is named by the RNTI the UE will get.
  void add_ue(rnti_t rnti, uint8_t ue_id, const emulated_ue_channel& ue_channel);

  /// Stops serving a UE.
  void rem_ue(rnti_t rnti);

  /// Gives the link the handles it reports indications and slot timing up to. Called once the adaptor exists.
  void connect(fapi::p7_indications_notifier& indications_notifier, fapi::p7_slot_indication_notifier& slot_notifier_);

  /// \brief Drives the link at the real-time slot rate.
  ///
  /// Takes everything the UEs transmitted since the last call and reports it, then delivers the SLOT.indication --
  /// so the scheduler sees this slot's feedback before it decides what to do about it.
  ///
  /// \remark The slot tick is *not* sent here. See \ref on_last_message.
  void on_slot(slot_point sl);

  /// Datagrams taken off the socket that no half of the link understood.
  [[nodiscard]] uint64_t nof_unhandled_datagrams() const { return unhandled_datagrams; }

  /// Datagrams too short or too long to be a message. Non-zero means a peer disagrees about the wire format.
  [[nodiscard]] uint64_t nof_malformed_datagrams() const { return malformed_datagrams; }

  /// \brief Writes one line summarising everything the link has dropped, and why.
  ///
  /// The counters exist on four different objects, so without this an operator cannot answer "is this run losing
  /// data?" without knowing where each one lives -- and the ones that matter most, the silent drops, are the
  /// easiest to forget to look at.
  void log_stats();

  // fapi::p7_requests_gateway interface.
  void send_dl_tti_request(const fapi::dl_tti_request& msg) override;
  void send_ul_tti_request(const fapi::ul_tti_request& msg) override;
  void send_ul_dci_request(const fapi::ul_dci_request& msg) override;
  void send_tx_data_request(const fapi::tx_data_request& msg) override;

  // fapi::p7_last_request_notifier interface.
  void on_last_message(slot_point slot) override;

private:
  /// \brief Tells every UE the slot has advanced.
  ///
  /// Header only, with no payload -- the frame and slot it carries are the whole message. Broadcast, so the cost
  /// of a tick does not grow with the number of UEs attached.
  void broadcast_slot_tick(slot_point sl);

  /// \brief Most datagrams one slot will take off the socket.
  ///
  /// Sized against the slot, not against nothing. A full cell offers at most 16 PUSCH and 128 PUCCH occasions per
  /// slot, so ~144 messages; 512 is three and a half times that and still costs only tens of microseconds at the
  /// ~0.13 us a `recvfrom` takes on this class of host. The point is that a peer flooding the socket cannot spend
  /// the whole 500 us budget draining it -- a cap high enough to do that bounds the loop without bounding the slot.
  static constexpr unsigned max_datagrams_per_slot = 512;

  /// Takes everything waiting on the socket and reports it upwards.
  void drain_uplink();

  const macemu_softue_phy_config cfg;

  macemu::gnb_transport   transport;
  macemu::ue_registry     ue_routes;
  emulated_channel        channel;
  macemu::downlink_translator downlink;
  macemu::uplink_translator   uplink;

  fapi::p7_slot_indication_notifier* slot_notifier = nullptr;
  /// The extended slot the MAC is told, advanced across the 1024-frame wrap so hyper SFN keeps counting.
  slot_point_extended ext_slot;

  /// \brief Scratch the socket is read into.
  ///
  /// One datagram at a time is enough because \ref drain_uplink hands each to the uplink half and that call
  /// returns before the next read overwrites the buffer. This matters: \c rx_data_indication carries the
  /// transport block as a **non-owning span** into this buffer, so its validity is exactly the duration of the
  /// synchronous notify. Every consumer copies it there (\c fapi_to_mac_indications_fastpath_translator.cpp:109).
  /// An \c std::array rather than a vector, so the absence of allocation is visible in the type.
  std::array<uint8_t, macemu::max_msg_size> rx_buf{};

  uint64_t unhandled_datagrams = 0;
  uint64_t malformed_datagrams = 0;

  /// Slots between stats lines. At a 500 us slot that is one line every two seconds.
  static constexpr unsigned stats_period_slots = 4000;
  unsigned                  slots_since_stats  = 0;
};

} // namespace ocudu::odu

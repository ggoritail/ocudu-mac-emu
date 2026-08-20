// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "macemu_softue_phy.h"
#include "ocudu/fapi/p7/builders/slot_indication_builder.h"
#include "ocudu/ocudulog/ocudulog.h"
#include <chrono>

using namespace ocudu;
using namespace ocudu::odu;

namespace {

/// \brief Builds the model, refusing to start on a curve library that cannot be read.
///
/// Falling back to a lossless link would leave an experiment silently running without the channel it was configured
/// with, and every result from it would be wrong in a way nothing reports.
emulated_channel build_channel(const emulated_channel_config& cfg)
{
  auto channel = emulated_channel::create(cfg);
  report_fatal_error_if_not(channel.has_value(), "macemu_softue_phy channel model: {}", channel.error());
  return std::move(channel.value());
}

} // namespace

macemu_softue_phy::macemu_softue_phy(const macemu_softue_phy_config& cfg_) :
  cfg(cfg_),
  channel(build_channel(cfg_.channel)),
  downlink(transport, ue_routes, channel, cfg_.ssb_arfcn),
  uplink(ue_routes, channel, cfg_.scs, cfg_.default_ue_channel, &cfg.ue_channels)
{
}

bool macemu_softue_phy::start()
{
  return transport.open(cfg.loopback_only, cfg.port_base);
}

void macemu_softue_phy::add_ue(rnti_t rnti, uint8_t ue_id, const emulated_ue_channel& ue_channel)
{
  emulated_ue_channel keyed = ue_channel;
  keyed.seed_salt           = ue_id;
  channel.add_ue(rnti, keyed);
  ue_routes.map_rnti(rnti, ue_id);
}

void macemu_softue_phy::rem_ue(rnti_t rnti)
{
  channel.rem_ue(rnti);
  ue_routes.unmap_rnti(rnti);
}

void macemu_softue_phy::connect(fapi::p7_indications_notifier&      indications_notifier,
                                fapi::p7_slot_indication_notifier& slot_notifier_)
{
  uplink.connect(indications_notifier);
  slot_notifier = &slot_notifier_;
}

void macemu_softue_phy::send_dl_tti_request(const fapi::dl_tti_request& msg)
{
  downlink.handle_dl_tti(msg);
}

void macemu_softue_phy::send_ul_tti_request(const fapi::ul_tti_request& msg)
{
  // Not sent to the UEs: they learn their grants from the DCIs. This is the receiver's own record of what it has
  // been told to expect, which is what everything arriving later is decoded against.
  uplink.note_ul_tti(msg);
}

void macemu_softue_phy::send_ul_dci_request(const fapi::ul_dci_request& msg)
{
  downlink.handle_ul_dci(msg);
}

void macemu_softue_phy::send_tx_data_request(const fapi::tx_data_request& msg)
{
  downlink.handle_tx_data(msg);
}

void macemu_softue_phy::on_last_message(slot_point slot)
{
  // This is the tick's correct home, and the reason is timing rather than tidiness. FAPI calls this once every
  // downlink request for the slot has been sent, so a UE woken by the tick finds the slot's DCIs and transport
  // blocks already in its socket buffer. The reference makes the same point about its own ordering
  // (`macemu_gnb.c:1935-1948`): waking a UE before the downlink is out costs it a slot, and the random-access
  // exchange does not tolerate that. Sending the tick from on_slot -- before the SLOT.indication that makes the
  // MAC produce any of this slot's downlink -- would be exactly the inversion that comment warns about.
  broadcast_slot_tick(slot);
}

void macemu_softue_phy::broadcast_slot_tick(slot_point sl)
{
  const macemu::msg_hdr tick =
      macemu::make_hdr(macemu::msg_type::slot_tick, macemu::ue_id_broadcast, sl.sfn(), sl.slot_index(), 0);
  transport.send(macemu::ue_id_broadcast, {reinterpret_cast<const uint8_t*>(&tick), sizeof(tick)});
}

void macemu_softue_phy::drain_uplink()
{
  // Everything waiting, not a fixed number: a slot's worth of transmissions from dozens of UEs arrives as a burst,
  // and leaving any of it for the next slot would report feedback a slot late.
  //
  // Bounded, though, so that one peer flooding the socket cannot hold the slot open indefinitely. The cap is far
  // above what a full cell produces in a slot; reaching it means something is wrong, and the remainder is left for
  // the next slot rather than the cell missing its deadline.
  for (unsigned read = 0; read != max_datagrams_per_slot; ++read) {
    const auto [result, datagram] = transport.receive(rx_buf);
    switch (result) {
      case macemu::gnb_transport::read_result::empty:
        return;
      case macemu::gnb_transport::read_result::malformed:
        // Keep reading. Stopping here would leave the rest of the burst queued behind one bad datagram.
        ++malformed_datagrams;
        break;
      case macemu::gnb_transport::read_result::message:
        if (not uplink.handle_datagram(datagram)) {
          ++unhandled_datagrams;
        }
        break;
    }
  }
}

void macemu_softue_phy::log_stats()
{
  auto& logger = ocudulog::fetch_basic_logger("MAC-EMU");
  if (not logger.info.enabled()) {
    return;
  }
  logger.info("MAC emulator link: tx_drops={} rx_malformed={} unhandled={} | dl: unpaired_blocks={} "
              "send_failures={} csi_reports={} block_errors={} | ul: ungranted_blocks={} unexpected_uci={} "
              "bad_timestamps={} crc_failures={} harq_underruns={} pucch_dtxs={} | dl_initial: blocks={} errors={}",
              transport.nof_send_drops(),
              transport.nof_malformed(),
              unhandled_datagrams,
              downlink.nof_unpaired_blocks(),
              downlink.nof_send_failures(),
              downlink.nof_channel_state_reports(),
              downlink.nof_dl_block_errors(),
              uplink.nof_ungranted_blocks(),
              uplink.nof_unexpected_uci(),
              uplink.nof_unusable_timestamps(),
              uplink.nof_crc_failures(),
              uplink.nof_harq_underruns(),
              uplink.nof_pucch_dtxs(),
              downlink.nof_dl_initial_blocks(),
              downlink.nof_dl_initial_errors());

  // One line per UE with short-format PUCCH occasions and misses: the ratio is the per-channel miss rate the
  // fidelity benchmark measures. Zero misses is a result too (TDL-A30's rate is under one in a thousand), so
  // the line appears for every UE that had occasions at all.
  for (const auto& [rnti, st] : uplink.pucch_stats_per_ue()) {
    if (st.occasions != 0) {
      logger.info("MAC emulator pucch: rnti={:#x} occasions={} misses={}", to_value(rnti), st.occasions, st.misses);
    }
  }
}

void macemu_softue_phy::on_slot(slot_point sl)
{
  ocudu_assert(transport.is_open(), "macemu_softue_phy used before start()");

  if (++slots_since_stats >= stats_period_slots) {
    slots_since_stats = 0;
    log_stats();
  }

  // What the UEs transmitted comes first, so the scheduler sees this slot's feedback before it decides.
  drain_uplink();

  // The SLOT.indication is the last step (phy_to_fapi_time_event_fastpath_translator.cpp:37): it is what makes the
  // MAC produce this slot's downlink, and everything drained above therefore precedes it. Skipped when something
  // else owns slot timing -- a harness driving the DU's slot handler would otherwise tick the MAC twice.
  //
  // The UEs' own tick is not sent here but from on_last_message, once that downlink has actually gone out.
  if (cfg.drives_slot_indication) {
    ocudu_assert(slot_notifier != nullptr, "macemu_softue_phy drives slot timing but was not connected");
    // The indication carries an EXTENDED slot: hyper SFN must keep counting across the 1024-frame wrap, the way
    // a real PHY's does. Rebuilding it from the plain slot every time pinned hyper SFN to zero, and every 10.24 s
    // the MAC saw time leap backwards a whole period -- a slot-jump warning on each wrap and a desynced metrics
    // pipeline.
    if (not ext_slot.valid()) {
      ext_slot = slot_point_extended(sl);
    } else {
      const int step = sl - ext_slot.without_hyper_sfn();
      if (OCUDU_UNLIKELY(step != 1)) {
        // A step above one is the clock's late-slot catch-up (counted in its late stats); anything else would be
        // a gap born here. Kept at debug as the proof point that separates this stream from downstream trouble:
        // the DU's own wrap-cadenced "Unexpected jump" warnings appear with this stream provably gapless.
        ocudulog::fetch_basic_logger("MAC-EMU").debug(
            "slot indication step={} at {} (hyper={})", step, sl, ext_slot.hyper_sfn());
      }
      // The modular difference to the previous slot, +1 in normal operation, carries the wrap.
      ext_slot += step;
    }
    slot_notifier->on_slot_indication(fapi::build_slot_indication(ext_slot, std::chrono::system_clock::now()));
  }
}

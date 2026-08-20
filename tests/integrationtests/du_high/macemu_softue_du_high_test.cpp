// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "lib/du/du_high/mac_emu/softue/macemu_softue_phy.h"
#include "lib/fapi_adaptor/mac/p7/mac_fapi_p7_sector_fastpath_adaptor_factory_impl.h"
#include "tests/integrationtests/du_high/test_utils/du_high_env_simulator.h"
#include "tests/test_doubles/du/macemu_wire_peer.h"
#include "ocudu/fapi_adaptor/mac/p7/mac_fapi_p7_sector_fastpath_adaptor.h"
#include "ocudu/fapi_adaptor/precoding_matrix_table_generator.h"
#include "ocudu/fapi_adaptor/uci_part2_correspondence_generator.h"
#include "ocudu/mac/mac_cell_result.h"
#include <gtest/gtest.h>

using namespace ocudu;
using namespace ocudu::odu;
using ocudu::odu::macemu::test::fake_ue_socket;

namespace {

/// A block of its own, so this binary can run alongside the macemu unit tests under ctest -j.
constexpr uint16_t test_port_base = 22200;
constexpr uint8_t  test_ue_id     = 0;

/// Sends every cell result to the FAPI adaptor and, in parallel, to the harness's own recorder. See
/// `fapi_emu_du_high_test.cpp` for why the recorder is needed: it owns the barrier `run_slot` waits on.
class tee_cell_result_notifier : public mac_cell_result_notifier
{
public:
  mac_cell_result_notifier* adaptor  = nullptr;
  mac_cell_result_notifier* recorder = nullptr;

  void on_new_downlink_scheduler_results(const mac_dl_sched_result& dl_res) override
  {
    adaptor->on_new_downlink_scheduler_results(dl_res);
    recorder->on_new_downlink_scheduler_results(dl_res);
  }
  void on_new_downlink_data(const mac_dl_data_result& dl_data) override
  {
    adaptor->on_new_downlink_data(dl_data);
    recorder->on_new_downlink_data(dl_data);
  }
  void on_new_uplink_scheduler_results(const mac_ul_sched_result& ul_res) override
  {
    adaptor->on_new_uplink_scheduler_results(ul_res);
    recorder->on_new_uplink_scheduler_results(ul_res);
  }
  void on_cell_results_completion(slot_point slot) override
  {
    adaptor->on_cell_results_completion(slot);
    recorder->on_cell_results_completion(slot);
  }
};

/// Presents the tee to the DU as if it were a whole PHY. A base class, so it is constructed before the simulator
/// whose constructor needs its address.
class phy_adapter_holder : public mac_result_notifier
{
public:
  tee_cell_result_notifier tee;

  mac_cell_result_notifier& get_cell(du_cell_index_t cell_index) override
  {
    report_fatal_error_if_not(tee.adaptor != nullptr, "PHY adapter used before the FAPI adaptor was connected");
    return tee;
  }
};

/// \brief A real DU-high cell whose PHY is the link software UEs attach over.
///
/// The claim under test is the one the unit tests cannot make: that the deployed stack -- scheduler, MAC, the FAPI
/// translation layer -- drives this link end to end, and that what a peer puts on the wire comes back through the
/// same path as an answer addressed to it.
class macemu_softue_du_high_test : public phy_adapter_holder, public du_high_env_simulator, public ::testing::Test
{
protected:
  macemu_softue_du_high_test() :
    du_high_env_simulator(create_du_high_configuration(du_high_env_sim_params{}),
                          /* auto_start */ false,
                          /* active_cells_on_start */ true,
                          this)
  {
    const auto& init_bwp = du_high_cfg.ran.cells[0].ran.dl_cfg_common.init_dl_bwp.generic_params;

    macemu_softue_phy_config phy_cfg;
    phy_cfg.cell_index = to_du_cell_index(0);
    phy_cfg.scs        = init_bwp.scs;
    phy_cfg.channel.scs           = init_bwp.scs;
    phy_cfg.channel.nof_cell_prbs = init_bwp.crbs.length();
    phy_cfg.ssb_arfcn             = 641280;
    phy_cfg.port_base             = test_port_base;
    // The harness owns slot timing: run_slot() pushes the slot indication itself.
    phy_cfg.drives_slot_indication = false;
    softue_phy                     = std::make_unique<macemu_softue_phy>(phy_cfg);

    fapi_adaptor::mac_fapi_p7_sector_fastpath_adaptor_config adaptor_cfg;
    adaptor_cfg.sector_id     = 0;
    adaptor_cfg.cell_nof_prbs = init_bwp.crbs.length();
    adaptor_cfg.scs           = init_bwp.scs;

    fapi_adaptor::mac_fapi_p7_sector_fastpath_adaptor_impl_dependencies adaptor_deps{
        {.p7_gateway           = *softue_phy,
         .p7_last_req_notifier = *softue_phy,
         .pm_mapper            = std::move(std::get<std::unique_ptr<fapi_adaptor::precoding_matrix_mapper>>(
             fapi_adaptor::generate_precoding_matrix_tables(pmi_codebook_config{pmi_codebook_one_port{}}, 0))),
         .part2_mapper         = std::move(std::get<std::unique_ptr<fapi_adaptor::uci_part2_correspondence_mapper>>(
             fapi_adaptor::generate_uci_part2_correspondence(1))),
         .fapi_logger          = ocudulog::fetch_basic_logger("FAPI")},
        du_hi->get_slot_handler(to_du_cell_index(0))};

    adaptor = fapi_adaptor::create_mac_fapi_p7_sector_fastpath_adaptor(adaptor_cfg, std::move(adaptor_deps));

    const du_cell_index_t cell_id = to_du_cell_index(0);
    tee.adaptor                   = &adaptor->get_cell_result_notifier();
    tee.recorder                  = &phy.get_cell(cell_id);
    softue_phy->connect(adaptor->get_p7_indications_notifier(), adaptor->get_p7_slot_indication_notifier());

    link_up = softue_phy->start();
    du_hi->start();

    // Every MAC-side handler a deployment gives the adaptor, in the deployment's own order: after the DU has
    // started (`lib/du/du_high/o_du_high_impl.cpp:48-66`). Before start() the cell handler does not exist yet and
    // get_rach_handler would hand back a null reference that segfaults on the first preamble.
    adaptor->set_cell_slot_handler(du_hi->get_slot_handler(cell_id));
    adaptor->set_cell_rach_handler(du_hi->get_rach_handler(cell_id));
    adaptor->set_cell_pdu_handler(du_hi->get_pdu_handler());
    adaptor->set_cell_crc_handler(du_hi->get_control_info_handler(cell_id));

    // The base fixture's auto-start does this too: without it the F1 Setup Request is still in flight when the
    // first exchange begins.
    run_until([this]() { return not cu_notifier.f1ap_ul_msgs.empty(); });
  }

  void SetUp() override
  {
    if (not link_up) {
      GTEST_SKIP() << "could not bind the cell's port; another emulator may be running on this host";
    }
    if (not peer.open()) {
      GTEST_SKIP() << "could not bind the peer's ports or join the broadcast group";
    }
  }

  /// Hands the slot to the link instead of synthesising uplink, which is the path this fixture exists to exercise.
  void handle_slot_results(du_cell_index_t cell_index) override { softue_phy->on_slot(next_slot.without_hyper_sfn()); }

  /// Runs slots until \c done, giving loopback delivery a chance between them.
  bool run_slots_until(const std::function<bool()>& done, unsigned max_slots = 200)
  {
    for (unsigned i = 0; i != max_slots; ++i) {
      if (done()) {
        return true;
      }
      run_slot();
    }
    return done();
  }

  bool                                                               link_up = false;
  fake_ue_socket                                                     peer{test_ue_id, test_port_base};
  std::unique_ptr<macemu_softue_phy>                                 softue_phy;
  std::unique_ptr<fapi_adaptor::mac_fapi_p7_sector_fastpath_adaptor> adaptor;

  std::array<uint8_t, macemu::max_msg_size> rx_buf{};
};

} // namespace

TEST_F(macemu_softue_du_high_test, the_cells_synchronisation_signal_reaches_the_wire)
{
  // The whole deployed downlink path in one assertion: the scheduler decides an SSB, the MAC builds it, the FAPI
  // translator marshals it, and the link puts it on the broadcast group where a UE would be listening.
  std::optional<macemu::dl_ssb_msg> ssb;
  const bool                        seen = run_slots_until([&]() {
    const int n = peer.recv_broadcast_once(rx_buf);
    if (n <= 0) {
      return false;
    }
    const auto hdr = macemu::peek_hdr({rx_buf.data(), static_cast<size_t>(n)});
    if (not hdr.has_value() or hdr->type != static_cast<uint8_t>(macemu::msg_type::dl_ssb)) {
      return false;
    }
    ssb = macemu::parse<macemu::dl_ssb_msg>({rx_buf.data(), static_cast<size_t>(n)});
    return ssb.has_value();
  });

  ASSERT_TRUE(seen) << "no SSB reached the wire; the cell's downlink never left the stack";
  EXPECT_NE(ssb->bch_payload, 0U) << "the MIB has to carry the cell's own broadcast, not an empty word";
  EXPECT_EQ(ssb->arfcn_ssb, 641280U);
}

TEST_F(macemu_softue_du_high_test, every_slot_is_announced_to_the_ues_including_the_ones_carrying_no_downlink)
{
  // The tick is sent from on_last_message, which the MAC reaches through on_cell_results_completion -- once per
  // slot, whether or not that slot carried anything. A UE paced by these ticks would stall on the first idle slot
  // if that were not so, which is why this is asserted against a real cell rather than a fixture that always has
  // downlink to send.
  constexpr unsigned nof_slots = 40;

  unsigned ticks = 0;
  for (unsigned i = 0; i != nof_slots; ++i) {
    run_slot();
    // Drain whatever the group carries this slot; several messages may share it.
    while (true) {
      const int n = peer.recv_broadcast_once(rx_buf);
      if (n <= 0) {
        break;
      }
      const auto hdr = macemu::peek_hdr({rx_buf.data(), static_cast<size_t>(n)});
      if (hdr.has_value() and hdr->type == static_cast<uint8_t>(macemu::msg_type::slot_tick)) {
        ++ticks;
      }
    }
  }

  EXPECT_GE(ticks, nof_slots - 2) << "a slot with nothing to send must still be announced";
}

TEST_F(macemu_softue_du_high_test, a_preamble_on_the_wire_is_answered_by_the_scheduler_back_to_the_sender)
{
  // The full loop, and the one thing no unit test can show: a preamble travels the socket, becomes a FAPI
  // indication, reaches the RA scheduler, which allocates a response; the response is built by the MAC, marshalled
  // by the deployed translator, routed by the RAPID inside its own MAC PDU, and arrives back at the one peer that
  // sent the preamble.

  // Find where this cell's random-access occasions fall, rather than assuming a periodicity the config could change.
  std::vector<slot_point> occasions;
  ASSERT_TRUE(run_slots_until(
      [&]() {
        auto& cell = phy.cells[0];
        if (cell.last_ul_res.has_value() and cell.last_ul_res->ul_res != nullptr and
            not cell.last_ul_res->ul_res->prachs.empty() and
            (occasions.empty() or cell.last_ul_res->slot != occasions.back())) {
          occasions.push_back(cell.last_ul_res->slot);
        }
        return not occasions.empty();
      },
      1000))
      << "the cell must offer random-access occasions for this test to mean anything";

  const slot_point occasion = occasions.back();

  macemu::ul_prach_msg prach{};
  prach.hdr            = macemu::make_hdr(macemu::msg_type::ul_prach,
                               test_ue_id,
                               occasion.sfn(),
                               occasion.slot_index(),
                               sizeof(prach) - sizeof(macemu::msg_hdr));
  prach.preamble_index = 17;
  prach.start_symbol   = 0;
  prach.freq_index     = 0;

  std::vector<uint8_t> buf(sizeof(prach));
  macemu::write(prach, buf);
  ASSERT_TRUE(peer.send_to_cell(buf));

  std::optional<macemu::dl_data_msg> response;
  std::vector<uint8_t>               response_block;
  const bool                         answered = run_slots_until([&]() {
    const int n = peer.poll_unicast_once(rx_buf);
    if (n <= 0) {
      return false;
    }
    const span<const uint8_t> datagram{rx_buf.data(), static_cast<size_t>(n)};
    const auto                hdr = macemu::peek_hdr(datagram);
    if (not hdr.has_value() or hdr->type != static_cast<uint8_t>(macemu::msg_type::dl_data)) {
      return false;
    }
    response = macemu::parse<macemu::dl_data_msg>(datagram);
    if (not response.has_value()) {
      return false;
    }
    const span<const uint8_t> block = macemu::dl_data_payload(datagram, *response);
    response_block.assign(block.begin(), block.end());
    return true;
  });

  ASSERT_TRUE(answered) << "the preamble was never answered; the loop is open somewhere between the socket and the "
                           "random-access scheduler";
  EXPECT_EQ(response->hdr.ue_id, test_ue_id)
      << "the response must be unicast to the peer whose preamble earned it, not broadcast to everyone";
  EXPECT_GT(response->tb_size, 0U);

  // And it answers *this* preamble. Without checking the RAPID the test would also pass on any unicast block that
  // happened to arrive, which is exactly the confusion the routing exists to prevent.
  EXPECT_EQ(ocudu::odu::macemu::ue_registry::rar_rapid(response_block), std::optional<uint8_t>{17});
}

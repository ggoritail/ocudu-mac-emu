// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#pragma once

#include "macemu_protocol.h"
#include "ocudu/adt/span.h"
#include <cstdint>
#include <netinet/in.h>

namespace ocudu::odu::macemu {

/// \brief The cell's end of the UDP link to its software UEs.
///
/// One non-blocking datagram socket, bound to \ref gnb_rx_port, carries everything: every UE sends to it, and it
/// sends to each UE's own receive port. Broadcasts go to the multicast group instead, so a cell serving dozens of
/// UEs pays one send for an SSB rather than one per UE.
///
/// \note Non-blocking throughout, and deliberately so. A blocking send in the slot path would couple the cell's
/// timing to a UE process's scheduling; a dropped datagram is the honest emulation of a lost transmission and the
/// stack's own retransmission machinery is what should handle it. Drops are counted, not hidden -- see
/// \ref nof_send_drops.
class gnb_transport
{
public:
  gnb_transport() = default;
  ~gnb_transport();

  gnb_transport(const gnb_transport&)            = delete;
  gnb_transport& operator=(const gnb_transport&) = delete;

  /// \brief Opens the socket and prepares the UE and broadcast destinations.
  ///
  /// \param loopback_only True binds and routes over the loopback interface, which is the single-host arrangement.
  /// \param port_base Base of the port block. Leave at the default to interoperate with a UE built against the
  ///                  reference; move it only to put a second cell, or a test, on the same host.
  /// \return True if the socket is ready.
  [[nodiscard]] bool open(bool loopback_only = true, uint16_t port_base = default_port_base);

  /// Closes the socket. Safe to call on a transport that was never opened.
  void close();

  /// Whether \ref open succeeded and \ref close has not been called since.
  [[nodiscard]] bool is_open() const { return sockfd >= 0; }

  /// \brief Sends a datagram to one UE, or to every UE if \c ue_id is \ref ue_id_broadcast.
  /// \return True if the datagram was handed to the kernel.
  bool send(uint8_t ue_id, span<const uint8_t> datagram);

  /// \brief What one read of the socket found.
  ///
  /// \c empty is first deliberately, so that a default-constructed \ref received means "nothing arrived". The
  /// inert value has to be the zero value: with \c message at zero, a caller that declares a \c received and
  /// loops until it holds a message exits immediately on an empty span, which is a silent data loss.
  enum class read_result {
    /// Nothing was waiting. The socket is drained.
    empty,
    /// A datagram long enough to hold a header. \c data holds it.
    message,
    /// Something arrived but could not be a message. The caller must keep reading: more may be queued behind it.
    malformed
  };

  /// One read of the socket. Default-constructs to "nothing arrived".
  struct received {
    read_result         result = read_result::empty;
    span<const uint8_t> data;
  };

  /// \brief Takes the next datagram waiting, if any.
  ///
  /// \remark The three outcomes are distinct on purpose. Collapsing \c malformed into \c empty -- as returning a
  /// bare span would -- makes one unusable datagram look like a drained socket, so a caller looping until empty
  /// would leave the rest of the slot's burst queued until the next slot, silently.
  ///
  /// \param buffer Storage the datagram is read into.
  received receive(span<uint8_t> buffer);

  /// Datagrams the kernel refused because its send buffer was full. Non-zero means the emulation is losing data.
  [[nodiscard]] uint64_t nof_send_drops() const { return send_drops; }

  /// Datagrams discarded on receipt for being too short to hold a header.
  [[nodiscard]] uint64_t nof_malformed() const { return malformed; }

private:
  int      sockfd     = -1;
  uint64_t send_drops = 0;
  uint64_t malformed  = 0;

  /// Where each UE listens. Filled once at \ref open, so the slot path never computes an address.
  std::array<sockaddr_in, max_ues> ue_dests{};
  sockaddr_in                      mcast_dest{};
};

} // namespace ocudu::odu::macemu

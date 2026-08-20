// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#include "macemu_transport.h"
#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>

using namespace ocudu;
using namespace ocudu::odu::macemu;

namespace {

/// \brief Socket buffer reserved in each direction.
///
/// A downlink transport block at MCS 28 over 106 PRBs is ~12 kB, and a busy slot carries several. The default
/// buffer holds about one frame's worth, so a burst is dropped silently on a non-blocking socket. This is the size
/// the reference implementation settled on for the same reason.
constexpr int socket_buffer_bytes = 4 * 1024 * 1024;

void set_nonblocking(int fd)
{
  const int flags = ::fcntl(fd, F_GETFL, 0);
  if (flags >= 0) {
    ::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
  }
}

sockaddr_in make_addr(uint32_t host_addr, uint16_t port)
{
  sockaddr_in addr{};
  addr.sin_family      = AF_INET;
  addr.sin_addr.s_addr = htonl(host_addr);
  addr.sin_port        = htons(port);
  return addr;
}

} // namespace

gnb_transport::~gnb_transport()
{
  close();
}

bool gnb_transport::open(bool loopback_only, uint16_t port_base)
{
  close();

  const uint32_t iface_addr = loopback_only ? INADDR_LOOPBACK : INADDR_ANY;

  sockfd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (sockfd < 0) {
    return false;
  }

  // Deliberately no SO_REUSEADDR. A second cell on the same ports must fail loudly here: with it, Linux lets
  // both binds succeed and then hands each datagram to whichever socket it picks, which is indistinguishable
  // from packet loss and was the cause of a real flakiness in this test suite.
  const int bufsize = socket_buffer_bytes;
  ::setsockopt(sockfd, SOL_SOCKET, SO_RCVBUF, &bufsize, sizeof(bufsize));
  ::setsockopt(sockfd, SOL_SOCKET, SO_SNDBUF, &bufsize, sizeof(bufsize));

  const sockaddr_in bind_addr = make_addr(iface_addr, gnb_rx_port(port_base));
  if (::bind(sockfd, reinterpret_cast<const sockaddr*>(&bind_addr), sizeof(bind_addr)) < 0) {
    close();
    return false;
  }

  set_nonblocking(sockfd);

  // Multicast for broadcast messages: keep it on the chosen interface, let this host see its own sends (the UEs
  // are local processes), and stop it at the first hop.
  in_addr mcast_iface{};
  mcast_iface.s_addr = htonl(iface_addr);
  ::setsockopt(sockfd, IPPROTO_IP, IP_MULTICAST_IF, &mcast_iface, sizeof(mcast_iface));
  const int loop = 1;
  ::setsockopt(sockfd, IPPROTO_IP, IP_MULTICAST_LOOP, &loop, sizeof(loop));
  const int ttl = 1;
  ::setsockopt(sockfd, IPPROTO_IP, IP_MULTICAST_TTL, &ttl, sizeof(ttl));

  mcast_dest                 = {};
  mcast_dest.sin_family      = AF_INET;
  mcast_dest.sin_addr.s_addr = ::inet_addr(mcast_group);
  mcast_dest.sin_port        = htons(mcast_port(port_base));

  for (unsigned i = 0; i != max_ues; ++i) {
    ue_dests[i] = make_addr(iface_addr, ue_rx_port(static_cast<uint8_t>(i), port_base));
  }

  return true;
}

void gnb_transport::close()
{
  if (sockfd >= 0) {
    ::close(sockfd);
    sockfd = -1;
  }
}

bool gnb_transport::send(uint8_t ue_id, span<const uint8_t> datagram)
{
  if (sockfd < 0 or datagram.empty()) {
    return false;
  }
  if (ue_id != ue_id_broadcast and ue_id >= max_ues) {
    return false;
  }

  const sockaddr_in& dest = ue_id == ue_id_broadcast ? mcast_dest : ue_dests[ue_id];

  const ssize_t sent = ::sendto(sockfd,
                                datagram.data(),
                                datagram.size(),
                                0,
                                reinterpret_cast<const sockaddr*>(&dest),
                                sizeof(dest));
  if (sent < 0) {
    // A full send buffer is the expected failure and is counted rather than retried: blocking here would put a UE
    // process's scheduling on the cell's critical path.
    ++send_drops;
    return false;
  }
  return true;
}

gnb_transport::received gnb_transport::receive(span<uint8_t> buffer)
{
  if (sockfd < 0 or buffer.empty()) {
    return {read_result::empty, {}};
  }

  // MSG_TRUNC makes recvfrom report the datagram's real length rather than what fitted, so an oversized one is
  // rejected instead of being handed on quietly truncated.
  const ssize_t nof_bytes = ::recvfrom(sockfd, buffer.data(), buffer.size(), MSG_TRUNC, nullptr, nullptr);
  if (nof_bytes <= 0) {
    // EAGAIN simply means nothing is waiting, which is the common case on every slot.
    return {read_result::empty, {}};
  }
  if (static_cast<size_t>(nof_bytes) < sizeof(msg_hdr) or static_cast<size_t>(nof_bytes) > buffer.size()) {
    ++malformed;
    return {read_result::malformed, {}};
  }
  return {read_result::message, buffer.subspan(0, nof_bytes)};
}

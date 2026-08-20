// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#pragma once

#include "lib/du/du_high/mac_emu/softue/macemu_transport.h"
#include <arpa/inet.h>
#include <chrono>
#include <fcntl.h>
#include <thread>
#include <unistd.h>

namespace ocudu::odu::macemu::test {

/// \brief Stands in for a software UE's socket, so a round trip can be tested without an OAI process.
///
/// It binds the ports a real UE would and joins the broadcast group, which is what makes this a test of the
/// addressing scheme and not just of the local socket. Deliberately not a UE: it has no MAC, decodes nothing and
/// answers nothing on its own. What it is for is the half a real UE cannot help with -- proving that what the cell
/// sends actually reaches the wire, and that what arrives on the wire actually reaches the scheduler.
class fake_ue_socket
{
public:
  fake_ue_socket(uint8_t ue_id_, uint16_t port_base_ = default_port_base) : ue_id(ue_id_), port_base(port_base_) {}

  ~fake_ue_socket()
  {
    if (rx_fd >= 0) {
      ::close(rx_fd);
    }
    if (mcast_fd >= 0) {
      ::close(mcast_fd);
    }
    if (tx_fd >= 0) {
      ::close(tx_fd);
    }
  }

  [[nodiscard]] bool open()
  {
    rx_fd = bind_udp(ue_rx_port(ue_id, port_base));
    tx_fd = bind_udp(ue_tx_port(ue_id, port_base));
    if (rx_fd < 0 or tx_fd < 0) {
      return false;
    }

    mcast_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (mcast_fd < 0) {
      return false;
    }
    // Deliberately no SO_REUSEADDR here or in bind_udp: with it, a second process binding the same port succeeds
    // and the two silently share the incoming datagrams, which is indistinguishable from packet loss. Without it
    // the bind fails and open() returns false, which the fixtures turn into a skip that says so.
    sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port        = htons(mcast_port(port_base));
    if (::bind(mcast_fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) < 0) {
      return false;
    }
    ip_mreq mreq{};
    mreq.imr_multiaddr.s_addr = ::inet_addr(mcast_group);
    mreq.imr_interface.s_addr = htonl(INADDR_LOOPBACK);
    if (::setsockopt(mcast_fd, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mreq, sizeof(mreq)) < 0) {
      return false;
    }
    set_nonblocking(mcast_fd);
    return true;
  }

  /// Reads whatever is waiting on the unicast port.
  int recv_unicast(span<uint8_t> buffer) { return recv_from(rx_fd, buffer); }

  /// Reads whatever is waiting on the broadcast group.
  int recv_broadcast(span<uint8_t> buffer) { return recv_from(mcast_fd, buffer); }

  /// One non-blocking read of the broadcast group, for asserting that nothing arrived there.
  int recv_broadcast_once(span<uint8_t> buffer)
  {
    const ssize_t n = ::recvfrom(mcast_fd, buffer.data(), buffer.size(), 0, nullptr, nullptr);
    return n > 0 ? static_cast<int>(n) : 0;
  }

  /// One non-blocking read of the unicast port, for asserting that nothing arrived there.
  int poll_unicast_once(span<uint8_t> buffer)
  {
    const ssize_t n = ::recvfrom(rx_fd, buffer.data(), buffer.size(), 0, nullptr, nullptr);
    return n > 0 ? static_cast<int>(n) : 0;
  }

  /// Sends to the cell, from the port a real UE would use.
  bool send_to_cell(span<const uint8_t> datagram)
  {
    sockaddr_in dest{};
    dest.sin_family      = AF_INET;
    dest.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    dest.sin_port        = htons(gnb_rx_port(port_base));
    return ::sendto(tx_fd,
                    datagram.data(),
                    datagram.size(),
                    0,
                    reinterpret_cast<const sockaddr*>(&dest),
                    sizeof(dest)) == static_cast<ssize_t>(datagram.size());
  }

private:
  static void set_nonblocking(int fd)
  {
    const int flags = ::fcntl(fd, F_GETFL, 0);
    ::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
  }

  static int bind_udp(uint16_t port)
  {
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
      return -1;
    }
    sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port        = htons(port);
    if (::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) < 0) {
      ::close(fd);
      return -1;
    }
    set_nonblocking(fd);
    return fd;
  }

  static int recv_from(int fd, span<uint8_t> buffer)
  {
    // Loopback delivery is not instantaneous relative to the sending call returning, so give it a bounded chance
    // rather than asserting on the first poll and flaking.
    for (unsigned attempt = 0; attempt != 200; ++attempt) {
      const ssize_t n = ::recvfrom(fd, buffer.data(), buffer.size(), 0, nullptr, nullptr);
      if (n > 0) {
        return static_cast<int>(n);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds{1});
    }
    return 0;
  }

  uint8_t  ue_id;
  uint16_t port_base;
  int      rx_fd    = -1;
  int     tx_fd    = -1;
  int     mcast_fd = -1;
};

} // namespace ocudu::odu::macemu::test

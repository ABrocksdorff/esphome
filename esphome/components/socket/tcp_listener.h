#pragma once

#include "headers.h"

#if defined(USE_SOCKET_IMPL_LWIP_TCP) || defined(USE_SOCKET_IMPL_LWIP_SOCKETS) || defined(USE_SOCKET_IMPL_BSD_SOCKETS)

#ifdef USE_SOCKET_IPV4_ALLOW
#include "ipv4_allow.h"
#endif
#include "esphome/core/progmem.h"
#include "socket.h"
#include "tcp_client_link.h"

#include <cstdint>
#include <memory>

namespace esphome::socket {

/// The server side of a bridged TCP link: owns the listen socket and the
/// allow list, accepts one peer at a time and adopts it into a TcpClientLink,
/// sharing that link's retry clock and connect port.
class TcpListener {
 public:
#ifdef USE_SOCKET_IPV4_ALLOW
  void set_allow(const Ipv4AllowEntry *entries, size_t count) { this->allow_.set(entries, count); }
#endif

  /// Call from setup(); tag names the log lines.
  void begin(const char *tag) { this->tag_ = tag; }
  /// Server state machine; call every loop. may_accept lets the caller hold
  /// accepts until its own disconnect edge has run.
  /// A peer that arrives while link is connected is sent reject_msg and closed
  /// instead of waiting in the backlog; leaving reject_msg unset keeps it queued.
  void poll(TcpClientLink &link, bool may_accept, ProgmemStr reject_msg = nullptr) {
    if (this->listen_ == nullptr) {
      if (!link.in_backoff()) {
        this->try_listen_(link);
      }
      return;
    }
    // A busy link with a reject_msg still accepts: the newcomer needs a socket
    // of its own to be told to go away on.
    const bool busy = link.connected();
    if (this->listen_->ready() && (busy ? reject_msg != nullptr : may_accept)) {
      this->accept_(link, busy ? reject_msg : nullptr);
    }
  }
  void close() { this->listen_.reset(); }
  /// One config line per allowed network.
  void dump_config() const;

 protected:
  void try_listen_(TcpClientLink &link);
  void accept_(TcpClientLink &link, ProgmemStr reject_msg);
  /// One rate limited line: a client retrying in a loop must not fill the log.
  void log_rejected_(const char *peer);

  std::unique_ptr<ListenSocket> listen_;
  const char *tag_{nullptr};
  uint32_t last_reject_log_ms_{0};
#ifdef USE_SOCKET_IPV4_ALLOW
  Ipv4Allow allow_;
#endif
};

}  // namespace esphome::socket

#endif

#include "tcp_listener.h"

#if defined(USE_SOCKET_IMPL_LWIP_TCP) || defined(USE_SOCKET_IMPL_LWIP_SOCKETS) || defined(USE_SOCKET_IMPL_BSD_SOCKETS)

#include "esphome/core/application.h"
#include "esphome/core/log.h"

#include <cerrno>
#include <cstring>
#include <span>

namespace esphome::socket {

// One client at a time; a second connection waits in the stack until the first drops.
static constexpr int LISTEN_BACKLOG = 1;
static constexpr uint32_t REJECT_LOG_INTERVAL_MS = 5000;

// Turn a peer away. The accepted socket blocks on every implementation but raw lwIP, so
// keep the write non-blocking; shutdown(SHUT_WR) puts the FIN behind the text, which a
// plain close() would replace with a reset over any byte the peer sent that we never read.
static void reject_and_close(Socket &sock, const char *text) {
  sock.setblocking(false);
  int yes = 1;
  sock.setsockopt(IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
  const size_t len = strlen(text);
  size_t sent = 0;
  while (sent < len) {
    const ssize_t written = sock.write(text + sent, len - sent);
    if (written <= 0) {
      break;
    }
    sent += static_cast<size_t>(written);
  }
  sock.shutdown(SHUT_WR);
  sock.close();
}

void TcpListener::try_listen_(TcpClientLink &link) {
  this->listen_ = socket_ip_loop_monitored(SOCK_STREAM, IPPROTO_TCP);
  int err = errno;
  if (this->listen_ != nullptr) {
    int yes = 1;
    this->listen_->setsockopt(SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    struct sockaddr_storage local;
    socklen_t local_len = set_sockaddr_any(reinterpret_cast<struct sockaddr *>(&local), sizeof(local), link.port());
    // A blocking listener would stall loop() inside accept(), so its
    // setblocking result is part of the success condition.
    if (this->listen_->setblocking(false) == 0 && local_len != 0 &&
        this->listen_->bind(reinterpret_cast<struct sockaddr *>(&local), local_len) == 0 &&
        this->listen_->listen(LISTEN_BACKLOG) == 0) {
      ESP_LOGI(this->tag_, "Listening on %u", link.port());
      return;
    }
    // Captured before reset(); the close inside can overwrite errno.
    err = errno;
    this->listen_.reset();
  }
  ESP_LOGW(this->tag_, "Listen on %u failed: %d", link.port(), err);
  link.note_attempt();
}

void TcpListener::accept_(TcpClientLink &link, const char *reject_msg) {
  struct sockaddr_storage peer {};
  socklen_t peer_len = sizeof(peer);
  auto client = this->listen_->accept_loop_monitored(reinterpret_cast<struct sockaddr *>(&peer), &peer_len);
  if (client == nullptr) {
    // A reset during the handshake or a signal only affects that connection.
    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == ECONNABORTED || errno == EINTR) {
      return;
    }
    // Rebuild the listener after the backoff instead of spinning on it.
    int err = errno;
    this->listen_.reset();
    ESP_LOGW(this->tag_, "Accept failed: %d", err);
    link.note_attempt();
    return;
  }
  const auto *sa = reinterpret_cast<const struct sockaddr *>(&peer);
#ifdef USE_SOCKET_IPV4_ALLOW
  if (!this->allow_.admit(sa, peer_len, this->tag_, App.get_loop_component_start_time())) {
    return;
  }
#endif
  char text[SOCKADDR_STR_LEN];
  format_sockaddr_to(sa, peer_len, std::span<char, SOCKADDR_STR_LEN>(text));
  if (reject_msg != nullptr && link.connected()) {
    // The caller has no room for a second peer: turn this one away on its own
    // socket, leaving the live peer's link alone.
    this->log_rejected_(text);
    reject_and_close(*client, reject_msg);
    return;
  }
  link.adopt(std::move(client));
  ESP_LOGI(this->tag_, "Client connected from %s", text);
}

void TcpListener::log_rejected_(const char *peer) {
  const uint32_t now = App.get_loop_component_start_time();
  if (this->last_reject_log_ms_ == 0 || now - this->last_reject_log_ms_ >= REJECT_LOG_INTERVAL_MS) {
    this->last_reject_log_ms_ = now;
    ESP_LOGW(this->tag_, "Rejected %s", peer);
  }
}

void TcpListener::dump_config() const {
#ifdef USE_SOCKET_IPV4_ALLOW
  this->allow_.dump_config(this->tag_);
#endif
}

}  // namespace esphome::socket

#endif

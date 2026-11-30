#include <cstring>
#include <string>
#include <gtest/gtest.h>

#include <fcntl.h>
#include <memory>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include "esphome/components/socket/tcp_listener.h"

#ifdef USE_HOST

// Host only: ESP-IDF has no poll.h.
#include <poll.h>

namespace esphome::socket::testing {

class ListenerUnderTest : public TcpListener {
 public:
  void set_listen(std::unique_ptr<ListenSocket> sock) { this->listen_ = std::move(sock); }
  bool listening() const { return this->listen_ != nullptr; }
  void accept(TcpClientLink &link, const char *reject_msg = nullptr) { this->accept_(link, reject_msg); }
};

class TcpListenerAccept : public ::testing::Test {
 protected:
  void SetUp() override {
    this->link_.set_port(1);
    this->link_.begin("listener_test");
    this->listener_.begin("listener_test");
  }
  void TearDown() override {
    this->listener_.close();
    this->link_.close();
    if (this->client_fd_ >= 0) {
      ::close(this->client_fd_);
    }
    if (this->second_fd_ >= 0) {
      ::close(this->second_fd_);
    }
  }
  // A non-blocking IPv4 listener on a free loopback port; returns the port.
  uint16_t listen_on_loopback() {
    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    EXPECT_GE(fd, 0);
    struct sockaddr_in addr {};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    socklen_t len = sizeof(addr);
    EXPECT_EQ(::bind(fd, reinterpret_cast<struct sockaddr *>(&addr), len), 0);
    EXPECT_EQ(::listen(fd, 1), 0);
    EXPECT_EQ(::getsockname(fd, reinterpret_cast<struct sockaddr *>(&addr), &len), 0);
    EXPECT_EQ(fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK), 0);
    this->listen_fd_ = fd;
    this->listener_.set_listen(std::make_unique<ListenSocket>(fd));
    return ntohs(addr.sin_port);
  }
  // A blocking connect to the loopback listener; it completes into the backlog.
  void connect_to(uint16_t port, int &fd) {
    fd = ::socket(AF_INET, SOCK_STREAM, 0);
    ASSERT_GE(fd, 0);
    struct sockaddr_in addr {};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(port);
    ASSERT_EQ(::connect(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)), 0);
    // The stack may queue the connection for accept() a moment after connect() returns.
    struct pollfd pfd {
      this->listen_fd_, POLLIN, 0
    };
    ASSERT_EQ(::poll(&pfd, 1, 1000), 1);
  }
  void connect_client(uint16_t port) { this->connect_to(port, this->client_fd_); }
  // What the peer sends before the stack closes it, up to want bytes.
  std::string read_from(int fd, size_t want) {
    std::string out;
    while (out.size() < want) {
      struct pollfd pfd {
        fd, POLLIN, 0
      };
      if (::poll(&pfd, 1, 1000) != 1) {
        break;
      }
      char buf[64];
      const ssize_t got = ::read(fd, buf, sizeof(buf));
      if (got <= 0) {
        break;
      }
      out.append(buf, static_cast<size_t>(got));
    }
    return out;
  }
  // The peer sees the close as an end of stream.
  void expect_closed(int fd) {
    struct pollfd pfd {
      fd, POLLIN, 0
    };
    ASSERT_EQ(::poll(&pfd, 1, 1000), 1);
    char b;
    EXPECT_EQ(::read(fd, &b, 1), 0);
  }

  TcpClientLink link_;
  ListenerUnderTest listener_;
  int listen_fd_{-1};
  int client_fd_{-1};
  int second_fd_{-1};
};

TEST_F(TcpListenerAccept, AcceptErrorRebuildsAfterTheBackoff) {
  // accept() on a bad descriptor fails with EBADF, which no retry fixes.
  this->listener_.set_listen(std::make_unique<ListenSocket>(-1));
  this->listener_.accept(this->link_);
  EXPECT_FALSE(this->listener_.listening());
  EXPECT_TRUE(this->link_.in_backoff());
  // No new listen socket until the backoff has passed.
  this->listener_.poll(this->link_, true);
  EXPECT_FALSE(this->listener_.listening());
}

TEST_F(TcpListenerAccept, NothingPendingKeepsTheListener) {
  this->listen_on_loopback();
  this->listener_.accept(this->link_);
  EXPECT_TRUE(this->listener_.listening());
  EXPECT_FALSE(this->link_.connected());
  EXPECT_FALSE(this->link_.in_backoff());
}

TEST_F(TcpListenerAccept, AcceptedClientIsAdopted) {
  this->connect_client(this->listen_on_loopback());
  this->listener_.accept(this->link_);
  EXPECT_TRUE(this->link_.connected());
  EXPECT_TRUE(this->listener_.listening());
}

TEST_F(TcpListenerAccept, PeerWhileBusyGetsTheRejectTextAndIsClosed) {
  // The exact wording gcodestreamer hands to poll().
  static constexpr const char *BUSY_MSG = "Another client already connected - Bye Bye\n";
  const uint16_t port = this->listen_on_loopback();
  this->connect_client(port);
  this->listener_.accept(this->link_);
  ASSERT_TRUE(this->link_.connected());
  this->connect_to(port, this->second_fd_);
  // No reject text means the newcomer stays in the backlog, as before.
  this->listener_.poll(this->link_, false);
  EXPECT_TRUE(this->link_.connected());
  // With it, the newcomer is accepted on its own socket, told, and hung up on.
  this->listener_.poll(this->link_, false, BUSY_MSG);
  EXPECT_EQ(this->read_from(this->second_fd_, strlen(BUSY_MSG)), BUSY_MSG);
  this->expect_closed(this->second_fd_);
  EXPECT_TRUE(this->listener_.listening());
  EXPECT_FALSE(this->link_.in_backoff());
  // The live peer is untouched and still receives.
  EXPECT_TRUE(this->link_.connected());
  const uint8_t hi[] = {'h', 'i'};
  this->link_.queue(hi, sizeof(hi));
  this->link_.flush_tx();
  EXPECT_EQ(this->read_from(this->client_fd_, 2), "hi");
}

TEST_F(TcpListenerAccept, PeerThatTalksFirstStillGetsTheTextAndAnEndOfStream) {
  static constexpr const char *BUSY_MSG = "Another client already connected - Bye Bye\n";
  const uint16_t port = this->listen_on_loopback();
  this->connect_client(port);
  this->listener_.accept(this->link_);
  ASSERT_TRUE(this->link_.connected());
  this->connect_to(port, this->second_fd_);
  // The clients this message is for connect and start talking straight away.
  ASSERT_EQ(::write(this->second_fd_, "M110 N0\n", 8), 8);
  this->listener_.poll(this->link_, false, BUSY_MSG);
  EXPECT_EQ(this->read_from(this->second_fd_, strlen(BUSY_MSG)), BUSY_MSG);
  // The close is a FIN: an unread byte from the peer must not turn it into a reset.
  this->expect_closed(this->second_fd_);
}

TEST_F(TcpListenerAccept, HeldAcceptIsAdoptedOnceTheLinkDrops) {
  const uint16_t port = this->listen_on_loopback();
  this->connect_client(port);
  this->listener_.accept(this->link_);
  ASSERT_TRUE(this->link_.connected());
  this->connect_to(port, this->second_fd_);
  // A caller holding its accept with nothing to tell the newcomer leaves it queued.
  this->listener_.poll(this->link_, false, nullptr);
  EXPECT_TRUE(this->link_.connected());
  // The held accept is what makes the next one adopt it once the peer is gone.
  this->link_.close();
  this->listener_.poll(this->link_, true);
  EXPECT_TRUE(this->link_.connected());
}

#ifdef USE_SOCKET_IPV4_ALLOW
TEST_F(TcpListenerAccept, PeerOutsideTheAllowListIsClosed) {
  static const Ipv4AllowEntry ONLY_TEN[] = {{htonl(0x0A000000), htonl(0xFF000000)}};
  this->listener_.set_allow(ONLY_TEN, 1);
  this->connect_client(this->listen_on_loopback());
  this->listener_.accept(this->link_);
  EXPECT_FALSE(this->link_.connected());
  EXPECT_TRUE(this->listener_.listening());
  EXPECT_FALSE(this->link_.in_backoff());
  // The peer sees the close.
  struct pollfd pfd {
    this->client_fd_, POLLIN, 0
  };
  ASSERT_EQ(::poll(&pfd, 1, 1000), 1);
  char b;
  EXPECT_EQ(::read(this->client_fd_, &b, 1), 0);
}

TEST_F(TcpListenerAccept, PeerInsideTheAllowListIsAdopted) {
  static const Ipv4AllowEntry LOOPBACK_ONLY[] = {{htonl(INADDR_LOOPBACK), htonl(0xFFFFFFFF)}};
  this->listener_.set_allow(LOOPBACK_ONLY, 1);
  this->connect_client(this->listen_on_loopback());
  this->listener_.accept(this->link_);
  EXPECT_TRUE(this->link_.connected());
}
#endif

}  // namespace esphome::socket::testing

#endif

#include <gtest/gtest.h>

#include <algorithm>
#include <arpa/inet.h>
#include <cerrno>
#include <cinttypes>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <netinet/in.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

#include "esphome/components/gcodestreamer/gcodestreamer.h"
#include "esphome/core/application.h"
#include "esphome/core/wake.h"

#ifdef USE_HOST

namespace esphome::gcodestreamer::testing {

// A UART the test fills and drains directly; what the component writes is captured.
class FakeUart : public uart::UARTComponent {
 public:
  FakeUart() { this->set_baud_rate(115200); }
  void write_array(const uint8_t *data, size_t len) override { this->tx.insert(this->tx.end(), data, data + len); }
  bool peek_byte(uint8_t *data) override {
    if (this->rx.empty())
      return false;
    *data = this->rx.front();
    return true;
  }
  bool read_array(uint8_t *data, size_t len) override {
    if (len > this->rx.size())
      return false;
    std::copy(this->rx.begin(), this->rx.begin() + len, data);
    this->rx.erase(this->rx.begin(), this->rx.begin() + len);
    return true;
  }
  size_t available() override { return this->rx.size(); }
  uart::UARTFlushResult flush() override { return uart::UARTFlushResult::UART_FLUSH_RESULT_ASSUMED_SUCCESS; }
  void check_logger_conflict() override {}

  void feed(const char *text) {
    for (const char *p = text; *p != '\0'; p++)
      this->rx.push_back(static_cast<uint8_t>(*p));
  }

  std::vector<uint8_t> rx;
  std::vector<uint8_t> tx;
};

// Only the counters the flow-control and resend assertions need are widened here.
class StreamUnderTest : public GCodeStreamer {
 public:
  // The real build passes codegen-sized BSS arrays; the host build provides its own.
  StreamUnderTest(uint16_t port, uint32_t printer_timeout_ms)
      : GCodeStreamer(port, queue_storage_, rx_storage_, printer_timeout_ms) {}
  size_t rx_len() const { return this->rx_len_; }
  size_t queue_count() const { return this->queue_count_; }
  uint16_t optimistic_resends() const { return this->optimistic_resends_; }
  // The split-line assertions need to know how much of the link's outgoing buffer the
  // current loop pass has left; it is what write_to_client_() runs out of.
  size_t tx_free() const { return this->link_.tx_free(); }
  // The firmware sets the safety lists from codegen; a test drives the same setters.
  void set_disconnect(std::initializer_list<const char *> lines) { this->set_disconnect_gcode(lines); }
  // A test that ends with the link up never runs its disconnect edge, so the fast loop it
  // requested has to be given back before the harness in tests/components/main.cpp flags it.
  void stop_fast_loop() { this->high_freq_.stop(); }

 private:
  static inline SendLine queue_storage_[GCODSTREAMER_BUFFER_SIZE];
  static inline char rx_storage_[GCODSTREAMER_BUFFER_SIZE * (MAX_COMMAND_LENGTH + 1)];
};

// What send_line_() puts on the wire for one line: N<number><text>*<xor checksum>.
static std::string frame(uint32_t number, const char *text) {
  char body[MAX_SENT_LINE_LENGTH];
  snprintf(body, sizeof(body), "N%" PRIu32 "%s", number, text);
  char line[MAX_SENT_LINE_LENGTH];
  snprintf(line, sizeof(line), "%s*%u", body, (unsigned) checksum_line(body));
  return std::string(line) + "\n";
}

static size_t count_occurrences(const std::string &text, const std::string &needle) {
  size_t count = 0;
  for (size_t at = text.find(needle); at != std::string::npos; at = text.find(needle, at + needle.size()))
    count++;
  return count;
}

// The component ends every forwarded piece with a newline, so dropping them re-joins a
// printer line that arrived in pieces and lets a test compare it with what was sent.
static std::string without_newlines(const std::string &text) {
  std::string out;
  for (const char c : text) {
    if (c != '\n')
      out += c;
  }
  return out;
}

static constexpr const char *OFF_LINE = "Printer off-line, close connection";

// Printer lines that leave exactly `room` bytes of the link's outgoing buffer free, so
// the next piece relayed in that same loop pass is the one that runs out of room. The
// buffer is only handed to the stack by flush_tx() at the end of the pass, so filling it
// inside one pass is what makes write_to_client_() say no - on the host the stack itself
// swallows megabytes before it ever refuses a byte.
static std::string tx_filler(size_t room) {
  const size_t tx_buffer = 1024;  // TcpClientLink::TX_BUFFER_SIZE
  const size_t piece = MAX_SERIAL_LINE_LENGTH + 1;
  const size_t whole = (tx_buffer - room) / piece;
  const size_t rest = tx_buffer - room - whole * piece;
  std::string batch;
  for (size_t i = 0; i < whole; i++) {
    batch += std::string(MAX_SERIAL_LINE_LENGTH, 'f') + "\n";
  }
  return batch + std::string(rest - 1, 'e') + "\n";
}

// The component listens; the test is the printer's peer and drives the clock.
// The dead-air window is a fixture argument so the timeout tests can use a short one.
class GCodeStreamerLoopback : public ::testing::Test {
 public:
  explicit GCodeStreamerLoopback(uint32_t printer_timeout_ms = DEFAULT_PRINTER_TIMEOUT_MS)
      : stream_{this->port_, printer_timeout_ms} {}

 protected:
  static uint16_t free_port() {
    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0)
      return 0;
    struct sockaddr_in addr {};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    if (::bind(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) != 0) {
      ::close(fd);
      return 0;
    }
    socklen_t len = sizeof(addr);
    ::getsockname(fd, reinterpret_cast<struct sockaddr *>(&addr), &len);
    const uint16_t port = ntohs(addr.sin_port);
    ::close(fd);
    return port;
  }

  void SetUp() override {
    // EPIPE must come back as an errno, not a signal.
    signal(SIGPIPE, SIG_IGN);
    App.set_loop_interval(16);
    this->tick(0);
    this->stream_.set_uart_parent(&this->uart_);
    // The header no longer hardcodes defaults, so drive the same setters codegen emits.
    this->stream_.set_boot_gcode({});
    this->stream_.set_connect_gcode({"M140S0", "M104S0", "M107", "G28X"});
    this->stream_.set_disconnect_gcode({"M140S0", "M104S0", "M107", "G28X"});
    this->stream_.setup();
  }
  void TearDown() override {
    this->stream_.on_shutdown();
    this->stream_.stop_fast_loop();
    this->close_peer();
    App.set_loop_interval(16);
  }

  // Advance the test clock and publish it as the loop start time, as Application::loop() does.
  void tick(uint32_t elapsed_ms) {
    this->now_ += elapsed_ms;
    LoopBlockingGuard dispatch{nullptr, nullptr, this->now_};
  }
  // One main loop pass that started elapsed_ms after the previous one: select()
  // marks readable sockets, then the component runs.
  void pass(uint32_t elapsed_ms = 16) {
    internal::wakeable_delay(5);
    this->tick(elapsed_ms);
    this->stream_.loop();
  }
  // Connect the peer, then wait for the component to accept it and publish the link.
  void connect() {
    for (int i = 0; i < 50 && this->peer_fd_ < 0; i++) {
      this->pass();
      if (this->peer_fd_ >= 0)
        continue;
      int fd = ::socket(AF_INET, SOCK_STREAM, 0);
      ASSERT_GE(fd, 0);
      struct sockaddr_in addr {};
      addr.sin_family = AF_INET;
      addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
      addr.sin_port = htons(this->port_);
      if (::connect(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) == 0) {
        this->peer_fd_ = fd;
      } else {
        ::close(fd);
      }
    }
    ASSERT_GE(this->peer_fd_, 0);
    for (int i = 0; i < 50 && !this->stream_.state; i++)
      this->pass();
    ASSERT_TRUE(this->stream_.state);
  }
  void close_peer() {
    if (this->peer_fd_ >= 0) {
      ::close(this->peer_fd_);
      this->peer_fd_ = -1;
    }
  }
  void send_lines(const char *text) {
    const size_t len = strlen(text);
    ASSERT_EQ(::write(this->peer_fd_, text, len), static_cast<ssize_t>(len));
  }
  // Everything the component has queued for the peer so far, without blocking.
  std::string from_component() {
    std::string out;
    char buf[128];
    for (int i = 0; i < 20; i++) {
      const ssize_t n = ::recv(this->peer_fd_, buf, sizeof(buf), MSG_DONTWAIT);
      if (n <= 0)
        break;
      out.append(buf, static_cast<size_t>(n));
    }
    return out;
  }
  // The printer's answer, then one loop pass so the component acts on it.
  void answer(const char *line) {
    this->uart_.feed(line);
    this->pass();
  }
  std::string sent() const { return std::string(this->uart_.tx.begin(), this->uart_.tx.end()); }
  // Answer until the whole connect burst is on the wire, and hand back what the
  // printer saw, so a test can pin one more line behind it.
  std::string drain_connect_burst() {
    for (int i = 0; i < 3; i++)
      this->answer("ok\n");
    return this->sent();
  }

  // The periodic jobs are scheduler intervals, and the scheduler times them from the
  // host's real clock: the host platform defines USE_NATIVE_64BIT_TIME, so
  // Scheduler::call() ignores its argument for the due check. The argument is still the
  // timestamp the callback sees, so passing the test clock keeps the component logic on
  // it while the wall clock decides when the interval is due.
  void scheduler_pass(uint32_t real_ms) {
    internal::wakeable_delay(real_ms);
    App.scheduler.call(this->now_);
    this->pass(real_ms);
  }
  // Wait out a scheduler interval in real time and return what reached the peer. An
  // interval first fires within half a period of being armed, and setup() arms them, so a
  // period and a half is generous. Fails the test if the job stopped running.
  std::string wait_for_interval(const char *needle, uint32_t period_ms) {
    std::string out;
    const uint32_t limit_ms = period_ms + period_ms / 2;
    for (uint32_t waited_ms = 0; waited_ms < limit_ms; waited_ms += REAL_PUMP_MS) {
      this->scheduler_pass(REAL_PUMP_MS);
      out += this->from_component();
      if (out.find(needle) != std::string::npos) {
        return out;
      }
    }
    ADD_FAILURE() << "nothing matching '" << needle << "' within " << limit_ms << " ms: the " << period_ms
                  << " ms scheduler interval never ran";
    return out;
  }

  static constexpr uint32_t REAL_PUMP_MS = 20;

  // Pump the scheduler intervals in real time for budget_ms, collecting what reached the
  // peer, and stop early once the needle shows up. An interval runs once a period whatever
  // the test clock, so this covers a branch that gates on the component's own clock - the
  // 5 minute idle close, which the test clock moves and the wall clock cannot. A null
  // needle pumps the whole budget.
  std::string pump_intervals(uint32_t budget_ms, const char *needle) {
    std::string out;
    for (uint32_t waited_ms = 0; waited_ms < budget_ms; waited_ms += REAL_PUMP_MS) {
      this->scheduler_pass(REAL_PUMP_MS);
      out += this->from_component();
      if (needle != nullptr && out.find(needle) != std::string::npos) {
        return out;
      }
    }
    return out;
  }

  uint16_t port_{free_port()};
  FakeUart uart_;
  StreamUnderTest stream_;
  int peer_fd_{-1};
  uint32_t now_{100000};
};

// Same fixture, with a dead-air window short enough to cross in a few loop passes.
class GCodeStreamerLoopbackFastTimeout : public GCodeStreamerLoopback {
 public:
  static constexpr uint32_t PRINTER_TIMEOUT_MS = 100;
  GCodeStreamerLoopbackFastTimeout() : GCodeStreamerLoopback(PRINTER_TIMEOUT_MS) {}
};

TEST_F(GCodeStreamerLoopback, FirstLineIsTheResetBurstAndWaitsForOk) {
  this->connect();
  // A client connect queues the reset lines; the first one goes out framed, and
  // nothing follows it until the printer answers.
  EXPECT_EQ(this->sent(), frame(0, "M110"));
  for (int i = 0; i < 10; i++)
    this->pass();
  EXPECT_EQ(this->sent(), frame(0, "M110"));
  // The 4-slot queue holds the rest of the burst (the fifth line is dropped).
  EXPECT_EQ(this->stream_.queue_count(), 3u);
}

TEST_F(GCodeStreamerLoopback, HoldsTheQueueAndResumesAfterOk) {
  this->connect();
  this->send_lines("G1 X1\nG1 X2\nG1 X3\nG1 X4\nG1 X5\n");
  for (int i = 0; i < 3; i++)
    this->pass();
  const size_t buffered = this->stream_.rx_len();
  EXPECT_GT(buffered, 0u);
  // Ring full: no more parsing, no more reading from the peer, nothing to the printer.
  this->pass();
  this->pass();
  EXPECT_EQ(this->stream_.rx_len(), buffered);
  EXPECT_EQ(this->stream_.queue_count(), 4u);
  EXPECT_EQ(this->sent(), frame(0, "M110"));
  // Each ok frees one slot; the held lines then reach the printer in order.
  for (int i = 0; i < 5; i++)
    this->answer("ok\n");
  EXPECT_EQ(this->sent(), frame(0, "M110") + frame(1, "M140S0") + frame(2, "M104S0") + frame(3, "M107") +
                              frame(4, "G1 X1") + frame(5, "G1 X2"));
  EXPECT_EQ(this->stream_.rx_len(), 0u);
  EXPECT_EQ(this->stream_.queue_count(), 3u);
}

TEST_F(GCodeStreamerLoopback, PrinterResendSetsTheLineNumber) {
  this->connect();
  this->answer("Resend: 7\n");
  this->answer("ok\n");
  EXPECT_EQ(this->sent(), frame(0, "M110") + frame(7, "M110"));
}

TEST_F(GCodeStreamerLoopback, ChecksumErrorResendsWithTheNextLineNumber) {
  this->connect();
  this->answer("Error:checksum mismatch 7\n");
  this->answer("ok\n");
  EXPECT_EQ(this->sent(), frame(0, "M110") + frame(8, "M110"));
}

TEST_F(GCodeStreamerLoopback, BusyPrinterWaitDoesNotResend) {
  this->connect();
  this->answer("ok\n");
  this->answer("wait:busy: processing\n");
  this->answer("wait:busy: processing\n");
  for (int i = 0; i < 20; i++)
    this->pass();
  // Marlin's wait means the line was accepted; only the deadline moves.
  EXPECT_EQ(this->sent(), frame(0, "M110") + frame(1, "M140S0"));
  EXPECT_EQ(this->stream_.optimistic_resends(), 0);
  // The next line keeps its own number, so the wait did not roll it back.
  this->answer("ok\n");
  EXPECT_EQ(this->sent(), frame(0, "M110") + frame(1, "M140S0") + frame(2, "M104S0"));
}

TEST_F(GCodeStreamerLoopbackFastTimeout, NoResendBeforeTheDeadline) {
  this->connect();
  // Four passes at 16 ms stay inside the fixture's 100 ms dead-air window.
  for (int i = 0; i < 4; i++)
    this->pass();
  EXPECT_EQ(this->sent(), frame(0, "M110"));
  EXPECT_EQ(this->stream_.optimistic_resends(), 0);
}

TEST_F(GCodeStreamerLoopbackFastTimeout, OneResendAfterTheDeadlineRollsTheNumberBack) {
  this->connect();
  this->pass(200);  // one pass past the window arms the resend
  this->pass();     // and it goes out on the next pass
  // The re-sent line keeps the number it had on the wire the first time: the
  // timeout rolls line_number_ back before re-sending, so it is 0 again here.
  EXPECT_EQ(this->sent(), frame(0, "M110") + frame(0, "M110"));
  EXPECT_EQ(this->stream_.optimistic_resends(), 1);
  // The rollback does not double-count: the next accepted line is still N1.
  this->answer("ok\n");
  EXPECT_EQ(this->sent(), frame(0, "M110") + frame(0, "M110") + frame(1, "M140S0"));
}

TEST_F(GCodeStreamerLoopbackFastTimeout, WaitInsideTheWindowPushesTheDeadlineOut) {
  this->connect();
  this->pass(48);
  this->answer("wait:busy: processing\n");  // inside the window: only the deadline moves
  this->pass(96);                           // 160 ms of silence, past the bare 100 ms window
  EXPECT_EQ(this->sent(), frame(0, "M110"));
  EXPECT_EQ(this->stream_.optimistic_resends(), 0);
}

TEST_F(GCodeStreamerLoopbackFastTimeout, SilentPrinterClosesAfterFiveOptimisticResends) {
  this->connect();
  // Each 1 s pass crosses the fixture's 100 ms dead-air window, but write_to_serial_()
  // either arms or sends in one pass, so each of the five optimistic resends costs two.
  for (int i = 0; i < 12 && this->stream_.optimistic_resends() < MAX_OPTIMISTIC_RESENDS; i++)
    this->pass(1000);
  this->pass(1000);  // the pass after the last arm puts the fifth resend on the wire
  EXPECT_EQ(this->stream_.optimistic_resends(), MAX_OPTIMISTIC_RESENDS);
  EXPECT_EQ(count_occurrences(this->sent(), frame(0, "M110")), 6u);
  // The give-up line, "Printer off-line", is the maintenance interval's, so it arrives
  // when the scheduler runs it. The pump that fires it also sees the disconnect edge,
  // which resets the counters - hence the checks above, before the wait.
  this->wait_for_interval(OFF_LINE, MAINTENANCE_INTERVAL_MS);
  EXPECT_FALSE(this->stream_.state);
}

TEST_F(GCodeStreamerLoopback, DisconnectListReachesThePrinterAfterThePeerDrops) {
  this->connect();
  // Drain the connect burst first; the host fixture's 4-slot queue keeps three lines
  // behind N0M110 and drops the fourth, exactly as the reset-burst test pins.
  for (int i = 0; i < 3; i++)
    this->answer("ok\n");
  const std::string connect_burst = this->sent();
  EXPECT_EQ(connect_burst, frame(0, "M110") + frame(1, "M140S0") + frame(2, "M104S0") + frame(3, "M107"));

  this->close_peer();
  for (int i = 0; i < 10 && this->stream_.state; i++)
    this->pass();
  EXPECT_FALSE(this->stream_.state);

  // loop() keeps driving the serial side without a peer, so the disconnect list
  // still walks out to the printer as it answers.
  for (int i = 0; i < 4; i++)
    this->answer("ok\n");
  EXPECT_EQ(this->sent(),
            connect_burst + frame(0, "M110") + frame(1, "M140S0") + frame(2, "M104S0") + frame(3, "M107"));
}

TEST_F(GCodeStreamerLoopback, EmptyDisconnectListSendsOnlyTheLineNumberReset) {
  this->stream_.set_disconnect({});
  this->connect();
  for (int i = 0; i < 3; i++)
    this->answer("ok\n");
  const std::string connect_burst = this->sent();

  this->close_peer();
  for (int i = 0; i < 10 && this->stream_.state; i++)
    this->pass();
  EXPECT_FALSE(this->stream_.state);

  // reset_state_() still ran: M110 goes out and the next line is numbered 0 again.
  EXPECT_EQ(this->sent(), connect_burst + frame(0, "M110"));
  for (int i = 0; i < 3; i++)
    this->answer("ok\n");
  EXPECT_EQ(this->sent(), connect_burst + frame(0, "M110"));
}

// A client may send its own checksum; only the command belongs in the frame the
// component builds for the printer.
TEST_F(GCodeStreamerLoopback, ClientChecksumIsNotPartOfTheCommand) {
  this->connect();
  const std::string connect_burst = this->drain_connect_burst();
  this->send_lines("M105*5A\n");
  for (int i = 0; i < 2; i++)
    this->pass();
  this->answer("ok\n");
  EXPECT_EQ(this->sent(), connect_burst + frame(4, "M105"));
}

// M117 carries the message the display shows, so its blanks and its letter case
// have to survive the trip to the printer.
TEST_F(GCodeStreamerLoopback, M117MessageReachesThePrinterIntact) {
  this->connect();
  const std::string connect_burst = this->drain_connect_burst();
  this->send_lines("M117 Printing 42%\n");
  for (int i = 0; i < 2; i++)
    this->pass();
  this->answer("ok\n");
  EXPECT_EQ(this->sent(), connect_burst + frame(4, "M117 Printing 42%"));
}

TEST_F(GCodeStreamerLoopback, M117BehindAClientLineNumberKeepsItsText) {
  this->connect();
  const std::string connect_burst = this->drain_connect_burst();
  this->send_lines("N9 m117 Hello world\n");
  for (int i = 0; i < 2; i++)
    this->pass();
  this->answer("ok\n");
  // Only the command word is uppercased; the text after it is the client's.
  EXPECT_EQ(this->sent(), connect_burst + frame(4, "N9 M117 Hello world"));
}

// A line of only blanks carries no command: it is consumed and nothing is queued,
// so the blanks never reach the printer as a line of their own.
TEST_F(GCodeStreamerLoopback, BlankLineReachesThePrinterAsNothing) {
  this->connect();
  const std::string connect_burst = this->drain_connect_burst();
  this->send_lines("   \n");
  for (int i = 0; i < 2; i++)
    this->pass();
  EXPECT_EQ(this->stream_.rx_len(), 0u);
  EXPECT_EQ(this->stream_.queue_count(), 0u);
  this->answer("ok\n");
  EXPECT_EQ(this->sent(), connect_burst);
}

// Only a '*' whose tail of one to three characters is all hex is the client's checksum;
// any other '*' is text and the body before it survives whole.
TEST_F(GCodeStreamerLoopback, OnlyAHexTailAfterTheLastStarIsCut) {
  this->connect();
  const std::string connect_burst = this->drain_connect_burst();
  this->send_lines("G1 X*1\nG1 X1*ABCD\nG1 X1*5Z\nG1 X1*7\n");
  for (int i = 0; i < 4; i++)
    this->pass();
  for (int i = 0; i < 4; i++)
    this->answer("ok\n");
  EXPECT_EQ(this->sent(),
            connect_burst + frame(4, "G1 X") + frame(5, "G1 X1*ABCD") + frame(6, "G1 X1*5Z") + frame(7, "G1 X1"));
}

TEST_F(GCodeStreamerLoopback, MoveKeepsTheSpacesBetweenItsWords) {
  this->connect();
  const std::string connect_burst = this->drain_connect_burst();
  this->send_lines("G1 X10 Y20\n");
  for (int i = 0; i < 2; i++)
    this->pass();
  this->answer("ok\n");
  EXPECT_EQ(this->sent(), connect_burst + frame(4, "G1 X10 Y20"));
}

// The control keywords ignore blanks, so "; DEBUG" means the same as ";DEBUG":
// the heartbeat line starts arriving once the debug interval is due.
TEST_F(GCodeStreamerLoopback, DebugKeywordWithASpaceStartsTheHeartbeat) {
  this->connect();
  this->send_lines("; DEBUG\n");
  for (int i = 0; i < 2; i++)
    this->pass();
  // The scheduler runs the interval before the component loop, so the same pump flushes
  // the heartbeat the callback queued.
  const std::string peer_text = this->wait_for_interval(" dbug ", DEBUG_INTERVAL_MS);
  EXPECT_NE(peer_text.find(" dbug "), std::string::npos);
}

// Marlin 2.1.2.5 buffers a block of at most 96 bytes (95 chars + LF): a 96-byte frame is
// truncated, the leftover parses as its own line, and the checksum error plus the
// leftover's bare 'ok' re-send the same frame forever (bench-proven, 790 sends in 15 s).
// 'N' + 10 digits + body + '*' + 3 checksum digits must stay at 95 for any uint32
// line number, so the queued body caps at 80.
TEST_F(GCodeStreamerLoopback, EightyByteBodyWithTenDigitNumberFramesUnderNinetyFive) {
  this->connect();
  this->drain_connect_burst();
  // Drive the wire number into 10-digit territory, the worst case for the frame length.
  this->answer("Resend: 1234567890\n");
  this->answer("ok\n");  // the re-sent M107 goes out as N1234567890
  const std::string body = "M117 " + std::string(75, 'x');
  this->send_lines((body + "\n").c_str());
  for (int i = 0; i < 2; i++)
    this->pass();
  this->answer("ok\n");
  const std::string big = frame(1234567891, body.c_str());
  EXPECT_NE(this->sent().find(big), std::string::npos);
  EXPECT_LE(big.size() - 1u, 95u);  // wire bytes, newline not counted
}

// The cap bites at 81 bytes: warn-and-keep-open mode refuses the line, and the 80-byte
// line behind it still reaches the printer.
TEST_F(GCodeStreamerLoopback, EightyOneByteLineIsRefusedAndTheLinkStaysOpen) {
  this->connect();
  this->drain_connect_burst();
  this->answer("ok\n");  // the answer for the last burst line; the queue is now free
  this->send_lines(";LLWARNONLY\n");
  for (int i = 0; i < 2; i++)
    this->pass();
  const std::string too_long(81, 'y');
  const std::string fits = "M117 " + std::string(75, 'z');
  this->send_lines((too_long + "\n" + fits + "\n").c_str());
  // One line is parsed per loop pass, and the over-long one takes a pass for the
  // flag branch that warns.
  for (int i = 0; i < 6; i++)
    this->pass();
  EXPECT_NE(this->from_component().find("Line too long"), std::string::npos);
  EXPECT_TRUE(this->stream_.state);  // warn-only: no close
  EXPECT_EQ(this->sent().find(std::string(81, 'y')), std::string::npos);
  EXPECT_NE(this->sent().find(frame(4, fits.c_str())), std::string::npos);
}

// The printer->component bound is a separate size from the send cap: Marlin's M503 header
// comments are 81-92 chars and the operator wants them. Pin the boundary from both sides.
TEST_F(GCodeStreamerLoopback, NinetyFiveCharPrinterLineReachesTheClientIntact) {
  this->connect();
  this->drain_connect_burst();
  const std::string reply = "echo:; " + std::string(88, 'a');
  ASSERT_EQ(reply.size(), 95u);
  this->answer((reply + "\n").c_str());
  this->pass();
  EXPECT_NE(this->from_component().find(reply + "\n"), std::string::npos);
}

TEST_F(GCodeStreamerLoopback, NinetySixCharPrinterLineArrivesInTwoPieces) {
  this->connect();
  this->drain_connect_burst();
  const std::string too_long = "echo:; " + std::string(89, 'b');
  ASSERT_EQ(too_long.size(), 96u);
  // One character past the bound no longer loses the line: the full piece goes out when
  // the 96th byte shows the line is longer, the last character follows on the newline.
  this->answer((too_long + "\n" + "echo:kept\n").c_str());
  this->pass();
  const std::string peer_text = this->from_component();
  const std::string joined = without_newlines(peer_text);
  // All 96 characters are there, in order, and no single line carries them: they came
  // as pieces.
  EXPECT_NE(joined.find(too_long), std::string::npos);
  EXPECT_EQ(peer_text.find(too_long + "\n"), std::string::npos);
  EXPECT_NE(joined.find("echo:kept"), std::string::npos);
  EXPECT_TRUE(this->stream_.state);
}

// Marlin's M115 FIRMWARE_NAME answer runs well past the 95-char piece, so a long reply
// has to arrive whole. Pin the split at the buffer bound, and that the bytes add up.
TEST_F(GCodeStreamerLoopback, LongPrinterLineReachesTheClientInPieces) {
  this->connect();
  this->drain_connect_burst();
  // Drop the banner and the burst answers, so what is read below is only the reply.
  for (int i = 0; i < 2; i++) {
    this->pass();
    this->from_component();
  }
  const std::string head = "echo:FIRMWARE_NAME:Marlin 2.1.2.5 ";
  const std::string reply = head + std::string(130u - head.size(), 'f');
  ASSERT_EQ(reply.size(), 130u);
  this->answer((reply + "\n").c_str());
  const std::string expected =
      reply.substr(0, MAX_SERIAL_LINE_LENGTH) + "\n" + reply.substr(MAX_SERIAL_LINE_LENGTH) + "\n";
  const std::string peer_text = this->from_component();
  EXPECT_EQ(peer_text, expected);
  EXPECT_EQ(without_newlines(peer_text), reply);
}

// Every byte of a split printer line has to reach the client. A 35-minute print lost the
// last characters of a long M115 answer: the client had stopped reading, the link's own
// outgoing buffer had no room, and write_to_client_() (gcodestreamer.cpp:93) threw the
// tail piece away instead of trying again - so the line reached the client with a hole in
// it and no piece behind it was lost.
//
// The host stack buffers megabytes that the device's lwIP would refuse, so a link that
// cannot drain cannot be staged over a loopback socket (measured: 3837120 bytes accepted
// before write() returns EAGAIN). What is staged here is the same discard from the
// producer's side: the outgoing buffer is filled within a single loop pass, so the piece
// that runs out of room is the one carrying the end of the line.
TEST_F(GCodeStreamerLoopback, EveryPieceOfALongPrinterLineReachesTheClient) {
  this->connect();
  this->drain_connect_burst();
  this->from_component();

  // TcpClientLink::TX_BUFFER_SIZE. Filling it inside one pass is what leaves a piece with
  // nowhere to go; the pass ends with flush_tx(), which empties it again.
  auto stage = [&](size_t room, const std::string &reply) {
    ASSERT_EQ(this->stream_.tx_free(), 1024u);
    this->uart_.feed((tx_filler(room) + reply + "\n").c_str());
    this->pass();
    // The next printer line is where a piece that had no room has to turn up again.
    this->answer("echo:kept\n");
  };
  auto expect_whole = [&](const std::string &reply) {
    std::string peer_text = this->from_component();
    peer_text += this->from_component();
    const std::string joined = without_newlines(peer_text);
    EXPECT_NE(joined.find(reply), std::string::npos)
        << "'" << reply.substr(0, 20) << "...' (" << reply.size() << " chars, pieces of " << MAX_SERIAL_LINE_LENGTH
        << ") did not reach the client whole; the client side read " << joined.size() << " bytes";
    // It came as pieces, not as one line: the guarantee is about the pieces adding up.
    EXPECT_EQ(peer_text.find(reply + "\n"), std::string::npos);
    EXPECT_NE(peer_text.find("echo:kept\n"), std::string::npos);
    return peer_text;
  };

  // The print's own shape: two full pieces and a 10-character tail.
  const std::string m115_head = "FIRMWARE_NAME:Marlin 2.1.2.5 (GitHub) /MarlinFirmware/Marlin";
  const std::string m115_tail = "UUID:0ab1b6c9-a5c0-4e45-83a6-ed4ca0722f8d";
  const std::string m115 = m115_head + std::string(200u - m115_head.size() - m115_tail.size(), '.') + m115_tail;
  ASSERT_EQ(m115.size(), 200u);
  stage(197, m115);
  // Nothing overtakes a held piece, whoever replays it: the held tail comes back directly
  // in front of the printer line written after it.
  EXPECT_NE(expect_whole(m115).find(m115.substr(2 * MAX_SERIAL_LINE_LENGTH) + "\necho:kept\n"), std::string::npos)
      << "the held tail piece turned up out of order";

  // A line that is exactly two pieces: the tail lands right at the buffer bound.
  const std::string two_pieces = std::string(90, 'q') + std::string(100, 'r');
  ASSERT_EQ(two_pieces.size(), 190u);
  stage(101, two_pieces);
  expect_whole(two_pieces);

  // One piece plus ten characters, with the client not reading any of it until later.
  const std::string one_piece_plus = std::string(90, 's') + std::string(15, 't');
  ASSERT_EQ(one_piece_plus.size(), 105u);
  stage(101, one_piece_plus);
  expect_whole(one_piece_plus);
  EXPECT_TRUE(this->stream_.state);
}

// A piece the outgoing buffer had no room for is the component's own debt, not the next
// caller's. When the tail of a split printer line is the last thing the printer has to
// say, waiting for an unrelated write to replay it costs a ;DEBUG heartbeat (only with
// ;DEBUG on), the ;EXIT goodbye, or the 5-minute idle close - which never runs at all
// after ;NOEXIT, where the piece would sit for the rest of the connection.
TEST_F(GCodeStreamerLoopback, AHeldPieceReachesTheClientWithoutAnotherWrite) {
  this->connect();
  this->drain_connect_burst();
  this->from_component();

  const std::string reply = std::string(90, 'v') + std::string(100, 'w');
  ASSERT_EQ(reply.size(), 190u);
  ASSERT_EQ(this->stream_.tx_free(), 1024u);
  // One pass: the filler leaves 101 bytes free, so the second piece - the end of the line
  // and the last thing printed will say - is the one held.
  this->uart_.feed((tx_filler(101) + reply + "\n").c_str());
  this->pass();
  // Then nothing more is ever written to this client: no printer line, no directive.
  for (int i = 0; i < 5; i++) {
    this->pass();
  }
  std::string peer_text = this->from_component();
  peer_text += this->from_component();
  EXPECT_NE(without_newlines(peer_text).find(reply), std::string::npos)
      << "the last 95 chars of a 190-char printer line never reached the client";
  EXPECT_EQ(peer_text.find(reply + "\n"), std::string::npos);
  EXPECT_TRUE(this->stream_.state);
}

// The regression this whole change exists for: a reply longer than the piece that opens
// with 'ok' used to be dropped whole, so the send gate never opened and the link waited
// on the dead-air timeout. A queued line goes out as soon as the head piece is read.
TEST_F(GCodeStreamerLoopback, LongAnswerStartingWithOkOpensTheSendGate) {
  this->connect();
  const std::string connect_burst = this->drain_connect_burst();
  this->send_lines("M115\n");
  for (int i = 0; i < 2; i++)
    this->pass();
  // The burst's last send closed the gate: M115 is queued but not on the wire.
  EXPECT_EQ(this->sent(), connect_burst);
  const std::string reply = "ok T:0 B:1 " + std::string(89, 'x');
  ASSERT_GT(reply.size(), MAX_SERIAL_LINE_LENGTH);
  this->answer((reply + "\n").c_str());
  // The head piece is parsed even though the line spans two of them, and both reach the
  // client. read_from_serial_() runs before write_to_serial_(), so it goes out at once.
  EXPECT_EQ(this->sent(), connect_burst + frame(4, "M115"));
  EXPECT_EQ(this->stream_.optimistic_resends(), 0);
  EXPECT_NE(this->from_component().find(reply.substr(0, MAX_SERIAL_LINE_LENGTH) + "\n"), std::string::npos);
}

// A dead-air resend was counted against the unanswered window; the split 'ok' clears it
// exactly as a short one does.
TEST_F(GCodeStreamerLoopbackFastTimeout, LongAnswerStartingWithOkClearsTheResendCounter) {
  this->connect();
  this->pass(200);  // one pass past the fixture's 100 ms window arms the resend
  this->pass();     // and it goes out on this one
  EXPECT_EQ(this->stream_.optimistic_resends(), 1);
  const std::string reply = "ok T:0 " + std::string(93, 'x');
  ASSERT_GT(reply.size(), MAX_SERIAL_LINE_LENGTH);
  this->answer((reply + "\n").c_str());
  EXPECT_EQ(this->stream_.optimistic_resends(), 0);
  // The counter is cleared and the gate is open, so the line behind the re-sent one goes
  // out instead of waiting for another timeout.
  EXPECT_EQ(this->sent(), frame(0, "M110") + frame(0, "M110") + frame(1, "M140S0"));
}

// A tail piece is relayed, never parsed: a break that lands where 'Resend: 7' starts must
// not re-align line_number_ or arm a re-send of the last line.
TEST_F(GCodeStreamerLoopback, ResendInALaterPieceReachesTheClientButIsNotParsed) {
  this->connect();
  const std::string connect_burst = this->drain_connect_burst();
  this->send_lines("M115\n");
  for (int i = 0; i < 2; i++)
    this->pass();
  // 90 filler puts the break exactly in front of the 'R'.
  const std::string reply = "echo:" + std::string(90, 'f') + "Resend: 7";
  ASSERT_EQ(reply.size(), 104u);
  this->answer((reply + "\n").c_str());
  this->answer("ok\n");  // an ordinary answer is the only thing that may open the gate
  // line_number_ stayed at 4 and no re-send was armed: M115 goes out as itself, and the
  // last accepted burst line (M107) is not repeated.
  EXPECT_EQ(this->sent(), connect_burst + frame(4, "M115"));
  EXPECT_NE(this->from_component().find("Resend: 7\n"), std::string::npos);
}

// Bench C04 verbatim: every cycle Marlin sent 'Error:checksum mismatch, Last Line: 3'
// AND its own 'Resend: 4' line then a bare 'ok'. A cap in the Error branches alone is
// bypassed because the 'Resend:' branch re-arms the resend from the other branch, so
// the identical frame reached the wire once per cycle (790 sends in 15 s).
TEST_F(GCodeStreamerLoopback, ChecksumMismatchWithResendDropsTheLineAfterThreeResends) {
  this->connect();
  this->drain_connect_burst();
  this->send_lines("G1 X1\nG4 P1\n");
  this->answer("ok\n");  // answer for the last burst line; queues G1 X1 on the same pass
  this->pass();          // G1 X1 goes out as N4
  const std::string stuck = frame(4, "G1 X1");
  EXPECT_EQ(count_occurrences(this->sent(), stuck), 1u);
  // The exact bench cycle, repeated four times.
  for (int i = 0; i < 4; i++)
    this->answer("Error:checksum mismatch, Last Line: 3\nResend: 4\nok\n");
  // The original send plus the three allowed error resends; the fourth cycle drops the line.
  EXPECT_EQ(count_occurrences(this->sent(), stuck), 4u);
  // The queue advanced, and 'Last Line: 3' means Marlin expects N4 next: the line behind
  // the drop keeps the counters aligned.
  EXPECT_NE(this->sent().find(frame(4, "G4 P1")), std::string::npos);
  EXPECT_TRUE(this->stream_.state);
}

// Bench C06 verbatim: 'Error:Line Number is not Last Line Number+1' then 'Resend:
// 1234567891'. Marlin's requested number wins the re-alignment, so the wedge leaves as
// N1234567891 every cycle; the cap must hold across the Error/Resend pair regardless.
TEST_F(GCodeStreamerLoopback, LineNumberMismatchWithResendDropsTheLineAfterThreeResends) {
  this->connect();
  this->drain_connect_burst();
  this->send_lines("G1 X1\nG4 P1\n");
  this->answer("ok\n");  // answer for the last burst line; queues G1 X1 on the same pass
  this->pass();          // G1 X1 goes out as N4
  EXPECT_EQ(count_occurrences(this->sent(), std::string("G1 X1")), 1u);
  for (int i = 0; i < 4; i++)
    this->answer("Error:Line Number is not Last Line Number+1, Last Line: 3\nResend: 1234567891\nok\n");
  // Three resends share Marlin's number; plus the original N4 send that is the same body.
  EXPECT_EQ(count_occurrences(this->sent(), frame(1234567891u, "G1 X1")), 3u);
  EXPECT_EQ(count_occurrences(this->sent(), std::string("G1 X1")), 4u);
  // The requested number still wins, so the line behind the drop leaves as N1234567891 too.
  EXPECT_NE(this->sent().find(frame(1234567891u, "G4 P1")), std::string::npos);
  EXPECT_TRUE(this->stream_.state);
}

// Healthy path must stay intact: one 'Resend:' after real corruption buys exactly one
// resend, the line is then accepted, and the budget is fresh for the line behind it.
TEST_F(GCodeStreamerLoopback, HealthySingleResendRecoversAndBudgetIsFresh) {
  this->connect();
  this->drain_connect_burst();  // N0..N3 accepted, queue empty
  this->send_lines("G1 X1\nG2 X2\nG3 X3\n");
  this->answer("ok\n");  // answer for the last burst line; queues G1 X1
  this->pass();          // G1 X1 goes out as N4
  // One corrupted cycle: exactly one resend, then the printer accepts it.
  this->answer("Error:checksum mismatch, Last Line: 3\nResend: 4\n");
  this->answer("ok\n");                                               // the resend is accepted
  EXPECT_EQ(count_occurrences(this->sent(), frame(4, "G1 X1")), 2u);  // original + one resend
  this->answer("ok\n");                                               // G2 X2 goes out as N5
  EXPECT_NE(this->sent().find(frame(5, "G2 X2")), std::string::npos);
  // A second corruption on a different line gets its own full budget: one resend, then it
  // is accepted, because popping a new line reset the counter.
  this->answer("Error:checksum mismatch, Last Line: 4\nResend: 5\n");
  this->answer("ok\n");  // G2 X2 resent once
  EXPECT_EQ(count_occurrences(this->sent(), frame(5, "G2 X2")), 2u);
  this->answer("ok\n");  // G3 X3 accepted
  EXPECT_NE(this->sent().find(frame(6, "G3 X3")), std::string::npos);
  EXPECT_TRUE(this->stream_.state);
}

// The idle close is the only thing that notices a client which vanished without a FIN:
// the socket layer sets no keepalive, and the socket stays "connected" through a NAT
// timeout or a pulled cable. That close is what runs the operator's disconnect lines, so
// a silent peer past TCP_IDLE_TIME_MS with an empty queue has to go, and the lines it
// queues have to reach the printer.
TEST_F(GCodeStreamerLoopback, IdleClientIsClosedAndTheDisconnectLinesReachThePrinter) {
  this->connect();
  // Four answers put the whole connect burst on the wire and leave the send gate open, so
  // what follows is the idle path and not the dead-air resend path.
  for (int i = 0; i < 4; i++)
    this->answer("ok\n");
  const std::string burst = this->sent();
  EXPECT_EQ(burst, frame(0, "M110") + frame(1, "M140S0") + frame(2, "M104S0") + frame(3, "M107"));
  this->from_component();  // drop the banner and whatever the burst echoed back
  // Past the idle window on the component's own clock, before the maintenance interval
  // next runs: the wall clock cannot wait five minutes, the test clock can.
  this->tick(TCP_IDLE_TIME_MS + 60000);
  const std::string peer_text = this->pump_intervals(MAINTENANCE_INTERVAL_MS * 2, "Close idle connection");
  EXPECT_NE(peer_text.find("Close idle connection\n"), std::string::npos);
  EXPECT_FALSE(this->stream_.state);
  // The disconnect edge queued the configured lines, and loop() keeps driving the serial
  // side without a peer, so they walk out to the printer as it answers.
  for (int i = 0; i < 4; i++)
    this->answer("ok\n");
  EXPECT_EQ(this->sent(), burst + frame(0, "M110") + frame(1, "M140S0") + frame(2, "M104S0") + frame(3, "M107"));
}

// ;NOEXIT switches that close off. With it set an idle peer keeps its link - and with it,
// the safety lines never run, which is the trade the directive makes.
TEST_F(GCodeStreamerLoopback, NoExitKeepsAnIdleClientConnectedAndWorking) {
  this->connect();
  this->send_lines(";NOEXIT\n");
  for (int i = 0; i < 2; i++)
    this->pass();
  for (int i = 0; i < 4; i++)
    this->answer("ok\n");
  const std::string burst = this->sent();
  // The idle window is behind the component's clock and the maintenance interval has run
  // at least once past it - the test above is what pins that it runs at all - and nothing
  // may have closed.
  this->tick(TCP_IDLE_TIME_MS + 60000);
  const std::string peer_text = this->pump_intervals(MAINTENANCE_INTERVAL_MS + MAINTENANCE_INTERVAL_MS / 2, nullptr);
  EXPECT_EQ(peer_text.find("Close idle"), std::string::npos);
  EXPECT_EQ(peer_text.find("Printer off-line"), std::string::npos);
  EXPECT_TRUE(this->stream_.state);
  // The same link still serves this peer: its next line reaches the printer.
  this->send_lines("M105\n");
  for (int i = 0; i < 2; i++)
    this->pass();
  this->answer("ok\n");
  EXPECT_NE(this->sent(), burst);
  EXPECT_NE(this->sent().find(frame(4, "M105")), std::string::npos);
}

// The relay buffers are cut to the worst case by arithmetic with no byte spare: a 10-digit
// stamp, a full 95-char printer piece, a full 80-char body inside a 10-digit frame. One
// byte short and snprintf drops the newline, which glues two client lines together with
// no log and no crash, so pin both stamped lines byte for byte.
TEST_F(GCodeStreamerLoopback, StampedRelayLinesAtFullLengthKeepTheirNewline) {
  this->connect();
  this->send_lines(";RELAYOUT\n;RELAYIN\n");
  for (int i = 0; i < 3; i++)
    this->pass();
  for (int i = 0; i < 4; i++)
    this->answer("ok\n");  // burst out, gate open again
  this->from_component();  // drop the banner and the relayed burst lines
  // Ten digits on the component's clock, which is the stamp width these buffers are cut
  // for, and into 10 digits as well the line number inside the frame.
  this->tick(1000000000);
  const std::string reply = "echo:; " + std::string(88, 'a');
  ASSERT_EQ(reply.size(), MAX_SERIAL_LINE_LENGTH);
  const std::string body = "M117 " + std::string(75, 'x');
  ASSERT_EQ(body.size(), MAX_COMMAND_LENGTH);
  this->answer("Resend: 1234567890\n");
  this->answer("ok\n");
  this->send_lines((body + "\n").c_str());
  this->pass();  // queued
  // This pass sends the body and reads the reply, and stamps both with its own clock:
  // dispatch_serial_line_ records the arrival tick before relaying, so the recv line carries
  // the tick the reply arrived on and the send line the tick the frame went out.
  this->answer((reply + "\n").c_str());
  char stamp[16];
  snprintf(stamp, sizeof(stamp), "%" PRIu32, this->now_);
  EXPECT_GE(this->now_, 1000000000u);
  const std::string framed = frame(1234567891u, body.c_str());
  // N + 10 digits + the full body + '*' + 3 checksum digits: the widest frame there is.
  ASSERT_EQ(framed.size() - 1u, 1u + 10u + body.size() + 1u + 3u);
  const std::string peer_text = this->from_component();
  // Both lines are exactly the 113 bytes their buffer holds: 10-digit stamp, " recv " or
  // " send ", a full 95-char piece or a full 95-char frame, newline and NUL.
  EXPECT_NE(peer_text.find(std::string(stamp) + " recv " + reply + "\n"), std::string::npos);
  EXPECT_NE(peer_text.find(std::string(stamp) + " send " + framed.substr(0, framed.size() - 1) + "\n"),
            std::string::npos);
}

// A printer reply longer than one piece is relayed in pieces. Each piece is stamped "<ms>
// recv", and because dispatch_serial_line_ stamps before it relays, every piece carries the
// tick the line arrived on - not the previous line's tick, and not one stamp for the head and
// another for the tail.
TEST_F(GCodeStreamerLoopback, SplitPrinterReplyStampsEveryPieceWithItsOwnArrivalTick) {
  this->connect();
  this->send_lines(";RELAYIN\n");
  for (int i = 0; i < 3; i++)
    this->pass();
  for (int i = 0; i < 4; i++)
    this->answer("ok\n");  // burst out, gate open
  this->from_component();  // drop the banner and the relayed burst lines

  // A reply on an earlier tick whose arrival time the split line's head must not reuse.
  this->uart_.feed("M115 old\n");
  this->pass();
  const uint32_t previous_tick = this->now_;

  // The split reply arrives on a later, distinct tick: 95 chars fill the head piece, the
  // bytes behind it and the newline are the tail piece. Both are relayed in one loop pass.
  const std::string head = std::string(MAX_SERIAL_LINE_LENGTH, 'q');
  ASSERT_EQ(head.size(), MAX_SERIAL_LINE_LENGTH);
  this->tick(500);
  this->uart_.feed((head + "tail\n").c_str());
  this->pass();
  const uint32_t arrival_tick = this->now_;
  ASSERT_NE(previous_tick, arrival_tick);

  const std::string peer_text = this->from_component();
  char stamp[16];
  snprintf(stamp, sizeof(stamp), "%" PRIu32, arrival_tick);
  // Both pieces carry the arrival tick, so they share one stamp and it is the tick the line
  // reached the component on - not the previous reply's tick.
  EXPECT_NE(peer_text.find(std::string(stamp) + " recv " + head + "\n"), std::string::npos) << peer_text;
  EXPECT_NE(peer_text.find(std::string(stamp) + " recv tail\n"), std::string::npos) << peer_text;
}

// A 'Resend:' left in the UART FIFO from before this session - a printer that was talking
// to another host, or bytes that outlived a reboot - must not frame the line_to_send_
// placeholder: nothing has gone out on this link, so there is nothing to re-send.
TEST_F(GCodeStreamerLoopback, ResendBeforeTheFirstSendPutsNothingOnTheWire) {
  this->uart_.feed("Resend: 7\n");
  for (int i = 0; i < 3; i++)
    this->pass();
  EXPECT_EQ(this->sent(), "");
  // The link behaves normally from there: its first wire line is the reset at N0, and the
  // stray line number did not roll it over.
  this->connect();
  EXPECT_EQ(this->sent(), frame(0, "M110"));
}

// A printer that goes quiet for more than the dead-air window in the middle of a long
// reply is still streaming one line. The fragment behind the pause is a continuation, so
// a tail that happens to start with 'ok' must not acknowledge the queued move early.
TEST_F(GCodeStreamerLoopback, TailOfASlowPrinterReplyDoesNotOpenTheSendGate) {
  this->connect();
  const std::string connect_burst = this->drain_connect_burst();
  this->send_lines("M115\n");
  for (int i = 0; i < 2; i++)
    this->pass();
  // Longer than one piece, so the split has happened and what follows is a continuation.
  const std::string head = "echo:" + std::string(MAX_SERIAL_LINE_LENGTH - 5u, 'f');
  ASSERT_EQ(head.size(), MAX_SERIAL_LINE_LENGTH);
  this->uart_.feed((head + "eed").c_str());
  this->pass();     // the split piece is read, the line is still open
  this->pass(150);  // dead air past READ_TIMEOUT_MS flushes the partial piece
  this->uart_.feed("ok T:0 B:1\n");
  this->pass();
  // The tail was relayed but not parsed: the gate stays shut and M115 waits for an answer
  // that really acknowledged it.
  EXPECT_EQ(this->sent(), connect_burst);
  EXPECT_EQ(this->stream_.optimistic_resends(), 0);
}

// ;QUIET must stop forwarding printer responses and ;NOQUIET must resume them. The pair
// is what a third-party commit deleted; assert what the client sees, not the flag.
TEST_F(GCodeStreamerLoopback, QuietStopsPrinterLinesAndNoQuietResumesThem) {
  this->connect();
  this->drain_connect_burst();
  this->from_component();  // drop the ready banner
  this->answer("echo:hi\n");
  EXPECT_NE(this->from_component().find("echo:hi\n"), std::string::npos);
  this->send_lines(";QUIET\n");
  for (int i = 0; i < 8; i++)
    this->pass();
  this->answer("echo:muted\n");
  EXPECT_EQ(this->from_component().find("echo:muted"), std::string::npos);
  this->send_lines(";NOQUIET\n");
  for (int i = 0; i < 8; i++)
    this->pass();
  this->answer("echo:back\n");
  EXPECT_NE(this->from_component().find("echo:back\n"), std::string::npos);
}

// ;RELAYIN adds a "<ms> recv <line>" echo on top of the plain printer line; ;NORELAYIN
// removes only the stamp and the plain line keeps arriving.
TEST_F(GCodeStreamerLoopback, RelayInStampsPrinterLinesAndNoRelayInStopsTheStamp) {
  this->connect();
  this->drain_connect_burst();
  this->from_component();  // drop the ready banner
  this->send_lines(";RELAYIN\n");
  for (int i = 0; i < 8; i++)
    this->pass();
  this->uart_.feed("echo:hi\n");
  this->pass();
  char stamp[16];
  snprintf(stamp, sizeof(stamp), "%" PRIu32, this->now_);
  const std::string relayed = this->from_component();
  EXPECT_NE(relayed.find(std::string(stamp) + " recv echo:hi\n"), std::string::npos) << relayed;
  EXPECT_NE(relayed.find("echo:hi\n"), std::string::npos) << relayed;
  this->send_lines(";NORELAYIN\n");
  for (int i = 0; i < 8; i++)
    this->pass();
  this->uart_.feed("echo:again\n");
  this->pass();
  const std::string plain = this->from_component();
  EXPECT_EQ(plain.find(" recv "), std::string::npos) << plain;
  EXPECT_NE(plain.find("echo:again\n"), std::string::npos) << plain;
}

// ;RELAYOUT echoes every framed command back as "<ms> send <frame>" while the frame still
// reaches the printer byte-exactly; ;NORELAYOUT drops the echo but not the frame.
TEST_F(GCodeStreamerLoopback, RelayOutEchoesSentCommandsAndNoRelayOutStopsTheEcho) {
  this->connect();
  this->drain_connect_burst();  // N0..N3 on the wire, gate shut awaiting N3's ok, queue empty
  this->from_component();
  this->send_lines(";RELAYOUT\nM105\n");
  for (int i = 0; i < 10 && this->stream_.queue_count() == 0; i++)
    this->pass();        // delivery + one line parsed per pass, until M105 is queued
  this->answer("ok\n");  // acks N3, so M105 leaves as N4 and is echoed
  char stamp[16];
  snprintf(stamp, sizeof(stamp), "%" PRIu32, this->now_);
  const std::string framed = frame(4, "M105");
  EXPECT_NE(this->sent().find(framed), std::string::npos);  // printer gets the frame exactly
  const std::string echoed = this->from_component();
  EXPECT_NE(echoed.find(std::string(stamp) + " send " + framed.substr(0, framed.size() - 1) + "\n"), std::string::npos)
      << echoed;
  this->send_lines(";NORELAYOUT\nM106\n");
  for (int i = 0; i < 10 && this->stream_.queue_count() == 0; i++)
    this->pass();
  this->answer("ok\n");  // acks N4, so M106 leaves as N5
  const std::string framed2 = frame(5, "M106");
  EXPECT_NE(this->sent().find(framed2), std::string::npos);  // frame still reaches the printer
  // Read what the client sees as M106 goes out: with ;NORELAYOUT off there is no
  // "<ms> send" echo, only the forwarded "ok".
  const std::string after_off = this->from_component();
  EXPECT_EQ(after_off.find(" send "), std::string::npos) << after_off;
}

// ;DEBUG makes the always-armed debug interval emit a heartbeat; ;NODEBUG stops it. Costs
// real time: one bounded interval wait to catch a heartbeat, then one window past an
// interval to prove the next one is silent.
TEST_F(GCodeStreamerLoopback, DebugHeartbeatArrivesAndNoDebugStopsIt) {
  this->connect();
  this->from_component();  // drop the ready banner
  this->send_lines(";DEBUG\n");
  for (int i = 0; i < 8; i++)
    this->pass();
  const std::string on = this->wait_for_interval(" dbug ", DEBUG_INTERVAL_MS);
  EXPECT_GE(count_occurrences(on, " dbug "), 1u);
  this->send_lines(";NODEBUG\n");
  for (int i = 0; i < 8; i++)
    this->pass();
  // The scheduler keeps running the debug job past its period, but debug is now clear, so
  // a whole interval of pumping produces no heartbeat.
  const std::string off = this->pump_intervals(DEBUG_INTERVAL_MS + DEBUG_INTERVAL_MS / 2, nullptr);
  EXPECT_EQ(count_occurrences(off, " dbug "), 0u) << off;
}

// ;LLWARNONLY keeps the link through an over-long line; ;NOLLWARNONLY puts the documented
// close-on-over-long-line posture back.
TEST_F(GCodeStreamerLoopback, LongLineWarnOnlyThenNoWarnOnlyClosesTheLink) {
  this->connect();
  this->drain_connect_burst();
  this->answer("ok\n");  // free the queue
  this->from_component();
  this->send_lines(";LLWARNONLY\n");
  for (int i = 0; i < 8; i++)
    this->pass();
  this->send_lines((std::string(81, 'y') + "\n").c_str());
  // Loopback TCP delivery and the detect-then-warn two-pass split both cost passes; a
  // generous budget keeps the assertion from racing the socket.
  std::string warn_text;
  for (int i = 0; i < 12; i++) {
    this->pass();
    warn_text += this->from_component();
    if (warn_text.find("Line too long") != std::string::npos)
      break;
  }
  EXPECT_NE(warn_text.find("Line too long"), std::string::npos);
  EXPECT_TRUE(this->stream_.state);  // warn-only: link stays up
  this->send_lines(";NOLLWARNONLY\n");
  for (int i = 0; i < 8; i++)
    this->pass();
  this->send_lines((std::string(81, 'z') + "\n").c_str());
  // The close is requested on the pass after the over-long line is detected, and the
  // state edge runs at the top of the pass after that, so pump past both.
  for (int i = 0; i < 20 && this->stream_.state; i++)
    this->pass();
  EXPECT_NE(this->from_component().find("Line too long"), std::string::npos);
  EXPECT_FALSE(this->stream_.state);  // off-switch: over-long line closes again
}

// ;EXIT sends the goodbye text, drops the link, and the configured disconnect_gcode still
// reaches the printer.
TEST_F(GCodeStreamerLoopback, ExitSaysGoodbyeAndRunsTheDisconnectLines) {
  this->connect();
  for (int i = 0; i < 4; i++)
    this->answer("ok\n");  // whole connect burst on the wire, queue free
  const std::string burst = this->sent();
  EXPECT_EQ(burst, frame(0, "M110") + frame(1, "M140S0") + frame(2, "M104S0") + frame(3, "M107"));
  this->from_component();
  this->send_lines(";EXIT\n");
  for (int i = 0; i < 8 && this->stream_.state; i++)
    this->pass();  // the close, then the down-edge that queues the disconnect lines
  EXPECT_NE(this->from_component().find("Bye Bye\n"), std::string::npos);
  EXPECT_FALSE(this->stream_.state);
  // loop() keeps driving the serial side without a peer, so the disconnect lines walk out.
  for (int i = 0; i < 4; i++)
    this->answer("ok\n");
  EXPECT_EQ(this->sent(), burst + frame(0, "M110") + frame(1, "M140S0") + frame(2, "M104S0") + frame(3, "M107"));
}

// A brand new peer must see the plain defaults no matter what the last peer switched on:
// the reset lives on the link edge, not in a keyword. Proves it from the client side so no
// one re-adds duplicate flag resets.
TEST_F(GCodeStreamerLoopback, ReconnectResetsEveryClientToggle) {
  this->connect();
  this->drain_connect_burst();
  this->from_component();
  this->send_lines(";RELAYIN\n;RELAYOUT\n;QUIET\n;LLWARNONLY\n");
  for (int i = 0; i < 12; i++)
    this->pass();  // delivery + one line parsed per pass, covers all four
  // Prove RELAYIN is on for this peer (relayed regardless of ;QUIET).
  this->answer("echo:marked\n");
  EXPECT_NE(this->from_component().find(" recv echo:marked\n"), std::string::npos);
  this->close_peer();
  for (int i = 0; i < 10 && this->stream_.state; i++)
    this->pass();
  EXPECT_FALSE(this->stream_.state);
  for (int i = 0; i < 5; i++)
    this->answer("ok\n");  // walk the disconnect lines out

  this->connect();
  this->drain_connect_burst();
  this->from_component();
  // Quiet off (the line arrives) and relay-in off (no "<ms> recv" stamp) at once; no heartbeat.
  this->answer("echo:plain\n");
  const std::string forwarded = this->from_component();
  EXPECT_NE(forwarded.find("echo:plain\n"), std::string::npos);
  EXPECT_EQ(forwarded.find(" recv "), std::string::npos);
  EXPECT_EQ(forwarded.find(" dbug "), std::string::npos);
  // Relay-out off: the command is framed to the printer but not echoed.
  this->send_lines("M105\n");
  for (int i = 0; i < 10 && this->stream_.queue_count() == 0; i++)
    this->pass();  // wait for M105 to be delivered and queued
  this->answer("ok\n");
  EXPECT_NE(this->sent().find(frame(4, "M105")), std::string::npos);
  this->from_component();
  this->answer("echo:y\n");
  EXPECT_EQ(this->from_component().find(" send "), std::string::npos);
  // Default long-line policy back: an over-long line closes the link.
  this->send_lines((std::string(81, 'q') + "\n").c_str());
  for (int i = 0; i < 20 && this->stream_.state; i++)
    this->pass();
  EXPECT_FALSE(this->stream_.state);
}

// A ';' keyword with an embedded space is matched with its blanks skipped, so "; NOQUIET"
// (a restored off-switch) resumes printer lines just like ";NOQUIET".
TEST_F(GCodeStreamerLoopback, NoQuietWithASpaceAfterTheSemicolonResumesPrinterLines) {
  this->connect();
  this->drain_connect_burst();
  this->from_component();
  this->send_lines(";QUIET\n");
  for (int i = 0; i < 8; i++)
    this->pass();
  this->answer("echo:gone\n");
  EXPECT_EQ(this->from_component().find("echo:gone"), std::string::npos);
  this->send_lines("; NOQUIET\n");
  for (int i = 0; i < 8; i++)
    this->pass();
  this->answer("echo:back\n");
  EXPECT_NE(this->from_component().find("echo:back\n"), std::string::npos);
}

}  // namespace esphome::gcodestreamer::testing

#endif

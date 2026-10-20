#pragma once

#include "esphome/components/async_tcp/async_tcp.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/uart/uart.h"
#include "esphome/core/application.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"

namespace esphome::gcodestreamer {

static constexpr uint8_t MAX_OPTIMISTIC_RESENDS = 5;
static constexpr size_t MAX_COMMAND_LENGTH = 95;
static constexpr size_t MAX_SENT_LINE_LENGTH = MAX_COMMAND_LENGTH + 1 + 1 + 10 + 1 + 3 + 1;
static constexpr uint32_t TEN_SECONDS_MS = 10 * 1000UL;
static constexpr uint32_t DEBUG_INTERVAL_MS = 5 * 1000UL;
static constexpr uint32_t SERIAL_TIMEOUT_MS = 3 * 1000UL;
static constexpr uint32_t TCP_IDLE_TIME_MS = 5 * 60 * 1000UL;
static constexpr uint16_t READ_TIMEOUT_MS = 100;

struct SendLine {
  std::array<char, MAX_COMMAND_LENGTH + 1> text{};
};

class GCodeStreamer : public uart::UARTDevice, public binary_sensor::BinarySensor, public Component {
 public:
  GCodeStreamer(uint16_t port, uint8_t buffer_size) : server_(port), port_(port), buffer_size_(buffer_size) {}
  ~GCodeStreamer() = default;

  void setup() override;
  void loop() override;
  void dump_config() override;
  void on_shutdown() override;
  float get_setup_priority() const override { return setup_priority::LATE; }

 protected:
  void run_maintenance_();
  void run_debug_();
  void write_to_serial_();
  void read_from_serial_();
  void process_tcp_buffer_();
  void end_serial_line_();
  void dispatch_serial_line_(const char *line);
  void serial_in_(const char *line);
  void relay_serial_in_(const char *line);
  void relay_serial_out_(const char *line);
  void send_line_();
  void reset_state_();
  void reset_printer_();
  bool is_queue_empty_() const;
  bool is_queue_full_() const;
  const char *queue_front_() const;
  void queue_pop_();
  void queue_push_(const char *line);
  uint8_t checksum_line_(const char *line) const;

  HighFrequencyLoopRequester high_freq_;

  AsyncServer server_{0};
  AsyncClient *client_{nullptr};
  bool client_connected_{false};
  uint16_t port_;
  uint8_t buffer_size_;
  FixedVector<SendLine> queue_;
  size_t queue_head_{0};
  size_t queue_count_{0};
  std::unique_ptr<char[]> rx_buf_;
  size_t rx_len_{0};
  size_t rx_capacity_{0};
  bool rx_full_flag_{false};
  bool line_too_long_flag_{false};
  char line_to_send_[MAX_COMMAND_LENGTH + 1]{'\n'};
  bool ready_to_send_flag_{true};
  bool resend_last_line_flag_{false};
  bool relay_serial_in_flag_{false};
  bool relay_serial_out_flag_{false};
  bool quiet_flag_{false};
  bool no_exit_flag_{false};
  bool connecting_flag_{false};
  bool disconnecting_flag_{false};
  bool debug_enabled_{false};
  uint16_t optimistic_resends_{0};
  uint32_t printer_timeout_{0};
  uint32_t line_number_{0};
  uint32_t last_send_serial_{0};
  uint32_t last_recv_serial_{0};
  uint32_t last_recv_tcp_{0};
  uint32_t debug_last_{0};
  uint32_t maintenance_last_{0};
  uint16_t loops_{0};

  char serial_line_[MAX_COMMAND_LENGTH + 1]{'\0'};
  size_t serial_line_len_{0};
  uint32_t serial_line_start_{0};
  bool serial_line_overflow_{false};
};

}  // namespace esphome::gcodestreamer

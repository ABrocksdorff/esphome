#include "gcodestreamer.h"

namespace esphome::gcodestreamer {

static const char *const TAG = "GCodeStreamer";

static optional<uint32_t> parse_trailing_uint(const char *line) {
  size_t end = strlen(line);
  size_t start = end;
  while (start > 0 && line[start - 1] >= '0' && line[start - 1] <= '9') {
    start--;
  }
  const size_t len = end - start;
  if (len == 0 || len > 10) {
    return {};
  }
  char digits[11];
  memcpy(digits, line + start, len);
  digits[len] = '\0';
  return parse_number<uint32_t>(digits);
}

static bool starts_with(const char *line, const char *prefix) {
  while (*prefix != '\0') {
    if (*line != *prefix) {
      return false;
    }
    line++;
    prefix++;
  }
  return true;
}

void GCodeStreamer::setup() {
  ESP_LOGCONFIG(TAG, "Setting up ...");
  this->server_.begin();
  this->server_.onClient(
      [this](void * /*unused*/, AsyncClient *new_client) {
        if (new_client == nullptr) {
          return;
        }
        if (this->client_ == nullptr) {
          this->client_ = new_client;
          this->connecting_flag_ = true;

          new_client->onDisconnect(
              [this](void * /*unused*/, AsyncClient *client) {
                this->client_connected_ = false;
                this->disconnecting_flag_ = true;
                this->rx_len_ = 0;
                this->rx_full_flag_ = false;
                this->line_too_long_flag_ = false;
                if (client != nullptr) {
                  delete client;  // NOLINT
                }
                this->client_ = nullptr;
              },
              nullptr);

          new_client->onData(
              [this](void * /*unused*/, AsyncClient *client, void *data, size_t len) {
                if (len == 0 || data == nullptr) {
                  return;
                }
                client->ackLater();
                const auto *buf = static_cast<const uint8_t *>(data);
                size_t free = this->rx_capacity_ - this->rx_len_;
                if (len > free) {
                  len = free;
                  this->rx_full_flag_ = true;
                }
                memcpy(this->rx_buf_.get() + this->rx_len_, buf, len);
                this->rx_len_ += len;
                this->last_recv_tcp_ = millis();
              },
              nullptr);

        } else {
          new_client->onDisconnect(
              [](void * /*unused*/, AsyncClient *client) {
                delete client;  // NOLINT
              },
              nullptr);

          new_client->write("Another client already connected - Bye Bye\n");
          new_client->close(true);
        }
      },
      this);

  this->queue_.init(this->buffer_size_);
  for (uint8_t i = 0; i < this->buffer_size_; i++) {
    this->queue_.push_back(SendLine{});
  }
  this->rx_capacity_ = static_cast<size_t>(this->buffer_size_) * (MAX_COMMAND_LENGTH + 1);
  this->rx_buf_ = std::make_unique<char[]>(this->rx_capacity_);
  this->rx_len_ = 0;

  this->publish_initial_state(false);
  this->maintenance_last_ = millis();
}

void GCodeStreamer::loop() {
  const uint32_t now = App.get_loop_component_start_time();
  this->loops_++;
  // The primary disconnect callback already deleted the AsyncClient and nulled
  // client_ synchronously. Do not touch client_ here; on a same-tick reconnect
  // (A disconnects, B connects before loop runs) client_ points at B.
  if (this->disconnecting_flag_) {
    this->disconnecting_flag_ = false;
    this->high_freq_.stop();
    this->debug_enabled_ = false;
    this->publish_state(false);
    this->reset_printer_();
    ESP_LOGI(TAG, "Client disconnected");
  }
  if (this->connecting_flag_) {
    this->connecting_flag_ = false;
    if (this->client_ == nullptr) {
      // Connect was immediately undone by a disconnect on the same tick.
    } else {
      this->client_connected_ = true;
      this->publish_state(true);
      this->client_->write("GCodeStreamer ready\n");
      this->high_freq_.start();
      this->last_recv_tcp_ = now;
      const IPAddress ip = this->client_->remoteIP();
      char ip_str[16];
      snprintf(ip_str, sizeof(ip_str), "%" PRIu8 ".%" PRIu8 ".%" PRIu8 ".%" PRIu8, ip[0], ip[1], ip[2], ip[3]);
      ESP_LOGI(TAG, "New client connected from %s", ip_str);
      this->reset_printer_();
    }
  }
  this->read_from_serial_();
  this->write_to_serial_();
  this->process_tcp_buffer_();
  if (now - this->maintenance_last_ >= TEN_SECONDS_MS) {
    this->maintenance_last_ = now;
    this->run_maintenance_();
  }
  if (this->debug_enabled_ && now - this->debug_last_ >= DEBUG_INTERVAL_MS) {
    this->debug_last_ = now;
    this->run_debug_();
  }
}

void GCodeStreamer::read_from_serial_() {
  const uint32_t now = App.get_loop_component_start_time();
  while (this->available() > 0) {
    const int b = this->read();
    if (b < 0) {
      break;
    }
    if (b == '\n') {
      this->end_serial_line_();
      this->serial_line_start_ = now;
    } else if (this->serial_line_len_ < MAX_COMMAND_LENGTH) {
      if (this->serial_line_len_ == 0) {
        this->serial_line_start_ = now;
      }
      this->serial_line_[this->serial_line_len_++] = static_cast<char>(b);
    } else {
      this->serial_line_overflow_ = true;
    }
  }
  if (this->serial_line_len_ > 0 && now - this->serial_line_start_ >= READ_TIMEOUT_MS) {
    this->end_serial_line_();
    this->serial_line_start_ = now;
  }
}

void GCodeStreamer::end_serial_line_() {
  if (this->serial_line_overflow_) {
    ESP_LOGW(TAG, "Serial line too long");
  } else {
    this->serial_line_[this->serial_line_len_] = '\0';
    this->dispatch_serial_line_(this->serial_line_);
  }
  this->serial_line_len_ = 0;
  this->serial_line_overflow_ = false;
}

void GCodeStreamer::dispatch_serial_line_(const char *line) {
  if (this->relay_serial_in_flag_) {
    this->relay_serial_in_(line);
  } else if (!this->quiet_flag_) {
    this->serial_in_(line);
  }
  const uint32_t now = App.get_loop_component_start_time();
  this->last_recv_serial_ = now;
  if (starts_with(line, "ok")) {
    this->ready_to_send_flag_ = true;
    this->optimistic_resends_ = 0;
  } else if (starts_with(line, "echo:busy:")) {
    this->printer_timeout_ = now + SERIAL_TIMEOUT_MS;
  } else if (starts_with(line, "Resend:")) {
    this->resend_last_line_flag_ = true;
    auto parsed = parse_trailing_uint(line);
    if (parsed) {
      this->line_number_ = *parsed;
      ESP_LOGI(TAG, "Resend with line number: %" PRIu32, this->line_number_);
    } else {
      ESP_LOGW(TAG, "Resend failed to parse line number: %s", line);
    }
  } else if (starts_with(line, "wait")) {
    if (!this->ready_to_send_flag_) {
      this->ready_to_send_flag_ = true;
      this->printer_timeout_ = now + SERIAL_TIMEOUT_MS;
      this->resend_last_line_flag_ = true;
      if (this->line_number_ > 0) {
        this->line_number_--;
      }
      ESP_LOGW(TAG, "Optimistic resend after wait: %s", this->line_to_send_);
      this->optimistic_resends_++;
    }
  } else if (starts_with(line, "Error")) {
    ESP_LOGW(TAG, "%s", line);
    if (starts_with(line, "Error:checksum")) {
      auto parsed = parse_trailing_uint(line);
      if (parsed) {
        this->line_number_ = *parsed + 1;
      }
      this->resend_last_line_flag_ = true;
      ESP_LOGW(TAG, "Resend after checksum mismatch: %s", this->line_to_send_);
    } else if (starts_with(line, "Error:Line")) {
      auto parsed = parse_trailing_uint(line);
      if (parsed) {
        this->line_number_ = *parsed + 1;
      }
      this->resend_last_line_flag_ = true;
      this->ready_to_send_flag_ = true;
      this->printer_timeout_ = now + SERIAL_TIMEOUT_MS;
      ESP_LOGW(TAG, "Resend after line number mismatch: %s", this->line_to_send_);
    }
  }
}

void GCodeStreamer::serial_in_(const char *line) {
  if (this->client_connected_) {
    char to_send[MAX_COMMAND_LENGTH + 2];
    snprintf(to_send, sizeof(to_send), "%s\n", line);
    this->client_->write(to_send);
  }
}

void GCodeStreamer::relay_serial_in_(const char *line) {
  if (this->client_connected_) {
    char to_send[MAX_COMMAND_LENGTH + 2 + 10 + 6];
    snprintf(to_send, sizeof(to_send), "%" PRIu32 " recv %s\n", this->last_recv_serial_, line);
    this->client_->write(to_send);
    this->serial_in_(line);
  }
}

void GCodeStreamer::relay_serial_out_(const char *line) {
  if (this->client_connected_) {
    char to_send[MAX_SENT_LINE_LENGTH + 10 + 6];
    snprintf(to_send, sizeof(to_send), "%" PRIu32 " send %s\n", this->last_send_serial_, line);
    this->client_->write(to_send);
  }
}

void GCodeStreamer::run_debug_() {
  if (this->client_connected_) {
    char to_send[170];
    snprintf(to_send, sizeof(to_send),
             "%" PRIu32 " dbug bs %zu qs %zu fh %" PRIu32 " l# %" PRIu32 " lc %u rs %" PRIu32 " ss %" PRIu32
             " rt %" PRIu32 "\n",
             App.get_loop_component_start_time(), this->rx_len_, this->queue_count_,
             static_cast<uint32_t>(ESP.getFreeHeap()),  // NOLINT(readability-static-accessed-through-instance)
             this->line_number_, this->loops_, this->last_recv_serial_, this->last_send_serial_,
             this->last_recv_tcp_);
    this->client_->write(to_send);
  }
  this->loops_ = 0;
}

void GCodeStreamer::run_maintenance_() {
  if (this->client_connected_) {
    const uint32_t now = App.get_loop_component_start_time();
    if (this->is_queue_empty_()) {
      if (now > this->last_recv_tcp_ + TCP_IDLE_TIME_MS) {
        if (this->no_exit_flag_) {
          return;
        }
        this->client_->write("Close idle connection\n");
        this->client_->close();
        ESP_LOGI(TAG, "Close idle connection");
      }
    } else if (this->optimistic_resends_ >= MAX_OPTIMISTIC_RESENDS) {
      this->client_->write("Printer off-line, close connection\n");
      this->client_->close();
      ESP_LOGI(TAG, "Printer off-line, close connection");
    }
  }
}

void GCodeStreamer::process_tcp_buffer_() {
  if (this->rx_full_flag_) {
    this->rx_full_flag_ = false;
    this->rx_len_ = 0;
    ESP_LOGE(TAG, "RX buffer full");
    if (this->client_connected_) {
      this->client_->write("RX buffer full\n");
      this->client_->close();
    }
    return;
  }
  if (this->line_too_long_flag_) {
    this->line_too_long_flag_ = false;
    ESP_LOGW(TAG, "Line too long");
    if (this->client_connected_) {
      this->client_->write("Line too long\n");
      this->client_->close();
    }
    return;
  }
  if (this->is_queue_full_() || this->rx_len_ == 0) {
    return;
  }
  const char *begin = this->rx_buf_.get();
  const char *end = begin + this->rx_len_;
  const char *it_line = std::find(begin, end, '\n');
  if (it_line == end) {
    if (this->rx_len_ >= this->rx_capacity_) {
      this->rx_full_flag_ = true;
    }
    return;
  }

  const size_t line_len = static_cast<size_t>(it_line - this->rx_buf_.get());
  if (line_len > MAX_COMMAND_LENGTH) {
    this->line_too_long_flag_ = true;
    return;
  }

  char line[MAX_COMMAND_LENGTH + 1];
  size_t j = 0;
  for (size_t i = 0; i < line_len; i++) {
    const char c = this->rx_buf_.get()[i];
    if (c == '*' || c == ' ' || c == '\t' || c == '\r') {
      continue;
    }
    line[j++] = (c >= 'a' && c <= 'z') ? static_cast<char>(c - 'a' + 'A') : c;
  }
  line[j] = '\0';

  const size_t consumed = line_len + 1;
  memmove(this->rx_buf_.get(), it_line + 1, this->rx_len_ - consumed);
  this->rx_len_ -= consumed;
  if (this->client_ != nullptr) {
    this->client_->ack(consumed);
  }

  if (j == 0) {
    return;
  }

  if (line[0] == ';') {
    if (starts_with(line, ";RELAYIN")) {
      this->relay_serial_in_flag_ = true;
    } else if (starts_with(line, ";RELAYOUT")) {
      this->relay_serial_out_flag_ = true;
    } else if (starts_with(line, ";DEBUG")) {
      this->loops_ = 0;
      this->debug_enabled_ = true;
      this->debug_last_ = App.get_loop_component_start_time();
    } else if (starts_with(line, ";QUIET")) {
      this->quiet_flag_ = true;
    } else if (starts_with(line, ";EXIT")) {
      if (this->client_connected_) {
        this->client_->write("Bye Bye\n");
        this->client_->close();
      }
    } else if (starts_with(line, ";NORELAYIN")) {
      this->relay_serial_in_flag_ = false;
    } else if (starts_with(line, ";NORELAYOUT")) {
      this->relay_serial_out_flag_ = false;
    } else if (starts_with(line, ";NODEBUG")) {
      this->debug_enabled_ = false;
    } else if (starts_with(line, ";NOQUIET")) {
      this->quiet_flag_ = false;
    } else if (starts_with(line, ";NOEXIT")) {
      this->no_exit_flag_ = true;
    }
    return;
  }

  if (starts_with(line, "M117")) {
    return;
  }

  const char *it_comment = static_cast<const char *>(memchr(line, ';', j));
  if (it_comment == nullptr) {
    this->queue_push_(line);
  } else {
    line[it_comment - line] = '\0';
    this->queue_push_(line);
  }
}

void GCodeStreamer::write_to_serial_() {
  const uint32_t now = App.get_loop_component_start_time();
  if (this->ready_to_send_flag_) {
    if (this->resend_last_line_flag_) {
      this->send_line_();
    } else if (!this->is_queue_empty_()) {
      const char *front = this->queue_front_();
      memcpy(this->line_to_send_, front, strlen(front) + 1);
      this->queue_pop_();
      this->send_line_();
    }
  } else if (now > this->printer_timeout_ && this->optimistic_resends_ < MAX_OPTIMISTIC_RESENDS) {
    this->ready_to_send_flag_ = true;
    this->resend_last_line_flag_ = true;
    if (this->line_number_ > 0) {
      this->line_number_--;
    }
    ESP_LOGW(TAG, "Optimistic resend after timeout: %s", this->line_to_send_);
    this->optimistic_resends_++;
  }
}

void GCodeStreamer::send_line_() {
  const uint32_t now = App.get_loop_component_start_time();
  char line_send[MAX_SENT_LINE_LENGTH];
  if (snprintf(line_send, sizeof(line_send), "N%" PRIu32 "%s", this->line_number_, this->line_to_send_) >=
      static_cast<int>(sizeof(line_send))) {
    return;
  }
  snprintf(line_send + strlen(line_send), sizeof(line_send) - strlen(line_send), "*%" PRIu32,
           this->checksum_line_(line_send));
  this->write_str(line_send);
  this->write_byte('\n');
  this->last_send_serial_ = now;
  this->printer_timeout_ = now + SERIAL_TIMEOUT_MS;
  if (this->relay_serial_out_flag_) {
    this->relay_serial_out_(line_send);
  }
  this->resend_last_line_flag_ = false;
  this->ready_to_send_flag_ = false;
  this->line_number_++;
}

void GCodeStreamer::reset_state_() {
  this->flush();

  this->line_to_send_[0] = '\n';
  this->line_to_send_[1] = '\0';
  this->ready_to_send_flag_ = true;
  this->resend_last_line_flag_ = false;
  this->relay_serial_in_flag_ = false;
  this->relay_serial_out_flag_ = false;
  this->quiet_flag_ = false;
  this->no_exit_flag_ = false;
  this->debug_enabled_ = false;
  this->optimistic_resends_ = 0;

  this->queue_head_ = 0;
  this->queue_count_ = 0;
  this->serial_line_len_ = 0;
  this->serial_line_overflow_ = false;
  this->line_number_ = 0;
  this->queue_push_("M110");
}

void GCodeStreamer::reset_printer_() {
  this->reset_state_();
  this->queue_push_("M140S0");
  this->queue_push_("M104S0");
  this->queue_push_("M107");
  this->queue_push_("G28X");
}

void GCodeStreamer::queue_push_(const char *line) {
  if (this->queue_count_ >= this->queue_.capacity()) {
    return;
  }
  const size_t len = std::min(strlen(line), MAX_COMMAND_LENGTH);
  const size_t idx = (this->queue_head_ + this->queue_count_) % this->queue_.capacity();
  memcpy(this->queue_[idx].text.data(), line, len + 1);
  this->queue_count_++;
}

bool GCodeStreamer::is_queue_empty_() const { return this->queue_count_ == 0; }

bool GCodeStreamer::is_queue_full_() const { return this->queue_count_ >= this->queue_.capacity(); }

const char *GCodeStreamer::queue_front_() const { return this->queue_[this->queue_head_].text.data(); }

void GCodeStreamer::queue_pop_() {
  this->queue_head_ = (this->queue_head_ + 1) % this->queue_.capacity();
  this->queue_count_--;
}

uint8_t GCodeStreamer::checksum_line_(const char *line) const {
  uint8_t checksum = 0;
  for (const char *p = line; *p != '\0'; p++) {
    checksum ^= static_cast<uint8_t>(*p);
  }
  return checksum;
}

void GCodeStreamer::dump_config() {
  ESP_LOGCONFIG(TAG, "GCodeStreamer:");
  ESP_LOGCONFIG(TAG, "  TCP Port: %u", this->port_);
  ESP_LOGCONFIG(TAG, "  Buffer up to %u lines", this->buffer_size_);
}

void GCodeStreamer::on_shutdown() {
  if (this->client_connected_) {
    this->client_->write("GCodeStreamer shutdown\n");
    this->client_->close(true);
  }
  if (this->client_ != nullptr) {
    delete this->client_;  // NOLINT
    this->client_ = nullptr;
  }
}

}  // namespace esphome::gcodestreamer

#include "gcodestreamer.h"

#include "esphome/core/application.h"

#include <algorithm>
#include <cinttypes>
#include <cstring>
#include <memory>

namespace esphome::gcodestreamer {

static const char *const TAG = "GCodeStreamer";

void GCodeStreamer::setup() {
  ESP_LOGCONFIG(TAG, "Setting up ...");
  this->link_.begin(TAG);
  this->listener_.begin(TAG);

  this->queue_.init(this->buffer_size_);
  for (uint8_t i = 0; i < this->buffer_size_; i++) {
    this->queue_.push_back(SendLine{});
  }
  this->rx_capacity_ = static_cast<size_t>(this->buffer_size_) * (MAX_COMMAND_LENGTH + 1);
  this->rx_buf_ = std::make_unique<char[]>(this->rx_capacity_);
  this->rx_len_ = 0;

  this->publish_initial_state(false);
  this->maintenance_last_ = App.get_loop_component_start_time();
}

void GCodeStreamer::sync_link_() {
  const bool up = this->link_.connected();
  this->link_was_up_ = up;
  this->rx_len_ = 0;
  this->rx_pending_ = false;
  this->rx_full_flag_ = false;
  this->line_too_long_flag_ = false;
  this->debug_enabled_ = false;
  this->publish_state(up);
  this->reset_printer_();
  if (up) {
    this->high_freq_.start();
    this->tx_drop_logged_ = false;
    this->last_recv_tcp_ = App.get_loop_component_start_time();
    this->write_to_client_("GCodeStreamer ready\n");
    ESP_LOGI(TAG, "Client connected");
  } else {
    this->high_freq_.stop();
    ESP_LOGI(TAG, "Client disconnected");
  }
}

void GCodeStreamer::read_from_client_() {
  if (this->is_queue_full_()) {
    // No slot for a parsed line; TCP flow control throttles the peer. Keep
    // asking: ready() may drop while the bytes still sit in the stack.
    this->rx_pending_ = true;
    return;
  }
  const size_t room = this->rx_capacity_ - this->rx_len_;
  if (room == 0) {
    // process_tcp_buffer_() reports the overflow; keep what it has not parsed.
    this->rx_pending_ = true;
    return;
  }
  const ssize_t got = this->link_.read(reinterpret_cast<uint8_t *>(this->rx_buf_.get() + this->rx_len_), room);
  if (got <= 0) {
    // A dropped link (-1) is handled by sync_link_() on the next pass.
    if (got == 0) {
      this->rx_pending_ = false;
    }
    return;
  }
  this->rx_len_ += static_cast<size_t>(got);
  this->last_recv_tcp_ = App.get_loop_component_start_time();
  this->rx_pending_ = static_cast<size_t>(got) == room;
}

void GCodeStreamer::write_to_client_(const char *text) {
  const size_t len = strlen(text);
  if (this->link_.tx_free() < len) {
    // tx_free() is 0 on a link that just dropped; that is not an overflow.
    if (this->link_.connected() && !this->tx_drop_logged_) {
      this->tx_drop_logged_ = true;
      ESP_LOGW(TAG, "TX buffer full, dropping client output");
    }
    return;
  }
  this->link_.queue(reinterpret_cast<const uint8_t *>(text), len);
}

void GCodeStreamer::loop() {
  const uint32_t now = App.get_loop_component_start_time();
  this->loops_++;
  // link_was_up_ holds the accept until the previous peer's edge has run.
  this->listener_.poll(this->link_, !this->link_was_up_);
  if (this->link_.connected() != this->link_was_up_) {
    this->sync_link_();
  }
  if (this->link_was_up_ && (this->rx_pending_ || this->link_.ready())) {
    this->read_from_client_();
  }
  // The serial side runs without a client: the reset lines queued by a dropped
  // peer still have to reach the printer.
  this->read_from_serial_();
  this->write_to_serial_();
  this->process_tcp_buffer_();
  this->link_.flush_tx();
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
  if (this->link_was_up_) {
    char to_send[MAX_COMMAND_LENGTH + 2];
    snprintf(to_send, sizeof(to_send), "%s\n", line);
    this->write_to_client_(to_send);
  }
}

void GCodeStreamer::relay_serial_in_(const char *line) {
  if (this->link_was_up_) {
    char to_send[MAX_COMMAND_LENGTH + 2 + 10 + 6];
    snprintf(to_send, sizeof(to_send), "%" PRIu32 " recv %s\n", this->last_recv_serial_, line);
    this->write_to_client_(to_send);
    this->serial_in_(line);
  }
}

void GCodeStreamer::relay_serial_out_(const char *line) {
  if (this->link_was_up_) {
    char to_send[MAX_SENT_LINE_LENGTH + 10 + 6];
    snprintf(to_send, sizeof(to_send), "%" PRIu32 " send %s\n", this->last_send_serial_, line);
    this->write_to_client_(to_send);
  }
}

void GCodeStreamer::run_debug_() {
  if (this->link_was_up_) {
    char to_send[170];
    snprintf(to_send, sizeof(to_send),
             "%" PRIu32 " dbug bs %zu qs %zu fh %" PRIu32 " l# %" PRIu32 " lc %u rs %" PRIu32 " ss %" PRIu32
             " rt %" PRIu32 "\n",
             App.get_loop_component_start_time(), this->rx_len_, this->queue_count_,
             static_cast<uint32_t>(RAMAllocator<uint8_t>().get_free_heap_size()), this->line_number_, this->loops_,
             this->last_recv_serial_, this->last_send_serial_, this->last_recv_tcp_);
    this->write_to_client_(to_send);
  }
  this->loops_ = 0;
}

void GCodeStreamer::run_maintenance_() {
  if (this->link_was_up_) {
    const uint32_t now = App.get_loop_component_start_time();
    if (this->is_queue_empty_()) {
      if (now > this->last_recv_tcp_ + TCP_IDLE_TIME_MS) {
        if (this->no_exit_flag_) {
          return;
        }
        this->write_to_client_("Close idle connection\n");
        this->link_.flush_tx();
        this->link_.close();
        ESP_LOGI(TAG, "Close idle connection");
      }
    } else if (this->optimistic_resends_ >= MAX_OPTIMISTIC_RESENDS) {
      this->write_to_client_("Printer off-line, close connection\n");
      this->link_.flush_tx();
      this->link_.close();
      ESP_LOGI(TAG, "Printer off-line, close connection");
    }
  }
}

void GCodeStreamer::process_tcp_buffer_() {
  if (this->rx_full_flag_) {
    this->rx_full_flag_ = false;
    this->rx_len_ = 0;
    ESP_LOGE(TAG, "RX buffer full");
    if (this->link_was_up_) {
      this->write_to_client_("RX buffer full\n");
      this->link_.flush_tx();
      this->link_.close();
    }
    return;
  }
  if (this->line_too_long_flag_) {
    this->line_too_long_flag_ = false;
    ESP_LOGW(TAG, "Line too long");
    if (this->link_was_up_) {
      this->write_to_client_("Line too long\n");
      this->link_.flush_tx();
      this->link_.close();
    }
    return;
  }
  if (this->rx_len_ == 0) {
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
  if (this->is_queue_full_()) {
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
      if (this->link_was_up_) {
        this->write_to_client_("Bye Bye\n");
        this->link_.flush_tx();
        this->link_.close();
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
  snprintf(line_send + strlen(line_send), sizeof(line_send) - strlen(line_send), "*%" PRIu32, checksum_line(line_send));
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

void GCodeStreamer::dump_config() {
  ESP_LOGCONFIG(TAG, "GCodeStreamer:");
  ESP_LOGCONFIG(TAG, "  TCP Port: %u", this->link_.port());
  ESP_LOGCONFIG(TAG, "  Buffer up to %u lines", this->buffer_size_);
}

void GCodeStreamer::on_shutdown() {
  if (this->link_was_up_) {
    this->write_to_client_("GCodeStreamer shutdown\n");
    this->link_.flush_tx();
    this->link_.close();
  }
  this->listener_.close();
}

}  // namespace esphome::gcodestreamer

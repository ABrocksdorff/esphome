#include "rowing_machine.h"

#include "esphome/core/application.h"
#include "esphome/core/log.h"

namespace esphome::rowing_machine {

ESPHOME_LOG_TAG(TAG, "rowing_machine");

#if defined(USE_ESP32) || defined(USE_ESP8266) || defined(USE_HOST)

void RowingMachine::setup() {
  ESP_LOGCONFIG(TAG, "Setting up ...");
  this->pin_->setup();
  this->isr_pin_ = this->pin_->to_isr();
  this->pin_->attach_interrupt(RowingMachine::gpio_intr, this, gpio::INTERRUPT_ANY_EDGE);

  this->pin_is_high_ = this->isr_pin_.digital_read();
  this->init_drag_();
  this->publish_initial_states_();
}

void RowingMachine::loop() {
  const uint32_t now = App.get_loop_component_start_time();
  this->tick_ms_ = now;

  // The silence a spell ends is measured between loop ticks, not against the handler's millis() stamp:
  // this pass and the pass that processed the last edge are the same clock, so the gap is right across
  // the 49.7 day rollover, and it cannot be hidden by a pulse that landed inside a blocked pass.
  if (this->is_running_ && now - this->last_tick_ms_ > this->timeout_us_ / MICROSECONDS_PER_MILLISECOND) {
    ESP_LOGD(TAG, "No pulse for %" PRIu32 " ms, assuming stopped", now - this->last_tick_ms_);
    this->avg_rpm_ = 0.0f;
    this->handle_stopped_();
    // Return without draining. The edges queued during that stall keep their own stamps in the ring and
    // the next pass takes them - the gate no longer holds, the spell is shut - as a spell of their own,
    // instead of integrating the silence into the totals of the one that just closed.
    return;
  }

  // Drain the queue oldest first, so the phase machine sees the pulses in the order they happened.
  // Reading the write position once means an edge arriving during this pass waits for the next one.
  const uint32_t queued = this->total_pulses_;
  if (queued - this->edges_read_ > EDGE_RING_SIZE) {
    // This pass was blocked for longer than a wheel revolution, so the oldest stamps are already
    // overwritten. What survives keeps the interval the handler measured for it, so nothing wrong is
    // measured for the stretch that was lost: its edges simply never reached the force window.
    const uint32_t lost = queued - this->edges_read_ - EDGE_RING_SIZE;
    this->edges_read_ += lost;
    if (this->edges_dropped_ == 0) {
      ESP_LOGW(TAG, "Edge queue overflowed, dropping the oldest %" PRIu32 " flywheel edges", lost);
    }
    this->edges_dropped_ += lost;
  }

  while (this->edges_read_ != queued) {
    const uint32_t slot = this->edges_read_ % EDGE_RING_SIZE;
    // ponytail: copied field by field. The handler can only land on this slot mid-copy once the
    // queue has already overflowed, which the branch above logs; shielding the read would lengthen
    // the window the magnet pulse is deaf to, which costs far more than it saves.
    const volatile EdgeSample &slot_ref = this->edge_ring_[slot];
    const EdgeSample edge{slot_ref.edge_us, slot_ref.edge_ms, slot_ref.period_us};
    this->handle_edge_(edge, this->edges_read_ + 1);
    this->edges_read_++;
  }
}

void RowingMachine::handle_edge_(const EdgeSample &edge, uint32_t pulse) {
  this->edge_ms_ = edge.edge_ms;
  this->edge_microseconds_ = edge.edge_us;
  this->edge_pulse_width_us_ = edge.period_us;
  this->edge_delta_t_ms_ = this->edge_ms_ - this->last_edge_ms_;
  // Recomputed for every queued edge: a pass that drained several of them spends its session clock
  // on the first and nothing on the rest, because last_tick_ms_ moves with each edge taken.
  this->tick_delta_t_ms_ = this->tick_ms_ - this->last_tick_ms_;
  this->total_pulses_at_edge_ = pulse;

  // INFO not DEBUG on purpose: `debug: true` is the user's switch, not the logger's level.
  if (this->verbose_) {
    ESP_LOGI(TAG, "Pulse %" PRIu32 " seq %" PRIu32 " at %" PRIu32 " ms (%" PRIu32 " us) width %" PRIu32 " us", pulse,
             this->debug_pulse_seq_++, this->edge_ms_, this->edge_microseconds_, this->edge_pulse_width_us_);
  }

  if (this->edge_pulse_width_us_ == 0) {
    // The first pulse since boot has no earlier edge to measure a width against, so there is no
    // flywheel speed to take from it yet. The clocks are still anchored on it: the pulse after that
    // measures its gap and its session time from here, not from boot. No rpm figures are invented.
    this->last_edge_ms_ = this->edge_ms_;
    this->last_tick_ms_ = this->tick_ms_;
    this->last_total_pulses_ = this->total_pulses_at_edge_;
    return;
  }

  this->raw_rpm_ =
      static_cast<float>(MICROSECONDS_PER_MINUTE) / (static_cast<float>(this->edge_pulse_width_us_) * this->magnets_);
  this->clamped_rpm_ = this->raw_rpm_;
  this->clamp_rpm_();
  this->avg_rpm_ = this->filter_rpm_ ? this->rpm_filter_.apply(this->clamped_rpm_) : this->clamped_rpm_;

  // The cycle window carries the filtered rpm: raw per-pulse jitter is far wider than the
  // transition band, so the trend the phase machine rides has to come from the smoothed reading.
  this->cycle_window_[this->cycle_window_head_] = CycleReading{this->edge_microseconds_, this->avg_rpm_};
  this->cycle_window_head_ = (this->cycle_window_head_ + 1) % CYCLE_RATE_HISTORY;
  if (this->cycle_window_count_ < CYCLE_RATE_HISTORY) {
    this->cycle_window_count_++;
  }

  // Every accepted pulse joins the force window, release pulses included: at the catch the
  // reference the force needs is the quiet tail before the drive. The interval the rpm was measured
  // over travels with it, because that is what says whether the reference is still honest.
  this->remember_rpm_(this->edge_microseconds_, this->edge_pulse_width_us_,
                      this->clamped_rpm_ > this->raw_rpm_ ? -this->raw_rpm_ : this->raw_rpm_);

  this->handle_running_();
  this->publish_target_();

  this->last_edge_ms_ = this->edge_ms_;
  this->last_tick_ms_ = this->tick_ms_;
  this->last_avg_rpm_ = this->avg_rpm_;
  this->last_clamped_rpm_ = this->clamped_rpm_;
  this->last_total_pulses_ = this->total_pulses_at_edge_;
}

void RowingMachine::clamp_rpm_() {
  if (this->max_deceleration_ <= 0.0f) {
    return;
  }
  // The measured rpm cannot fall faster than the measured coast-down table (model.md §12) allows;
  // max_deceleration_ gives a little rope above that so a short missed pulse is not read as a hard brake.
  const float floor_rpm =
      this->max_deceleration_ * (this->last_clamped_rpm_ - calc_coast_rate(this->last_clamped_rpm_, this->drag_scale_) *
                                                               static_cast<float>(this->edge_delta_t_ms_) / 1000.0f);
  if (this->clamped_rpm_ < floor_rpm) {
    if (this->verbose_) {
      ESP_LOGW(TAG, "rpm %.1f below drag floor %.1f, clamping", this->clamped_rpm_, floor_rpm);
    }
    this->clamped_rpm_ = floor_rpm;
  }
}

void RowingMachine::handle_running_() {
  if (!this->is_running_) {
    this->is_running_ = true;
    if (this->high_freq_loop_) {
      this->high_freq_.start();
      ESP_LOGD(TAG, "High frequency loop requested");
    }
    // The pulse that opens a spell measures the quiet stretch before it, so it carries no
    // speed: the totals integrate from the stop and the readings start one pulse later.
    this->update_speed_raw_(0.0f, this->tick_ms_, false);
    this->log_settings_();
    this->publish_state(true);
  } else {
    this->total_time_ms_ += this->tick_delta_t_ms_;
    this->update_speed_raw_(calc_speed(this->avg_rpm_, this->speed_magic_, this->drag_filter_.value()), this->tick_ms_,
                            true);
  }

  this->update_handle_force_();

  const bool driving = this->is_drive_phase_;
  if (driving) {
    this->handle_drive_phase_();
  } else {
    this->handle_release_phase_();
  }

  // The stream: one sample per accepted pulse, in whichever phase it falls. Unsigned subtraction,
  // so a wrap of the loop clock does not stall it. A pulse that flipped the phase has already sent
  // its boundary marker, which carries the same rpm and gap.
  if (this->is_drive_phase_ == driving && this->curve_enabled_ &&
      this->tick_ms_ - this->last_curve_ms_ >= CURVE_MIN_INTERVAL_MS) {
    this->last_curve_ms_ = this->tick_ms_;
    const uint32_t phase_in_ms = driving ? this->drive_in_ms_ : this->release_in_ms_;
    const uint32_t phase_in_pulses = driving ? this->drive_in_pulses_ : this->release_in_pulses_;
    this->publish_curve_(this->total_pulses_at_edge_ - phase_in_pulses, this->edge_ms_ - phase_in_ms);
  }
}

void RowingMachine::handle_stopped_() {
  if (!this->is_running_) {
    return;
  }
  this->is_running_ = false;
  if (this->high_freq_loop_) {
    this->high_freq_.stop();
    ESP_LOGD(TAG, "High frequency loop released");
  }
  if (this->has_valid_stroke_) {
    // The flywheel kept slowing down after the last release phase was measured.
    const uint32_t duration_ms = this->last_edge_ms_ - this->release_in_ms_;
    if (this->stroke_pending_) {
      // A stroke is normally credited when the drive after it opens, so a spell's last drive would be
      // dropped. Flush it with the same bookkeeping that credit does; the flag says the drive closed,
      // so one still open when the wheel stopped earns nothing.
      this->update_drag_(this->release_in_rpm_, this->last_avg_rpm_, duration_ms, true);
      // Same reason as in the release handler: a wheel that came to rest on the pulse that closed the
      // drive measures no release, and a zero there would dilute the average of the real ones.
      if (duration_ms > 0) {
        this->release_length_filter_.apply(static_cast<float>(duration_ms));
      }
      this->total_strokes_++;
    } else {
      this->update_drag_(this->release_in_rpm_, this->last_avg_rpm_, duration_ms, false);
    }
  }
  this->has_valid_stroke_ = false;
  this->stroke_pending_ = false;
  // A gap longer than the timeout is read as a full stop, so the readings of the spell that
  // just ended are history: a stale filtered rpm or speed would lift the first strokes
  // of the next one. The stroke lengths are kept, as they describe the last completed stroke.
  this->rpm_filter_.reset();
  this->speed_filter_.reset();
  this->handle_force_ = 0.0f;
  this->handle_force_peak_ = 0.0f;
  this->drive_work_j_ = 0.0f;
  this->handle_power_ = 0.0f;
  this->rpm_window_count_ = 0;
  this->rpm_window_head_ = 0;
  this->cycle_window_count_ = 0;
  this->cycle_window_head_ = 0;
  this->cycle_trough_rpm_ = -1.0f;  // no bottom to confirm the first drive against until a reading arrives
  this->cycle_peak_rpm_ = 0.0f;
  this->cycle_drive_swing_rpm_ = 0.0f;
  this->last_avg_rpm_ = 0.0f;
  this->last_clamped_rpm_ = 0.0f;
  // The flywheel came to rest at the last pulse, so the silence up to this pass earns the
  // session no metres and no watt hours: the totals stop where the pulses did.
  this->update_speed_raw_(0.0f, this->last_tick_ms_, false);
  this->set_drive_phase_(false);
  this->set_release_phase_(false);
  this->publish_speed_();
  this->publish_force_();
  this->publish_totals_();
  this->publish_integrals_();
  this->release_in_ms_ = 0;
  this->drive_in_ms_ = 0;
  this->publish_state(false);
  this->log_live_stats_();
}

void RowingMachine::handle_drive_phase_() {
  this->cycle_peak_rpm_ = std::max(this->cycle_peak_rpm_, this->avg_rpm_);
  const float slope = this->cycle_rpm_slope_();
  const uint32_t duration_ms = this->edge_ms_ - this->drive_in_ms_;
  // Metres of cord the drive has paid out so far, not a pulse count: a pulse is 1/magnets of a turn, so
  // one is worth the drum circumference over the magnet count. drum_radius_ is read live, so calibration
  // moves it.
  const uint32_t drive_pulses = this->total_pulses_at_edge_ - this->drive_in_pulses_;
  const float pulse_cord_m = TWO_PI_RAD * this->drum_radius_ / static_cast<float>(this->magnets_);
  const float cord_m = static_cast<float>(drive_pulses) * pulse_cord_m;
  // What the drive has lifted the wheel above where its phase opened. A pull that never did that is a
  // wobble of the fit, not a stroke, whatever ends the phase.
  const float swing_rpm = this->cycle_peak_rpm_ - this->cycle_trough_rpm_;
  const bool lifted = swing_rpm >= std::max(CYCLE_MIN_RISE_RPM, CYCLE_MIN_RISE_FRACTION * this->cycle_trough_rpm_);
  // Whether this drive counts as a pull at all: the wheel has to have been lifted, and the cord it paid
  // out has to be a pull's worth. The length bound sits in front of everything below because the drive
  // publishes its own length, and a number under MIN_DRIVE_CORD_M is a wobble the fit invented.
  const bool counts = lifted && (this->max_drive_cord_m_ == 0.0f || cord_m >= MIN_DRIVE_CORD_M);
  if (this->verbose_) {
    ESP_LOGD(TAG, "Drive pulse %" PRIu32 " rpm %.1f slope %.1f trough %.1f peak %.1f dur %" PRIu32 " ms",
             this->total_pulses_at_edge_, this->avg_rpm_, slope, this->cycle_trough_rpm_, this->cycle_peak_rpm_,
             duration_ms);
  }
  // The drive ends when the pull lets go: the filtered wheel braking at the close rate or harder, and its
  // pull having actually lifted the wheel. A release wobble that only grazed the open band gets no stroke
  // out of that.
  const bool braking = slope < -CYCLE_CLOSE_RATE_RPM_S;
  // The backstop, and only a backstop: the wheel is braking, just too gently for the band because the
  // drag floor is shallow at slow speeds. It waits for the trend to turn, so a pull that is still
  // lifting the wheel is never cut in half, and it cannot open a drive - the rise gate below still has
  // to hold before it closes one, so it can never count a stroke on its own.
  const bool run_over = duration_ms >= MAX_DRIVE_DURATION_MS && slope < 0.0f;
  // The cord bound: no pull can take out more cord than the slide has, and the wheel keeps turning after
  // the handle stops, so a drive that has paid a pull's cord is over whatever the trend says. It ends on
  // the last pulse still inside the bound - the closed drive publishes its own length, and that figure is
  // measured a pulse at a time. It ends the phase on its own because the rise gate cannot hold it open
  // past what is physically possible; the stroke count still rides on the lift, so a wobble cut at the
  // bound stays uncounted.
  const bool cord_out = this->max_drive_cord_m_ > 0.0f && cord_m + pulse_cord_m > this->max_drive_cord_m_;
  if (cord_out || ((braking || run_over) && lifted)) {
    this->release_in_rpm_ = this->avg_rpm_;
    this->release_in_ms_ = this->edge_ms_;
    this->release_in_pulses_ = this->total_pulses_at_edge_;
    // What this drive lifted the wheel, kept for the release in front of the next one: the release gate
    // asks the next drive for a share of it, and zero here says the drive that just closed was a wobble
    // and earns no stroke. Read before the trough moves on.
    this->cycle_drive_swing_rpm_ = counts ? swing_rpm : 0.0f;
    // The stroke this drive earned is only counted when the next drive opens. Keep that debt, so the
    // stop can pay it if no next drive comes.
    this->stroke_pending_ = counts;
    // The rise the next drive must show is measured from the bottom of this one's wheel, and the
    // release from here down is where that bottom will sit.
    this->cycle_trough_rpm_ = this->avg_rpm_;
    if (lifted) {
      if (counts) {
        this->drive_length_filter_.apply(static_cast<float>(duration_ms));
        // The session's watt hours are the sum of the drives' own joules: the same work the
        // handle watts above are the mean of.
        this->total_work_j_ += this->drive_work_j_;
        // The drive's mean handle watts: what its engaged cord carried, over the whole drive length
        // including the pulses the force guard found no honest rate for.
        this->handle_power_ =
            this->drive_work_j_ * static_cast<float>(MILLISECONDS_PER_SECOND) / static_cast<float>(duration_ms);
      }
      if (this->curve_enabled_) {
        this->publish_curve_(drive_pulses, duration_ms);
      }
    }
    this->set_drive_phase_(false);
    if (counts) {
#ifdef USE_SENSOR
      if (this->drive_length_out_ != nullptr) {
        this->drive_length_out_->publish_state(cord_m);
      }
#endif
      this->publish_all_();
    }
    this->set_release_phase_(true);
  }
}

void RowingMachine::handle_release_phase_() {
  const float slope = this->cycle_rpm_slope_();
  const uint32_t duration_ms = this->edge_ms_ - this->release_in_ms_;
  // The bottom of the next pull is the lowest the filtered wheel reaches before its rise. A spell has
  // none to start with, and the pulse that ends its opening silence measures that silence, not the
  // wheel the first pull turns: seed from the reading after it, so a spell's first drive has a real
  // rise to confirm and is not passed for free by a flywheel that never runs backwards.
  if (this->cycle_trough_rpm_ < 0.0f) {
    if (this->edge_delta_t_ms_ <= this->timeout_us_ / MICROSECONDS_PER_MILLISECOND) {
      this->cycle_trough_rpm_ = this->avg_rpm_;
    }
  } else {
    this->cycle_trough_rpm_ = std::min(this->cycle_trough_rpm_, this->avg_rpm_);
  }
  if (this->verbose_) {
    ESP_LOGD(TAG, "Release pulse %" PRIu32 " rpm %.1f slope %.1f trough %.1f dur %" PRIu32 " ms",
             this->total_pulses_at_edge_, this->avg_rpm_, slope, this->cycle_trough_rpm_, duration_ms);
  }
  // A drive opens on the wheel's rise, whenever the fit sees it: no minimum release length in front of
  // the catch any more. It does need a real release behind it, or the count below credits one stroke for
  // every stroke the drive swallows. The fit clears the open band on noise one or two pulses after a
  // close, so a real release means the wheel taking back a share of what the last drive lifted it. The
  // first drive of a spell has no previous lift to measure against, so it opens on the rise alone.
  const bool released = this->cycle_drive_swing_rpm_ <= 0.0f ||
                        this->cycle_peak_rpm_ - this->cycle_trough_rpm_ >=
                            std::max(CYCLE_MIN_RISE_RPM, CYCLE_RELEASE_FRACTION * this->cycle_drive_swing_rpm_);
  if (released && slope > CYCLE_OPEN_RATE_RPM_S) {
    this->set_release_phase_(false);
    this->set_drive_phase_(true);
    // The pull starts here: the peak force, the work total and the peak confirmation the drive
    // closes on all start from this reading.
    this->cycle_peak_rpm_ = this->avg_rpm_;
    this->handle_force_peak_ = 0.0f;
    this->drive_work_j_ = 0.0f;
    if (this->curve_enabled_) {
      this->publish_curve_(0, 0);
    }
    if (this->has_valid_stroke_) {
      // The drive phase is taken from the pulse before the release ended, so the
      // first acceleration sample is not counted twice.
      this->drive_in_ms_ = this->last_edge_ms_;
      this->drive_in_pulses_ = this->last_total_pulses_;
      if (this->curve_enabled_) {
        this->publish_curve_(this->total_pulses_at_edge_ - this->drive_in_pulses_, this->edge_delta_t_ms_);
      }
      // The stroke, the drag figure and the release length only travel with a drive that lifted the
      // wheel: the close leaves the swing at zero for one that did not, so a wobble the cord bound cut
      // short is neither a stroke nor a drag measurement.
      if (this->cycle_drive_swing_rpm_ > 0.0f) {
        // The release ends where the next drive is credited to start: the pulse before this one, whose
        // reading is the last coast figure. Both the rate's span and the phase's own length stop there -
        // up to this edge would credit this magnet gap to the drive that starts here and to the release.
        const uint32_t release_span_ms = this->last_edge_ms_ - this->release_in_ms_;
        this->update_drag_(this->release_in_rpm_, this->last_avg_rpm_, release_span_ms, true);
        // A catch spotted on the pulse straight after the close leaves the release no interval of its
        // own. Skip the sample rather than feed a zero: the average cannot tell a measured 0 ms from a
        // release it never got to measure, and a zero there stops the stroke figures publishing at all.
        if (release_span_ms > 0) {
          this->release_length_filter_.apply(static_cast<float>(release_span_ms));
        }
        this->total_strokes_++;
        this->stroke_pending_ = false;
      }
    } else {
      // The first release end only starts the session: there is no drive behind it to
      // measure a drag against, and it is not a completed stroke either.
      this->has_valid_stroke_ = true;
      this->drive_in_ms_ = this->edge_ms_;
      this->drive_in_pulses_ = this->total_pulses_at_edge_;
    }
  }
}

void RowingMachine::update_speed_raw_(float speed, uint32_t now_ms, bool smooth) {
  this->speed_raw_ = speed;
  if (smooth) {
    this->speed_filter_.apply(speed, now_ms);
  }
  this->distance_integrator_.update(speed, now_ms);
}

void RowingMachine::remember_rpm_(uint32_t edge_us, uint32_t period_us, float rpm) {
  this->rpm_window_[this->rpm_window_head_] = RpmEdge{edge_us, period_us, rpm};
  this->rpm_window_head_ = (this->rpm_window_head_ + 1) % FORCE_RATE_HISTORY;
  if (this->rpm_window_count_ < FORCE_RATE_HISTORY) {
    this->rpm_window_count_++;
  }
}

const RowingMachine::RpmEdge &RowingMachine::rpm_window_slot_(size_t back) const {
  return this->rpm_window_[(this->rpm_window_head_ + FORCE_RATE_HISTORY - back) % FORCE_RATE_HISTORY];
}

const RowingMachine::CycleReading &RowingMachine::cycle_window_slot_(size_t back) const {
  return this->cycle_window_[(this->cycle_window_head_ + CYCLE_RATE_HISTORY - back) % CYCLE_RATE_HISTORY];
}

float RowingMachine::cycle_rpm_slope_() const {
  if (this->cycle_window_count_ < 3) {
    return NAN;  // nothing to fit yet: the phase handlers hold their last decision
  }
  // Walk back from the newest reading to the oldest one inside the window.
  const uint32_t newest_us = this->cycle_window_slot_(1).edge_us;
  size_t count = 1;
  while (count < this->cycle_window_count_ &&
         newest_us - this->cycle_window_slot_(count + 1).edge_us <= CYCLE_RATE_WINDOW_US) {
    count++;
  }
  // ponytail: below ~20 edges a second (the 1 and 4 magnet test rigs, a wheel just restarted)
  // 150 ms holds under 3 readings; fit the newest 3 over whatever span they cover instead of
  // holding the phase shut forever. A 16 magnet wheel at rowing rates always has 3 inside the
  // window, so on the machine this never fires.
  if (count < 3) {
    count = 3;
  }
  const uint32_t base_us = this->cycle_window_slot_(count).edge_us;
  float sx = 0.0f;
  float sy = 0.0f;
  float sxx = 0.0f;
  float sxy = 0.0f;
  for (size_t back = count; back >= 1; back--) {
    const CycleReading &reading = this->cycle_window_slot_(back);
    const float x = static_cast<float>(reading.edge_us - base_us) / 1000000.0f;
    sx += x;
    sy += reading.rpm;
    sxx += x * x;
    sxy += x * reading.rpm;
  }
  const float n = static_cast<float>(count);
  const float den = n * sxx - sx * sx;
  if (den <= 0.0f) {
    return NAN;
  }
  return (n * sxy - sx * sy) / den;
}

float RowingMachine::windowed_rpm_rate_(uint32_t edge_us, float rpm) const {
  // The pulse being processed has just joined the window, so it sits one entry behind the head and
  // the walk starts at the pulse before it. Unsigned subtraction on the microsecond counter stays
  // correct across its rollover, and accepted pulses always carry different edges, so the span is
  // never empty.
  if (this->rpm_window_count_ < 2) {
    return NAN;  // one pulse carries no change
  }
  size_t reference_back = this->rpm_window_count_;  // the widest span the window holds
  for (size_t back = 2; back < this->rpm_window_count_; back++) {
    if (this->rpm_window_slot_(back).rpm < 0.0f) {
      continue;  // a floor-corrected rpm (a missed edge) is a sensor artifact, not a wheel
    }
    if (edge_us - this->rpm_window_slot_(back).edge_us >= FORCE_RATE_WINDOW_US) {
      reference_back = back;
      break;
    }
  }
  const RpmEdge &reference = this->rpm_window_slot_(reference_back);
  // Only the fallback can land on a flagged entry, the scan above steps past them. A flagged entry is
  // still a pulse and its magnitude is still the raw reading; refusing it outright cost 52 % of a
  // clamp-ON drive's pulses their newton, because above ~140 rpm at 16 magnets the sixteen stored
  // pulses cannot reach 700 ms apart and the reference is always the fallback (model.md §15).
  // ponytail: a missed edge carries the same flag and the ring cannot tell the two apart. Measured on
  // the 2026-11-23 capture: none of the 496 flagged fallback references was missed-edge-shaped - the
  // worst of the 2011 firings read 84 % of the floor it missed - so no extra guard is paid for here.
  const float reference_rpm = reference.rpm < 0.0f ? -reference.rpm : reference.rpm;
  const uint32_t span_us = edge_us - reference.edge_us;
  // A pulse's rpm is the mean over the interval that produced it, so subtracting that mean is only
  // honest across a span as wide as the interval it was taken over: at the catch the reference is
  // the long quiet tail before the pull, so the whole of the cord taking up its slack lands in the
  // numerator. The rig's 5.1 kg pull, which cannot pass 50 N, then read 152 N and 164 N. The same
  // stale mean with the window still refilling after a stop reads four figures of newtons. No rate,
  // no newtons. Across a span equal to its own interval the subtraction is just two adjacent
  // intervals, which is honest, so the ceiling carries a quarter of slack for clocks that stamp
  // edges coarser than the timer that measured the period.
  if (reference.period_us > span_us + span_us / 4) {
    return NAN;
  }
  // Nothing old enough: measure across the widest span there is, rather than inventing a rate from
  // one pulse or reading the last one back as zero.
  return (rpm - reference_rpm) * 1e6f / static_cast<float>(span_us);
}

void RowingMachine::update_handle_force_() {
  if (!this->is_drive_phase_) {
    this->handle_force_ = 0.0f;
    return;
  }
  // The rate comes from raw rpm only, across a fixed window: the constants were fit against raw
  // stream slopes (model.md §15), and smoothing the rpm before differentiating scales the
  // acceleration by (1 - exp(-t/tau)) from wherever that smoothing restarted - the catch, where
  // the force peaks. Two consecutive pulses instead of a fixed window over-reads the other way, by
  // (T_prev + T_now) / (2 * T_now), which is the 4x the machine showed at the catch.
  const float rpm_rate = this->windowed_rpm_rate_(this->edge_microseconds_, this->raw_rpm_);
  if (std::isnan(rpm_rate)) {
    this->handle_force_ = 0.0f;
    return;
  }
  this->handle_force_ = calc_handle_force(this->raw_rpm_, rpm_rate, this->inertia_, this->drum_radius_,
                                          this->parasitic_torque_, this->drag_scale_);
  this->handle_force_peak_ = std::max(this->handle_force_peak_, this->handle_force_);
  // Force and rpm are both means over the interval that produced this pulse, so the rectangle over
  // that interval is the honest area under F*v; a trapezoid would pair two different intervals. A
  // braking wheel (negative F) pays work back rather than adding it.
  this->drive_work_j_ += this->handle_force_ * calc_cord_speed(this->raw_rpm_, this->drum_radius_) *
                         static_cast<float>(this->edge_delta_t_ms_) / MILLISECONDS_PER_SECOND;
}

void RowingMachine::update_drag_(float start_rpm, float end_rpm, uint32_t duration_ms, bool to_filter) {
  if (this->verbose_) {
    ESP_LOGD(TAG, "Drag from %.1f to %.1f rpm over %" PRIu32 " ms", start_rpm, end_rpm, duration_ms);
  }
  const float rate = calc_log_rate(start_rpm, end_rpm, duration_ms);
  if (rate >= 0.0f) {
    ESP_LOGW(TAG, "Discarding drag value %.6f", -rate);
    return;
  }
  if (this->verbose_ || duration_ms > this->timeout_us_ / MICROSECONDS_PER_MILLISECOND) {
    ESP_LOGD(TAG, "Drag value: %.6f", -rate);
  }
  if (to_filter) {
    this->drag_filter_.apply(rate);
  }
}

void RowingMachine::init_drag_() {
  this->drag_filter_.reset();
  this->drag_filter_.apply(DEFAULT_DRAG);
}

void RowingMachine::set_drive_phase_(bool active) {
  this->is_drive_phase_ = active;
  if (this->drive_out_ != nullptr) {
    this->drive_out_->publish_state(active);
  }
}

void RowingMachine::set_release_phase_(bool active) {
  if (this->release_out_ != nullptr) {
    this->release_out_->publish_state(active);
  }
}

void RowingMachine::publish_all_() {
  this->publish_totals_();
  this->publish_speed_();
  this->publish_integrals_();
  this->publish_force_();
  this->publish_stroke_stats_();
}

void RowingMachine::publish_speed_() {
#ifdef USE_SENSOR
  const float speed = this->speed_raw_ > 0.0f ? this->speed_filter_.value() : 0.0f;
  if (this->speed_out_ != nullptr) {
    this->speed_out_->publish_state(speed);
  }
  if (this->split_out_ != nullptr) {
    // A stopped boat has no split; as at boot it is reported as zero rather than left at
    // the last rowing pace.
    const float split = calc_time_per_distance(speed, SPLIT_DISTANCE_M);
    this->split_out_->publish_state(std::isnan(split) ? 0.0f : split);
  }
#endif
}

void RowingMachine::publish_force_() {
#ifdef USE_SENSOR
  if (this->force_out_ != nullptr) {
    // The peak of the drive that just ended: by the pulse that closes it the pull is over, so the
    // sample of that instant is not the stroke's figure.
    this->force_out_->publish_state(this->handle_force_peak_);
  }
  if (this->handle_power_out_ != nullptr) {
    // The mean of the drive that just ended, not the watts at the pulse that closed it.
    this->handle_power_out_->publish_state(this->handle_power_);
  }
#endif
}

void RowingMachine::publish_integrals_() {
#ifdef USE_SENSOR
  if (this->distance_out_ != nullptr) {
    this->distance_out_->publish_state(this->distance_integrator_.result());
  }
  if (this->work_out_ != nullptr) {
    this->work_out_->publish_state(this->total_work_j_ / JOULES_PER_WATT_HOUR);
  }
#endif
}

void RowingMachine::publish_totals_() {
#ifdef USE_SENSOR
  if (this->total_time_out_ != nullptr) {
    this->total_time_out_->publish_state(static_cast<float>(this->total_time_ms_) / MILLISECONDS_PER_SECOND);
  }
  if (this->strokes_out_ != nullptr) {
    this->strokes_out_->publish_state(static_cast<float>(this->total_strokes_));
  }
#endif
}

void RowingMachine::publish_stroke_stats_() {
#ifdef USE_SENSOR
  if (this->drag_out_ != nullptr) {
    this->drag_out_->publish_state(-this->drag_filter_.value() * DRAG_SENSOR_SCALE);
  }
  const float drive_ms = this->drive_length_filter_.value();
  const float release_ms = this->release_length_filter_.value();
  if (drive_ms > 0.0f && release_ms > 0.0f) {
    if (this->release_duration_out_ != nullptr) {
      this->release_duration_out_->publish_state(release_ms);
    }
    if (this->drive_duration_out_ != nullptr) {
      this->drive_duration_out_->publish_state(drive_ms);
    }
    if (this->div_ratio_out_ != nullptr) {
      this->div_ratio_out_->publish_state(release_ms / drive_ms);
    }
    if (this->stroke_rate_out_ != nullptr) {
      this->stroke_rate_out_->publish_state(calc_strokes_per_minute(drive_ms, release_ms));
    }
  }
#endif
}

void RowingMachine::publish_target_() {
#ifdef USE_TEXT_SENSOR
  if (this->target_out_ == nullptr || this->distance_integrator_.result() < static_cast<float>(this->next_target_m_)) {
    return;
  }
  char buf[TARGET_JSON_MAX_LEN];
  const size_t len = format_target_json(buf, sizeof(buf), this->next_target_m_, this->total_time_ms_);
  if (len > 0) {
    this->target_out_->publish_state(buf, len);
  }
  this->next_target_m_ += SPLIT_DISTANCE_M;
#endif
}

void RowingMachine::publish_curve_(uint32_t pulses, uint32_t duration_ms) {
#ifdef USE_TEXT_SENSOR
  if (this->curve_out_ == nullptr) {
    return;
  }
  char buf[CURVE_JSON_MAX_LEN];
  const size_t len = format_curve_json(buf, sizeof(buf), pulses, duration_ms, this->raw_rpm_, this->edge_delta_t_ms_,
                                       this->is_drive_phase_, this->handle_force_);
  if (len > 0) {
    this->curve_out_->publish_state(buf, len);
  }
#endif
}

void RowingMachine::publish_initial_states_() {
  this->publish_initial_state(false);
  if (this->drive_out_ != nullptr) {
    this->drive_out_->publish_initial_state(false);
  }
  if (this->release_out_ != nullptr) {
    this->release_out_->publish_initial_state(false);
  }
#ifdef USE_SENSOR
  if (this->speed_out_ != nullptr) {
    this->speed_out_->publish_state(0.0f);
  }
  if (this->split_out_ != nullptr) {
    this->split_out_->publish_state(0.0f);
  }
  if (this->force_out_ != nullptr) {
    this->force_out_->publish_state(0.0f);
  }
  if (this->handle_power_out_ != nullptr) {
    this->handle_power_out_->publish_state(0.0f);
  }
  if (this->distance_out_ != nullptr) {
    this->distance_out_->publish_state(0.0f);
  }
  if (this->work_out_ != nullptr) {
    this->work_out_->publish_state(0.0f);
  }
  if (this->strokes_out_ != nullptr) {
    this->strokes_out_->publish_state(0.0f);
  }
  if (this->total_time_out_ != nullptr) {
    this->total_time_out_->publish_state(0.0f);
  }
  if (this->drag_out_ != nullptr) {
    this->drag_out_->publish_state(-this->drag_filter_.value() * DRAG_SENSOR_SCALE);
  }
#endif
}

void RowingMachine::reset() {
  this->total_time_ms_ = 0;
  this->total_strokes_ = 0;
  this->debug_pulse_seq_ = 0;
  this->next_target_m_ = SPLIT_DISTANCE_M;
  this->rpm_filter_.reset();
  this->speed_filter_.reset();
  this->handle_force_ = 0.0f;
  this->handle_force_peak_ = 0.0f;
  this->drive_work_j_ = 0.0f;
  this->handle_power_ = 0.0f;
  this->drive_length_filter_.reset();
  this->release_length_filter_.reset();
  this->distance_integrator_.reset();
  this->total_work_j_ = 0.0f;
  this->init_drag_();
  // The flywheel pulse counter is deliberately left alone: every stroke measure is a
  // difference, and zeroing it mid-stroke would wrap the next drive length.
  if (!this->is_running_) {
    this->publish_initial_states_();
  } else {
    // Still rowing: anchor the stroke in progress at the last pulse, seed the live averages
    // with the current values and re-publish instead of reporting the zeroed boot states.
    this->rpm_filter_.apply(this->clamped_rpm_);
    this->speed_filter_.seed(this->speed_raw_, this->tick_ms_);
    // The force window is deliberately kept: it still holds the pulses of the stroke in progress,
    // which is what the next rate is measured against.
    this->drive_in_ms_ = this->edge_ms_;
    this->drive_in_pulses_ = this->total_pulses_at_edge_;
    this->release_in_ms_ = this->edge_ms_;
    this->release_in_pulses_ = this->total_pulses_at_edge_;
    this->release_in_rpm_ = this->avg_rpm_;
    this->has_valid_stroke_ = false;
    this->stroke_pending_ = false;
    this->publish_state(true);
    const bool driving = this->is_drive_phase_;
    this->set_drive_phase_(driving);
    this->set_release_phase_(!driving);
    this->publish_all_();
  }
  ESP_LOGD(TAG, "Session reset");
}

void RowingMachine::log_settings_() const {
  ESP_LOGD(TAG, "Rowing started: speed magic %.4f, magnets %u", this->speed_magic_, this->magnets_);
  this->log_live_stats_();
}

void RowingMachine::log_live_stats_() const {
  if (this->max_deceleration_ > 0.0f) {
    ESP_LOGD(TAG, "Max deceleration factor: %.6f", this->max_deceleration_);
  } else {
    ESP_LOGD(TAG, "Max deceleration clamp disabled");
  }
  ESP_LOGD(TAG, "Current drag: %.1f", -this->drag_filter_.value() * DRAG_SENSOR_SCALE);
}

void RowingMachine::dump_config() {
  LOG_BINARY_SENSOR("", "Rowing Machine", this);
  LOG_PIN("  Pin: ", this->pin_);
  ESP_LOGCONFIG(TAG, "  Magnets: %u", this->magnets_);
  ESP_LOGCONFIG(TAG, "  Filtering pulses shorter than %" PRIu32 " µs", this->filter_us_);
  ESP_LOGCONFIG(TAG, "  Assuming stopped after %" PRIu32 " ms without a pulse",
                this->timeout_us_ / MICROSECONDS_PER_MILLISECOND);
  ESP_LOGCONFIG(TAG, "  Speed magic: %.4f", this->speed_magic_);
  ESP_LOGCONFIG(TAG,
                "  Drive force: inertia %.2f kg m^2, drum radius %.3f m, parasitic torque %.2f N m, "
                "coast scale %.2f",
                this->inertia_, this->drum_radius_, this->parasitic_torque_, this->drag_scale_);
  if (this->max_deceleration_ > 0.0f) {
    ESP_LOGCONFIG(TAG, "  Max deceleration factor: %.6f", this->max_deceleration_);
  } else {
    ESP_LOGCONFIG(TAG, "  Max deceleration clamp disabled");
  }
  if (this->high_freq_loop_) {
    ESP_LOGCONFIG(TAG, "  High frequency loop while rowing");
  }
  if (this->curve_enabled_) {
    ESP_LOGCONFIG(TAG, "  Force curve stream enabled");
  }
}

void IRAM_ATTR RowingMachine::gpio_intr(RowingMachine *machine) {
  // Both clocks are read first, so every measurement in the handler shares one instant.
  // The two are kept apart on purpose: the microsecond counter rolls over every 71 minutes,
  // so a gap in it is only ever measured against another microsecond stamp.
  const uint32_t now_us = micros();
  const uint32_t now_ms = millis();
  record_edge(machine, machine->isr_pin_.digital_read(), now_us, now_ms);
}

void IRAM_ATTR RowingMachine::record_edge(RowingMachine *machine, bool level, uint32_t now_us, uint32_t now_ms) {
  // Ignore bouncing edges and leave the handler as early as possible.
  if (level == machine->pin_is_high_) {
    return;
  }
  // Only count an edge once the level has held for the configured filter time.
  if (machine->has_detected_edge_ && (now_us - machine->last_detected_edge_us_ > machine->filter_us_)) {
    if (level) {
      machine->pin_is_high_ = true;
    } else {
      // A pulse is complete when a long enough low level follows a valid one.
      const uint32_t period_us =
          machine->has_valid_low_edge_ ? machine->last_detected_edge_us_ - machine->last_valid_low_edge_us_ : 0;
      machine->has_valid_low_edge_ = true;
      machine->last_valid_low_edge_us_ = machine->last_detected_edge_us_;
      machine->pin_is_high_ = false;
      // Queued last, so loop() never sees an edge whose stamps are not written yet.
      queue_edge(machine, machine->last_detected_edge_us_, now_ms, period_us);
    }
  }
  machine->has_detected_edge_ = true;
  machine->last_detected_edge_us_ = now_us;
}

#endif  // USE_ESP32 || USE_ESP8266 || USE_HOST

}  // namespace esphome::rowing_machine

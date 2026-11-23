#pragma once

#include <algorithm>
#include <array>
#include <cinttypes>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdint>

#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"

#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif
#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif
#if defined(USE_ESP32) || defined(USE_ESP8266) || defined(USE_HOST)
#include "esphome/core/gpio.h"
#endif

namespace esphome::rowing_machine {

static constexpr uint32_t MICROSECONDS_PER_MILLISECOND = 1000;
static constexpr uint32_t MICROSECONDS_PER_MINUTE = 60000000;
static constexpr uint32_t MILLISECONDS_PER_SECOND = 1000;
static constexpr uint32_t MILLISECONDS_PER_MINUTE = 60000;
static constexpr uint32_t MILLISECONDS_PER_HOUR = 3600000;
// The firmware floors both periods at a millisecond; __init__.py rejects less outright.
static constexpr uint32_t MIN_FILTER_US = MICROSECONDS_PER_MILLISECOND;
static constexpr uint32_t MIN_TIMEOUT_US = MICROSECONDS_PER_MILLISECOND;
static constexpr uint8_t MIN_MAGNETS = 1;
static constexpr uint8_t MAX_MAGNETS = 64;  // the schema limit in __init__.py
// The runtime setters clamp to the bounds cv.float_range validates in __init__.py.
static constexpr float MIN_SPEED_MAGIC = 1.0f;
static constexpr float MAX_SPEED_MAGIC = 3.0f;
static constexpr float MIN_POWER_MAGIC = 1.0f;
static constexpr float MAX_POWER_MAGIC = 5.0f;
static constexpr float MIN_DECELERATION = 0.0f;
static constexpr float MAX_DECELERATION = 1.0f;
// The drive force model (model.md §15). Measured on the machine to about a tenth; the runtime
// setters clamp to the bounds cv.float_range validates in __init__.py.
static constexpr float MIN_INERTIA = 0.1f;
static constexpr float MAX_INERTIA = 5.0f;
// kg m^2, flywheel plus the water it drags, from the 5.1 kg pulley rig: a known 49.7 N at the
// handle against the wheel's own acceleration. The rig is good to about +-0.05, the recorded pulls
// in the unit tests resolve +-0.1 (model.md §16).
static constexpr float DEFAULT_INERTIA = 1.30f;
static constexpr float MIN_PARASITIC_TORQUE = 0.0f;
static constexpr float MAX_PARASITIC_TORQUE = 5.0f;
static constexpr float DEFAULT_PARASITIC_TORQUE = 1.00f;  // N m, return band plus cord path
static constexpr float MIN_DRUM_RADIUS = 0.01f;
static constexpr float MAX_DRUM_RADIUS = 0.2f;
// m, the groove the cord rides in. The same figure is repeated as DEFAULT_DRUM_RADIUS in
// __init__.py, so both have to move together.
static constexpr float DEFAULT_DRUM_RADIUS = 0.0575f;
static constexpr float MIN_DRAG_SCALE = 0.0f;
static constexpr float MAX_DRAG_SCALE = 3.0f;
static constexpr float DEFAULT_DRAG_SCALE = 1.0f;
// rpm -> rad/s
static constexpr float RPM_TO_RAD_PER_S = 0.10471976f;
// rad in a whole turn; one turn of the drum pays out TWO_PI_RAD * drum_radius of cord
static constexpr float TWO_PI_RAD = 6.2831853f;
// Coast-down rate of the free flywheel in rpm per second, one entry every 12.5 rpm, 0 to 312.5 rpm -
// the highest wheel this machine has been measured turning (model.md §12). The entries at 25 rpm and
// above are the ones the old grid measured; the 12.5 rpm steps between them are their straight-line
// midpoints, so nothing above 50 rpm changes shape. The step halves because the coast-down fit
// (model.md §12, three coasts from 310 rpm to a dead stop) shows a 3.3-4.4 rpm/s PLATEAU across
// 12.5-37.5 rpm: a constant-torque floor that a 0 at 0 rpm and 2.3 at 25 rpm cannot both hold.
static constexpr float DRAG_TABLE_STEP_RPM = 12.5f;
inline constexpr std::array<float, 26> DRAG_TABLE_RPM_PER_S{
    0.0f,  3.3f,  3.7f,  4.4f,  6.5f,  9.2f,   11.9f,  16.8f,  21.6f,  28.6f,  35.5f,  44.4f,  53.3f,
    61.6f, 70.0f, 77.5f, 85.0f, 92.9f, 100.8f, 109.2f, 117.5f, 126.2f, 134.9f, 143.9f, 153.0f, 162.0f};
// The cycle state machine reads the flywheel's trend, not its step-to-step direction: the least
// squares slope of the clamped, filtered rpm across this window. 150 ms holds 5-7 edges of the
// 16 magnet wheel at rowing rates (25-40 ms apart at 150-240 rpm), long enough to see a pull start
// and short enough to catch the coast before the next pull.
static constexpr uint32_t CYCLE_RATE_WINDOW_US = 150000;
// The band the trend has to clear to flip a phase. Raw per-pulse rpm jitters +-15 rpm at 25 ms
// spacing, which is +-600 rpm/s step to step and +-100 rpm/s across a 150 ms fit - far above any
// sane threshold - so the fit uses the clamped and filtered rpm, whose noise sits under
// +-10 rpm/s. The slowest recorded pulls still run +50 rpm/s, and every coast in the 16 magnet
// capture reads -29 rpm/s or steeper.
static constexpr float CYCLE_OPEN_RATE_RPM_S = 25.0f;
static constexpr float CYCLE_CLOSE_RATE_RPM_S = 25.0f;
// A drive only closes once its pull actually turned the wheel: the filtered rpm must peak this far
// above where the phase opened (15 rpm at low speeds, 10 % of a fast wheel). Without it a release
// wobble that grazed the open band counts itself a stroke at ~1.4 s, which is the exact hum the
// duration floors used to break into a stroke-rate limit cycle.
static constexpr float CYCLE_MIN_RISE_RPM = 15.0f;
static constexpr float CYCLE_MIN_RISE_FRACTION = 0.10f;
// How much of the last drive's lift the release has to take back before a new drive may open. The fit
// clears its own open band on noise one or two pulses after any close - on the 16 magnet 16 spm capture
// the least-squares slope runs +-140 rpm/s across a quiet release - and a drive opened that soon has no
// release of its own: it is still open when the next catch comes, and it is credited one stroke for
// every stroke it swallowed. It is measured against the lift of the drive it follows, so a warm-up pull
// and a hard one are asked for the same shape of curve. 30 % is mid-plateau: 20 % to 50 % all score the
// same 21 strokes on that capture, against the 3 it counted before.
static constexpr float CYCLE_RELEASE_FRACTION = 0.30f;
// Backstop for the drive the fit never brings back negative: below ~90 rpm the drag floor caps the
// braking under the close band, so a gentle pull at a slow wheel would otherwise sit in the drive
// phase for ever and no stroke would ever be counted. Longer than any drive a rower makes: the seven
// real pulls of the capture ran 0.20-0.65 s and took up 0.2-0.8 m of cord (the cord wraps the
// 0.0575 m drum direct, no gearing, 0.361 m per flywheel revolution), and the slowest sane warm-up
// rate, 16 spm, gives a drive of about 1.5 s. It waits for the trend to turn, so a pull still lifting
// the wheel is never cut in half. Closing a drive is not counting a stroke: opening still needs the
// +band and the counted stroke still needs the rise confirmation, so this cannot set the stroke rate
// the way the 500/750 ms floors it replaces free-ran at their own sum.
static constexpr uint32_t MAX_DRIVE_DURATION_MS = 2000;
// The cord a pull can take out, which the wheel cannot see. The handle stops at the end of its pull and
// the flywheel goes on turning on its own inertia, so a drive that has paid out this much cord is over
// whatever the trend says. The machine's pulls run 0.8-1.1 m from catch to finish and cannot pass 1.2 m,
// and this is the slide's own cord out. It is a bound and never a floor, so a short pull stays short.
// Without it the drive runs on into the recovery - on the 16 magnet 16 spm capture twelve of the
// twenty-one drives ran past 1.2 m, and one reached 2.73 m, because the least-squares slope never fell
// under the close band.
static constexpr float MAX_DRIVE_CORD_M = 1.10f;
// A drive that closed with less cord out than this is not a pull. Such a drive still ends its phase,
// because a phase left open swallows the next pull, and earns nothing else - no stroke, no published
// length, no drag figure, no drive-mean watts, no stroke rate.
// The floor sits at 0.50 m because that is where a coast cannot reach. A freely spinning flywheel at
// 150-185 rpm still pays 0.34-0.38 m inside the 255-290 ms it takes the fit to call that drive over,
// so anything down at a drum turn (0.361 m) lets those phantoms through and they count as strokes: the
// 10 pull capture published four of them at 0.34, 0.36, 0.38 and 0.34 m, against real pulls in the same
// runs measuring 0.65-1.08 m.
// What that costs: a deliberate half-slide pull shorter than 0.50 m is no longer counted as a stroke.
static constexpr float MIN_DRIVE_CORD_M = 0.50f;
// Filtered readings kept for the fit. 8 cover the window for every wheel the schema allows; when
// 150 ms holds fewer than 3 (wheels below ~20 edges/s: the 1 and 4 magnet test rigs), the fit
// takes the newest 3 over whatever span they have - see cycle_rpm_slope_.
// ponytail: 64 bytes; the fit never needs more edges than 150 ms of them
static constexpr size_t CYCLE_RATE_HISTORY = 8;
// A rowing split is 500 m of boat travel; the passed-split targets step by the same.
static constexpr uint32_t SPLIT_DISTANCE_M = 500;
// The stored drag is a per-millisecond log decay rate; the scales turn it into the
// number the speed formula and the drag sensor report.
static constexpr float DRAG_SPEED_SCALE = 1000.0f;
static constexpr float DRAG_SENSOR_SCALE = 1000000.0f;
// Seeds the drag model at boot and on a reset; the drag sensor reports 300.
static constexpr float DEFAULT_DRAG = -0.0003f;
// Exponential moving average strengths: the lower the value, the slower a reading
// follows the input.
static constexpr float RPM_FILTER_ALPHA = 0.6f;
static constexpr float DRAG_FILTER_ALPHA = 0.3f;
static constexpr float DURATION_FILTER_ALPHA = 0.3f;
// Time constants of the live readings, in milliseconds. A drive and the release that
// follows it swing the flywheel, so the reading is smoothed over about one stroke cycle.
static constexpr uint32_t SPEED_SMOOTHING_MS = 5000;
static constexpr uint32_t POWER_SMOOTHING_MS = 5000;
// The force's rpm rate is taken across at least this much time (700 ms) rather than across two
// consecutive pulses. Each pulse's rpm is the average over the interval that produced it, so two
// pulses divide a change that took the earlier, longer interval by the new shorter one: an
// over-read of (T_prev + T_now) / (2 * T_now), which on the machine reaches 4x at the catch where
// the pulse period falls from half a second to a sixth of it. The width is also the sampling noise:
// at 45 rpm with 4 magnets a quarter turn is 300 ms, so a 300 ms window compares two pulses and read
// 48-78 % sample to sample on the pulley rig's unchanging pull, while 700 ms covers about three
// pulses, 11-31 %, with the six recorded pulls' means within 12 % of the known force (§15-§16).
static constexpr uint32_t FORCE_RATE_WINDOW_US = 700000;
// How many pulses the window holds. The widest span it can offer is FORCE_RATE_HISTORY - 1 gaps, so
// 16 entries reach 700 ms back down to a 46.7 ms period: about 321 rpm at 4 magnets, 80 rpm at 16.
// Faster than that falls back to the oldest stored pulse, which only shortens the span; its own interval is what
// decides whether the rate it carries is usable (see `windowed_rpm_rate_`).
// ponytail: 16 samples is 192 bytes of RAM; raise it if a build spins a much faster disc
static constexpr size_t FORCE_RATE_HISTORY = 16;
// Caps the flywheel pulse stream; each sample is a blocking text_sensor send to the native API. The
// phase boundary samples are deliberately not throttled: they carry the stroke shape. 25 ms passes
// every edge of a 16 magnet wheel up to 150 rpm (60 / (16 magnets * 0.025 s)); above that the stream
// thins again, worst case 40 sends a second of at most CURVE_JSON_MAX_LEN characters.
// ponytail: fixed rate, a config knob only if someone needs a different one
static constexpr uint32_t CURVE_MIN_INTERVAL_MS = 25;
// Worst case for one stream sample is 91 characters, so the buffer needs 92 with the NUL: 40 of
// braces, commas and key names; p, ms and gap at ten digits each (the uint32 extremes,
// unsigned so no sign); rpm at seven, because the pulse filter floors a gap at 1 ms and
// 60 000 000 / 1000 is under 60 000 rpm; the drive flag at one; and F at one decimal, thirteen for
// its schema ceiling with the minus - a raw rpm under 60 000 can change by that much across the
// 1 ms gap floor, so the largest figure is 5 kg m^2 * 60 000 000 rpm/s * 2*pi/60 / 0.01 m, about
// 3.1e9 newtons, ten digits, a point and a decimal, and F is negative whenever the cord is engaged
// while the wheel is braking.
static constexpr size_t CURVE_JSON_MAX_LEN = 92;
// Worst case for the target JSON is 32 characters, so two bytes are spare.
static constexpr size_t TARGET_JSON_MAX_LEN = 34;

/// Exponential moving average of one value stream that can be restarted.
///
/// Same arithmetic as sensor::ExponentialMovingAverageFilter with send_every=1, but
/// without a Sensor parent, a filter chain or any allocation.
struct EmaFilter {
  explicit EmaFilter(float alpha) : alpha_(alpha) {}

  /// Forget the accumulated value; the next sample becomes the new average.
  void reset() { this->value_ = NAN; }
  /// Push the average towards `sample` and return the new average.
  float apply(float sample) {
    if (std::isnan(sample)) {
      return this->value_;
    }
    this->value_ = std::isnan(this->value_) ? sample : (this->alpha_ * sample) + ((1.0f - this->alpha_) * this->value_);
    return this->value_;
  }
  /// NAN while no sample has been applied.
  float value() const { return this->value_; }

 protected:
  float alpha_;
  float value_{NAN};
};

/// Exponential moving average that forgets at a rate set in time rather than in samples, so
/// the smoothing of a reading does not change with the pulse rate or the magnet count.
///
/// `tau_ms` is the time constant: one tau after a step change the average still holds two
/// thirds of the old value.
struct TimedEmaFilter {
  explicit TimedEmaFilter(uint32_t tau_ms) : tau_ms_(tau_ms) {}

  /// Forget the accumulated value; the next sample starts it again.
  void reset() { this->value_ = NAN; }
  /// Start the average over at `sample`, measured at `now_ms`.
  void seed(float sample, uint32_t now_ms) {
    this->value_ = sample;
    this->last_ms_ = now_ms;
  }
  /// Push the average towards `sample`, taken `now_ms` minus the previous sample's instant
  /// later, and return the new average. The first sample after a reset starts the average.
  float apply(float sample, uint32_t now_ms) {
    if (std::isnan(sample)) {
      return this->value_;
    }
    if (std::isnan(this->value_)) {
      this->seed(sample, now_ms);
    } else {
      const float dt = static_cast<float>(now_ms - this->last_ms_);
      const float alpha = 1.0f - expf(-dt / static_cast<float>(this->tau_ms_));
      this->value_ = (alpha * sample) + ((1.0f - alpha) * this->value_);
      this->last_ms_ = now_ms;
    }
    return this->value_;
  }
  /// NAN while no sample has been applied.
  float value() const { return this->value_; }

 protected:
  uint32_t tau_ms_;
  float value_{NAN};
  uint32_t last_ms_{0};
};

/// Trapezoidal integrator of a value stream, over time between its own updates.
///
/// `scale` converts the elapsed milliseconds into the value's own time base, so
/// integrating m/s with scale 1/1000 accumulates metres.
struct TrapezoidIntegrator {
  explicit TrapezoidIntegrator(float scale) : scale_(scale) {}

  void update(float value, uint32_t now_ms) {
    if (std::isnan(value)) {
      return;
    }
    if (this->primed_) {
      const float dt_ms = static_cast<float>(now_ms - this->last_ms_);
      this->result_ += dt_ms * this->scale_ * ((this->last_value_ + value) / 2.0f);
    }
    this->last_value_ = value;
    this->last_ms_ = now_ms;
    this->primed_ = true;
  }

  float result() const { return this->result_; }
  void reset() {
    this->result_ = 0.0f;
    this->last_value_ = 0.0f;
    this->last_ms_ = 0;
    this->primed_ = false;
  }

 protected:
  float scale_;
  float result_{0.0f};
  float last_value_{0.0f};
  uint32_t last_ms_{0};
  bool primed_{false};
};

/// Boat speed in m/s from the flywheel rpm, the wheel travel per revolution
/// (`speed_magic`) and the stored (negative) drag rate.
inline float calc_speed(float rpm, float speed_magic, float drag) {
  if (rpm <= 0.0f) {
    return 0.0f;
  }
  return (speed_magic / 60.0f) * rpm * std::cbrt(-drag * DRAG_SPEED_SCALE);
}

/// Power in W to move the boat at `speed`.
inline float calc_power(float speed, float power_magic) {
  if (speed <= 0.0f) {
    return 0.0f;
  }
  return speed * speed * speed * power_magic;
}

/// Seconds to cover `distance` metres at `speed`; NAN when the boat is stopped.
inline float calc_time_per_distance(float speed, float distance) {
  if (speed <= 0.0f) {
    return NAN;
  }
  return distance / speed;
}

/// Average log rate of change per millisecond between two rpm samples. Negative
/// when the flywheel slowed down, which is what the drag model stores.
inline float calc_log_rate(float start_rpm, float end_rpm, uint32_t duration_ms) {
  if (duration_ms == 0 || start_rpm <= 0.0f || end_rpm <= 0.0f) {
    return 0.0f;
  }
  return std::log(end_rpm / start_rpm) / static_cast<float>(duration_ms);
}

/// rpm reached after `duration_ms` at the log rate `rate`.
inline float calc_rpm_after_rate(float rpm, float rate, uint32_t duration_ms) {
  return rpm * std::exp(rate * static_cast<float>(duration_ms));
}

/// Coast-down rate the free flywheel shows at `rpm`, in rpm per second: the measured table
/// linearly interpolated and scaled by `drag_scale`. A lookup outside the table's span reads
/// its nearest end rather than extrapolating further.
inline float calc_coast_rate(float rpm, float drag_scale) {
  const float index = rpm / DRAG_TABLE_STEP_RPM;
  if (index <= 0.0f) {
    return DRAG_TABLE_RPM_PER_S.front() * drag_scale;
  }
  if (index >= static_cast<float>(DRAG_TABLE_RPM_PER_S.size() - 1)) {
    return DRAG_TABLE_RPM_PER_S.back() * drag_scale;
  }
  const size_t lower = static_cast<size_t>(index);
  const float weight = index - static_cast<float>(lower);
  const float rate =
      DRAG_TABLE_RPM_PER_S[lower] + weight * (DRAG_TABLE_RPM_PER_S[lower + 1] - DRAG_TABLE_RPM_PER_S[lower]);
  return rate * drag_scale;
}

/// Handle force in newtons while the cord is engaged: what it costs to accelerate the flywheel,
/// to hold the water off it at this speed, and to pay the band and the cord path. `rpm_rate` is
/// the rate of change of the same rpm reading it is handed, in rpm per second.
inline float calc_handle_force(float rpm, float rpm_rate, float inertia, float drum_radius, float parasitic_torque,
                               float drag_scale) {
  const float omega_rate = (rpm_rate + calc_coast_rate(rpm, drag_scale)) * RPM_TO_RAD_PER_S;
  return (inertia * omega_rate + parasitic_torque) / drum_radius;
}

/// Cord speed in m/s at the handle: the drum surface's speed at this flywheel rpm.
inline float calc_cord_speed(float rpm, float drum_radius) {
  if (rpm <= 0.0f) {
    return 0.0f;
  }
  return drum_radius * RPM_TO_RAD_PER_S * rpm;
}

/// Strokes per minute for a drive and a release phase of the given lengths.
inline float calc_strokes_per_minute(float drive_ms, float release_ms) {
  const float cycle_ms = drive_ms + release_ms;
  if (cycle_ms <= 0.0f) {
    return 0.0f;
  }
  return static_cast<float>(MILLISECONDS_PER_MINUTE) / cycle_ms;
}

/// One sample of the flywheel stream, as
/// `{"p":..,"ms":..,"rpm":..,"gap":..,"drive":0|1,"F":..}`. `p` and `ms` count the pulses and
/// milliseconds since the phase `drive` names opened, `gap` is the milliseconds since the
/// previous accepted pulse, `rpm` the rate over that gap before any filtering and `F` the handle
/// force in newtons for that pulse, unsmoothed and zero outside a drive phase.
/// Returns the number of characters written, or 0 if the buffer was too small.
inline size_t format_curve_json(char *buf, size_t size, uint32_t pulses, uint32_t duration_ms, float rpm,
                                uint32_t gap_ms, bool drive, float newtons) {
  const int written = snprintf(
      buf, size, R"({"p":%)" PRIu32 R"(,"ms":%)" PRIu32 R"(,"rpm":%.1f,"gap":%)" PRIu32 R"(,"drive":%d,"F":%.1f})",
      pulses, duration_ms, rpm, gap_ms, drive ? 1 : 0, newtons);
  if (written < 0 || static_cast<size_t>(written) >= size) {
    return 0;
  }
  return static_cast<size_t>(written);
}

/// A passed split time, as `{"m":..,"ms":..}`.
/// Returns the number of characters written, or 0 if the buffer was too small.
inline size_t format_target_json(char *buf, size_t size, uint32_t distance_m, uint32_t total_time_ms) {
  const int written = snprintf(buf, size, R"({"m":%)" PRIu32 R"(,"ms":%)" PRIu32 R"(})", distance_m, total_time_ms);
  if (written < 0 || static_cast<size_t>(written) >= size) {
    return 0;
  }
  return static_cast<size_t>(written);
}

// The host build only exists for the C++ unit tests; real configurations are ESP32 or ESP8266.
#if defined(USE_ESP32) || defined(USE_ESP8266) || defined(USE_HOST)
/// Tracks a Concept2-style flywheel and derives the rowing statistics of one boat.
///
/// The flywheel carries `magnets` magnets; each pulse closes one drive phase and
/// the following release phase. The component is a binary sensor that is on while
/// the rower is moving, and publishes per-stroke and per-session entities through
/// its `sensor`, `binary_sensor` and `text_sensor` platforms.
class RowingMachine : public binary_sensor::BinarySensor, public Component {
 public:
  /// `filter_us` and `timeout_us` arrive as microsecond periods from the schema and are
  /// clamped to at least one millisecond. Edges and pulse widths are timed in
  /// microseconds; the session and its gaps are kept in milliseconds.
  /// `magnets` is the number of pulses the wheel makes in one revolution, so the interval
  /// between two pulses is the revolution divided by that count. With one magnet a pulse
  /// spans a whole revolution and its rpm already averages the drive and the release that
  /// followed; with more, a pulse can fall wholly inside one of them, so the rpm reading is
  /// filtered. `speed_magic` stays the metres per flywheel revolution it is configured as;
  /// `calc_speed` converts it to metres per second per rpm.
  RowingMachine(uint32_t filter_us, uint32_t timeout_us, uint8_t magnets, float speed_magic, float power_magic,
                float max_deceleration)
      : filter_us_(std::max(MIN_FILTER_US, filter_us)),
        timeout_us_(std::max(MIN_TIMEOUT_US, timeout_us)),
        magnets_(std::min(std::max(magnets, MIN_MAGNETS), MAX_MAGNETS)),
        speed_magic_(speed_magic),
        power_magic_(power_magic),
        max_deceleration_(max_deceleration),
        filter_rpm_(magnets_ > MIN_MAGNETS) {}

  void setup() override;
  void loop() override;
  void dump_config() override;

  /// Zero the session: counters, integrators, filters and the split target.
  void reset();

  void set_pin(InternalGPIOPin *pin) { this->pin_ = pin; }
  void set_verbose(bool verbose) { this->verbose_ = verbose; }
  void set_high_freq_loop(bool high_freq_loop) { this->high_freq_loop_ = high_freq_loop; }
  /// Turning the curve stream on does nothing until a curve output is registered.
  void set_force_curve(bool force_curve) { this->curve_enabled_ = force_curve; }
  /// Values outside the schema range are clamped; readings already recorded keep the
  /// factor that was in force when they were taken.
  void set_speed_magic(float speed_magic) {
    this->speed_magic_ = std::clamp(speed_magic, MIN_SPEED_MAGIC, MAX_SPEED_MAGIC);
  }
  void set_power_magic(float power_magic) {
    this->power_magic_ = std::clamp(power_magic, MIN_POWER_MAGIC, MAX_POWER_MAGIC);
  }
  /// Out-of-range values are clamped; 0 disables the deceleration clamp.
  void set_max_deceleration(float max_deceleration) {
    this->max_deceleration_ = std::clamp(max_deceleration, MIN_DECELERATION, MAX_DECELERATION);
  }
  /// The drive force model: the flywheel inertia in kg m^2, the constant parasitic torque of the
  /// band and cord path in N m, the drum radius the cord winds on in m, and a factor on the
  /// measured coast-down table. Out-of-range values are clamped.
  void set_inertia(float inertia) { this->inertia_ = std::clamp(inertia, MIN_INERTIA, MAX_INERTIA); }
  void set_parasitic_torque(float parasitic_torque) {
    this->parasitic_torque_ = std::clamp(parasitic_torque, MIN_PARASITIC_TORQUE, MAX_PARASITIC_TORQUE);
  }
  void set_drum_radius(float drum_radius) {
    this->drum_radius_ = std::clamp(drum_radius, MIN_DRUM_RADIUS, MAX_DRUM_RADIUS);
  }
  void set_drag_scale(float drag_scale) { this->drag_scale_ = std::clamp(drag_scale, MIN_DRAG_SCALE, MAX_DRAG_SCALE); }
  /// The cord a pull on this machine can take out, in metres: see MAX_DRIVE_CORD_M and
  /// MIN_DRIVE_CORD_M. Zero turns both bounds off, which is what a bench rig with no slide wants -
  /// there the cord a drive pays out says nothing about the pull.
  void set_max_drive_cord_m(float max_drive_cord_m) { this->max_drive_cord_m_ = max_drive_cord_m; }

  void set_drive_sensor(binary_sensor::BinarySensor *sensor) { this->drive_out_ = sensor; }
  void set_release_sensor(binary_sensor::BinarySensor *sensor) { this->release_out_ = sensor; }

#ifdef USE_SENSOR
  void set_speed_sensor(sensor::Sensor *sensor) { this->speed_out_ = sensor; }
  void set_split_sensor(sensor::Sensor *sensor) { this->split_out_ = sensor; }
  void set_power_sensor(sensor::Sensor *sensor) { this->power_out_ = sensor; }
  void set_force_sensor(sensor::Sensor *sensor) { this->force_out_ = sensor; }
  void set_handle_power_sensor(sensor::Sensor *sensor) { this->handle_power_out_ = sensor; }
  void set_distance_sensor(sensor::Sensor *sensor) { this->distance_out_ = sensor; }
  void set_work_sensor(sensor::Sensor *sensor) { this->work_out_ = sensor; }
  void set_strokes_sensor(sensor::Sensor *sensor) { this->strokes_out_ = sensor; }
  void set_total_time_sensor(sensor::Sensor *sensor) { this->total_time_out_ = sensor; }
  void set_drag_sensor(sensor::Sensor *sensor) { this->drag_out_ = sensor; }
  void set_div_ratio_sensor(sensor::Sensor *sensor) { this->div_ratio_out_ = sensor; }
  void set_stroke_rate_sensor(sensor::Sensor *sensor) { this->stroke_rate_out_ = sensor; }
  void set_drive_duration_sensor(sensor::Sensor *sensor) { this->drive_duration_out_ = sensor; }
  void set_release_duration_sensor(sensor::Sensor *sensor) { this->release_duration_out_ = sensor; }
  void set_drive_length_sensor(sensor::Sensor *sensor) { this->drive_length_out_ = sensor; }
#endif
#ifdef USE_TEXT_SENSOR
  /// Registering the force curve output also turns the curve stream on.
  void set_curve_sensor(text_sensor::TextSensor *sensor) {
    this->curve_out_ = sensor;
    this->curve_enabled_ = true;
  }
  void set_target_sensor(text_sensor::TextSensor *sensor) { this->target_out_ = sensor; }
#endif

 protected:
  static void gpio_intr(RowingMachine *machine);
  /// The edge bookkeeping of the interrupt handler, taking the pin level and both stamps of
  /// this instant - microseconds for the pulse timing, milliseconds for the session gap the
  /// loop measures - so the host tests can feed a pulse train directly.
  static void record_edge(RowingMachine *machine, bool level, uint32_t now_us, uint32_t now_ms);

  // The accepted edges, queued by the handler for loop() to drain in the order they happened: the
  // phase machine and the force window only land their boundaries right if they see every pulse.
  // Each entry is what the single latest-edge slot used to hold - both stamps of the edge plus the
  // interval the handler measured to it - so nothing is measured or counted a second time. Both
  // queue positions count accepted edges since boot, so the entry at position p is pulse p + 1.
  // The queue is two wheel revolutions deep (__init__.py sizes it at 2 * magnets), so losing edges
  // needs a pass blocked for longer than a revolution; a pass blocked that long simply loses the
  // oldest entries, and the ones that survive keep their own true intervals. One revolution of slack
  // would leave nothing for a pass that is itself slow: the panel frame write and an MQTT flush land
  // in the same pass as the drain.
  // Both clocks are kept because the handler stamps the microsecond one at the edge and the
  // millisecond one when it confirms the pulse: mixing them reads that difference as part of a gap.
  // ponytail: 24 bytes per magnet; a 64 magnet wheel pays 1536 bytes
  struct EdgeSample {
    uint32_t edge_us;
    uint32_t edge_ms;
    uint32_t period_us;
  };
  static_assert(sizeof(EdgeSample) == 12, "the edge queue's RAM cost is EDGE_RING_SIZE of these");
#ifdef ROWING_MACHINE_EDGE_RING_SIZE
  static constexpr size_t EDGE_RING_SIZE = static_cast<size_t>(ROWING_MACHINE_EDGE_RING_SIZE);
#else
  static constexpr size_t EDGE_RING_SIZE = MAX_MAGNETS;  // the host tests have no codegen to size it
#endif
  static void IRAM_ATTR queue_edge(RowingMachine *machine, uint32_t edge_us, uint32_t edge_ms, uint32_t period_us) {
    const uint32_t position = machine->total_pulses_;
    const uint32_t slot = position % EDGE_RING_SIZE;
    machine->edge_ring_[slot].edge_us = edge_us;
    machine->edge_ring_[slot].edge_ms = edge_ms;
    machine->edge_ring_[slot].period_us = period_us;
    machine->total_pulses_ = position + 1;
  }

  /// The whole reading path of one accepted pulse: its interval, rpm, force, phase transitions and
  /// stream sample. Its interval is 0 for the first pulse of a boot, which has no earlier edge to
  /// measure a width against.
  void handle_edge_(const EdgeSample &edge, uint32_t pulse);
  void handle_running_();
  void handle_stopped_();
  void handle_drive_phase_();
  void handle_release_phase_();
  void clamp_rpm_();

  /// `now_ms` is when the reading applies: the totals integrate up to that point, so the
  /// stop pass passes the last pulse rather than the pass that noticed the silence.
  /// `smooth` is false for the pulse that opens a spell and for the stop pass: the width of
  /// such a pulse spans the quiet stretch beside it, so it carries no speed worth smoothing,
  /// and the readings start again with the first pulse that does.
  void update_speed_raw_(float speed, uint32_t now_ms, bool smooth);
  void update_power_raw_(float power, uint32_t now_ms, bool smooth);
  /// Recompute the handle force from the pulse being processed, and keep the drive's peak force
  /// for the sensor. A pulse with no trustworthy rpm rate carries no newtons.
  void update_handle_force_();
  // The force window: raw rpm, the microseconds of the edge that produced it, and the interval that
  // rpm is a mean over. Newest at the head. Fixed size, nothing allocated after setup.
  struct RpmEdge {
    uint32_t edge_us;
    uint32_t period_us;
    float rpm;  // negative when the deceleration floor lifted it: the sensor reading was impossible
  };
  // The cycle window: the filtered rpm of each recent edge and its microsecond stamp, newest at the
  // head. Fixed size, nothing allocated after setup.
  struct CycleReading {
    uint32_t edge_us;
    float rpm;
  };
  static_assert(sizeof(CycleReading) == 8, "the cycle window's RAM cost is CYCLE_RATE_HISTORY of these");
  /// Add this pulse's raw rpm, its edge and the interval it was measured over to the force window.
  void remember_rpm_(uint32_t edge_us, uint32_t period_us, float rpm);
  /// Raw rpm rate in rpm per second: this pulse's rpm against the newest stored pulse at least
  /// FORCE_RATE_WINDOW_US old (or the oldest stored one, if none is old enough yet). NAN when the
  /// reference rpm is a mean over a longer interval than the span it is being subtracted across,
  /// which makes it a stale reading of the flywheel rather than a rate - see `update_handle_force_`.
  float windowed_rpm_rate_(uint32_t edge_us, float rpm) const;
  /// The force window entry `back` pulses back: 1 is the pulse being processed, 2 the one before
  /// it, and `FORCE_RATE_HISTORY` the oldest held.
  const RpmEdge &rpm_window_slot_(size_t back) const;
  /// The least squares slope of the filtered rpm over the cycle window, in rpm per second: the
  /// newest 3 readings at minimum, spread over `CYCLE_RATE_WINDOW_US` where edges come that fast.
  /// NAN when too few readings exist yet, which makes the phase handlers hold their decision.
  float cycle_rpm_slope_() const;
  /// The cycle window entry `back` readings back: 1 is the pulse being processed.
  const CycleReading &cycle_window_slot_(size_t back) const;
  void update_drag_(float start_rpm, float end_rpm, uint32_t duration_ms, bool to_filter);
  void init_drag_();

  void set_drive_phase_(bool active);
  void set_release_phase_(bool active);

  void publish_all_();
  void publish_speed_();
  void publish_power_();
  void publish_force_();
  void publish_integrals_();
  void publish_totals_();
  void publish_stroke_stats_();
  void publish_target_();
  void publish_curve_(uint32_t pulses, uint32_t duration_ms);
  void publish_initial_states_();

  void log_settings_() const;
  void log_live_stats_() const;

  // settings
  InternalGPIOPin *pin_{nullptr};
  const uint32_t filter_us_;
  const uint32_t timeout_us_;
  const uint8_t magnets_;
  float speed_magic_;
  float power_magic_;
  float max_deceleration_;  // 0 turns the deceleration clamp off
  float inertia_{DEFAULT_INERTIA};
  float parasitic_torque_{DEFAULT_PARASITIC_TORQUE};
  float drum_radius_{DEFAULT_DRUM_RADIUS};
  float drag_scale_{DEFAULT_DRAG_SCALE};
  float max_drive_cord_m_{MAX_DRIVE_CORD_M};
  const bool filter_rpm_;
  bool high_freq_loop_{false};
  bool verbose_{false};
  bool curve_enabled_{false};
  uint32_t last_curve_ms_{0};

  HighFrequencyLoopRequester high_freq_;

  // pulse input, written by the interrupt handler. Edges are timed in microseconds; the
  // last accepted low edge carries a millisecond stamp too, so the loop can measure the
  // gap against its own cached tick without wrapping at the microsecond counter's rollover.
  ISRInternalGPIOPin isr_pin_;
  volatile uint32_t last_detected_edge_us_{0};
  volatile uint32_t last_valid_low_edge_us_{0};
  volatile uint32_t last_valid_low_edge_ms_{0};
  volatile uint32_t pulse_width_us_{0};  // the newest interval; loop() takes each one from the queue
  volatile uint32_t total_pulses_{0};    // accepted edges since boot, and the queue's write position
  volatile bool pin_is_high_{false};
  volatile bool has_detected_edge_{false};
  volatile bool has_valid_low_edge_{false};

  // The edge queue: see EdgeSample and queue_edge above. The handler writes at `total_pulses_` and
  // loop() reads up to `edges_read_`; `edges_dropped_` counts the entries the handler overwrote
  // before loop() could read them.
  std::array<volatile EdgeSample, EDGE_RING_SIZE> edge_ring_{};
  uint32_t edges_read_{0};
  uint32_t edges_dropped_{0};
  uint32_t debug_pulse_seq_{0};  // debug line only: 0-based, counts the pulses it logged, reset with the session

  // the pulse being processed
  uint32_t tick_ms_{0};
  uint32_t edge_ms_{0};
  uint32_t edge_microseconds_{0};
  uint32_t edge_pulse_width_us_{0};
  uint32_t edge_delta_t_ms_{0};
  uint32_t last_edge_ms_{0};
  uint32_t tick_delta_t_ms_{0};
  uint32_t last_tick_ms_{0};
  uint32_t total_pulses_at_edge_{0};
  uint32_t last_total_pulses_{0};

  float raw_rpm_{0.0f};
  float clamped_rpm_{0.0f};
  float avg_rpm_{0.0f};
  float last_avg_rpm_{0.0f};
  float last_clamped_rpm_{0.0f};
  // The force window, newest entry at the head; see RpmEdge above. Three 4-byte fields and a
  // compile-time count: 192 bytes, no allocation.
  static_assert(sizeof(RpmEdge) == 12, "the force window's RAM cost is FORCE_RATE_HISTORY of these");
  std::array<RpmEdge, FORCE_RATE_HISTORY> rpm_window_{};
  size_t rpm_window_head_{0};
  size_t rpm_window_count_{0};
  std::array<CycleReading, CYCLE_RATE_HISTORY> cycle_window_{};
  size_t cycle_window_head_{0};
  size_t cycle_window_count_{0};
  // The lowest filtered rpm of the spell so far, and the highest of the drive in progress: the peak
  // confirmation that closes a drive is measured between these. The trough carries -1 while a spell
  // has no reading to measure from: a spell that started at 0 would hand its first drive a free
  // rise confirmation, because the flywheel never runs backwards.
  float cycle_trough_rpm_{-1.0f};
  float cycle_peak_rpm_{0.0f};
  // How far the drive that last closed lifted the wheel, in rpm: the release in front of the next drive
  // is measured against it. Zero until a drive has closed, so the first drive of a spell opens on its
  // rise alone.
  float cycle_drive_swing_rpm_{0.0f};
  EmaFilter rpm_filter_{RPM_FILTER_ALPHA};
  EmaFilter drag_filter_{DRAG_FILTER_ALPHA};
  TimedEmaFilter speed_filter_{SPEED_SMOOTHING_MS};
  TimedEmaFilter power_filter_{POWER_SMOOTHING_MS};
  EmaFilter drive_length_filter_{DURATION_FILTER_ALPHA};
  EmaFilter release_length_filter_{DURATION_FILTER_ALPHA};
  float speed_raw_{0.0f};
  float power_raw_{0.0f};
  float last_power_raw_{0.0f};
  float handle_force_{0.0f};       // newtons for the pulse being processed
  float handle_force_peak_{0.0f};  // the largest of those over the drive phase in progress
  // Handle work in joules over the drive in progress, and the watts that drive averaged over its
  // own length once it closes.
  float drive_work_j_{0.0f};
  float handle_power_{0.0f};
  TrapezoidIntegrator distance_integrator_{1.0f / MILLISECONDS_PER_SECOND};
  TrapezoidIntegrator work_integrator_{1.0f / MILLISECONDS_PER_HOUR};

  // session
  uint32_t total_time_ms_{0};
  uint32_t total_strokes_{0};
  uint32_t next_target_m_{SPLIT_DISTANCE_M};
  bool is_running_{false};
  bool is_drive_phase_{false};
  bool has_valid_stroke_{false};
  // A counted drive whose stroke is owed but not paid yet. The credit rides on the next drive opening
  // (see handle_release_phase_), and the last drive of a spell has no next one: the stop pays it out.
  // Cleared by whichever of the two takes it, so a drive is never counted twice.
  bool stroke_pending_{false};

  // current stroke
  uint32_t drive_in_ms_{0};
  uint32_t drive_in_pulses_{0};
  uint32_t release_in_ms_{0};
  uint32_t release_in_pulses_{0};
  float release_in_rpm_{0.0f};

  // outputs
  binary_sensor::BinarySensor *drive_out_{nullptr};
  binary_sensor::BinarySensor *release_out_{nullptr};
#ifdef USE_SENSOR
  sensor::Sensor *speed_out_{nullptr};
  sensor::Sensor *split_out_{nullptr};
  sensor::Sensor *power_out_{nullptr};
  sensor::Sensor *force_out_{nullptr};
  sensor::Sensor *handle_power_out_{nullptr};
  sensor::Sensor *distance_out_{nullptr};
  sensor::Sensor *work_out_{nullptr};
  sensor::Sensor *strokes_out_{nullptr};
  sensor::Sensor *total_time_out_{nullptr};
  sensor::Sensor *drag_out_{nullptr};
  sensor::Sensor *div_ratio_out_{nullptr};
  sensor::Sensor *stroke_rate_out_{nullptr};
  sensor::Sensor *drive_duration_out_{nullptr};
  sensor::Sensor *release_duration_out_{nullptr};
  sensor::Sensor *drive_length_out_{nullptr};
#endif
#ifdef USE_TEXT_SENSOR
  text_sensor::TextSensor *curve_out_{nullptr};
  text_sensor::TextSensor *target_out_{nullptr};
#endif
};
#endif  // USE_ESP32 || USE_ESP8266 || USE_HOST

}  // namespace esphome::rowing_machine

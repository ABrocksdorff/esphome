#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/rowing_machine/rowing_machine.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/core/application.h"

namespace esphome::rowing_machine::testing {

// --- calc_speed ---

TEST(CalcSpeed, ZeroAndNegativeRpmGiveZero) {
  EXPECT_FLOAT_EQ(calc_speed(0.0f, 1.7f, -0.0003f), 0.0f);
  EXPECT_FLOAT_EQ(calc_speed(-10.0f, 1.7f, -0.0003f), 0.0f);
}

TEST(CalcSpeed, ScalesWithRpmAndWheelTravel) {
  // (1.2 m per revolution / 60) * 60 rpm * cbrt(0.3) = 0.80332 m/s
  EXPECT_NEAR(calc_speed(60.0f, 1.2f, -0.0003f), 0.80332f, 1e-4f);
  EXPECT_NEAR(calc_speed(120.0f, 1.2f, -0.0003f), 2 * calc_speed(60.0f, 1.2f, -0.0003f), 1e-3f);
}

TEST(CalcSpeed, MoreDragMeansFaster) {
  EXPECT_GT(calc_speed(60.0f, 1.7f, -0.0006f), calc_speed(60.0f, 1.7f, -0.0003f));
}

// --- calc_power ---

TEST(CalcPower, CubicInSpeed) { EXPECT_FLOAT_EQ(calc_power(2.0f, 3.0f), 24.0f); }

TEST(CalcPower, ZeroAndNegativeSpeedGiveZero) {
  EXPECT_FLOAT_EQ(calc_power(0.0f, 3.0f), 0.0f);
  EXPECT_FLOAT_EQ(calc_power(-1.0f, 3.0f), 0.0f);
}

// --- calc_time_per_distance ---

TEST(CalcTimePerDistance, SplitsTheDistance) { EXPECT_FLOAT_EQ(calc_time_per_distance(2.0f, 500.0f), 250.0f); }

TEST(CalcTimePerDistance, StoppedBoatHasNoSplit) { EXPECT_TRUE(std::isnan(calc_time_per_distance(0.0f, 500.0f))); }

// --- calc_log_rate / calc_rpm_after_rate ---

TEST(CalcLogRate, SteadyFlywheelIsZero) { EXPECT_FLOAT_EQ(calc_log_rate(100.0f, 100.0f, 1000), 0.0f); }

TEST(CalcLogRate, SlowingDownIsNegative) { EXPECT_NEAR(calc_log_rate(100.0f, 50.0f, 1000), -0.00069315f, 1e-7f); }

TEST(CalcLogRate, SpeedingUpIsPositive) { EXPECT_GT(calc_log_rate(50.0f, 100.0f, 1000), 0.0f); }

TEST(CalcLogRate, RejectsUselessInputs) {
  EXPECT_FLOAT_EQ(calc_log_rate(100.0f, 50.0f, 0), 0.0f);
  EXPECT_FLOAT_EQ(calc_log_rate(0.0f, 50.0f, 1000), 0.0f);
  EXPECT_FLOAT_EQ(calc_log_rate(100.0f, 0.0f, 1000), 0.0f);
}

TEST(CalcRpmAfterRate, ReversesTheLogRate) {
  const float rate = calc_log_rate(100.0f, 50.0f, 1000);
  EXPECT_NEAR(calc_rpm_after_rate(100.0f, rate, 1000), 50.0f, 1e-3f);
}

TEST(CalcRpmAfterRate, NoTimeMeansNoChange) { EXPECT_FLOAT_EQ(calc_rpm_after_rate(100.0f, -0.001f, 0), 100.0f); }

// --- calc_coast_rate ---

TEST(CalcCoastRate, ReadsTheTableAtItsPoints) {
  EXPECT_FLOAT_EQ(calc_coast_rate(0.0f, 1.0f), 0.0f);
  EXPECT_FLOAT_EQ(calc_coast_rate(100.0f, 1.0f), 21.6f);
  EXPECT_FLOAT_EQ(calc_coast_rate(300.0f, 1.0f), 153.0f);
}

TEST(CalcCoastRate, InterpolatesBetweenThePoints) {
  EXPECT_NEAR(calc_coast_rate(87.5f, 1.0f), (11.9f + 21.6f) / 2.0f, 1e-4f);
  EXPECT_NEAR(calc_coast_rate(10.0f, 1.0f), 0.4f * 2.3f, 1e-5f);
}

TEST(CalcCoastRate, ALookupOutsideTheTableReadsItsNearestEnd) {
  EXPECT_FLOAT_EQ(calc_coast_rate(-25.0f, 1.0f), 0.0f);
  EXPECT_FLOAT_EQ(calc_coast_rate(400.0f, 1.0f), 153.0f);
}

TEST(CalcCoastRate, DragScaleScalesTheWholeTable) {
  EXPECT_FLOAT_EQ(calc_coast_rate(100.0f, 2.0f), 43.2f);
  EXPECT_FLOAT_EQ(calc_coast_rate(100.0f, 0.0f), 0.0f);
}

// --- calc_handle_force ---

TEST(CalcHandleForce, ASteadyFlywheelPaysTheCoastAndTheBand) {
  // No acceleration at 100 rpm: the pull holds the water off the wheel and drags the band along.
  EXPECT_NEAR(calc_handle_force(100.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f), 21.6f * RPM_TO_RAD_PER_S + 1.0f, 1e-4f);
  // With the coast table switched off and no inertia to accelerate, only the band is left.
  EXPECT_FLOAT_EQ(calc_handle_force(100.0f, 0.0f, 1.0f, 0.5f, 2.0f, 0.0f), 4.0f);
}

// The inertia and parasitic torque behind calc_handle_force are pinned by the recorded pulley pulls
// further down: a 5.1 kg mass is a better instrument than the luggage scale the nine drags in
// model.md §14 were fitted from, which turned out to read a kg low at the low end.

// --- calc_strokes_per_minute ---

TEST(CalcStrokesPerMinute, CycleLengthSetsTheRate) {
  EXPECT_FLOAT_EQ(calc_strokes_per_minute(1000.0f, 2000.0f), 20.0f);
}

TEST(CalcStrokesPerMinute, ZeroCycleGivesZero) { EXPECT_FLOAT_EQ(calc_strokes_per_minute(0.0f, 0.0f), 0.0f); }

// --- EmaFilter ---

TEST(EmaFilter, FirstSampleBecomesTheAverage) {
  EmaFilter filter(0.5f);
  EXPECT_TRUE(std::isnan(filter.value()));
  EXPECT_FLOAT_EQ(filter.apply(10.0f), 10.0f);
}

TEST(EmaFilter, WeightsTheNewSampleByAlpha) {
  EmaFilter filter(0.5f);
  filter.apply(10.0f);
  EXPECT_FLOAT_EQ(filter.apply(20.0f), 15.0f);
  EXPECT_FLOAT_EQ(filter.apply(20.0f), 17.5f);
}

TEST(EmaFilter, AlphaOneFollowsTheInput) {
  EmaFilter filter(1.0f);
  filter.apply(10.0f);
  EXPECT_FLOAT_EQ(filter.apply(30.0f), 30.0f);
}

TEST(EmaFilter, ResetRestartsFromTheNextSample) {
  EmaFilter filter(0.5f);
  filter.apply(10.0f);
  filter.apply(20.0f);
  filter.reset();
  EXPECT_TRUE(std::isnan(filter.value()));
  EXPECT_FLOAT_EQ(filter.apply(5.0f), 5.0f);
}

TEST(EmaFilter, NanSamplesAreIgnored) {
  EmaFilter filter(0.5f);
  filter.apply(10.0f);
  EXPECT_FLOAT_EQ(filter.apply(NAN), 10.0f);
  EXPECT_FLOAT_EQ(filter.apply(20.0f), 15.0f);
}

// --- TrapezoidIntegrator ---

TEST(TrapezoidIntegrator, FirstUpdateOnlyPrimes) {
  TrapezoidIntegrator integrator(1.0f / MILLISECONDS_PER_SECOND);
  integrator.update(4.0f, 1000);
  EXPECT_FLOAT_EQ(integrator.result(), 0.0f);
}

TEST(TrapezoidIntegrator, TrapezoidAreaOfASpeedProfile) {
  TrapezoidIntegrator integrator(1.0f / MILLISECONDS_PER_SECOND);
  integrator.update(0.0f, 0);
  integrator.update(2.0f, 1000);
  EXPECT_NEAR(integrator.result(), 1.0f, 1e-5f);
  integrator.update(2.0f, 2000);
  EXPECT_NEAR(integrator.result(), 3.0f, 1e-5f);
}

TEST(TrapezoidIntegrator, ScalePicksTheTimeBase) {
  TrapezoidIntegrator power_in_hours(1.0f / MILLISECONDS_PER_HOUR);
  power_in_hours.update(0.0f, 0);
  power_in_hours.update(100.0f, 3600000);
  EXPECT_NEAR(power_in_hours.result(), 50.0f, 1e-2f);
}

TEST(TrapezoidIntegrator, NanValuesAreSkippedWithoutAdvancingTheClock) {
  TrapezoidIntegrator integrator(1.0f / MILLISECONDS_PER_SECOND);
  integrator.update(0.0f, 0);
  integrator.update(NAN, 5000);
  integrator.update(2.0f, 1000);
  EXPECT_NEAR(integrator.result(), 1.0f, 1e-5f);
}

TEST(TrapezoidIntegrator, ResetClearsTheAccumulator) {
  TrapezoidIntegrator integrator(1.0f / MILLISECONDS_PER_SECOND);
  integrator.update(2.0f, 0);
  integrator.update(2.0f, 1000);
  EXPECT_GT(integrator.result(), 0.0f);
  integrator.reset();
  EXPECT_FLOAT_EQ(integrator.result(), 0.0f);
  integrator.update(4.0f, 5000);
  EXPECT_FLOAT_EQ(integrator.result(), 0.0f);
}

// --- json payloads ---

TEST(FormatCurveJson, WritesTheDocumentedFields) {
  char buf[CURVE_JSON_MAX_LEN];
  const size_t len = format_curve_json(buf, sizeof(buf), 12, 850, 95.2f, 400, false, 96.4f);
  EXPECT_EQ(len, 57u);
  EXPECT_EQ(std::string(buf, len), R"({"p":12,"ms":850,"rpm":95.2,"gap":400,"drive":0,"F":96.4})");
}

TEST(FormatCurveJson, NegativeForceIsKept) {
  char buf[CURVE_JSON_MAX_LEN];
  format_curve_json(buf, sizeof(buf), 0, 0, 600.0f, 0, true, -12.5f);
  EXPECT_EQ(std::string(buf), R"({"p":0,"ms":0,"rpm":600.0,"gap":0,"drive":1,"F":-12.5})");
}

TEST(FormatCurveJson, WorstCaseFillsTheBufferExactly) {
  char buf[CURVE_JSON_MAX_LEN];
  const size_t len = format_curve_json(buf, sizeof(buf), UINT32_MAX, UINT32_MAX, 59999.9f, UINT32_MAX, true, -3.1e9f);
  EXPECT_EQ(len, CURVE_JSON_MAX_LEN - 1);
}

TEST(FormatCurveJson, TooSmallBufferYieldsNothing) {
  char buf[8];
  EXPECT_EQ(format_curve_json(buf, sizeof(buf), 12, 850, 95.2f, 400, false, 96.4f), 0u);
}

TEST(FormatTargetJson, WritesThePassedSplit) {
  char buf[TARGET_JSON_MAX_LEN];
  const size_t len = format_target_json(buf, sizeof(buf), 500, 1234);
  EXPECT_EQ(len, 19u);
  EXPECT_EQ(std::string(buf, len), R"({"m":500,"ms":1234})");
}

TEST(FormatTargetJson, FormatsDistancesPastSixtyFiveThousandMetres) {
  char buf[TARGET_JSON_MAX_LEN];
  format_target_json(buf, sizeof(buf), 70000, 1);
  EXPECT_EQ(std::string(buf), R"({"m":70000,"ms":1})");
}

TEST(FormatTargetJson, TooSmallBufferYieldsNothing) {
  char buf[4];
  EXPECT_EQ(format_target_json(buf, sizeof(buf), 500, 1234), 0u);
}

// --- TimedEmaFilter ---

TEST(TimedEmaFilter, FirstSampleStartsTheAverage) {
  TimedEmaFilter filter(5000);
  EXPECT_TRUE(std::isnan(filter.value()));
  EXPECT_FLOAT_EQ(filter.apply(10.0f, 1000), 10.0f);
}

TEST(TimedEmaFilter, ForgetsAtATimeRateNotASampleRate) {
  TimedEmaFilter filter(1000);
  filter.apply(0.0f, 0);
  // One tau closes two thirds of the gap, whatever the sample interval around it.
  EXPECT_NEAR(filter.apply(10.0f, 1000), 10.0f * (1.0f - expf(-1.0f)), 0.01f);
  EXPECT_NEAR(filter.apply(10.0f, 3000), 10.0f - 3.68f * expf(-2.0f), 0.01f);
}

TEST(TimedEmaFilter, TheSameAverageFromAnySampleRate) {
  TimedEmaFilter often(5000);
  TimedEmaFilter rarely(5000);
  often.apply(0.0f, 0);
  rarely.apply(0.0f, 0);
  for (uint32_t t = 1000; t <= 20000; t += 1000) {
    often.apply(10.0f, t);
  }
  for (uint32_t t = 5000; t <= 20000; t += 5000) {
    rarely.apply(10.0f, t);
  }
  EXPECT_NEAR(often.value(), rarely.value(), 0.01f);
  EXPECT_NEAR(rarely.value(), 10.0f * (1.0f - expf(-4.0f)), 0.01f);
}

TEST(TimedEmaFilter, SeedRestartsFromTheGivenValue) {
  TimedEmaFilter filter(5000);
  filter.apply(10.0f, 0);
  filter.seed(5.0f, 2000);
  EXPECT_FLOAT_EQ(filter.value(), 5.0f);
  EXPECT_NEAR(filter.apply(25.0f, 7000), 5.0f + 20.0f * (1.0f - expf(-1.0f)), 0.01f);
}

TEST(TimedEmaFilter, NanSamplesAreIgnoredWithoutSpendingTheTimeConstant) {
  TimedEmaFilter filter(5000);
  filter.apply(10.0f, 0);
  EXPECT_FLOAT_EQ(filter.apply(NAN, 5000), 10.0f);
  EXPECT_NEAR(filter.apply(20.0f, 5000), 10.0f + 10.0f * (1.0f - expf(-1.0f)), 0.01f);
}

TEST(TimedEmaFilter, ResetLeavesNoAverage) {
  TimedEmaFilter filter(5000);
  filter.apply(10.0f, 0);
  filter.reset();
  EXPECT_TRUE(std::isnan(filter.value()));
  EXPECT_FLOAT_EQ(filter.apply(4.0f, 9000), 4.0f);
}

// --- stroke phase machine ---

/// The value of one key of a stream sample, as text; empty when the key is not there.
static std::string stream_value(const std::string &sample, const std::string &key) {
  const size_t found = sample.find(key);
  if (found == std::string::npos) {
    return {};
  }
  const size_t start = found + key.size();
  return sample.substr(start, sample.find_first_of(",}", start) - start);
}

static constexpr uint32_t TEST_FILTER_US = 2000;
static constexpr uint32_t TEST_TIMEOUT_US = 5000000;
static constexpr float TEST_WHEEL_TRAVEL_M = 1.727876f;
static constexpr float TEST_POWER_MAGIC = 2.8f;
static constexpr float TEST_MAX_DECELERATION = 0.995f;

/// gpio_intr() needs a real pin, so the tests leave behind the state one complete
/// pulse produces, and drive the loop clock the component reads.
class RowingProbe : public RowingMachine {
 public:
  explicit RowingProbe(uint8_t magnets = 1, uint32_t filter_us = TEST_FILTER_US, uint32_t timeout_us = TEST_TIMEOUT_US,
                       float max_deceleration = TEST_MAX_DECELERATION)
      : RowingMachine(filter_us, timeout_us, magnets, TEST_WHEEL_TRAVEL_M, TEST_POWER_MAGIC, max_deceleration) {
    // setup() primes the drag model; the tests cannot run setup() because it needs a pin.
    this->init_drag_();
    // setup() also latches the idle pin level; the edge tests assume an idle-high sensor.
    this->pin_is_high_ = true;
  }

  /// Leaves behind the state one accepted pulse produces: the width in microseconds, and
  /// the same instant stamped in both clocks the handler writes, queued for loop() the way
  /// the handler queues it.
  void feed_pulse(uint32_t now_ms, uint32_t pulse_width_us) {
    const uint32_t edge_us = now_ms * MICROSECONDS_PER_MILLISECOND;
    RowingMachine::queue_edge(this, edge_us, now_ms, pulse_width_us);
    this->pulse_width_us_ = pulse_width_us;
    this->pin_is_high_ = false;
    this->has_detected_edge_ = true;
    this->last_detected_edge_us_ = edge_us;
    this->has_valid_low_edge_ = true;
    this->last_valid_low_edge_us_ = edge_us;
    this->last_valid_low_edge_ms_ = now_ms;
  }

  void run_loop(uint32_t now_ms) {
    LoopBlockingGuard clock(this, nullptr, now_ms);
    this->loop();
  }

  void publish_boot_states() { this->publish_initial_states_(); }
  uint32_t next_target_m() const { return this->next_target_m_; }
  void set_next_target_m(uint32_t metres) { this->next_target_m_ = metres; }
  float distance_m() const { return this->distance_integrator_.result(); }
  float work_wh() const { return this->work_integrator_.result(); }
  uint32_t filter_us() const { return this->filter_us_; }
  uint32_t timeout_us() const { return this->timeout_us_; }
  uint8_t magnet_count() const { return this->magnets_; }
  void edge(bool level, uint32_t now_us) {
    RowingMachine::record_edge(this, level, now_us, now_us / MICROSECONDS_PER_MILLISECOND);
  }
  uint32_t pulse_count() const { return this->total_pulses_; }
  uint32_t measured_width_us() const { return this->pulse_width_us_; }
  size_t edge_queue_size() const { return EDGE_RING_SIZE; }
  uint32_t edges_dropped() const { return this->edges_dropped_; }
  size_t force_window_count() const { return this->rpm_window_count_; }
  float drive_length_ms() const { return this->drive_length_filter_.value(); }
  uint32_t stroke_count() const { return this->total_strokes_; }
  float flywheel_rpm() const { return this->avg_rpm_; }
  float measured_rpm() const { return this->raw_rpm_; }
  float newtons() const { return this->handle_force_; }
  float newtons_peak() const { return this->handle_force_peak_; }
  float wheel_inertia() const { return this->inertia_; }
  float wheel_torque() const { return this->parasitic_torque_; }
  float wheel_drum_radius() const { return this->drum_radius_; }
  float wheel_drag_scale() const { return this->drag_scale_; }
  float raw_speed() const { return this->speed_raw_; }
  bool in_drive_phase() const { return this->is_drive_phase_; }
  bool running() const { return this->is_running_; }
};

TEST(RowingPhase, StrokeCompletesWithoutForceCurveSensor) {
  RowingProbe rower;
  sensor::Sensor strokes, drive_length, stroke_rate, div_ratio;
  binary_sensor::BinarySensor drive, release;
  rower.set_strokes_sensor(&strokes);
  rower.set_drive_length_sensor(&drive_length);
  rower.set_stroke_rate_sensor(&stroke_rate);
  rower.set_div_ratio_sensor(&div_ratio);
  rower.set_drive_sensor(&drive);
  rower.set_release_sensor(&release);

  rower.feed_pulse(1000, 100000);
  rower.run_loop(1000);
  EXPECT_TRUE(rower.get_state());
  EXPECT_TRUE(drive.get_state());
  EXPECT_FALSE(release.get_state());
  EXPECT_FALSE(strokes.has_state());

  // A falling rpm with a long enough drive ends the drive phase even with no force
  // curve entity configured; the pre-modern component ended it only when one was.
  rower.feed_pulse(2600, 107000);
  rower.run_loop(2600);
  EXPECT_FALSE(drive.get_state());
  EXPECT_TRUE(release.get_state());
  EXPECT_FLOAT_EQ(strokes.get_state(), 0.0f);
  EXPECT_FLOAT_EQ(drive_length.get_state(), 1.0f);
  EXPECT_FALSE(stroke_rate.has_state());

  rower.feed_pulse(4200, 90000);
  rower.run_loop(4200);
  EXPECT_TRUE(drive.get_state());
  EXPECT_FALSE(release.get_state());

  rower.feed_pulse(5800, 100000);
  rower.run_loop(5800);
  EXPECT_FLOAT_EQ(strokes.get_state(), 1.0f);
  EXPECT_FLOAT_EQ(drive_length.get_state(), 2.0f);
  // The drive lengths averaged to 2080 ms and the release measured 1600 ms.
  EXPECT_NEAR(stroke_rate.get_state(), 60000.0f / 3680.0f, 0.01f);
  EXPECT_NEAR(div_ratio.get_state(), 1600.0f / 2080.0f, 0.01f);
}

TEST(RowingPhase, BootStatesReportAStoppedSession) {
  RowingProbe rower;
  binary_sensor::BinarySensor drive, release;
  sensor::Sensor speed, drag, stroke_rate;
  rower.set_drive_sensor(&drive);
  rower.set_release_sensor(&release);
  rower.set_speed_sensor(&speed);
  rower.set_drag_sensor(&drag);
  rower.set_stroke_rate_sensor(&stroke_rate);

  rower.publish_boot_states();
  EXPECT_TRUE(rower.has_state());
  EXPECT_FALSE(rower.get_state());
  EXPECT_TRUE(drive.has_state());
  EXPECT_FALSE(drive.get_state());
  EXPECT_TRUE(release.has_state());
  EXPECT_FALSE(release.get_state());
  EXPECT_FLOAT_EQ(speed.get_state(), 0.0f);
  EXPECT_NEAR(drag.get_state(), 300.0f, 0.01f);
  EXPECT_FALSE(stroke_rate.has_state());
}

TEST(RowingPhase, GapLongerThanTheTimeoutEndsTheSession) {
  RowingProbe rower;
  sensor::Sensor speed, power;
  rower.set_speed_sensor(&speed);
  rower.set_power_sensor(&power);

  rower.feed_pulse(1000, 100000);
  rower.run_loop(1000);
  EXPECT_TRUE(rower.get_state());

  rower.run_loop(7000);
  EXPECT_FALSE(rower.get_state());
  EXPECT_FLOAT_EQ(speed.get_state(), 0.0f);
  EXPECT_FLOAT_EQ(power.get_state(), 0.0f);
}

TEST(RowingPhase, TheGapAfterTheLastPulseEarnsNoDistance) {
  RowingProbe rower;
  sensor::Sensor distance, work;
  rower.set_distance_sensor(&distance);
  rower.set_work_sensor(&work);

  rower.feed_pulse(1000, 1000000);  // 60 rpm, about 1.2 m/s
  rower.run_loop(1000);
  rower.feed_pulse(2000, 1000000);
  rower.run_loop(2000);
  const float covered = rower.distance_m();
  const float spent = rower.work_wh();
  EXPECT_GT(covered, 0.0f);

  // The flywheel stopped at the last pulse, so the six second silence before the timeout
  // is noticed must not be integrated as if the boat kept moving.
  rower.run_loop(8000);
  rower.run_loop(8001);
  EXPECT_FALSE(rower.get_state());
  EXPECT_FLOAT_EQ(rower.distance_m(), covered);
  EXPECT_FLOAT_EQ(rower.work_wh(), spent);
  EXPECT_FLOAT_EQ(distance.get_state(), covered);
  EXPECT_FLOAT_EQ(work.get_state(), spent);
}

TEST(RowingPhase, AQuietSensorLineIsNotReadAsAFreshPulse) {
  RowingProbe rower;

  rower.feed_pulse(1000, 100000);
  rower.run_loop(1000);
  EXPECT_TRUE(rower.get_state());

  // A pulse stamped just after the loop's own tick: the gap subtraction would wrap and
  // would end the session in the middle of a rowing spell.
  rower.feed_pulse(1050, 100000);
  rower.run_loop(1000);
  EXPECT_TRUE(rower.get_state());
  EXPECT_NEAR(rower.flywheel_rpm(), 600.0f, 0.01f);
}

TEST(RowingPhase, ForceCurveStreamFollowsTheStroke) {
  RowingProbe rower;
  text_sensor::TextSensor curve;
  rower.set_curve_sensor(&curve);

  // The release that opens the session starts the drive, and that is the first sample.
  rower.feed_pulse(1000, 100000);
  rower.run_loop(1000);
  EXPECT_EQ(curve.get_state(), R"({"p":0,"ms":0,"rpm":600.0,"gap":1000,"drive":1,"F":0.0})");

  // The drive ends. The rate of this pulse is taken across the force window, and the newest pulse
  // old enough is the one that opened the drive 1.6 s back: 600 down to 560.7 rpm over that span is
  // -24.5 rpm/s, slower than the 153.0 rpm/s the coast table promises above its top entry, so the
  // newtons stay positive rather than reading the short closing interval as a hard brake.
  rower.feed_pulse(2600, 107000);
  rower.run_loop(2600);
  EXPECT_EQ(curve.get_state(), R"({"p":1,"ms":1600,"rpm":560.7,"gap":1600,"drive":1,"F":321.5})");

  // The release ends: first the marker that opens the new drive, then the first sample of that
  // drive, measured across the whole drive that preceded the marker. Its newtons are 0 because the
  // phase only flips after the force is computed; the pull's first reading is the next pulse.
  rower.feed_pulse(4200, 90000);
  rower.run_loop(4200);
  EXPECT_EQ(curve.get_state(), R"({"p":1,"ms":1600,"rpm":666.7,"gap":1600,"drive":1,"F":0.0})");
}

TEST(RowingPhase, ForceCurveStreamIsThrottledToFortyHertz) {
  RowingProbe rower;
  text_sensor::TextSensor curve;
  sensor::Sensor force;
  rower.set_curve_sensor(&curve);
  rower.set_force_sensor(&force);

  // The release that opens the session ends a phase, so its marker is never throttled.
  rower.feed_pulse(1000, 100000);
  rower.run_loop(1000);
  EXPECT_EQ(curve.get_state(), R"({"p":0,"ms":0,"rpm":600.0,"gap":1000,"drive":1,"F":0.0})");

  // The first edge of the drive reports itself. The two that follow inside the 25 ms window
  // would report {"p":2,"ms":30,..} and {"p":3,"ms":40,..} but never reach the text sensor.
  rower.feed_pulse(1020, 100000);
  rower.run_loop(1020);
  EXPECT_TRUE(curve.get_state().starts_with(R"({"p":1,"ms":20,"rpm":)"));
  rower.feed_pulse(1030, 100000);
  rower.run_loop(1030);
  rower.feed_pulse(1040, 100000);
  rower.run_loop(1040);
  EXPECT_TRUE(curve.get_state().starts_with(R"({"p":1,"ms":20,"rpm":)"));

  // Past the window the next mid-drive sample arrives, carrying the edges it replaced.
  rower.feed_pulse(1100, 100000);
  rower.run_loop(1100);
  EXPECT_TRUE(curve.get_state().starts_with(R"({"p":4,"ms":100,"rpm":)"));

  // A sample just before the drive ends ...
  rower.feed_pulse(1580, 100000);
  rower.run_loop(1580);
  EXPECT_TRUE(curve.get_state().starts_with(R"({"p":5,"ms":580,"rpm":)"));

  // ... and the sample that ends the drive 20 ms later, still inside the window. It closes a
  // phase, so it is delivered unthrottled and reports the whole drive.
  rower.feed_pulse(1600, 107000);
  rower.run_loop(1600);
  EXPECT_EQ(curve.get_state(), R"({"p":6,"ms":600,"rpm":560.7,"gap":20,"drive":1,"F":224.7})");

  // The entity reports the peak of the drive that just closed, not that closing sample. The pull
  // held the wheel at a steady 600 rpm, and inside a 600 ms drive no pulse is old enough for the
  // 700 ms force window, so the closing pulse is measured across the whole drive: -65.4 rpm/s, a
  // brake of 225 N against the 380 N the coast alone costs at that speed.
  const float steady = calc_handle_force(600.0f, 0.0f, DEFAULT_INERTIA, DEFAULT_DRUM_RADIUS, DEFAULT_PARASITIC_TORQUE,
                                         DEFAULT_DRAG_SCALE);
  EXPECT_NEAR(force.get_state(), steady, 0.01f);
  EXPECT_GT(force.get_state(), 0.0f);
}

TEST(RowingPhase, ReleasePulsesAreStreamedToo) {
  RowingProbe rower;
  text_sensor::TextSensor curve;
  rower.set_curve_sensor(&curve);

  // A drive and the release that follows it, both closed by a phase transition.
  rower.feed_pulse(1000, 100000);
  rower.run_loop(1000);
  rower.feed_pulse(2600, 107000);
  rower.run_loop(2600);
  EXPECT_EQ(stream_value(curve.get_state(), R"("drive":)"), "1");

  // A release pulse that changes nothing: it is streamed anyway, and says which phase it
  // falls in. One pulse and 400 ms since the release opened.
  rower.feed_pulse(3000, 110000);
  rower.run_loop(3000);
  EXPECT_EQ(stream_value(curve.get_state(), R"("drive":)"), "0");
  EXPECT_EQ(stream_value(curve.get_state(), R"("p":)"), "1");
  EXPECT_EQ(stream_value(curve.get_state(), R"("ms":)"), "400");
  EXPECT_EQ(stream_value(curve.get_state(), R"("gap":)"), "400");
  EXPECT_EQ(stream_value(curve.get_state(), R"("rpm":)"), "545.5");
}

TEST(RowingPhase, AFreeCoastStreamsEveryPulseWithoutATransition) {
  // A wheel spun up by hand and left to slow down: every gap is longer than the one before, so the
  // rpm only ever falls and the phase machine never finds the rise that would open a drive. The
  // deceleration clamp is off so the filtered reading falls along with the raw one.
  RowingProbe rower(1, TEST_FILTER_US, TEST_TIMEOUT_US, 0.0f);
  text_sensor::TextSensor curve;
  binary_sensor::BinarySensor drive, release;
  rower.set_curve_sensor(&curve);
  rower.set_drive_sensor(&drive);
  rower.set_release_sensor(&release);

  // Each pulse is stamped a width after the one before it, so rpm and gap agree: 60 000 / gap.
  uint32_t now_ms = 0;
  for (const uint32_t width_us : {200000u, 220000u, 250000u, 300000u, 380000u}) {
    now_ms += width_us / MICROSECONDS_PER_MILLISECOND;
    rower.feed_pulse(now_ms, width_us);
    rower.run_loop(now_ms);
    // Every accepted pulse reports, and counts the whole coast since the phase it is in opened.
    EXPECT_EQ(stream_value(curve.get_state(), R"("p":)"), std::to_string(rower.pulse_count()));
    EXPECT_EQ(stream_value(curve.get_state(), R"("drive":)"), "0");
  }

  EXPECT_FALSE(drive.has_state());
  EXPECT_FALSE(release.has_state());
  EXPECT_EQ(rower.stroke_count(), 0u);
  EXPECT_EQ(stream_value(curve.get_state(), R"("gap":)"), "380");
  EXPECT_EQ(stream_value(curve.get_state(), R"("rpm":)"), "157.9");

  // The coast ends when the silence is longer than the timeout, and the pass that notices it is
  // not a pulse: it streams nothing.
  rower.run_loop(6400);
  EXPECT_FALSE(rower.running());
  EXPECT_EQ(stream_value(curve.get_state(), R"("p":)"), "5");
  EXPECT_EQ(stream_value(curve.get_state(), R"("gap":)"), "380");
  EXPECT_EQ(stream_value(curve.get_state(), R"("rpm":)"), "157.9");
}

TEST(RowingPhase, TheStreamCarriesTheRawRateOfTheGap) {
  // Six magnets share one revolution out, so a 105 ms gap is a sixth of a turn: 95.2 rpm. The live
  // readings work from the EMA of that, which is 97.1 here; a decay fit wants the gap's own rate.
  RowingProbe rower(6);
  text_sensor::TextSensor curve;
  rower.set_curve_sensor(&curve);

  rower.feed_pulse(1000, 100000);  // 100 rpm, opens the session and the drive
  rower.run_loop(1000);
  rower.feed_pulse(1150, 105000);
  rower.run_loop(1150);

  EXPECT_EQ(stream_value(curve.get_state(), R"("rpm":)"), "95.2");
  EXPECT_EQ(stream_value(curve.get_state(), R"("gap":)"), "150");
  EXPECT_NEAR(rower.flywheel_rpm(), 0.6f * 95.238f + 0.4f * 100.0f, 0.05f);
}

TEST(RowingPhase, DragIsOnlyTakenFromAReleaseThatKeptSlowingDown) {
  RowingProbe rower;
  sensor::Sensor drag;
  rower.set_drag_sensor(&drag);

  // One magnet and one pulse per phase: the release ends on the pulse right after the
  // drive ended, so both ends of the release read the same rpm and the rate is not a
  // deceleration at all. The drag keeps the value the boot seeded.
  rower.feed_pulse(1000, 100000);
  rower.run_loop(1000);
  rower.feed_pulse(2600, 107000);
  rower.run_loop(2600);
  rower.feed_pulse(4200, 90000);
  rower.run_loop(4200);
  EXPECT_EQ(rower.stroke_count(), 1u);
  EXPECT_NEAR(drag.get_state(), 300.0f, 0.01f);

  // A drive and a release that each last three pulses, so the release really does
  // measure a flywheel slowing down and the drag moves.
  rower.feed_pulse(5200, 110000);
  rower.run_loop(5200);
  rower.feed_pulse(6200, 120000);
  rower.run_loop(6200);
  rower.feed_pulse(7200, 130000);
  rower.run_loop(7200);
  rower.feed_pulse(8200, 120000);
  rower.run_loop(8200);
  EXPECT_NEAR(rower.flywheel_rpm(), 60000.0f / 120.0f, 0.01f);

  // The drag figure travels with the stroke statistics, which are published when the
  // drive that the release just opened comes to an end.
  rower.feed_pulse(9200, 125000);
  rower.run_loop(9200);

  const float release_start_rpm = 60000.0f / 110.0f;  // the pulse that ended the drive
  const float release_end_rpm = 60000.0f / 130.0f;    // the pulse before the release ended
  const float rate = calc_log_rate(release_start_rpm, release_end_rpm, 3000);
  EXPECT_LT(rate, 0.0f);
  const float expected = -(DRAG_FILTER_ALPHA * rate + (1.0f - DRAG_FILTER_ALPHA) * DEFAULT_DRAG) * DRAG_SENSOR_SCALE;
  EXPECT_NEAR(drag.get_state(), expected, 0.5f);
}

TEST(RowingPhase, RpmReadingIsFlooredAtWhatTheDragModelAllows) {
  RowingProbe rower;

  rower.feed_pulse(1000, 100000);
  rower.run_loop(1000);
  EXPECT_NEAR(rower.flywheel_rpm(), 600.0f, 0.01f);

  // A ten times longer pulse is 60 rpm, far below the drag floor for a second of coasting,
  // so the reading is held at the floor instead of falling that fast.
  rower.feed_pulse(2000, 1000000);
  rower.run_loop(2000);
  EXPECT_NEAR(rower.measured_rpm(), 60.0f, 0.01f);
  const float floor_rpm = 0.995f * 600.0f * expf(DEFAULT_DRAG * 1000.0f);
  EXPECT_NEAR(rower.flywheel_rpm(), floor_rpm, 0.1f);
}

TEST(RowingSettings, ConstructorFloorsThePeriodsAndClampsTheMagnetCount) {
  RowingProbe none(0, 0, 0);
  EXPECT_EQ(none.filter_us(), MIN_FILTER_US);
  EXPECT_EQ(none.timeout_us(), MIN_TIMEOUT_US);
  EXPECT_EQ(none.magnet_count(), MIN_MAGNETS);

  RowingProbe many(200, 5000, 900000000);
  EXPECT_EQ(many.magnet_count(), MAX_MAGNETS);
  EXPECT_EQ(many.filter_us(), 5000u);
  EXPECT_EQ(many.timeout_us(), 900000000u);  // the schema's 15 minute ceiling
}

TEST(RowingSettings, CalibrationSettersClampToTheSchemaRanges) {
  RowingProbe rower;
  EXPECT_FLOAT_EQ(rower.wheel_inertia(), DEFAULT_INERTIA);
  EXPECT_FLOAT_EQ(rower.wheel_torque(), DEFAULT_PARASITIC_TORQUE);
  EXPECT_FLOAT_EQ(rower.wheel_drum_radius(), DEFAULT_DRUM_RADIUS);
  EXPECT_FLOAT_EQ(rower.wheel_drag_scale(), DEFAULT_DRAG_SCALE);

  // The drum radius floor also keeps the force's division safe.
  rower.set_inertia(-1.0f);
  rower.set_parasitic_torque(-1.0f);
  rower.set_drum_radius(0.0f);
  rower.set_drag_scale(-1.0f);
  EXPECT_FLOAT_EQ(rower.wheel_inertia(), MIN_INERTIA);
  EXPECT_FLOAT_EQ(rower.wheel_torque(), MIN_PARASITIC_TORQUE);
  EXPECT_FLOAT_EQ(rower.wheel_drum_radius(), MIN_DRUM_RADIUS);
  EXPECT_FLOAT_EQ(rower.wheel_drag_scale(), MIN_DRAG_SCALE);

  rower.set_inertia(100.0f);
  rower.set_parasitic_torque(100.0f);
  rower.set_drum_radius(100.0f);
  rower.set_drag_scale(100.0f);
  EXPECT_FLOAT_EQ(rower.wheel_inertia(), MAX_INERTIA);
  EXPECT_FLOAT_EQ(rower.wheel_torque(), MAX_PARASITIC_TORQUE);
  EXPECT_FLOAT_EQ(rower.wheel_drum_radius(), MAX_DRUM_RADIUS);
  EXPECT_FLOAT_EQ(rower.wheel_drag_scale(), MAX_DRAG_SCALE);
}

// --- drive force ---

TEST(RowingForce, ACoastReportsNoNewtons) {
  // A wheel spun by hand and left alone: the flywheel turns and slows, but the cord is not
  // engaged, so there is no handle force at all and every stream sample says zero newtons.
  RowingProbe rower(1, TEST_FILTER_US, TEST_TIMEOUT_US, 0.0f);
  text_sensor::TextSensor curve;
  sensor::Sensor force;
  rower.set_curve_sensor(&curve);
  rower.set_force_sensor(&force);

  uint32_t now_ms = 0;
  for (const uint32_t width_us : {200000u, 250000u, 300000u, 400000u}) {
    now_ms += width_us / MICROSECONDS_PER_MILLISECOND;
    rower.feed_pulse(now_ms, width_us);
    rower.run_loop(now_ms);
    EXPECT_EQ(stream_value(curve.get_state(), R"("F":)"), "0.0");
    EXPECT_FLOAT_EQ(rower.newtons(), 0.0f);
  }

  // The force entity is published with the rest of the stroke statistics, and a stopped
  // flywheel leaves it at zero rather than at the last pull.
  rower.run_loop(now_ms + 6000);
  EXPECT_FALSE(rower.running());
  EXPECT_FLOAT_EQ(force.get_state(), 0.0f);
}

TEST(RowingForce, RisesThroughADrive) {
  // Four pulses of one drive, the flywheel accelerating all the way. Each sample carries more
  // newtons than the one before it; the first is zero because a drive's own rpm has just started.
  RowingProbe rower(1, TEST_FILTER_US, TEST_TIMEOUT_US, 0.0f);
  text_sensor::TextSensor curve;
  rower.set_curve_sensor(&curve);

  float previous_newtons = -1.0f;
  uint32_t now_ms = 1000;
  for (const uint32_t width_us : {100000u, 90000u, 80000u, 70000u}) {
    rower.feed_pulse(now_ms, width_us);
    rower.run_loop(now_ms);
    const std::string field = stream_value(curve.get_state(), R"("F":)");
    ASSERT_FALSE(field.empty());
    const float reported = std::strtof(field.c_str(), nullptr);
    EXPECT_GT(reported, previous_newtons) << "at " << now_ms << " ms";
    previous_newtons = reported;
    now_ms += 150;
  }
  EXPECT_GT(previous_newtons, 0.0f);
}

TEST(RowingForce, ARampUpHoldsItsForceFromTheFirstPulse) {
  // Four magnets, so the wheel reports a pulse every quarter turn and the component differentiates
  // two consecutive raw readings over the interval between them. A drive's opening pulse carries
  // no force of its own, so the first reading comes one pulse later.
  //
  // The train is a flywheel taken up through the 45 rpm/s slope the fit of model.md 14 was made
  // against, and every reading must land on the newtons that fit predicts - including the first
  // one, a couple of hundred milliseconds into the drive. Smoothing the rpm over a stroke cycle
  // read 29 per cent of the figure there and never more than 90 per cent further up. A wheel at
  // rest sends no pulses, so the spell starts at 55 rpm; the 5 s stop timeout would have called
  // anything slower a stopped machine anyway.
  RowingProbe rower(4, TEST_FILTER_US, TEST_TIMEOUT_US, 0.0f);
  text_sensor::TextSensor curve;
  rower.set_curve_sensor(&curve);
  constexpr float ramp_rpm_per_s = 45.0f;
  // Microseconds per quarter turn at one rpm: 60 minutes in microseconds, over the magnet count.
  const double us_per_rpm = 60000000.0 / static_cast<double>(rower.magnet_count());

  uint32_t now_ms = 1000;
  float target_rpm = 55.0f;
  float last_expected = 0.0f;
  for (int pulse = 0; pulse < 11; pulse++) {
    const uint32_t width_us = static_cast<uint32_t>(std::lround(us_per_rpm / target_rpm));
    rower.feed_pulse(now_ms, width_us);
    rower.run_loop(now_ms);
    // The next target keeps the slope at ramp_rpm_per_s across that interval.
    target_rpm =
        0.5f *
        static_cast<float>(target_rpm + std::sqrt(target_rpm * target_rpm + 4.0f * ramp_rpm_per_s * us_per_rpm / 1e6f));
    now_ms += width_us / 1000;
    if (pulse == 0) {
      continue;
    }
    const std::string field = stream_value(curve.get_state(), R"("F":)");
    ASSERT_FALSE(field.empty()) << "no stream sample at pulse " << pulse;
    const float expected = calc_handle_force(rower.measured_rpm(), ramp_rpm_per_s, DEFAULT_INERTIA, DEFAULT_DRUM_RADIUS,
                                             DEFAULT_PARASITIC_TORQUE, DEFAULT_DRAG_SCALE);
    const float reported = std::strtof(field.c_str(), nullptr);
    EXPECT_NEAR(reported, expected, 0.2f * std::fabs(expected))
        << "sample " << pulse << " at " << rower.measured_rpm() << " rpm, "
        << stream_value(curve.get_state(), "\"ms\":") << " ms into the drive";
    last_expected = expected;
    if (pulse == 1) {
      // this is the reading near the catch, where the bias did its damage
      EXPECT_LT(std::strtof(stream_value(curve.get_state(), R"("ms":)").c_str(), nullptr), 300.0f);
    }
  }
  // The force rises the whole way up the ramp, so the drive's peak is its last reading.
  EXPECT_NEAR(rower.newtons_peak(), last_expected, 0.2f * std::fabs(last_expected));
}

TEST(RowingForce, ASparseCatchDoesNotInventANewtonPeak) {
  // A flywheel crawling at 5 rpm (one pulse every 3 s at 4 magnets) pulled up through 150 rpm in
  // about two seconds. The quarter-turn edges of a wheel with a constant acceleration fall at
  // rpm0*t + a*t^2/2 = 60k/4 turns, so this is the shape of a real catch: the first gap is 573 ms
  // and the ones after it shrink towards 100 ms.
  //
  // The stroke peak is what the `kraft` entity reports, and it has to stay near the newtons the
  // pull really costs. The first readings of the catch cannot: three of them are diluted because the
  // span they are measured across reaches back into the three seconds of crawl, and the two after
  // those over-read because their reference rpm is itself a mean over 572 ms. From a 125 ms gap
  // onwards the readings follow the fit within 4 %, and the peak stays near the real force.
  RowingProbe rower(4);  // the deceleration clamp is on, as it is on the machine
  constexpr float ramp_rpm_per_s = 74.0f;
  constexpr float crawl_rpm = 5.0f;

  uint32_t now_ms = 1000;
  rower.feed_pulse(now_ms, 3000000);  // the crawl: three seconds of a nearly still wheel
  rower.run_loop(now_ms);
  float last_edge_s = 0.0f;
  float last_expected = 0.0f;
  int samples = 0;
  for (int turn = 1; turn <= 16; turn++) {
    const float target = 60.0f * static_cast<float>(turn) / static_cast<float>(rower.magnet_count());
    const float edge_s =
        (-crawl_rpm + std::sqrt(crawl_rpm * crawl_rpm + 2.0f * ramp_rpm_per_s * target)) / ramp_rpm_per_s;
    const uint32_t width_us = static_cast<uint32_t>(std::lround((edge_s - last_edge_s) * 1e6f));
    last_edge_s = edge_s;
    now_ms += width_us / 1000;
    rower.feed_pulse(now_ms, width_us);
    rower.run_loop(now_ms);
    // Outside a drive phase the force is zero by definition, so a positive reading is a drive pulse.
    const float reported = rower.newtons();
    if (reported <= 0.0f) {
      continue;
    }
    const float expected = calc_handle_force(rower.measured_rpm(), ramp_rpm_per_s, DEFAULT_INERTIA, DEFAULT_DRUM_RADIUS,
                                             DEFAULT_PARASITIC_TORQUE, DEFAULT_DRAG_SCALE);
    if (samples >= 6) {
      EXPECT_NEAR(reported, expected, 0.15f * std::fabs(expected))
          << "at " << rower.measured_rpm() << " rpm, gap " << width_us / 1000 << " ms, sample " << samples;
    }
    last_expected = expected;
    samples++;
  }
  EXPECT_GE(samples, 10);
  EXPECT_NEAR(rower.newtons_peak(), last_expected, 0.3f * std::fabs(last_expected));
}

TEST(RowingForce, OneMissedEdgeDoesNotMoveTheStrokePeak) {
  // A missed edge reads a fifth of the flywheel's speed, and the pulse after it reads all of that
  // back in one step of 80 ms: nearly 2000 rpm/s of nothing, several kilonewtons. Across the force
  // window both pulses are measured against a reference from before the miss, so the stroke peak
  // does not notice it. The clamp holds the drive open across the miss, as it does on the machine.
  auto peak_for = [](std::array<uint32_t, 16> widths) {
    RowingProbe rower(4);
    text_sensor::TextSensor curve;
    rower.set_curve_sensor(&curve);
    uint32_t now_ms = 1000;
    for (const uint32_t width_us : widths) {
      rower.feed_pulse(now_ms, width_us);
      rower.run_loop(now_ms);
      now_ms += width_us / 1000;
    }
    return rower.newtons_peak();
  };
  // The drive opens after about 750 ms of rising rpm; the miss lands roughly 250 ms into it, which
  // is inside the 500 ms a phase must last before it can end, so the drive is still open on both
  // sides of it.
  const std::array<uint32_t, 16> clean{100000, 95000, 90000, 85000, 80000, 80000, 80000, 80000,
                                       80000,  80000, 80000, 80000, 80000, 80000, 80000, 80000};
  auto broken = clean;
  broken[11] = 500000;  // one period read five times long

  const float clean_peak = peak_for(clean);
  const float broken_peak = peak_for(broken);
  EXPECT_GT(clean_peak, 0.0f);
  EXPECT_NEAR(broken_peak, clean_peak, 0.3f * std::fabs(clean_peak));
}

TEST(RowingForce, TheDecelerationClampDoesNotLiftIt) {
  // The same pulse train on two machines, one with the clamp off and one with it on. The clamped
  // one reports a much higher rpm for the same raw pulses, yet the newtons are identical: the
  // force is computed from the raw rate, which is what the physics was fitted against.
  RowingProbe free(1, TEST_FILTER_US, TEST_TIMEOUT_US, 0.0f);
  RowingProbe clamped(1);
  text_sensor::TextSensor free_curve;
  text_sensor::TextSensor clamped_curve;
  free.set_curve_sensor(&free_curve);
  clamped.set_curve_sensor(&clamped_curve);

  for (RowingProbe *rower : {&free, &clamped}) {
    rower->feed_pulse(1000, 100000);  // 600 rpm, opens the spell and its drive
    rower->run_loop(1000);
    rower->feed_pulse(2000, 1000000);  // 60 rpm for the same one second gap
    rower->run_loop(2000);
  }

  EXPECT_NEAR(free.measured_rpm(), clamped.measured_rpm(), 0.01f);
  EXPECT_NEAR(free.flywheel_rpm(), 60.0f, 0.01f);
  EXPECT_GT(clamped.flywheel_rpm(), 400.0f);
  // 600 to 60 rpm in one revolution is a hard brake on any machine, so both report negative
  // newtons; what the clamp must not do is change the figure.
  EXPECT_LT(free.newtons(), 0.0f);
  EXPECT_FLOAT_EQ(free.newtons(), clamped.newtons());
  EXPECT_EQ(stream_value(free_curve.get_state(), R"("F":)"), stream_value(clamped_curve.get_state(), R"("F":)"));
}

// --- the pulley rig: the force everyone is measured against --------------------------------------
//
// A 5.1 kg mass over a bearing sheave pulled the cord 0.85-0.94 m in 2.5-3.1 s, six times. Its own
// acceleration stayed under 0.1 m/s^2, so the tension it held was m(g-a) = 49.5-49.9 N the whole
// way, and no steady force above m*g = 50.0 N plus a little sheave friction can reach the handle.
// That is the reference the inertia was fitted against; the luggage-scale drags of model.md §14
// read about 12 % light beside it and are retired.
//
// The rows are the flywheel speeds the interrupt measured, accepted pulses in order, quiet coast in
// front of each pull. Each rpm is a mean over 60 / (rpm x 4 magnets) seconds, and the test drives
// the clock from that interval, because it is the interval the component stamps its edge with and
// differentiates across. The recording's own `gap` field comes off a second, millisecond clock and
// disagrees with that interval by more than 2 % on 41 % of the samples above 5 rpm: clocked from
// `gap` the component reproduces the newtons it published for its own samples to about 5 %, clocked
// from the rpm to about 1 %.
//
// `spike_pulse` carries the artefact `spike_newtons` the machine published for it: the first pulse
// of a pull whose only reference was a wheel that had stood still for minutes.
//
// ponytail: nothing here pins the force above 52 rpm and 50 N, which the retired §14 drags reached
// (85-107 rpm at 100-135 N). A 1.5 m drop of the same 5.1 kg hits about 100 rpm at the same known
// force, and that is what would fill the band.
struct PulleyPull {
  uint8_t count;
  uint8_t spike_pulse;
  float spike_newtons;
  std::array<float, 14> rpm;
};

static constexpr PulleyPull PULLEY_PULLS[]{
    PulleyPull{11, 3, 151.8f, {9.7f, 0.1f, 1.4f, 32.4f, 37.7f, 41.7f, 45.3f, 45.8f, 47.7f, 51.1f, 48.9f}},
    PulleyPull{
        13, 5, 87.8f, {24.1f, 19.3f, 12.0f, 3.6f, 26.0f, 38.6f, 40.3f, 44.3f, 47.5f, 46.5f, 49.4f, 50.1f, 43.0f}},
    PulleyPull{12, 5, 67.9f, {18.9f, 14.6f, 10.3f, 8.6f, 36.8f, 44.0f, 43.2f, 45.3f, 48.6f, 49.2f, 51.4f, 49.7f}},
    PulleyPull{14,
               6,
               164.3f,
               {21.4f, 15.6f, 15.6f, 11.9f, 0.1f, 3.2f, 31.6f, 38.8f, 41.9f, 44.5f, 46.1f, 50.0f, 50.9f, 49.0f}},
    PulleyPull{13, 5, 93.0f, {21.4f, 14.6f, 9.1f, 4.9f, 29.7f, 40.1f, 41.5f, 43.8f, 48.5f, 48.3f, 50.6f, 50.8f, 45.6f}},
    PulleyPull{13, 5, 60.6f, {16.5f, 11.0f, 8.8f, 8.0f, 36.5f, 41.5f, 42.5f, 45.5f, 49.5f, 48.7f, 51.0f, 52.2f, 45.3f}},
};

TEST(RowingForce, ThePulleyRigsSixPullsReadItsKnownForce) {
  constexpr float rig_newtons = 49.7f;  // 5.1 kg at m(g-a), a under 0.1 m/s^2
  float pooled = 0.0f, pooled_peak = 0.0f;
  uint16_t pooled_scored = 0;
  for (const PulleyPull &pull : PULLEY_PULLS) {
    RowingProbe rower(4);  // four magnets and the deceleration clamp, as the machine has them
    float sum = 0.0f, previous_rpm = 0.0f;
    uint32_t now_ms = 1000;
    uint16_t scored = 0, silent = 0;
    for (uint8_t pulse = 0; pulse < pull.count; pulse++) {
      const uint32_t period_ms =
          static_cast<uint32_t>(60000.0f / static_cast<float>(pull.rpm[pulse] * rower.magnet_count()));
      if (pulse > 0) {
        now_ms += period_ms;  // this rpm is a mean over the interval that ends at this edge
      }
      rower.feed_pulse(now_ms, period_ms * MICROSECONDS_PER_MILLISECOND);
      rower.run_loop(now_ms);
      const float rpm = rower.measured_rpm();
      const float newtons = rower.newtons();
      if (pulse == pull.spike_pulse) {
        EXPECT_EQ(newtons, 0.0f) << "pull " << &pull - PULLEY_PULLS << ": the machine published " << pull.spike_newtons
                                 << " N here";
      }
      if (rpm <= previous_rpm) {
        previous_rpm = rpm;
        continue;  // quiet coast, or the mass has landed and the cord has gone slack
      }
      previous_rpm = rpm;
      if (newtons <= 0.0f) {
        silent++;
        continue;  // no honest rate: the guard, or the pulse that opens the drive
      }
      sum += newtons;
      scored++;
    }
    ASSERT_GE(scored, 4);
    const float mean = sum / static_cast<float>(scored);
    std::printf("pull %ld: %d pulses read %+.1f N mean, peak %+.1f N, %d silent\n",
                static_cast<long>(&pull - PULLEY_PULLS), scored, mean, rower.newtons_peak(), silent);
    // The band the six pulls can actually support: the recording prints rpm to one decimal and the
    // change the rate needs at the start of a pull is only 20-30 rpm, so the reference rpm alone
    // carries 2-3 % of it. Measured here they land within 8 %; a ±10 % band on a ±0.05 constant is
    // as much as this fixture resolves (model.md §16).
    EXPECT_NEAR(mean, rig_newtons, 0.1f * rig_newtons);
    // What `kraft` publishes. The cord snapping taut after its slack is a real impulse above m*g,
    // but the three-times artefact is gone: the worst sample of the six pulls is 70 N.
    EXPECT_LT(rower.newtons_peak(), 1.5f * rig_newtons);
    EXPECT_LE(silent, 5);  // three or four here: the guard, plus the pulse that opens the drive
    pooled += sum;
    pooled_scored += scored;
    if (rower.newtons_peak() > pooled_peak) {
      pooled_peak = rower.newtons_peak();
    }
  }
  std::printf("six pulls pooled: %+.1f N over %d samples, worst peak %+.1f N\n",
              pooled / static_cast<float>(pooled_scored), pooled_scored, pooled_peak);
  EXPECT_NEAR(pooled / static_cast<float>(pooled_scored), rig_newtons, 0.1f * rig_newtons);
}

TEST(RowingForce, ThePulleyRigsHandleWattsAreItsForceTimesCordSpeed) {
  // The same six pulls read as watts. The entity publishes the mean of F * v_cord over the closed
  // drive, v_cord being the drum surface: drum_radius * 2*pi*rpm/60. The pull took the wheel to
  // 49-52 rpm, where the cord runs at 0.31 m/s, so the anchor the rig sets is 49.7 N * 0.314 m/s.
  constexpr float rig_newtons = 49.7f;
  const float anchor_watts = rig_newtons * calc_cord_speed(50.0f, DEFAULT_DRUM_RADIUS);  // 15.6 W
  for (const PulleyPull &pull : PULLEY_PULLS) {
    RowingProbe rower(4);
    sensor::Sensor watts;
    rower.set_handle_power_sensor(&watts);
    uint32_t now_ms = 1000;
    float fastest = 0.0f;
    for (uint8_t pulse = 0; pulse < pull.count; pulse++) {
      const uint32_t period_ms =
          static_cast<uint32_t>(60000.0f / static_cast<float>(pull.rpm[pulse] * rower.magnet_count()));
      if (pulse > 0) {
        now_ms += period_ms;
      }
      rower.feed_pulse(now_ms, period_ms * MICROSECONDS_PER_MILLISECOND);
      rower.run_loop(now_ms);
      fastest = std::max(fastest, rower.newtons() * calc_cord_speed(rower.measured_rpm(), rower.wheel_drum_radius()));
    }
    std::printf("pull %ld: %+.1f W mean over the drive, %+.1f W at its fastest pulse\n",
                static_cast<long>(&pull - PULLEY_PULLS), watts.get_state(), fastest);
    // The anchor: the pull's own force at the wheel's fastest honest pulse against 49.7 N at 50 rpm.
    EXPECT_NEAR(fastest, anchor_watts, 0.2f * anchor_watts);
    // What the entity publishes is the mean over the whole drive, and that drive carries the
    // guarded catch pulses and the slow start: never above the fastest instant, and measured here
    // never below half of it.
    EXPECT_LE(watts.get_state(), fastest);
    EXPECT_GE(watts.get_state(), 0.4f * fastest);
  }
}

// --- the 2026-11-21 rig sessions: replay the whole recording, not just the
// pulls -----------------
//
// Two recorded sessions from the pulley rig at the flashed constants: four
// magnets, 2 ms filter, 30 s timeout, inertia 1.30 kg m^2, parasitic
// torque 1.00 N m, drum radius 0.060 m. The 10.2 kg session holds three pulls
// to 85-91 rpm and three free coasts. The 5.1 kg session opens with one 10.2 kg
// pull whose release cleanliness is unknown, then a 347 s gap where the mass
// was swapped, then three control pulls to 50-52 rpm from the same 1.00 m drop.
//
// The three columns are the recording's own `gap` (ms since the previous
// accepted pulse), the raw rpm it published for that pulse (x10) and the
// newtons it published (x10), copied verbatim from
// specs/rowing-machine/fixtures/row-records.set5kg1m.jsonl and
// row-records.set10kg.jsonl once the duplicated phase-boundary samples are
// dropped: the same gap and rpm twice in a row is one pulse published twice.
// Nothing here is fitted or corrected.
//
// The replay steps the millisecond clock by the recording's `gap` and hands the
// component the pulse width that published rpm came from, 150 000 000 / rpm_x10
// microseconds, so the force path sees the flywheel the machine saw. A gap over
// the timeout is the machine's stop pass. After a stop the first pulse's width
// is stale and its rpm is an artefact (0.0 and 0.1 here): those pulses are
// replayed but left out of the newton comparison, because no width can
// reproduce a figure that came out of a silence.
//
// The comparison reproduces the machine's newtons to the 0.1 N the recording
// carries for most pulses, and to under 2 N for every pulse the machine gave a
// figure for. Where it parts company is which pulses belong to a drive: the
// machine booked the first three pulses of one 10.2 kg pull as a release, so
// that pull's per-pull statistics differ between the recording and the replay
// even though the pulse values agree. That is what this test is for - a
// per-pull mean or median depends on the phase boundary as much as on the
// force, and the two have to be quoted separately.
static constexpr uint32_t RIG_5KG_GAP_MS[]{
    1662, 438736, 185684, 386, 325, 287, 263, 247, 231, 225, 211, 207,  212,    234,  247,   261,  283,   283, 293, 312,
    314,  328,    367,    383, 415, 436, 486, 536, 605, 683, 967, 1752, 347403, 1704, 460,   379,  339,   339, 323, 308,
    295,  299,    309,    337, 359, 391, 407, 431, 470, 537, 596, 668,  832,    1691, 18223, 750,  453,   392, 345, 336,
    327,  312,    294,    302, 302, 333, 356, 388, 398, 430, 461, 534,  585,    655,  792,   1397, 14219, 425, 374, 335,
    319,  307,    297,    293, 289, 321, 343, 375, 389, 398, 445, 483,  540,    593,  683,   924,  1873,
};
static constexpr uint16_t RIG_5KG_RPM_X10[]{
    107, 0,   1,   352, 444, 509, 562, 605, 639, 657, 700, 732, 713, 654, 611, 588, 541, 522, 519, 492,
    476, 462, 417, 400, 369, 343, 320, 287, 254, 229, 174, 97,  0,   60,  296, 407, 414, 447, 465, 479,
    502, 506, 503, 441, 428, 390, 373, 351, 326, 291, 260, 227, 194, 110, 11,  27,  282, 382, 410, 451,
    462, 470, 502, 510, 498, 452, 436, 391, 382, 352, 333, 292, 266, 229, 201, 129, 10,  325, 397, 447,
    476, 469, 502, 520, 518, 477, 443, 412, 388, 377, 346, 321, 282, 258, 229, 179, 100,
};
static constexpr int16_t RIG_5KG_NEWTON_X10[]{
    0, 0, 0, 0, 0,   0,   873, 818, 777, 696, 752, 754, 614, 380, 0,   0,   0,   0,   0,   0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0,   0,   0,   0,   0,   0,   0,   649, 616, 429, 457, 448, 418, 378, 145, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0,   0,   0,   0,   662, 645, 476, 441, 440, 438, 383, 0,   0,   0,   0,   0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 681, 637, 473, 448, 435, 448, 242, 0,   0,   0,   0,   0,   0,   0,   0,   0, 0, 0,
};
static constexpr size_t RIG_5KG_COUNT = 97;

static constexpr uint32_t RIG_10KG_GAP_MS[]{
    1001,  545771, 3415, 277, 231, 222, 212, 207, 185, 173, 168, 212, 200,  207,  223,  236,   224,  247,
    262,   255,    263,  299, 308, 308, 343, 346, 361, 398, 396, 462, 485,  565,  608,  714,   1084, 1799,
    15974, 217,    281,  226, 224, 199, 203, 178, 173, 207, 212, 208, 224,  235,  236,  244,   267,  264,
    273,   307,    316,  321, 354, 364, 383, 416, 431, 511, 539, 603, 724,  1026, 2075, 16855, 675,  217,
    270,   227,    219,  205, 194, 176, 171, 211, 209, 208, 222, 235, 234,  247,  264,  261,   275,  307,
    315,   322,    352,  360, 383, 412, 428, 503, 530, 597, 704, 943, 1662,
};
static constexpr uint16_t RIG_10KG_RPM_X10[]{
    167, 86,  0,   613, 587, 657, 692, 725, 786, 864, 906, 749, 716, 743, 687, 639, 657, 626, 580, 585, 573,
    517, 488, 493, 445, 430, 429, 381, 376, 341, 314, 274, 254, 215, 161, 97,  10,  97,  522, 693, 674, 726,
    724, 840, 854, 778, 683, 737, 677, 639, 630, 637, 567, 563, 554, 511, 470, 470, 434, 412, 406, 356, 358,
    302, 291, 245, 218, 162, 93,  9,   87,  612, 526, 678, 676, 740, 743, 854, 865, 757, 695, 740, 684, 638,
    637, 630, 570, 570, 554, 510, 470, 469, 436, 418, 407, 359, 360, 307, 294, 248, 224, 173, 107,
};
static constexpr int16_t RIG_10KG_NEWTON_X10[]{
    0,    0,   166, 0, 0, 0, 0, 704, 1004, 1134, 1235, 512, 0, 0, 0, 0, 0,   0,   0,    0,   0, 0, 0,   0,   0,    0,
    0,    0,   0,   0, 0, 0, 0, 0,   0,    0,    0,    0,   0, 0, 0, 0, 961, 924, 1060, 617, 0, 0, 0,   0,   0,    0,
    0,    0,   0,   0, 0, 0, 0, 0,   0,    0,    0,    0,   0, 0, 0, 0, 0,   0,   0,    0,   0, 0, 600, 746, 1016, 1027,
    1109, 493, 0,   0, 0, 0, 0, 0,   0,    0,    0,    0,   0, 0, 0, 0, 0,   0,   0,    0,   0, 0, 0,   0,   0,
};
static constexpr size_t RIG_10KG_COUNT = 103;
// The drum radius the flashed build divided its torques by. Force is torque over this radius, so
// these newtons only come back at it; replaying at the flashed default answers a different question.
static constexpr float RECORDED_DRUM_RADIUS = 0.060f;
/// Replay one recorded session and report, per drive phase, what the
/// component's own force path makes of it. Every figure names its own
/// estimator, so a mean cannot be read as a median. `against_recording` says this
/// replay runs at the recording's own radius, which is the only one whose newtons
/// the machine published.
size_t replay_rig_session(const char *name, const uint32_t *gap_ms, const uint16_t *rpm_x10, const int16_t *newton_x10,
                          size_t count, float drum_radius, bool against_recording) {
  RowingProbe rower(4, TEST_FILTER_US, 30000000, TEST_MAX_DECELERATION);
  rower.set_drum_radius(drum_radius);
  constexpr uint32_t timeout_ms = 30000000 / MICROSECONDS_PER_MILLISECOND;
  uint32_t now_ms = 10000;
  size_t compared = 0, exact = 0, artefacts = 0, pulls = 0;
  std::array<float, 32> forces{};
  size_t scored = 0, blind = 0, rising_scored = 0;
  float sum = 0.0f, rising_sum = 0.0f, previous_rpm = 0.0f, peak_rpm = 0.0f, peak_newtons = 0.0f;
  int32_t worst_any_tenth = 0, worst_answered_tenth = 0;

  const auto close_pull = [&]() {
    if (scored < 3) {
      return;  // one or two samples is the stop pass's artefact, not a pull
    }
    std::sort(forces.begin(), forces.begin() + scored);
    const float median = (scored % 2 == 0) ? (forces[scored / 2 - 1] + forces[scored / 2]) / 2.0f : forces[scored / 2];
    std::printf("%s pull %zu: %2zu force samples, %2zu blind, mean %+.1f N, "
                "median %+.1f N, "
                "rising-only mean %+.1f N, peak %.1f rpm, peak %+.1f N\n",
                name, pulls, scored, blind, sum / static_cast<float>(scored), median,
                rising_sum / static_cast<float>(rising_scored), peak_rpm, peak_newtons);
    pulls++;
    scored = 0;
    blind = 0;
    rising_scored = 0;
    sum = 0.0f;
    rising_sum = 0.0f;
    peak_rpm = 0.0f;
    peak_newtons = 0.0f;
  };

  for (size_t i = 0; i < count; i++) {
    // The phase this pulse's force will be computed in: the phase only flips
    // after the force.
    const bool driving = rower.in_drive_phase();
    if (gap_ms[i] > timeout_ms) {
      rower.run_loop(now_ms + timeout_ms + 1);  // the pass that declares the session stopped
    }
    now_ms += gap_ms[i];
    const uint32_t width_us = (rpm_x10[i] >= 20) ? 150000000u / rpm_x10[i] : gap_ms[i] * MICROSECONDS_PER_MILLISECOND;
    rower.feed_pulse(now_ms, width_us);
    rower.run_loop(now_ms);
    const float newtons = rower.newtons();
    const float rpm = rower.measured_rpm();

    if (rpm_x10[i] < 20) {
      artefacts++;
    } else {
      const int32_t error = static_cast<int32_t>(lroundf(newtons * 10.0f)) - newton_x10[i];
      compared++;
      exact += (error == 0) ? 1 : 0;
      if (std::abs(error) > std::abs(worst_any_tenth)) {
        worst_any_tenth = error;
      }
      if (newton_x10[i] > 0 && std::abs(error) > std::abs(worst_answered_tenth)) {
        worst_answered_tenth = error;
      }
      if (std::abs(error) > 5) {
        std::printf("  %s pulse %zu: replay %+.1f N against the %+.1f N "
                    "published, at %.1f rpm\n",
                    name, i, newtons, static_cast<float>(newton_x10[i]) / 10.0f, rpm_x10[i] / 10.0f);
      }
    }

    if (driving) {
      peak_rpm = std::max(peak_rpm, rpm);
      peak_newtons = std::max(peak_newtons, newtons);
      if (newtons > 0.0f && scored < forces.size()) {
        forces[scored++] = newtons;
        sum += newtons;
        if (rpm > previous_rpm) {
          rising_sum += newtons;
          rising_scored++;
        }
      } else {
        blind++;
      }
    } else {
      close_pull();
    }
    previous_rpm = rpm;
  }
  close_pull();
  std::printf("%s: %zu pulses compared with the published newtons, %zu the "
              "same to 0.1 N, worst %+.1f N on a "
              "pulse the machine answered, worst %+.1f N anywhere, %zu "
              "stale-width pulses skipped\n",
              name, compared, exact, static_cast<float>(worst_answered_tenth) / 10.0f,
              static_cast<float>(worst_any_tenth) / 10.0f, artefacts);
  // The replay is the machine's own force path on the machine's own pulses, so
  // a pulse the machine answered has to come back with the machine's figure:
  // 0.1 N is the recording's own decimal, and 2 N of slack covers the
  // millisecond edge clock against the microsecond one. Where the machine
  // answered 0 N because its guard found no honest rate, the replay may or may
  // not find one: printed, not pinned. Both pins are arithmetic fidelity at the
  // recording's radius, not calibration, so the flashed-radius pass only prints.
  if (against_recording) {
    EXPECT_GE(exact * 4, compared) << name << ": the replay stopped reproducing the published force";
    EXPECT_LE(std::abs(worst_answered_tenth), 20) << name << ": the replay drifts off an answered pulse";
  }
  return pulls;
}

TEST(RowingForce, TheRecordedRigSessionsReplayTheirOwnPublishedForces) {
  // Seven pulls carry force: the 10.2 kg pull that opens the 5.1 kg session,
  // three 5.1 kg control pulls after the 347 s swap, and three 10.2 kg pulls.
  // The printed per-pull lines are what the parasitic load-dependence report
  // reads its means, medians and blind counts off.
  //
  // Each session is replayed twice: at the radius that recorded it, which is the
  // fidelity guard, and at the flashed default, whose printed medians are the
  // calibration change's effect on the same seven pulls. Same pulses, same
  // estimator, only the divisor moves.
  EXPECT_EQ(replay_rig_session("5kg@0.060", RIG_5KG_GAP_MS, RIG_5KG_RPM_X10, RIG_5KG_NEWTON_X10, RIG_5KG_COUNT,
                               RECORDED_DRUM_RADIUS, true),
            4);
  EXPECT_EQ(replay_rig_session("10kg@0.060", RIG_10KG_GAP_MS, RIG_10KG_RPM_X10, RIG_10KG_NEWTON_X10, RIG_10KG_COUNT,
                               RECORDED_DRUM_RADIUS, true),
            3);
  replay_rig_session("5kg@0.0575", RIG_5KG_GAP_MS, RIG_5KG_RPM_X10, RIG_5KG_NEWTON_X10, RIG_5KG_COUNT,
                     DEFAULT_DRUM_RADIUS, false);
  replay_rig_session("10kg@0.0575", RIG_10KG_GAP_MS, RIG_10KG_RPM_X10, RIG_10KG_NEWTON_X10, RIG_10KG_COUNT,
                     DEFAULT_DRUM_RADIUS, false);
}

TEST(RowingForce, AWindowStillRefillingMeasuresNoNewtons) {
  // One long quiet pulse and then a hard spin-up. No stored pulse is 700 ms behind, so the reference
  // is the oldest entry there is, and its rpm is a mean over the whole quiet stretch - a longer
  // interval than the span the rate is taken across. There is no rate there, so there are no newtons.
  // This is the everyday path as much as the catch: the window is refilled after every stop, and
  // above about 321 rpm at four magnets sixteen pulses cannot reach 700 ms apart at all.
  //
  // Without the interval each rpm was measured over travelling with the window entry, the last three
  // of these read 875.0 N, 737.5 N and 700.2 N, and 875.0 N is what `kraft` would publish for the
  // drive - against the 550 N its own slope supports.
  RowingProbe rower(1);  // one magnet: a pulse per turn, so 300 ms apart is already 200 rpm
  uint32_t now_ms = 1000;
  for (const float rpm : {20.0f, 150.0f, 190.0f, 220.0f}) {
    const uint32_t period_ms = static_cast<uint32_t>(60000.0f / rpm);
    if (rpm > 20.0f) {
      now_ms += period_ms;
    }
    rower.feed_pulse(now_ms, period_ms * MICROSECONDS_PER_MILLISECOND);
    rower.run_loop(now_ms);
    std::printf("  %6.1f rpm -> %+.1f N\n", rower.measured_rpm(), rower.newtons());
  }
  EXPECT_EQ(rower.newtons(), 0.0f);
  // A drive with no honest rate in it publishes nothing rather than inventing a peak. `kraft` reads
  // 0.0 N, which is the same 0-for-unknown the other split entities use.
  EXPECT_EQ(rower.newtons_peak(), 0.0f);
}

TEST(RowingPhase, ResetClearsTheSessionWithoutBreakingStrokeCounts) {
  RowingProbe rower;
  sensor::Sensor strokes, drive_length;
  rower.set_strokes_sensor(&strokes);
  rower.set_drive_length_sensor(&drive_length);

  rower.feed_pulse(1000, 100000);
  rower.run_loop(1000);
  rower.feed_pulse(2600, 100000);
  rower.run_loop(2600);
  rower.reset();
  EXPECT_FLOAT_EQ(strokes.get_state(), 0.0f);
  EXPECT_FLOAT_EQ(rower.distance_m(), 0.0f);
  EXPECT_EQ(rower.next_target_m(), 500u);

  // The stroke in progress is re-anchored at the last pulse, so this drive counts one
  // pulse; the flywheel counter itself is not zeroed, so no difference wraps around.
  rower.feed_pulse(3200, 107000);
  rower.run_loop(3200);
  EXPECT_FLOAT_EQ(drive_length.get_state(), 1.0f);
  EXPECT_EQ(rower.pulse_count(), 3u);
}

TEST(RowingPhase, SplitTargetKeepsCountingPastSixtyFiveThousandMetres) {
  RowingProbe rower;
  text_sensor::TextSensor target;
  rower.set_target_sensor(&target);
  rower.set_next_target_m(65000);

  rower.feed_pulse(1000, 100000);
  rower.run_loop(1000);
  rower.feed_pulse(6001000, 100000);
  rower.run_loop(6001000);
  // 600 rpm over 6000 s from a stop: (1.727876 m per revolution / 60) * 600 rpm *
  // cbrt(0.3) = 11.57 m/s, so the wheel travel is scaled to per-second exactly once.
  EXPECT_NEAR(rower.distance_m(), 34701.0f, 100.0f);
  EXPECT_EQ(target.get_state(), "");

  rower.feed_pulse(12001000, 100000);
  rower.run_loop(12001000);
  EXPECT_EQ(target.get_state(), R"({"m":65000,"ms":12000000})");
  EXPECT_EQ(rower.next_target_m(), 65500u);
}

TEST(RowingEdge, CountsOnePulsePerRevolutionAndMeasuresTheWidth) {
  RowingProbe rower;

  rower.edge(false, 0);
  EXPECT_EQ(rower.pulse_count(), 0u);
  // The sensor is idle high, so the first rising edge looks like the accepted level.
  rower.edge(true, 100000);
  EXPECT_EQ(rower.pulse_count(), 0u);

  rower.edge(false, 1000000);
  EXPECT_EQ(rower.pulse_count(), 1u);
  EXPECT_EQ(rower.measured_width_us(), 0u);
  rower.edge(true, 1100000);
  EXPECT_EQ(rower.pulse_count(), 1u);

  // Two low edges 1100 ms apart, then the widths are taken between matching edges, which
  // is the true 1000 ms revolution period.
  rower.edge(false, 2000000);
  EXPECT_EQ(rower.pulse_count(), 2u);
  EXPECT_EQ(rower.measured_width_us(), 1100000u);
  rower.edge(true, 2100000);
  rower.edge(false, 3000000);
  EXPECT_EQ(rower.pulse_count(), 3u);
  EXPECT_EQ(rower.measured_width_us(), 1000000u);
}

TEST(RowingEdge, BounceBackToTheStableLevelIsIgnored) {
  RowingProbe rower;

  rower.edge(false, 0);
  rower.edge(true, 1000);
  rower.edge(true, 2000);
  EXPECT_EQ(rower.pulse_count(), 0u);

  rower.edge(false, 1000000);
  EXPECT_EQ(rower.pulse_count(), 1u);
}

TEST(RowingEdge, LevelChangeShorterThanTheFilterIsNotAPulse) {
  RowingProbe rower;

  // A 3 ms blip: the falling edge is seen, but the level never holds for the 2 ms filter.
  rower.edge(false, 0);
  rower.edge(true, 1000);
  rower.edge(false, 2000);
  rower.edge(false, 3000);
  EXPECT_EQ(rower.pulse_count(), 0u);

  rower.edge(true, 1000000);
  rower.edge(false, 1001000);
  EXPECT_EQ(rower.pulse_count(), 1u);
}

TEST(RowingEdge, ABlockedPassDrainsEveryEdgeAndDropsTheOldest) {
  // Sixteen magnets at 300 rpm edge every 12.5 ms, so a pass blocked for a second - a display
  // redraw, a slow MQTT socket - queues eighty edges behind the one this loop used to read. The
  // handler keeps every stamp now, and loop() drains them oldest first, so the force window ends up
  // with one entry per accepted edge instead of one per pass, the phase machine sees the pulses in
  // the order they fell, and a stream sample carries one magnet gap rather than the whole blocked
  // stretch. The count and the intervals stay the handler's own figures: nothing is counted twice.
  // The queue is one wheel revolution deep, so a pass that queued more edges than that is a wheel
  // faster than any erg turns: the oldest stamps go, counted once, and the edge at the gap is left
  // without an interval to measure instead of inventing a wheel that stopped dead.
  RowingProbe rower(16, TEST_FILTER_US, TEST_TIMEOUT_US, 0.0f);  // clamp off: a steadily turning wheel
  text_sensor::TextSensor curve;
  rower.set_curve_sensor(&curve);
  constexpr uint32_t period_us = 12500;  // 300 rpm at 16 magnets: 6.25 ms a sensor level
  uint32_t at_us = 1000000;
  const auto feed_edges = [&](uint32_t pulses) {
    for (uint32_t pulse = 0; pulse < pulses; pulse++) {
      rower.edge(false, at_us);
      at_us += period_us / 2;
      rower.edge(true, at_us);
      at_us += period_us / 2;
    }
  };

  // The handler confirms a pulse once the level has held past the filter, so one edge pair on its
  // own is not a pulse yet.
  feed_edges(1);
  EXPECT_EQ(rower.pulse_count(), 0u);
  feed_edges(1);
  rower.run_loop(at_us / MICROSECONDS_PER_MILLISECOND);
  EXPECT_EQ(rower.pulse_count(), 1u);
  EXPECT_EQ(rower.force_window_count(), 0u);  // it has no earlier edge to measure a width against

  // Eight edges arrive while the loop is blocked; one pass then reads every one of them.
  feed_edges(8);
  EXPECT_EQ(rower.pulse_count(), 9u);
  EXPECT_EQ(rower.force_window_count(), 0u);  // nothing drained yet
  rower.run_loop(at_us / MICROSECONDS_PER_MILLISECOND);
  EXPECT_EQ(rower.force_window_count(), 8u);  // one entry per edge, not one per pass
  EXPECT_EQ(rower.pulse_count(), 9u);
  EXPECT_NEAR(rower.measured_rpm(), 300.0f, 0.01f);
  EXPECT_EQ(rower.edges_dropped(), 0u);
  // The one sample that pass gets to send (the stream's 25 ms cap holds back the rest) belongs to a
  // single edge: a 12 ms gap, not the ~100 ms the blocked stretch used to report as one pulse.
  EXPECT_EQ(stream_value(curve.get_state(), R"("gap":)"), "12");
  EXPECT_EQ(stream_value(curve.get_state(), R"("p":)"), "1");

  // More edges in one pass than the queue holds, which needs a wheel past 3750 rpm.
  const uint32_t queue_depth = rower.edge_queue_size();
  const uint32_t counted_before = rower.pulse_count();
  feed_edges(queue_depth + 6);
  rower.run_loop(at_us / MICROSECONDS_PER_MILLISECOND);
  EXPECT_EQ(rower.pulse_count(), counted_before + queue_depth + 6);  // the handler still saw them all
  EXPECT_EQ(rower.edges_dropped(), 6u);
  // The newest edge is still measured over one magnet gap, not over the stretch the queue lost, and
  // the window is full rather than stretched.
  EXPECT_NEAR(rower.measured_rpm(), 300.0f, 0.01f);
  EXPECT_EQ(rower.force_window_count(), FORCE_RATE_HISTORY);
}

TEST(RowingPhase, ResetWhileRunningKeepsTheSessionLive) {
  RowingProbe rower;
  sensor::Sensor speed, strokes, drive_length;
  binary_sensor::BinarySensor drive, release;
  rower.set_speed_sensor(&speed);
  rower.set_strokes_sensor(&strokes);
  rower.set_drive_length_sensor(&drive_length);
  rower.set_drive_sensor(&drive);
  rower.set_release_sensor(&release);

  rower.feed_pulse(1000, 100000);
  rower.run_loop(1000);
  rower.feed_pulse(2600, 107000);
  rower.run_loop(2600);
  rower.feed_pulse(4200, 90000);
  rower.run_loop(4200);
  EXPECT_TRUE(rower.running());
  EXPECT_TRUE(drive.get_state());

  rower.reset();
  EXPECT_TRUE(rower.running());
  EXPECT_TRUE(rower.get_state());
  EXPECT_TRUE(drive.get_state());
  EXPECT_FALSE(release.get_state());
  EXPECT_FLOAT_EQ(strokes.get_state(), 0.0f);
  EXPECT_FLOAT_EQ(rower.distance_m(), 0.0f);
  // The flywheel is still turning, so speed keeps its reading instead of going to zero.
  EXPECT_GT(speed.get_state(), 0.0f);

  // The drive in progress is measured from the last pulse before the reset, not from the
  // one that started it.
  rower.feed_pulse(7000, 120000);
  rower.run_loop(7000);
  EXPECT_NEAR(rower.drive_length_ms(), 2800.0f, 1.0f);
  EXPECT_FLOAT_EQ(drive_length.get_state(), 1.0f);
  EXPECT_FLOAT_EQ(strokes.get_state(), 0.0f);
}

TEST(RowingPhase, ResetWhileStoppedReportsTheStoppedStates) {
  RowingProbe rower;
  sensor::Sensor speed, strokes;
  rower.set_speed_sensor(&speed);
  rower.set_strokes_sensor(&strokes);

  rower.feed_pulse(1000, 100000);
  rower.run_loop(1000);
  rower.run_loop(7000);
  rower.run_loop(7001);
  EXPECT_FALSE(rower.get_state());

  rower.reset();
  EXPECT_FALSE(rower.get_state());
  EXPECT_FLOAT_EQ(speed.get_state(), 0.0f);
  EXPECT_FLOAT_EQ(strokes.get_state(), 0.0f);
}

TEST(RowingPhase, FirstStrokeNeedsACompleteCycle) {
  RowingProbe rower;
  sensor::Sensor strokes;
  rower.set_strokes_sensor(&strokes);

  // The release phase that a session starts in has no drive behind it, so it is not
  // counted as a stroke.
  rower.feed_pulse(1000, 100000);
  rower.run_loop(1000);
  EXPECT_EQ(rower.stroke_count(), 0u);
  rower.feed_pulse(2600, 107000);
  rower.run_loop(2600);
  EXPECT_EQ(rower.stroke_count(), 0u);

  // The drive and the release are both measured now, so this is one stroke.
  rower.feed_pulse(4200, 90000);
  rower.run_loop(4200);
  EXPECT_EQ(rower.stroke_count(), 1u);
  rower.feed_pulse(5800, 100000);
  rower.run_loop(5800);
  EXPECT_FLOAT_EQ(strokes.get_state(), 1.0f);
}

TEST(RowingPhase, SixMagnetRpmIsFilteredFromTheFirstPulse) {
  // The component decides whether to filter the rpm reading from the magnet count in the
  // constructor, so a test that never runs setup() still gets the filtered path.
  RowingProbe rower(6);
  rower.feed_pulse(1000, 100000);  // 100 rpm
  rower.run_loop(1000);
  rower.feed_pulse(1300, 105000);  // 95.24 rpm, a drop the drag model allows
  rower.run_loop(1300);
  EXPECT_NEAR(rower.flywheel_rpm(), 0.6f * 95.238f + 0.4f * 100.0f, 0.05f);
}

TEST(RowingPhase, PulseWidthIsReadToTheMicrosecond) {
  // A fast flywheel with the deceleration clamp off, to show what the microsecond clock
  // buys: 400 us off a 15 ms revolution is a hundred rpm, and a millisecond clock would
  // have rounded both readings to the same width.
  RowingProbe rower(1, TEST_FILTER_US, TEST_TIMEOUT_US, 0.0f);

  rower.feed_pulse(1000, 15000);
  rower.run_loop(1000);
  EXPECT_NEAR(rower.flywheel_rpm(), 4000.0f, 0.01f);

  rower.feed_pulse(1016, 15400);
  rower.run_loop(1016);
  EXPECT_NEAR(rower.flywheel_rpm(), 3896.1f, 0.1f);
}

TEST(RowingPhase, NextSessionStartsFromItsOwnFlywheelReadings) {
  RowingProbe rower(6);
  sensor::Sensor speed;
  rower.set_speed_sensor(&speed);

  rower.feed_pulse(1000, 100000);  // 100 rpm
  rower.run_loop(1000);
  rower.feed_pulse(1300, 100000);
  rower.run_loop(1300);
  rower.run_loop(7000);
  rower.run_loop(7001);
  EXPECT_FALSE(rower.running());

  // A much slower flywheel: the averaged reading must be the new rpm alone, not four
  // tenths of the previous session's value on top of it.
  rower.feed_pulse(20000, 1000000);  // 10 rpm
  rower.run_loop(20000);
  EXPECT_FLOAT_EQ(rower.flywheel_rpm(), 10.0f);
  rower.feed_pulse(21000, 1000000);
  rower.run_loop(21000);
  EXPECT_FLOAT_EQ(rower.flywheel_rpm(), 10.0f);
  // The session's first pulse reports no speed, so the drag-adjusted reading is checked
  // one pulse later.
  EXPECT_NEAR(rower.raw_speed(), calc_speed(10.0f, TEST_WHEEL_TRAVEL_M, DEFAULT_DRAG), 0.01f);
}

TEST(RowingPhase, NextSessionReportsItsOwnSpeed) {
  RowingProbe rower;
  sensor::Sensor speed, split, stroke_rate;
  rower.set_speed_sensor(&speed);
  rower.set_split_sensor(&split);
  rower.set_stroke_rate_sensor(&stroke_rate);

  // A spell at 60 rpm with strokes completing, so the readings get published, and then a
  // gap longer than the timeout: a full stop.
  for (uint32_t i = 0; i < 40; ++i) {
    const uint32_t t = 1000 + i * 1000;
    rower.feed_pulse(t, (i % 2 == 0) ? 1000000u : 1100000u);
    rower.run_loop(t);
  }
  const float rowing_pace = speed.get_state();
  EXPECT_GT(rowing_pace, 0.0f);
  EXPECT_GT(split.get_state(), 0.0f);
  rower.run_loop(46000);
  EXPECT_FALSE(rower.running());
  EXPECT_FLOAT_EQ(speed.get_state(), 0.0f);
  EXPECT_FLOAT_EQ(split.get_state(), 0.0f);

  // A gentler spell an hour later: 20 rpm. The smoothing restarts with it, so the reading
  // climbs from its own speed instead of sitting at the pace of the spell that ended.
  for (uint32_t i = 0; i < 10; ++i) {
    const uint32_t t = 4000000 + i * 3000;
    rower.feed_pulse(t, (i % 2 == 0) ? 3000000u : 2900000u);
    rower.run_loop(t);
  }
  const float own_speed = calc_speed(60000.0f / 2900.0f, TEST_WHEEL_TRAVEL_M, DEFAULT_DRAG);
  EXPECT_NEAR(rower.raw_speed(), own_speed, 0.01f);
  // The smoothing restarted with the spell, so the reading can only have climbed towards
  // its own 0.4 m/s; it used to sit at the 0.6 m/s pace of the spell that ended.
  EXPECT_LE(speed.get_state(), own_speed);
  // The rhythm of the last completed stroke is kept as history across the stop.
  EXPECT_GT(stroke_rate.get_state(), 0.0f);
}

TEST(RowingPhase, SpellReadingsSettleInsideTheSpeedSwing) {
  RowingProbe rower;
  sensor::Sensor speed, power;
  rower.set_speed_sensor(&speed);
  rower.set_power_sensor(&power);

  // Twenty seconds of steady rowing at 60 rpm; the rpm wobbles so the strokes complete and
  // the readings get published. The flywheel alternates between these two speeds, so a
  // reading that belongs to this spell must sit between them.
  float slowest = 0.0f;
  float fastest = 0.0f;
  for (uint32_t i = 0; i < 20; ++i) {
    const uint32_t t = 1000 + i * 1000;
    rower.feed_pulse(t, (i % 2 == 0) ? 900000u : 1300000u);
    rower.run_loop(t);
    const float raw = rower.raw_speed();
    if (raw > 0.0f && (slowest == 0.0f || raw < slowest)) {
      slowest = raw;
    }
    if (raw > fastest) {
      fastest = raw;
    }
  }
  const float mean = (slowest + fastest) / 2.0f;
  EXPECT_GT(slowest, 0.0f);
  EXPECT_GT(fastest, 1.2f * slowest);
  EXPECT_NEAR(speed.get_state(), mean, 0.08f * mean);
  EXPECT_GT(power.get_state(), 0.0f);
}

TEST(RowingPhase, SlowRowingSettlesInTheSameWallClockTime) {
  RowingProbe rower;
  sensor::Sensor speed;
  rower.set_speed_sensor(&speed);

  // The same twenty seconds at 20 rpm, so the pulses arrive three times more slowly. A
  // smoothing set by a count of samples would still be climbing here.
  float slowest = 0.0f;
  float fastest = 0.0f;
  for (uint32_t i = 0; i < 8; ++i) {
    const uint32_t t = 1000 + i * 3000;
    rower.feed_pulse(t, (i % 2 == 0) ? 2700000u : 3300000u);
    rower.run_loop(t);
    const float raw = rower.raw_speed();
    if (raw > 0.0f && (slowest == 0.0f || raw < slowest)) {
      slowest = raw;
    }
    if (raw > fastest) {
      fastest = raw;
    }
  }
  const float mean = (slowest + fastest) / 2.0f;
  EXPECT_GT(slowest, 0.0f);
  EXPECT_GT(fastest, 1.15f * slowest);
  EXPECT_NEAR(speed.get_state(), mean, 0.08f * mean);
}

TEST(RowingPhase, ReadingsSettleInSameTimeWithMoreMagnets) {
  RowingProbe rower(2);
  sensor::Sensor speed;
  rower.set_speed_sensor(&speed);

  // The same twenty seconds of pulses as above, on a flywheel that takes two of them each
  // turn. A smoothing set by a count of pulses would be further along here than it is when
  // one magnet makes a pulse each turn; a time constant does not care.
  float slowest = 0.0f;
  float fastest = 0.0f;
  for (uint32_t i = 0; i < 20; ++i) {
    const uint32_t t = 1000 + i * 1000;
    rower.feed_pulse(t, (i % 2 == 0) ? 900000u : 1300000u);
    rower.run_loop(t);
    const float raw = rower.raw_speed();
    if (raw > 0.0f && (slowest == 0.0f || raw < slowest)) {
      slowest = raw;
    }
    if (raw > fastest) {
      fastest = raw;
    }
  }
  const float mean = (slowest + fastest) / 2.0f;
  EXPECT_GT(slowest, 0.0f);
  EXPECT_NEAR(speed.get_state(), mean, 0.08f * mean);
}

TEST(RowingPhase, FirstPulsesOfASpellReportTheirOwnPace) {
  RowingProbe rower;
  sensor::Sensor speed;
  rower.set_speed_sensor(&speed);

  // The pulse that opens a spell measures the quiet stretch before it, so the readings do
  // not climb from zero: the first pulse with a usable width starts the average, and the
  // drive that ends two pulses later already reports the pace the flywheel is doing.
  rower.feed_pulse(1000, 3000000);  // 20 rpm, opens the spell
  rower.run_loop(1000);
  rower.feed_pulse(4000, 2900000);  // 20.7 rpm
  rower.run_loop(4000);
  rower.feed_pulse(7000, 3000000);  // the drive ends here and the readings are published
  rower.run_loop(7000);
  EXPECT_GT(speed.get_state(), 0.0f);
  EXPECT_NEAR(speed.get_state(), rower.raw_speed(), 0.05f * rower.raw_speed());
}

TEST(RowingSettings, MagnetsCountPulsesPerRevolution) {
  // The pulse interval is a revolution shared out between the magnets: pulses half a second
  // apart turn the wheel twice a second on a one-magnet flywheel, and once a second on one
  // with two.
  RowingProbe one(1);
  one.feed_pulse(1000, 500000);
  one.run_loop(1000);
  one.feed_pulse(1500, 500000);
  one.run_loop(1500);
  EXPECT_NEAR(one.measured_rpm(), 120.0f, 0.01f);
  EXPECT_NEAR(one.flywheel_rpm(), 120.0f, 0.01f);

  RowingProbe two(2);
  two.feed_pulse(1000, 500000);
  two.run_loop(1000);
  two.feed_pulse(1500, 500000);
  two.run_loop(1500);
  EXPECT_NEAR(two.measured_rpm(), 60.0f, 0.01f);
  EXPECT_NEAR(two.flywheel_rpm(), 60.0f, 0.01f);
  // The boat speed follows the revolutions, never the pulse rate.
  EXPECT_NEAR(two.raw_speed(), calc_speed(60.0f, TEST_WHEEL_TRAVEL_M, DEFAULT_DRAG), 0.01f);
}

}  // namespace esphome::rowing_machine::testing

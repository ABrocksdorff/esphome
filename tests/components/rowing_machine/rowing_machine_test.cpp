#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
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
  const size_t len = format_curve_json(buf, sizeof(buf), 12, 850, 250, 95.2f, 400, false);
  EXPECT_EQ(len, 56u);
  EXPECT_EQ(std::string(buf, len), R"({"p":12,"ms":850,"N":250,"rpm":95.2,"gap":400,"drive":0})");
}

TEST(FormatCurveJson, NegativeForceIsKept) {
  char buf[CURVE_JSON_MAX_LEN];
  format_curve_json(buf, sizeof(buf), 0, 0, -7, 600.0f, 0, true);
  EXPECT_EQ(std::string(buf), R"({"p":0,"ms":0,"N":-7,"rpm":600.0,"gap":0,"drive":1})");
}

TEST(FormatCurveJson, WorstCaseFillsTheBufferExactly) {
  char buf[CURVE_JSON_MAX_LEN];
  const size_t len = format_curve_json(buf, sizeof(buf), UINT32_MAX, UINT32_MAX, INT32_MIN, 59999.9f, UINT32_MAX, true);
  EXPECT_EQ(len, CURVE_JSON_MAX_LEN - 1);
}

TEST(FormatCurveJson, TooSmallBufferYieldsNothing) {
  char buf[8];
  EXPECT_EQ(format_curve_json(buf, sizeof(buf), 12, 850, 250, 95.2f, 400, false), 0u);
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
  /// the same instant stamped in both clocks the handler writes.
  void feed_pulse(uint32_t now_ms, uint32_t pulse_width_us) {
    const uint32_t pulses = this->total_pulses_ + 1;
    this->total_pulses_ = pulses;
    this->pulse_width_us_ = pulse_width_us;
    this->pin_is_high_ = false;
    this->has_detected_edge_ = true;
    this->last_detected_edge_us_ = now_ms * MICROSECONDS_PER_MILLISECOND;
    this->has_valid_low_edge_ = true;
    this->last_valid_low_edge_us_ = now_ms * MICROSECONDS_PER_MILLISECOND;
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
  float drive_length_ms() const { return this->drive_length_filter_.value(); }
  uint32_t stroke_count() const { return this->total_strokes_; }
  float flywheel_rpm() const { return this->avg_rpm_; }
  float measured_rpm() const { return this->raw_rpm_; }
  float raw_speed() const { return this->speed_raw_; }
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
  EXPECT_EQ(curve.get_state(), R"({"p":0,"ms":0,"N":0,"rpm":600.0,"gap":1000,"drive":1})");

  // The drive ends: the sample carries its pulses and its length, with the force left at
  // zero because the pull is over.
  rower.feed_pulse(2600, 107000);
  rower.run_loop(2600);
  EXPECT_EQ(curve.get_state(), R"({"p":1,"ms":1600,"N":0,"rpm":560.7,"gap":1600,"drive":1})");

  // The release ends: first the marker that opens the new drive, then the first sample of
  // that drive, whose force is positive because the pull is speeding the flywheel up.
  rower.feed_pulse(4200, 90000);
  rower.run_loop(4200);
  const std::string &resumed = curve.get_state();
  ASSERT_TRUE(resumed.starts_with(R"({"p":1,"ms":1600,"N":)"));
  const size_t force_pos = resumed.find(R"("N":)") + 4;
  EXPECT_GT(std::strtol(resumed.c_str() + force_pos, nullptr, 10), 0);
}

TEST(RowingPhase, ForceCurveStreamIsThrottledToTenHertz) {
  RowingProbe rower;
  text_sensor::TextSensor curve;
  rower.set_curve_sensor(&curve);

  // The release that opens the session ends a phase, so its marker is never throttled.
  rower.feed_pulse(1000, 100000);
  rower.run_loop(1000);
  EXPECT_EQ(curve.get_state(), R"({"p":0,"ms":0,"N":0,"rpm":600.0,"gap":1000,"drive":1})");

  // The first edge of the drive reports itself. The two that follow inside the 100 ms window
  // would report {"p":2,"ms":50,..} and {"p":3,"ms":80,..} but never reach the text sensor.
  rower.feed_pulse(1020, 100000);
  rower.run_loop(1020);
  EXPECT_TRUE(curve.get_state().starts_with(R"({"p":1,"ms":20,"N":)"));
  rower.feed_pulse(1050, 100000);
  rower.run_loop(1050);
  rower.feed_pulse(1080, 100000);
  rower.run_loop(1080);
  EXPECT_TRUE(curve.get_state().starts_with(R"({"p":1,"ms":20,"N":)"));

  // Past the window the next mid-drive sample arrives, carrying the edges it replaced.
  rower.feed_pulse(1200, 100000);
  rower.run_loop(1200);
  EXPECT_TRUE(curve.get_state().starts_with(R"({"p":4,"ms":200,"N":)"));

  // A sample just before the drive ends ...
  rower.feed_pulse(1550, 100000);
  rower.run_loop(1550);
  EXPECT_TRUE(curve.get_state().starts_with(R"({"p":5,"ms":550,"N":)"));

  // ... and the sample that ends the drive 50 ms later, still inside the window. It closes a
  // phase, so it is delivered unthrottled and reports the whole drive.
  rower.feed_pulse(1600, 107000);
  rower.run_loop(1600);
  EXPECT_EQ(curve.get_state(), R"({"p":6,"ms":600,"N":0,"rpm":560.7,"gap":50,"drive":1})");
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

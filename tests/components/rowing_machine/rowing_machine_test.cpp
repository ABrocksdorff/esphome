#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>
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

// --- calc_time_per_distance ---

TEST(CalcTimePerDistance, SplitsTheDistance) { EXPECT_FLOAT_EQ(calc_time_per_distance(2.0f, 500.0f), 250.0f); }

TEST(CalcTimePerDistance, StoppedBoatHasNoSplit) { EXPECT_TRUE(std::isnan(calc_time_per_distance(0.0f, 500.0f))); }

// --- calc_log_rate ---

TEST(CalcLogRate, SteadyFlywheelIsZero) { EXPECT_FLOAT_EQ(calc_log_rate(100.0f, 100.0f, 1000), 0.0f); }

TEST(CalcLogRate, SlowingDownIsNegative) { EXPECT_NEAR(calc_log_rate(100.0f, 50.0f, 1000), -0.00069315f, 1e-7f); }

TEST(CalcLogRate, SpeedingUpIsPositive) { EXPECT_GT(calc_log_rate(50.0f, 100.0f, 1000), 0.0f); }

TEST(CalcLogRate, RejectsUselessInputs) {
  EXPECT_FLOAT_EQ(calc_log_rate(100.0f, 50.0f, 0), 0.0f);
  EXPECT_FLOAT_EQ(calc_log_rate(0.0f, 50.0f, 1000), 0.0f);
  EXPECT_FLOAT_EQ(calc_log_rate(100.0f, 0.0f, 1000), 0.0f);
}

// --- calc_coast_rate ---

TEST(CalcCoastRate, ReadsTheTableAtItsPoints) {
  EXPECT_FLOAT_EQ(calc_coast_rate(0.0f, 1.0f), 0.0f);
  EXPECT_FLOAT_EQ(calc_coast_rate(100.0f, 1.0f), 21.6f);
  EXPECT_FLOAT_EQ(calc_coast_rate(300.0f, 1.0f), 153.0f);
}

TEST(CalcCoastRate, InterpolatesBetweenThePoints) {
  // 18.75 rpm sits halfway between the two plateau entries: across 12.5-25 rpm the coast-down rate
  // barely moves, which is the whole reason the grid is 12.5 rpm wide there.
  EXPECT_NEAR(calc_coast_rate(18.75f, 1.0f), (3.3f + 3.7f) / 2.0f, 1e-5f);
  EXPECT_NEAR(calc_coast_rate(93.75f, 1.0f), (16.8f + 21.6f) / 2.0f, 1e-4f);
  EXPECT_NEAR(calc_coast_rate(10.0f, 1.0f), 0.8f * 3.3f, 1e-5f);
}

TEST(CalcCoastRate, ALookupOutsideTheTableReadsItsNearestEnd) {
  EXPECT_FLOAT_EQ(calc_coast_rate(-25.0f, 1.0f), 0.0f);
  EXPECT_FLOAT_EQ(calc_coast_rate(400.0f, 1.0f), 162.0f);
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
  TrapezoidIntegrator power_in_hours(1.0f / 3600000.0f);  // watts to watt hours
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
static constexpr float TEST_MAX_DECELERATION = 0.995f;

/// gpio_intr() needs a real pin, so the tests leave behind the state one complete
/// pulse produces, and drive the loop clock the component reads.
class RowingProbe : public RowingMachine {
 public:
  explicit RowingProbe(uint8_t magnets = 1, uint32_t filter_us = TEST_FILTER_US, uint32_t timeout_us = TEST_TIMEOUT_US,
                       float max_deceleration = TEST_MAX_DECELERATION)
      : RowingMachine(filter_us, timeout_us, magnets, TEST_WHEEL_TRAVEL_M, max_deceleration) {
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
    this->pin_is_high_ = false;
    this->has_detected_edge_ = true;
    this->last_detected_edge_us_ = edge_us;
    this->has_valid_low_edge_ = true;
    this->last_valid_low_edge_us_ = edge_us;
  }

  void run_loop(uint32_t now_ms) {
    LoopBlockingGuard clock(this, nullptr, now_ms);
    this->loop();
  }

  void publish_boot_states() { this->publish_initial_states_(); }
  uint32_t next_target_m() const { return this->next_target_m_; }
  void set_next_target_m(uint32_t metres) { this->next_target_m_ = metres; }
  float distance_m() const { return this->distance_integrator_.result(); }
  float work_wh() const { return this->total_work_j_ / JOULES_PER_WATT_HOUR; }
  uint32_t session_time_ms() const { return this->total_time_ms_; }
  uint32_t filter_us() const { return this->filter_us_; }
  uint32_t timeout_us() const { return this->timeout_us_; }
  uint8_t magnet_count() const { return this->magnets_; }
  void edge(bool level, uint32_t now_us) {
    RowingMachine::record_edge(this, level, now_us, now_us / MICROSECONDS_PER_MILLISECOND);
  }
  uint32_t pulse_count() const { return this->total_pulses_; }
  // The width of the edge loop() is currently processing: what rpm and the force window are built from.
  uint32_t measured_width_us() const { return this->edge_pulse_width_us_; }
  size_t edge_queue_size() const { return EDGE_RING_SIZE; }
  uint32_t edges_dropped() const { return this->edges_dropped_; }
  size_t force_window_count() const { return this->rpm_window_count_; }
  float drive_length_ms() const { return this->drive_length_filter_.value(); }
  float release_length_ms() const { return this->release_length_filter_.value(); }
  uint32_t stroke_count() const { return this->total_strokes_; }
  float flywheel_rpm() const { return this->avg_rpm_; }
  float measured_rpm() const { return this->raw_rpm_; }
  float floored_rpm() const { return this->clamped_rpm_; }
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
  // One magnet means one pulse per turn, so this drive pays 0.361 m of cord and no slide on any machine
  // bounds a drive that short. The bounds are off the topic here, which is the sensors that get published.
  rower.set_max_drive_cord_m(0.0f);
  sensor::Sensor strokes, drive_length, stroke_rate, div_ratio;
  binary_sensor::BinarySensor drive, release;
  rower.set_strokes_sensor(&strokes);
  rower.set_drive_length_sensor(&drive_length);
  rower.set_stroke_rate_sensor(&stroke_rate);
  rower.set_div_ratio_sensor(&div_ratio);
  rower.set_drive_sensor(&drive);
  rower.set_release_sensor(&release);

  // The spell starts in the release; a drive opens only once the rpm fit clears +25 rpm/s, which
  // at one magnet's pulse spacing means three rising pulses (a 47 rpm/s fit over 3.2 s).
  rower.feed_pulse(1000, 100000);  // 600 rpm
  rower.run_loop(1000);
  EXPECT_TRUE(rower.get_state());
  EXPECT_FALSE(drive.get_state());
  EXPECT_FALSE(release.get_state());
  EXPECT_FALSE(strokes.has_state());

  rower.feed_pulse(2600, 90000);  // 666.7 rpm
  rower.run_loop(2600);
  EXPECT_FALSE(drive.get_state());

  rower.feed_pulse(4200, 80000);  // 750 rpm: the fit crossed, the drive opens
  rower.run_loop(4200);
  EXPECT_TRUE(drive.get_state());
  EXPECT_FALSE(strokes.has_state());

  // A falling rpm does not end the drive by itself; the fit has to read the brake (-59 rpm/s) and
  // the pull has to have lifted the wheel above its bottom. Both hold here, 3.2 s after the open.
  rower.feed_pulse(7400, 107000);  // 560.7 rpm
  rower.run_loop(7400);
  EXPECT_FALSE(drive.get_state());
  EXPECT_TRUE(release.get_state());
  EXPECT_FLOAT_EQ(strokes.get_state(), 0.0f);
  // One accepted pulse of this one-magnet wheel is a whole turn, so the drive paid out one drum
  // circumference: 2*pi*0.0575 m = 0.3613 m.
  EXPECT_NEAR(drive_length.get_state(), 0.3613f, 1e-3f);
  EXPECT_FALSE(stroke_rate.has_state());

  rower.feed_pulse(9000, 90000);  // 666.7 rpm
  rower.run_loop(9000);
  rower.feed_pulse(10600, 80000);  // 750 rpm: the fit crossed, the stroke opens
  rower.run_loop(10600);
  EXPECT_TRUE(drive.get_state());

  // The second drive closes the same way, and only now are the stroke and both phase lengths
  // reported. The drive ran 9000 to 12200 ms, 3200 ms both times; the release ran 7400 to 9000, one
  // 1600 ms interval: the pulse at 9000 (666.7 rpm) is the wheel's last coast reading, and the gap from
  // it to 10600 is the interval the drive above is credited with. Cycle 3200 + 1600 = 4800 ms.
  rower.feed_pulse(12200, 107000);  // 560.7 rpm
  rower.run_loop(12200);
  EXPECT_FLOAT_EQ(strokes.get_state(), 1.0f);
  // two turns of the same one-magnet wheel = 2 * 0.3613 m of cord
  EXPECT_NEAR(drive_length.get_state(), 0.7226f, 1e-3f);
  EXPECT_NEAR(stroke_rate.get_state(), 60000.0f / 4800.0f, 0.01f);
  EXPECT_NEAR(div_ratio.get_state(), 1600.0f / 3200.0f, 0.01f);
}

TEST(RowingPhase, AReleaseSpottedOnTheNextPulseStillGetsALength) {
  RowingProbe rower;
  // One magnet, cord bounds off: this is about the published stroke figures, not about the slide.
  rower.set_max_drive_cord_m(0.0f);
  sensor::Sensor strokes, release_duration, drive_duration, stroke_rate, div_ratio, drag;
  rower.set_strokes_sensor(&strokes);
  rower.set_release_duration_sensor(&release_duration);
  rower.set_drive_duration_sensor(&drive_duration);
  rower.set_stroke_rate_sensor(&stroke_rate);
  rower.set_div_ratio_sensor(&div_ratio);
  rower.set_drag_sensor(&drag);

  // Stroke 1 runs the cycle above: drive opens at 4200 ms, the braking fit closes it at 7400 ms, and the
  // next catch is spotted at 10600 ms. That leaves a release of one whole 1600 ms interval (7400 to
  // 9000) and a drive of 3200 ms (9000 to 12200), both credited.
  rower.feed_pulse(1000, 100000);  // 600 rpm
  rower.run_loop(1000);
  rower.feed_pulse(2600, 90000);  // 666.7 rpm
  rower.run_loop(2600);
  rower.feed_pulse(4200, 80000);  // 750 rpm: the fit crossed, the drive opens
  rower.run_loop(4200);
  rower.feed_pulse(7400, 107000);  // 560.7 rpm: the braking fit closes it, the release starts here
  rower.run_loop(7400);
  rower.feed_pulse(9000, 90000);  // 666.7 rpm
  rower.run_loop(9000);
  rower.feed_pulse(10600, 80000);  // 750 rpm: the fit crossed, stroke 2 opens and pays stroke 1
  rower.run_loop(10600);
  rower.feed_pulse(12200, 107000);  // 560.7 rpm: stroke 2's drive closes on the braking fit
  rower.run_loop(12200);
  EXPECT_EQ(rower.stroke_count(), 1u);
  EXPECT_NEAR(release_duration.get_state(), 1600.0f, 0.01f);

  // Stroke 3's catch is spotted on the very next pulse after the close, so the release never got an
  // interval of its own: last_edge_ms_ is still 12200, the pulse that closed the drive, and the span
  // the credit would use is 12200 - 12200 = 0 ms.
  rower.feed_pulse(13800, 60000);  // 1000 rpm: +78 rpm/s fit, the drive opens
  rower.run_loop(13800);
  EXPECT_EQ(rower.stroke_count(), 2u);
  rower.feed_pulse(15400, 63000);  // 952.4 rpm: still driving
  rower.run_loop(15400);
  // 560.7 rpm raw, lifted to 689.7 by the coast floor, -97 rpm/s fit: the drive closes 4800 ms after
  // the 12200 ms it is credited from, and the published figures are the two averages after this.
  rower.feed_pulse(17000, 107000);
  rower.run_loop(17000);

  // Drive lengths 3200, 3200, 4800 ms, weighted 0.3: 3200, 3200, then 0.7*3200 + 0.3*4800 = 3680 ms.
  EXPECT_NEAR(drive_duration.get_state(), 3680.0f, 0.01f);
  // The zero span is skipped, so the release average still holds stroke 1's measured 1600 ms. Feeding
  // the zero would have pulled it to 0.7*1600 + 0.3*0 = 1120 ms and called that a release.
  EXPECT_NEAR(release_duration.get_state(), 1600.0f, 0.01f);
  EXPECT_NEAR(div_ratio.get_state(), 1600.0f / 3680.0f, 0.01f);
  EXPECT_NEAR(stroke_rate.get_state(), 60000.0f / (3680.0f + 1600.0f), 0.01f);
  EXPECT_FLOAT_EQ(strokes.get_state(), 2.0f);
  // Nothing garbage reached the drag figure either: a zero interval has no rate to take, so the drag
  // still sits at the value the boot seeded. Both releases here ran uphill, which the same guard
  // discards, so it never moved.
  EXPECT_NEAR(drag.get_state(), 300.0f, 0.01f);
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
  sensor::Sensor speed;
  rower.set_speed_sensor(&speed);

  rower.feed_pulse(1000, 100000);
  rower.run_loop(1000);
  EXPECT_TRUE(rower.get_state());

  rower.run_loop(7000);
  EXPECT_FALSE(rower.get_state());
  EXPECT_FLOAT_EQ(speed.get_state(), 0.0f);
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

TEST(RowingPhase, ASpellEndsAcrossTheRolloverOfTheLoopClock) {
  // millis() wraps every 49.7 days and the loop's cached tick wraps with it. A silence that straddles
  // the wrap has to be measured between loop ticks: an interrupt stamp taken before it reads as being
  // in the future afterwards, and a guard that compares against that never shuts the spell - nor
  // releases the high frequency loop - for the rest of the device's life.
  RowingProbe rower;
  sensor::Sensor distance, work;
  rower.set_distance_sensor(&distance);
  rower.set_work_sensor(&work);

  // Row up to five seconds before the wrap: 600 rpm on a one magnet wheel is about 11.6 m/s.
  rower.feed_pulse(UINT32_MAX - 9000, 100000);
  rower.run_loop(UINT32_MAX - 9000);
  rower.feed_pulse(UINT32_MAX - 4000, 100000);
  rower.run_loop(UINT32_MAX - 4000);
  const float covered = rower.distance_m();
  const float spent = rower.work_wh();
  const uint32_t spent_ms = rower.session_time_ms();
  EXPECT_GT(covered, 0.0f);
  EXPECT_EQ(spent_ms, 5000u);

  // The first pass on the far side of the wrap is 4901 ms after the last pulse: still a spell.
  rower.run_loop(900);
  EXPECT_TRUE(rower.get_state());

  // A second pass, 10001 ms after the last pulse: the flywheel has stopped, wrap or no wrap.
  rower.run_loop(6000);
  EXPECT_FALSE(rower.get_state());
  EXPECT_FLOAT_EQ(distance.get_state(), covered);

  // The flywheel turns again. The silence between the stop and this pulse earns the session nothing:
  // the totals closed at the last pulse, and this one opens a spell of its own.
  rower.feed_pulse(12000, 100000);
  rower.run_loop(12000);
  EXPECT_TRUE(rower.get_state());
  EXPECT_FLOAT_EQ(rower.distance_m(), covered);
  EXPECT_FLOAT_EQ(rower.work_wh(), spent);
  EXPECT_EQ(rower.session_time_ms(), spent_ms);
  EXPECT_FLOAT_EQ(distance.get_state(), covered);
  EXPECT_FLOAT_EQ(work.get_state(), spent);
}

TEST(RowingPhase, ABlockedPassLongerThanTheTimeoutEndsTheSession) {
  // A pass that was blocked for longer than the timeout - a Wi-Fi reconnect, an OTA flush, a component
  // hogging the loop, the 153 ms display frame this machine logged - comes back carrying the silence and
  // a pulse at once. Measuring the silence from the newest edge would see a gap of nought, leave the
  // spell open, and bill the whole stall to distance, work and session time.
  RowingProbe rower;
  sensor::Sensor distance, work;
  rower.set_distance_sensor(&distance);
  rower.set_work_sensor(&work);

  rower.feed_pulse(1000, 1000000);  // 60 rpm, about 1.16 m/s
  rower.run_loop(1000);
  rower.feed_pulse(2000, 1000000);
  rower.run_loop(2000);
  const float covered = rower.distance_m();
  const float spent = rower.work_wh();
  const uint32_t spent_ms = rower.session_time_ms();
  EXPECT_GT(covered, 0.0f);
  EXPECT_EQ(spent_ms, 1000u);

  // Seven seconds later, in one pass: the loop was away and the flywheel pulsed while it was.
  rower.feed_pulse(9000, 1000000);
  rower.run_loop(9000);
  EXPECT_FALSE(rower.running());
  EXPECT_FLOAT_EQ(rower.distance_m(), covered);
  EXPECT_FLOAT_EQ(rower.work_wh(), spent);
  EXPECT_EQ(rower.session_time_ms(), spent_ms);

  // The edge is not lost. The next pass has no spell to time out, so it drains the edge the handler
  // queued during the stall and that pulse opens the next spell - which reports no speed, as the
  // pulse that opens a spell never does.
  rower.run_loop(9016);
  EXPECT_TRUE(rower.running());
  EXPECT_EQ(rower.pulse_count(), 3u);
  EXPECT_FLOAT_EQ(rower.distance_m(), covered);
  EXPECT_EQ(rower.session_time_ms(), spent_ms);
}

TEST(RowingPhase, TheFirstEdgeOfABootAnchorsThePulseAfterIt) {
  // The first accepted edge of a boot carries no width: there is no earlier edge to measure one
  // against, so loop() takes no flywheel speed from it. It still has to anchor the clocks on that edge,
  // or the pulse after it measures its gap across everything since boot instead of across its own
  // magnet gap. The stream's gap column is what shows it: 1000 ms, not the 10000 ms of boot.
  RowingProbe rower;
  text_sensor::TextSensor curve;
  rower.set_curve_sensor(&curve);

  rower.feed_pulse(9000, 0);  // nine seconds of idle sensor before the wheel turns
  rower.run_loop(9000);
  EXPECT_EQ(rower.pulse_count(), 1u);
  EXPECT_FALSE(rower.running());  // an edge with no width in it opens no spell

  // A 600 rpm one magnet wheel from there: one millisecond a pulse.
  rower.feed_pulse(10000, 1000000);
  rower.run_loop(10000);
  EXPECT_NEAR(rower.measured_rpm(), 60.0f, 0.01f);
  EXPECT_EQ(stream_value(curve.get_state(), R"("gap":)"), "1000");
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
  // One magnet means one pulse per turn, so these widths pay 0.361 m of cord each: no slide on any
  // machine bounds a drive this short, and the bound is off the topic here.
  rower.set_max_drive_cord_m(0.0f);

  // The spell starts in the release; the drive opens when three rising pulses lift the fit over
  // +25 rpm/s.
  rower.feed_pulse(1000, 100000);  // 600 rpm
  rower.run_loop(1000);
  EXPECT_EQ(curve.get_state(), R"({"p":1,"ms":1000,"rpm":600.0,"gap":1000,"drive":0,"F":0.0})");

  rower.feed_pulse(1100, 90000);  // 666.7 rpm: two samples carry no fit
  rower.run_loop(1100);
  EXPECT_EQ(curve.get_state(), R"({"p":2,"ms":1100,"rpm":666.7,"gap":100,"drive":0,"F":0.0})");

  rower.feed_pulse(1200, 80000);  // 750 rpm: the fit crossed, the drive opens
  rower.run_loop(1200);
  EXPECT_EQ(curve.get_state(), R"({"p":0,"ms":0,"rpm":750.0,"gap":100,"drive":1,"F":0.0})");

  // The drive ends: the fit reads the brake (-98 rpm/s) and the closing pulse's rate is taken
  // across the force window, 750 down to 560.7 rpm over 1.4 s is -135.2 rpm/s, slower than the
  // 162.0 rpm/s the coast table promises above its top entry, so the newtons stay positive.
  rower.feed_pulse(2600, 107000);  // 560.7 rpm
  rower.run_loop(2600);
  EXPECT_EQ(curve.get_state(), R"({"p":1,"ms":1400,"rpm":560.7,"gap":1400,"drive":1,"F":80.9})");

  // The release ends: the markers that open the new drive, their newtons 0 because the phase only
  // flips after the force is computed. The drive counts from the pulse before the release ended.
  rower.feed_pulse(4200, 60000);  // 1000 rpm: the fit crossed again
  rower.run_loop(4200);
  EXPECT_EQ(curve.get_state(), R"({"p":1,"ms":1600,"rpm":1000.0,"gap":1600,"drive":1,"F":0.0})");
}

TEST(RowingPhase, ForceCurveStreamIsThrottledToFortyHertz) {
  RowingProbe rower;
  text_sensor::TextSensor curve;
  sensor::Sensor force;
  rower.set_curve_sensor(&curve);
  rower.set_force_sensor(&force);
  // A one magnet wheel pays 0.361 m of cord per pulse, so the cord bound would end this scripted drive
  // three pulses in. It is off the topic, which is the 25 ms stream cap.
  rower.set_max_drive_cord_m(0.0f);

  // Three rising edges 10 ms apart: the third crosses +25 rpm/s and opens the drive. It closes a
  // phase, so its marker is never throttled. The widths stand in for the clock only: they put the
  // wheel at 240 rpm, where the cord still reaches the 0.0575 m drum, and the catch lifts it 60 rpm
  // - the rise a drive has to show before the close band is allowed to end it.
  rower.feed_pulse(1000, 250000);  // 240 rpm
  rower.run_loop(1000);
  rower.feed_pulse(1010, 249000);  // 241.0 rpm
  rower.run_loop(1010);
  rower.feed_pulse(1020, 200000);  // 300 rpm: the drive opens
  rower.run_loop(1020);
  EXPECT_EQ(curve.get_state(), R"({"p":0,"ms":0,"rpm":300.0,"gap":10,"drive":1,"F":0.0})");

  // The drive's own first edge reports itself past the 25 ms window; the edge that follows inside
  // the window never reaches the text sensor.
  rower.feed_pulse(1030, 200000);
  rower.run_loop(1030);
  EXPECT_TRUE(curve.get_state().starts_with(R"({"p":1,"ms":10,"rpm":)"));
  rower.feed_pulse(1040, 200000);
  rower.run_loop(1040);
  EXPECT_TRUE(curve.get_state().starts_with(R"({"p":1,"ms":10,"rpm":)"));

  // Past the window the next mid-drive sample arrives, carrying the edges it replaced.
  rower.feed_pulse(1100, 200000);
  rower.run_loop(1100);
  EXPECT_TRUE(curve.get_state().starts_with(R"({"p":3,"ms":80,"rpm":)"));

  // A sample just before the drive ends ...
  rower.feed_pulse(1580, 200000);
  rower.run_loop(1580);
  EXPECT_TRUE(curve.get_state().starts_with(R"({"p":4,"ms":560,"rpm":)"));

  // ... and two braking pulses 20 ms apart, each drop small enough for the deceleration floor to
  // allow. The fit turns under -25 rpm/s at the second, which ends the phase, so that pulse is
  // delivered unthrottled and reports the whole drive.
  rower.feed_pulse(1600, 205000);  // 292.7 rpm
  rower.run_loop(1600);
  rower.feed_pulse(1620, 208000);  // 288.5 rpm
  rower.run_loop(1620);
  EXPECT_EQ(curve.get_state(), R"({"p":6,"ms":600,"rpm":288.5,"gap":20,"drive":1,"F":544.8})");

  // The entity reports the peak of the drive that just closed, not that closing sample. The pull ran
  // the wheel at a steady 300 rpm; inside a 600 ms drive no pulse is 700 ms behind the window's
  // oldest, so the pulses are measured across the whole drive from the 240 rpm edge that started it.
  // The widest rate the window offers is the 1580 ms pulse: +103.4 rpm/s across the first 580 ms.
  const float held = calc_handle_force(300.0f, (300.0f - 240.0f) / 0.58f, DEFAULT_INERTIA, DEFAULT_DRUM_RADIUS,
                                       DEFAULT_PARASITIC_TORQUE, DEFAULT_DRAG_SCALE);
  EXPECT_NEAR(force.get_state(), held, 0.01f);
  EXPECT_GT(force.get_state(), 0.0f);
}

TEST(RowingPhase, ReleasePulsesAreStreamedToo) {
  RowingProbe rower;
  text_sensor::TextSensor curve;
  rower.set_curve_sensor(&curve);
  // As in the other curve tests: one pulse per turn here, so these drives pay more cord than any slide
  // allows and the cord bound is not what the test is about.
  rower.set_max_drive_cord_m(0.0f);

  // A drive and the release that follows it, both closed by a phase transition: the drive opens
  // when three rising pulses cross the fit band, and closes on the braking fit.
  rower.feed_pulse(1000, 100000);
  rower.run_loop(1000);
  rower.feed_pulse(1100, 90000);
  rower.run_loop(1100);
  rower.feed_pulse(1200, 80000);
  rower.run_loop(1200);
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
    char reported[UINT32_MAX_STR_SIZE];
    uint32_to_str(reported, rower.pulse_count());
    EXPECT_EQ(stream_value(curve.get_state(), R"("p":)"), reported);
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
  // readings work from the EMA of that, which is 97.8 here; a decay fit wants the gap's own rate.
  RowingProbe rower(6);
  text_sensor::TextSensor curve;
  rower.set_curve_sensor(&curve);

  rower.feed_pulse(1000, 100000);  // 100 rpm, opens the session and the drive
  rower.run_loop(1000);
  rower.feed_pulse(1150, 105000);
  rower.run_loop(1150);

  EXPECT_EQ(stream_value(curve.get_state(), R"("rpm":)"), "95.2");
  EXPECT_EQ(stream_value(curve.get_state(), R"("gap":)"), "150");
  // The gap's reading is below what a measured coast from 100 rpm allows (21.6 rpm/s over 150 ms
  // is 3.2 rpm), so the live reading is floored at 96.3 while the stream keeps the raw 95.2.
  const float floored_gap_rpm = TEST_MAX_DECELERATION * (100.0f - calc_coast_rate(100.0f, DEFAULT_DRAG_SCALE) * 0.15f);
  EXPECT_NEAR(rower.flywheel_rpm(), 0.6f * floored_gap_rpm + 0.4f * 100.0f, 0.05f);
}

TEST(RowingPhase, DragIsOnlyTakenFromAReleaseThatKeptSlowingDown) {
  RowingProbe rower;
  // One magnet, one pulse per turn: these scripted drives pay 0.361-0.723 m of cord and the test is about
  // the drag figure, not the slide's cord bounds.
  rower.set_max_drive_cord_m(0.0f);
  sensor::Sensor drag;
  rower.set_drag_sensor(&drag);

  // One magnet: the release between the two drive opens reads the same rpm at both its ends (the
  // pulse that closed the drive, and the pulse before the release ended), so the rate is not a
  // deceleration at all and the drag keeps the value the boot seeded.
  rower.feed_pulse(1000, 100000);  // 600 rpm
  rower.run_loop(1000);
  rower.feed_pulse(1100, 90000);  // 666.7 rpm
  rower.run_loop(1100);
  rower.feed_pulse(1200, 80000);  // 750 rpm: the fit crossed, the drive opens
  rower.run_loop(1200);
  rower.feed_pulse(2600, 107000);  // 560.7 rpm: the braking fit closes it
  rower.run_loop(2600);
  rower.feed_pulse(4200, 60000);  // 1000 rpm: the fit crossed, stroke 1 opens
  rower.run_loop(4200);
  EXPECT_EQ(rower.stroke_count(), 1u);
  EXPECT_NEAR(drag.get_state(), 300.0f, 0.01f);

  // A release that really does slow the flywheel, coasting inside the measured coast table so the
  // deceleration clamp leaves it alone: 952 to 522 rpm in 3 s, its steepest step 152 rpm/s, under the
  // 162 rpm/s the table measures at its steepest. The old exponential floor allowed about 280 rpm/s
  // up here, so the 250 rpm/s this fixture used to run is a brake the machine cannot physically do.
  // The next fit crossing ends it.
  rower.feed_pulse(4300, 62100);  // 966.2 rpm: the drive is still open
  rower.run_loop(4300);
  rower.feed_pulse(4400, 63000);  // 952.4 rpm: the braking fit closes the drive
  rower.run_loop(4400);
  rower.feed_pulse(5400, 75000);  // 800.0 rpm
  rower.run_loop(5400);
  rower.feed_pulse(6400, 90000);  // 666.7 rpm
  rower.run_loop(6400);
  rower.feed_pulse(7400, 115000);  // 521.7 rpm
  rower.run_loop(7400);
  EXPECT_NEAR(rower.flywheel_rpm(), 60000.0f / 115.0f, 0.01f);

  // The drag figure travels with the stroke statistics, which are published when the drive the
  // release just opened comes to an end. It sits between the release's two ends: the pulse that closed
  // the drive at 4400 ms and the pulse before the release ended at 7400 ms, a 3000 ms span. The last
  // 1000 ms, from that pulse to the catch at 8400 ms, is the drive's and not the coast's: measuring the
  // rate over 4000 ms instead of 3000 shallows it by a quarter and the sensor reads 255.6, some 15
  // units - thirty times this tolerance - away from the figure the two readings give.
  //
  // The reading the release opens on is not the raw width of that pulse. At 4200 ms the wheel reads
  // 1000 rpm, and the coast table's steepest 162 rpm/s lets it lose 16.2 rpm in the 100 ms to the next
  // pulse, so the 62100 us pulse (966.2 rpm) is floored at 0.995 x (1000 - 16.2) = 978.9 and the 63000
  // us pulse that closes the drive (952.4 rpm) is floored again off that, at 0.995 x (978.9 - 16.2) =
  // 957.9. The three pulses down the coast are inside the table, so 521.7 rpm reaches the other end
  // unlifted.
  rower.feed_pulse(8400, 60000);  // 1000 rpm: the fit crossed, stroke 2 opens
  rower.run_loop(8400);
  // The two pulses that close the drive are 100 ms apart, so each table rate is taken over 0.1 s. Both
  // sit under the floor the reading before them allows, and each floor is measured off the lifted
  // reading, the way the machine walks the pulses.
  const float floored_at_4300 = TEST_MAX_DECELERATION * (1000.0f - calc_coast_rate(1000.0f, DEFAULT_DRAG_SCALE) * 0.1f);
  const float floored_at_4400 =
      TEST_MAX_DECELERATION * (floored_at_4300 - calc_coast_rate(floored_at_4300, DEFAULT_DRAG_SCALE) * 0.1f);
  const float release_end_rpm = 60000.0f / 115.0f;  // the pulse before the release ended
  const float rate = calc_log_rate(floored_at_4400, release_end_rpm, 3000);
  EXPECT_LT(rate, 0.0f);
  const float expected = -(DRAG_FILTER_ALPHA * rate + (1.0f - DRAG_FILTER_ALPHA) * DEFAULT_DRAG) * DRAG_SENSOR_SCALE;

  rower.feed_pulse(8500, 62100);  // 966.2 rpm
  rower.run_loop(8500);
  rower.feed_pulse(8600, 63000);  // 952.4 rpm: the braking fit closes the drive, publishing it
  rower.run_loop(8600);
  EXPECT_NEAR(drag.get_state(), expected, 0.5f);
}

TEST(RowingPhase, RpmReadingIsFlooredAtWhatTheDragModelAllows) {
  RowingProbe rower;

  rower.feed_pulse(1000, 100000);
  rower.run_loop(1000);
  EXPECT_NEAR(rower.flywheel_rpm(), 600.0f, 0.01f);

  // A ten times longer pulse is 60 rpm, far below the floor a second of coasting allows, so the
  // reading is held at the floor instead of falling that fast. This pins the floor to the measured
  // coast-down table - calc_coast_rate at the previous reading, over the edge's own span - and no
  // longer to an exponential decay fit. 600 rpm sits past the table's 312.5 rpm top, so it also
  // pins a wheel faster than anything measured to the table's steepest entry.
  rower.feed_pulse(2000, 1000000);
  rower.run_loop(2000);
  EXPECT_NEAR(rower.measured_rpm(), 60.0f, 0.01f);
  constexpr float edge_s = 1.0f;  // the second this pulse took to arrive
  const float floor_rpm = TEST_MAX_DECELERATION * (600.0f - calc_coast_rate(600.0f, DEFAULT_DRAG_SCALE) * edge_s);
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
  // Five pulses of accelerating flywheel. The fit opens the drive on the third one, and from
  // there every sample carries more newtons than the one before it; before it the wheel is in
  // its release and carries no force.
  RowingProbe rower(1, TEST_FILTER_US, TEST_TIMEOUT_US, 0.0f);
  text_sensor::TextSensor curve;
  rower.set_curve_sensor(&curve);

  std::vector<float> forces;
  uint32_t now_ms = 1000;
  for (const uint32_t width_us : {100000u, 90000u, 80000u, 70000u, 60000u}) {
    rower.feed_pulse(now_ms, width_us);
    rower.run_loop(now_ms);
    const std::string field = stream_value(curve.get_state(), R"("F":)");
    ASSERT_FALSE(field.empty());
    forces.push_back(std::strtof(field.c_str(), nullptr));
    now_ms += 150;
  }
  EXPECT_FLOAT_EQ(forces[0], 0.0f);
  EXPECT_FLOAT_EQ(forces[1], 0.0f);
  EXPECT_GT(forces[3], forces[2]);
  EXPECT_GT(forces[4], forces[3]);
  EXPECT_GT(forces[4], 0.0f);
}

TEST(RowingForce, ARampUpHoldsItsForceFromTheFirstPulse) {
  // Four magnets, so the wheel reports a pulse every quarter turn and the component differentiates
  // two consecutive raw readings over the interval between them. The fit needs three readings
  // before it can see the rise, so the drive opens on the third pulse and the first force reading
  // comes on the one after it.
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
    if (pulse < 3) {
      continue;  // the fit has not opened the drive yet: those samples belong to the release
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
    if (pulse == 3) {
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
  // force is computed from the raw rate, which is what the physics was fitted against. Three
  // rising pulses let the fit open the drive before the hard brake lands in it.
  RowingProbe free(1, TEST_FILTER_US, TEST_TIMEOUT_US, 0.0f);
  RowingProbe clamped(1);
  text_sensor::TextSensor free_curve;
  text_sensor::TextSensor clamped_curve;
  free.set_curve_sensor(&free_curve);
  clamped.set_curve_sensor(&clamped_curve);

  for (RowingProbe *rower : {&free, &clamped}) {
    for (uint32_t width_us : {100000u, 90000u, 80000u}) {  // 600, 667, 750 rpm: the fit opens the drive
      rower->feed_pulse(1000 + (100000 - width_us) / 200, width_us);
      rower->run_loop(1000 + (100000 - width_us) / 200);
    }
    rower->feed_pulse(3000, 1000000);  // 60 rpm for the same one second gap
    rower->run_loop(3000);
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

TEST(RowingForce, TheFloorDoesNotChooseWhichPulsesEarnANewton) {
  // A rowing wheel at 16 magnets: sixteen stored pulses span 240 ms, under the 700 ms the force rate
  // wants, so the reference is always the oldest one. A wobble the drag floor lifts puts that oldest
  // entry in the flagged state fifteen pulses later, and the pulse landing on it used to earn no
  // newton at all - 52 % of a clamp-ON drive on the machine, none with the floor off (§15). Same
  // widths both ways now, because the reference is the raw reading either way.
  static constexpr uint32_t WIDTHS_US[]{
      93750u, 93750u, 93750u, 93750u, 93750u, 90000u, 80000u, 70000u, 60000u, 50000u, 40000u,
      32000u, 26000u, 21000u, 18000u, 16000u, 15000u, 15000u, 15000u, 30000u, 15000u, 15000u,
      15000u, 30000u, 15000u, 15000u, 15000u, 30000u, 15000u, 15000u, 15000u, 30000u, 15000u,
      15000u, 15000u, 30000u, 15000u, 15000u, 15000u, 30000u, 15000u, 15000u, 15000u, 30000u,
  };
  RowingProbe free_rower(16, TEST_FILTER_US, TEST_TIMEOUT_US, 0.0f);
  RowingProbe floored_rower(16);
  constexpr size_t pulses = sizeof(WIDTHS_US) / sizeof(WIDTHS_US[0]);
  std::array<float, pulses> forces[2]{};
  std::array<bool, pulses> driving[2]{};
  bool floor_lifted = false;
  for (size_t run = 0; run < 2; run++) {
    RowingProbe &rower = run == 0 ? free_rower : floored_rower;
    uint32_t now_ms = 1000;
    for (size_t pulse = 0; pulse < pulses; pulse++) {
      driving[run][pulse] = rower.in_drive_phase();  // the phase the force is computed in
      rower.feed_pulse(now_ms, WIDTHS_US[pulse]);
      rower.run_loop(now_ms);
      forces[run][pulse] = rower.newtons();
      if (run == 1 && rower.floored_rpm() > 1.5f * rower.measured_rpm()) {
        floor_lifted = true;  // the floor read a 125 rpm wobble as an impossible wheel
      }
      now_ms += WIDTHS_US[pulse] / MICROSECONDS_PER_MILLISECOND;
    }
  }
  // Which pulses belong to a drive does move with the floor - the phase machine rides the filtered
  // rpm, and that is its own path, pinned elsewhere. What must not move is the newton of a pulse
  // both machines call a drive.
  size_t both = 0, differs = 0;
  for (size_t pulse = 0; pulse < pulses; pulse++) {
    if (!driving[0][pulse] || !driving[1][pulse]) {
      continue;
    }
    both++;
    differs += forces[0][pulse] != forces[1][pulse];
  }
  std::printf("16 magnets at 250 rpm with a floor-lifted wobble every fourth pulse: %zu of %zu pulses are a "
              "drive both ways, %zu of them disagree on newtons\n",
              both, pulses, differs);
  EXPECT_TRUE(floor_lifted);
  EXPECT_GE(both, 20u);  // the fixture held a drive across the wobbles
  EXPECT_EQ(differs, 0u) << "the deceleration floor decided which pulses earn a newton";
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
  uint8_t which = 0;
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
    if (which == 1) {
      // This pull lifts the wheel only 17 rpm/s at the catch, under the band that opens a
      // drive: there is no drive here, and so no force to read.
      EXPECT_EQ(scored, 0);
    } else {
      EXPECT_GE(scored, 4);
    }
    const float mean = scored > 0 ? sum / static_cast<float>(scored) : 0.0f;
    std::printf("pull %ld: %d pulses read %+.1f N mean, peak %+.1f N, %d silent\n",
                static_cast<long>(&pull - PULLEY_PULLS), scored, mean, rower.newtons_peak(), silent);
    // The band the six pulls can actually support: the recording prints rpm to one decimal and the
    // change the rate needs at the start of a pull is only 20-30 rpm, so the reference rpm alone
    // carries 2-3 % of it. Measured here they land within 8 %; a ±10 % band on a ±0.05 constant is
    // as much as this fixture resolves (model.md §16).
    if (scored > 0) {
      EXPECT_NEAR(mean, rig_newtons, 0.1f * rig_newtons);
    }
    // What `kraft` publishes. The cord snapping taut after its slack is a real impulse above m*g,
    // but the three-times artefact is gone: the worst sample of the six pulls is 70 N.
    EXPECT_LT(rower.newtons_peak(), 1.5f * rig_newtons);
    EXPECT_LE(silent, 8);  // the guard, plus the pulses before the fit opens the drive
    pooled += sum;
    pooled_scored += scored;
    if (rower.newtons_peak() > pooled_peak) {
      pooled_peak = rower.newtons_peak();
    }
    which++;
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
    uint32_t period_ms = 0;
    for (uint8_t pulse = 0; pulse < pull.count; pulse++) {
      period_ms = static_cast<uint32_t>(60000.0f / static_cast<float>(pull.rpm[pulse] * rower.magnet_count()));
      if (pulse > 0) {
        now_ms += period_ms;
      }
      rower.feed_pulse(now_ms, period_ms * MICROSECONDS_PER_MILLISECOND);
      rower.run_loop(now_ms);
      fastest = std::max(fastest, rower.newtons() * calc_cord_speed(rower.measured_rpm(), rower.wheel_drum_radius()));
    }
    // Close the drive the pull left open: a hand on the flywheel, braking it hard.
    rower.feed_pulse(now_ms + 4 * period_ms, 4 * period_ms * MICROSECONDS_PER_MILLISECOND);
    rower.run_loop(now_ms + 4 * period_ms);
    std::printf("pull %ld: %+.1f W mean over the drive, %+.1f W at its fastest pulse\n",
                static_cast<long>(&pull - PULLEY_PULLS), watts.get_state(), fastest);
    if (std::isnan(watts.get_state())) {
      continue;  // this catch is under the band that opens a drive: no drive, no watts
    }
    // The anchor: the pull's own force at the wheel's fastest honest pulse against 49.7 N at 50 rpm.
    EXPECT_NEAR(fastest, anchor_watts, 0.2f * anchor_watts);
    // What the entity publishes is the mean over the whole drive, and that drive carries the
    // guarded catch pulses and the slow start: never above the fastest instant. Four of these six
    // pulls used to strand open at 40-50 rpm and publish nothing at all, so their floor was never
    // measured; with the drive closed on the backstop, the mean lands a third of the way to the
    // fastest pulse at the worst pull - the slow start of the pull is inside the window now.
    EXPECT_LE(watts.get_state(), fastest);
    EXPECT_GE(watts.get_state(), 0.3f * fastest);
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
  size_t compared = 0, exact = 0, artefacts = 0, pulls = 0, shifted = 0, off_pin = 0;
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
      if ((newton_x10[i] != 0) != (newtons != 0.0f)) {
        // One of the two machines found no honest rate or no drive here. The phase machine
        // changed which pulses belong to a drive, so only pulses both of them answered carry
        // a fidelity duty.
        shifted++;
      } else {
        compared++;
        exact += (std::abs(error) <= 5) ? 1 : 0;
        if (std::abs(error) > std::abs(worst_any_tenth)) {
          worst_any_tenth = error;
        }
        if (newton_x10[i] > 0) {
          if (std::abs(error) > std::abs(worst_answered_tenth)) {
            worst_answered_tenth = error;
          }
          // At most two pulses per session may answer off-pin: when its window reaches an artefact
          // the deceleration floor caught, the old machine leaned on that artefact and published a
          // figure the new one is right to refuse.
          off_pin += (std::abs(error) > 20) ? 1 : 0;
        }
        if (std::abs(error) > 5) {
          std::printf("  %s pulse %zu: replay %+.1f N against the %+.1f N "
                      "published, at %.1f rpm\n",
                      name, i, newtons, static_cast<float>(newton_x10[i]) / 10.0f, rpm_x10[i] / 10.0f);
        }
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
  std::printf("%s: %zu pulses both machines answered, %zu the "
              "same to 0.5 N, worst %+.1f N on a "
              "pulse the machine answered, worst %+.1f N anywhere, %zu answered on one "
              "side only (phase moved), %zu stale-width pulses skipped\n",
              name, compared, exact, static_cast<float>(worst_answered_tenth) / 10.0f,
              static_cast<float>(worst_any_tenth) / 10.0f, shifted, artefacts);
  // The replay is the machine's own force path on the machine's own pulses, so
  // a pulse the machine answered has to come back with the machine's figure:
  // 0.1 N is the recording's own decimal, and 2 N of slack covers the
  // millisecond edge clock against the microsecond one. Where the machine
  // answered 0 N because its guard found no honest rate, the replay may or may
  // not find one: printed, not pinned. Both pins are arithmetic fidelity at the
  // recording's radius, not calibration, so the flashed-radius pass only prints.
  if (against_recording) {
    EXPECT_GE(exact * 5, compared * 3) << name << ": the replay stopped reproducing the published force";
    // Two, not one: the table floor now catches one more edge of the 10 kg session's first pull (78.6
    // rpm, 16 N off). That is the floor itself, not the two 50/62.5 rpm entries still held at the old
    // grid's 6.5 and 9.2: putting the coast fit's 5.5 and 8.3 there instead makes both sessions worse.
    EXPECT_LE(off_pin, 2u) << name << ": too many answered pulses drift off pin";
    EXPECT_LE(std::abs(worst_answered_tenth), 400) << name << ": the replay drifts far off an answered pulse";
  }
  return pulls;
}

TEST(RowingForce, TheRecordedRigSessionsReplayTheirOwnPublishedForces) {
  // All seven recorded pulls carry a force window again: four in the 5.1 kg session, three in the
  // 10.2 kg one. Pins of 2 and 1 here encoded those pulls stranding open - at these 40-90 rpm wheels
  // the drive ran past the close band with nothing to end it, so whole pulls fell out of the count.
  // The 2 s backstop ends them and the count is back to the seven the recording actually holds. The
  // printed per-pull lines are what the parasitic load-dependence report reads its means, medians and
  // blind counts off.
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

  rower.feed_pulse(1000, 100000);  // 600 rpm
  rower.run_loop(1000);
  rower.feed_pulse(2600, 90000);  // 666.7 rpm
  rower.run_loop(2600);
  rower.feed_pulse(3000, 80000);  // 750 rpm: the fit crossed, the drive is open
  rower.run_loop(3000);
  rower.reset();
  EXPECT_FLOAT_EQ(strokes.get_state(), 0.0f);
  EXPECT_FLOAT_EQ(rower.distance_m(), 0.0f);
  EXPECT_EQ(rower.next_target_m(), 500u);

  // The stroke in progress is re-anchored at the last pulse, so this drive counts the
  // two braking pulses that coast down at the drag rate; the flywheel counter itself is not
  // zeroed, so no difference wraps around.
  rower.feed_pulse(3200, 84800);  // 707.5 rpm, at the coast the drag model allows
  rower.run_loop(3200);
  rower.feed_pulse(3400, 90100);  // 665.9 rpm: the fit has swung to -210 rpm/s
  rower.run_loop(3400);
  // the two braking pulses are two turns of the one-magnet wheel: 2 * 0.3613 m of cord
  EXPECT_NEAR(drive_length.get_state(), 0.7226f, 1e-3f);
  EXPECT_EQ(rower.pulse_count(), 5u);
}

TEST(RowingPhase, SplitTargetKeepsCountingPastSixtyFiveThousandMetres) {
  // The silence between pulses is now measured from the pass that processed the last one, so pulses
  // 6000 s apart are a stop by definition - no wheel holds speed that long without reporting. The
  // fixture paces them 3000 s apart against a 4000 s timeout, the longest the schema's uint32 period
  // can hold, and still turns a 65 km split out of four pulses.
  RowingProbe rower(1, TEST_FILTER_US, 4000000000u);
  text_sensor::TextSensor target;
  rower.set_target_sensor(&target);
  rower.set_next_target_m(65000);

  rower.feed_pulse(1000, 100000);
  rower.run_loop(1000);
  rower.feed_pulse(3001000, 100000);
  rower.run_loop(3001000);
  // 600 rpm over 3000 s from a stop: (1.727876 m per revolution / 60) * 600 rpm *
  // cbrt(0.3) = 11.57 m/s, so the wheel travel is scaled to per-second exactly once. The trapezoid
  // spends the first 3000 s climbing from nought: 3000 * 11.57 / 2.
  EXPECT_NEAR(rower.distance_m(), 17350.0f, 100.0f);
  EXPECT_EQ(target.get_state(), "");

  // One more whole 3000 s at the full pace: 17350 + 34695.
  rower.feed_pulse(6001000, 100000);
  rower.run_loop(6001000);
  EXPECT_NEAR(rower.distance_m(), 52051.0f, 100.0f);
  EXPECT_EQ(target.get_state(), "");

  // The fourth pulse takes it over 65 km: 52051 + 34695, with the session clock at three whole 3000 s
  // gaps because the pulse that opens a spell never spends one.
  rower.feed_pulse(9001000, 100000);
  rower.run_loop(9001000);
  EXPECT_NEAR(rower.distance_m(), 86752.0f, 100.0f);
  EXPECT_EQ(target.get_state(), R"({"m":65000,"ms":9000000})");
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
  // The width is read after loop() has taken that edge off the queue, so the test asserts on the
  // same value rpm and the force window are built from.
  rower.run_loop(1000);
  EXPECT_EQ(rower.measured_width_us(), 0u);
  rower.edge(true, 1100000);
  EXPECT_EQ(rower.pulse_count(), 1u);

  // Two low edges 1100 ms apart, then the widths are taken between matching edges, which
  // is the true 1000 ms revolution period.
  rower.edge(false, 2000000);
  EXPECT_EQ(rower.pulse_count(), 2u);
  rower.run_loop(2000);
  EXPECT_EQ(rower.measured_width_us(), 1100000u);
  rower.edge(true, 2100000);
  rower.edge(false, 3000000);
  EXPECT_EQ(rower.pulse_count(), 3u);
  rower.run_loop(3000);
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
  // single edge: a 12-13 ms gap, not the ~100 ms the blocked stretch used to report as one pulse.
  // The steady wheel settles into one drive the fit opened on the session's first rise, so the
  // newest sample is that opening marker.
  EXPECT_EQ(stream_value(curve.get_state(), R"("gap":)"), "13");
  EXPECT_EQ(stream_value(curve.get_state(), R"("p":)"), "0");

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
  // One magnet, one pulse per turn: the drive the reset leaves behind pays 0.361 m of cord, and the cord
  // bounds are not what this test is about.
  rower.set_max_drive_cord_m(0.0f);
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
  rower.feed_pulse(4200, 80000);  // 750 rpm: three rising pulses cross the fit band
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
  // one that started it. The braking fit closes it there.
  rower.feed_pulse(7000, 150000);  // 400 rpm
  rower.run_loop(7000);
  EXPECT_NEAR(rower.drive_length_ms(), 2800.0f, 1.0f);
  // one pulse = one turn of the one-magnet wheel = 0.3613 m of cord
  EXPECT_NEAR(drive_length.get_state(), 0.3613f, 1e-3f);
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
  // One magnet, one pulse per turn: these drives pay 0.361 m of cord, well under what any slide's cord
  // floor asks for, and the test is about which cycle ends count as a stroke.
  rower.set_max_drive_cord_m(0.0f);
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

  // The first release end only opens a drive: no stroke is counted until a release with a
  // drive behind it ends. The rise and the brake that follows both have to reach the fit
  // band (+46.9 and -81.5 rpm/s here).
  rower.feed_pulse(4200, 80000);  // 750 rpm
  rower.run_loop(4200);
  EXPECT_EQ(rower.stroke_count(), 0u);
  rower.feed_pulse(5800, 150000);  // 400 rpm: the braking fit closes the drive
  rower.run_loop(5800);

  // A new cycle: the drive opens when the fit crosses again, which is the stroke.
  rower.feed_pulse(7400, 109100);  // 550 rpm
  rower.run_loop(7400);
  rower.feed_pulse(9000, 85700);  // 700 rpm: +93.8 rpm/s across the last three pulses
  rower.run_loop(9000);
  EXPECT_EQ(rower.stroke_count(), 1u);
  rower.feed_pulse(10600, 150000);  // 400 rpm: the fit closes, and the sensor reads the stroke
  rower.run_loop(10600);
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

  // A spell with strokes completing, so the readings get published, and then a gap longer
  // than the timeout: a full stop.
  static constexpr uint32_t CYCLE_WIDTHS_US[5] = {400000u, 315800u, 230800u, 313000u, 424500u};
  for (uint32_t i = 0; i < 40; ++i) {
    const uint32_t t = 1000 + i * 1000;
    rower.feed_pulse(t, CYCLE_WIDTHS_US[i % 5]);
    rower.run_loop(t);
  }
  const float rowing_pace = speed.get_state();
  EXPECT_GT(rowing_pace, 0.0f);
  EXPECT_GT(split.get_state(), 0.0f);
  rower.run_loop(46000);
  EXPECT_FALSE(rower.running());
  EXPECT_FLOAT_EQ(speed.get_state(), 0.0f);
  EXPECT_FLOAT_EQ(split.get_state(), 0.0f);

  // A gentler spell an hour later, at half the wheel speed. The smoothing restarts with it,
  // so the reading can no longer be the pace of the spell that ended.
  for (uint32_t i = 0; i < 11; ++i) {
    const uint32_t t = 4000000 + i * 1000;
    rower.feed_pulse(t, CYCLE_WIDTHS_US[i % 5] * 2);
    rower.run_loop(t);
  }
  const float own_speed = calc_speed(60000.0f / 800.0f, TEST_WHEEL_TRAVEL_M, DEFAULT_DRAG);
  EXPECT_NEAR(rower.raw_speed(), own_speed, 0.01f);
  EXPECT_LT(speed.get_state(), rowing_pace);
  // The rhythm of the last completed stroke is kept as history across the stop.
  EXPECT_GT(stroke_rate.get_state(), 0.0f);
}

TEST(RowingPhase, SpellReadingsSettleInsideTheSpeedSwing) {
  RowingProbe rower;
  sensor::Sensor speed;
  rower.set_speed_sensor(&speed);

  // Twenty seconds of rowing whose rpm ramps up for three pulses and coasts down for two, so the
  // fit crosses the transition band both ways and the readings get published. At this wobble the
  // raw speed swings between these two extremes, and a reading that belongs to this spell must
  // sit between them.
  static constexpr uint32_t CYCLE_WIDTHS_US[5] = {400000u, 315800u, 230800u, 313000u, 424500u};
  float slowest = 0.0f;
  float fastest = 0.0f;
  for (uint32_t i = 0; i < 20; ++i) {
    const uint32_t t = 1000 + i * 1000;
    rower.feed_pulse(t, CYCLE_WIDTHS_US[i % 5]);
    rower.run_loop(t);
    const float raw = rower.raw_speed();
    if (raw > 0.0f && (slowest == 0.0f || raw < slowest)) {
      slowest = raw;
    }
    if (raw > fastest) {
      fastest = raw;
    }
  }
  EXPECT_GT(slowest, 0.0f);
  EXPECT_GT(fastest, 1.2f * slowest);
  EXPECT_GT(speed.get_state(), slowest);
  EXPECT_LT(speed.get_state(), fastest);
}

TEST(RowingPhase, SlowRowingSettlesInTheSameWallClockTime) {
  RowingProbe rower;
  sensor::Sensor speed;
  rower.set_speed_sensor(&speed);

  // The same cycle at two second pulse spacing. A smoothing set by a count of samples would
  // still be climbing here; the time constant is no further behind than it was a second ago.
  static constexpr uint32_t CYCLE_WIDTHS_US[5] = {400000u, 315800u, 230800u, 313000u, 424500u};
  float slowest = 0.0f;
  float fastest = 0.0f;
  for (uint32_t i = 0; i < 15; ++i) {
    const uint32_t t = 1000 + i * 2000;
    rower.feed_pulse(t, CYCLE_WIDTHS_US[i % 5]);
    rower.run_loop(t);
    const float raw = rower.raw_speed();
    if (raw > 0.0f && (slowest == 0.0f || raw < slowest)) {
      slowest = raw;
    }
    if (raw > fastest) {
      fastest = raw;
    }
  }
  EXPECT_GT(slowest, 0.0f);
  EXPECT_GT(fastest, 1.15f * slowest);
  EXPECT_GT(speed.get_state(), slowest);
  EXPECT_LT(speed.get_state(), fastest);
}

TEST(RowingPhase, ReadingsSettleInSameTimeWithMoreMagnets) {
  RowingProbe rower(2);
  sensor::Sensor speed;
  rower.set_speed_sensor(&speed);

  // The same twenty seconds of pulses, on a flywheel that takes two of them each turn, so the
  // widths and the rpm they measure are halved to the same wheel. A smoothing set by a count of
  // pulses would be further along here than it is when one magnet makes a pulse each turn; a
  // time constant does not care.
  static constexpr uint32_t CYCLE_WIDTHS_US[5] = {200000u, 157900u, 115400u, 156500u, 212500u};
  float slowest = 0.0f;
  float fastest = 0.0f;
  for (uint32_t i = 0; i < 20; ++i) {
    const uint32_t t = 1000 + i * 1000;
    rower.feed_pulse(t, CYCLE_WIDTHS_US[i % 5]);
    rower.run_loop(t);
    const float raw = rower.raw_speed();
    if (raw > 0.0f && (slowest == 0.0f || raw < slowest)) {
      slowest = raw;
    }
    if (raw > fastest) {
      fastest = raw;
    }
  }
  EXPECT_GT(slowest, 0.0f);
  EXPECT_GT(speed.get_state(), slowest);
  EXPECT_LT(speed.get_state(), fastest);
}

TEST(RowingPhase, FirstPulsesOfASpellReportTheirOwnPace) {
  RowingProbe rower;
  sensor::Sensor speed;
  rower.set_speed_sensor(&speed);

  // The readings do not climb from zero: the average starts at the first pulse, the fit
  // opens the drive on the third one (+33 rpm/s) and closes it two pulses later
  // (-45 rpm/s), and the readings published at that close report the pace the flywheel
  // is already doing. The pull lifts the wheel 25 rpm, above the 15 rpm a drive has to show.
  static constexpr uint32_t WIDTHS_US[5] = {480000u, 454800u, 400000u, 454800u, 480000u};
  for (uint32_t i = 0; i < 5; ++i) {
    const uint32_t t = 1000 + i * 250;
    rower.feed_pulse(t, WIDTHS_US[i]);
    rower.run_loop(t);
  }
  // The reading is within one 250 ms sample of the pace the flywheel is doing.
  EXPECT_GT(speed.get_state(), 0.0f);
  EXPECT_NEAR(speed.get_state(), rower.raw_speed(), 0.08f * rower.raw_speed());
}

TEST(RowingPhase, TheCycleBrokenFieldCaptureReplaysItsOwnStrokes) {
  // The eleven-minute capture that started this change, replayed pulse by pulse. Each recorded
  // force-stream sample becomes one pulse: the width is rebuilt from the rpm the device
  // published, and the edges the 25 ms stream cap left out are re-inserted at the neighbouring
  // width. The widths stand in for the clock: the recording has no edge timestamps, and its gap
  // column disagrees with the rpm periods by up to a quarter, which would smear the 150 ms fit
  // the phase machine rides on.
  static constexpr uint32_t REPLAY[][2] = {
      // width_us, and any recording gap that reads as a stop, in ms
      {681818u, 0u}, {68934u, 789533u}, {56904u, 0u}, {54269u, 0u}, {50000u, 0u}, {47051u, 0u}, {41482u, 0u},
      {38780u, 0u},  {35613u, 0u},      {34626u, 0u}, {31646u, 0u}, {33814u, 0u}, {30438u, 0u}, {30438u, 0u},
      {29320u, 0u},  {26060u, 0u},      {26060u, 0u}, {23191u, 0u}, {23191u, 0u}, {23585u, 0u}, {23335u, 0u},
      {23335u, 0u},  {22536u, 0u},      {22536u, 0u}, {22509u, 0u}, {22469u, 0u}, {20447u, 0u}, {20447u, 0u},
      {20447u, 0u},  {20447u, 0u},      {19831u, 0u}, {19831u, 0u}, {18892u, 0u}, {18892u, 0u}, {19113u, 0u},
      {19113u, 0u},  {20425u, 0u},      {20425u, 0u}, {18844u, 0u}, {18844u, 0u}, {18638u, 0u}, {18638u, 0u},
      {19623u, 0u},  {19623u, 0u},      {19152u, 0u}, {19152u, 0u}, {19290u, 0u}, {19290u, 0u}, {19350u, 0u},
      {19350u, 0u},  {20425u, 0u},      {20425u, 0u}, {22727u, 0u}, {22727u, 0u}, {21478u, 0u}, {21478u, 0u},
      {21815u, 0u},  {21815u, 0u},      {21091u, 0u}, {22335u, 0u}, {22335u, 0u}, {23526u, 0u}, {23526u, 0u},
      {23177u, 0u},  {23177u, 0u},      {22838u, 0u}, {22033u, 0u}, {22033u, 0u}, {23394u, 0u}, {24752u, 0u},
      {24752u, 0u},  {23870u, 0u},      {24008u, 0u}, {24008u, 0u}, {24382u, 0u}, {26353u, 0u}, {26353u, 0u},
      {25632u, 0u},  {25632u, 0u},      {25050u, 0u}, {25050u, 0u}, {25952u, 0u}, {25650u, 0u}, {25650u, 0u},
      {27194u, 0u},  {29621u, 0u},      {29621u, 0u}, {27943u, 0u}, {29025u, 0u}, {29025u, 0u}, {29025u, 0u},
      {27513u, 0u},  {29070u, 0u},      {29070u, 0u}, {29715u, 0u}, {29597u, 0u}, {29597u, 0u}, {30788u, 0u},
      {29412u, 0u},  {29412u, 0u},      {31619u, 0u}, {32024u, 0u}, {30637u, 0u}, {30637u, 0u}, {32609u, 0u},
      {32216u, 0u},  {32780u, 0u},      {34690u, 0u}, {34690u, 0u}, {33215u, 0u}, {34091u, 0u}, {34884u, 0u},
      {34594u, 0u},  {34981u, 0u},      {34467u, 0u}, {33845u, 0u}, {33845u, 0u}, {35885u, 0u}, {36909u, 0u},
      {38383u, 0u},  {36837u, 0u},      {37425u, 0u}, {35954u, 0u}, {37538u, 0u}, {36372u, 0u}, {40193u, 0u},
      {38422u, 0u},  {39391u, 0u},      {40064u, 0u}, {38620u, 0u}, {39894u, 0u}, {38110u, 0u}, {38110u, 0u},
      {36729u, 0u},  {33422u, 0u},      {36585u, 0u}, {27213u, 0u}, {27213u, 0u}, {25000u, 0u}, {25000u, 0u},
      {24884u, 0u},  {24884u, 0u},      {23321u, 0u}, {23570u, 0u}, {23570u, 0u}, {22111u, 0u}, {22111u, 0u},
      {20216u, 0u},  {20216u, 0u},      {21577u, 0u}, {21577u, 0u}, {20259u, 0u}, {20259u, 0u}, {18788u, 0u},
      {18788u, 0u},  {17597u, 0u},      {17597u, 0u}, {17756u, 0u}, {17756u, 0u}, {18428u, 0u}, {18428u, 0u},
      {17639u, 0u},  {17639u, 0u},      {17622u, 0u}, {17115u, 0u}, {17115u, 0u}, {17115u, 0u}, {17722u, 0u},
      {17722u, 0u},  {16404u, 0u},      {16404u, 0u}, {16178u, 0u}, {16178u, 0u}, {16046u, 0u}, {16046u, 0u},
      {16046u, 0u},  {16786u, 0u},      {16786u, 0u}, {16157u, 0u}, {16157u, 0u}, {15188u, 0u}, {15188u, 0u},
      {16484u, 0u},  {16484u, 0u},      {16411u, 0u}, {16411u, 0u}, {16411u, 0u}, {16824u, 0u}, {16824u, 0u},
      {19103u, 0u},  {19103u, 0u},      {18555u, 0u}, {18391u, 0u}, {16771u, 0u}, {16771u, 0u}, {16771u, 0u},
      {16771u, 0u},  {16771u, 0u},      {18583u, 0u}, {18583u, 0u}, {18629u, 0u}, {18629u, 0u}, {18911u, 0u},
      {18911u, 0u},  {18666u, 0u},      {18666u, 0u}, {19685u, 0u}, {19685u, 0u}, {19737u, 0u}, {19737u, 0u},
      {19541u, 0u},  {19541u, 0u},      {19531u, 0u}, {19531u, 0u}, {21956u, 0u}, {21956u, 0u}, {22176u, 0u},
      {22176u, 0u},  {22295u, 0u},      {22295u, 0u}, {21368u, 0u}, {21368u, 0u}, {22482u, 0u}, {22482u, 0u},
      {23049u, 0u},  {23049u, 0u},      {22810u, 0u}, {22810u, 0u}, {22796u, 0u}, {22796u, 0u}, {25067u, 0u},
      {25067u, 0u},  {26060u, 0u},      {25000u, 0u}, {25000u, 0u}, {24622u, 0u}, {24622u, 0u}, {24085u, 0u},
      {24085u, 0u},  {26151u, 0u},      {25424u, 0u}, {25424u, 0u}, {26408u, 0u}, {26408u, 0u}, {27473u, 0u},
      {27473u, 0u},  {26728u, 0u},      {29025u, 0u}, {29025u, 0u}, {28539u, 0u}, {28539u, 0u}, {28495u, 0u},
      {28582u, 0u},  {28582u, 0u},      {27312u, 0u}, {29002u, 0u}, {29002u, 0u}, {30048u, 0u}, {31753u, 0u},
      {31753u, 0u},  {31753u, 0u},      {30612u, 0u}, {30389u, 0u}, {32468u, 0u}, {32468u, 0u}, {33723u, 0u},
      {32024u, 0u},  {31328u, 0u},      {31328u, 0u}, {32723u, 0u}, {31942u, 0u}, {35444u, 0u}, {34029u, 0u},
      {35080u, 0u},  {35954u, 0u},      {34884u, 0u}, {35954u, 0u}, {35511u, 0u}, {34690u, 0u}, {36657u, 0u},
      {37202u, 0u},  {38422u, 0u},      {36585u, 0u}, {34530u, 0u}, {34530u, 0u}, {28846u, 0u}, {32079u, 0u},
      {26060u, 0u},  {26060u, 0u},      {23134u, 0u}, {23177u, 0u}, {23177u, 0u}, {21777u, 0u}, {21777u, 0u},
      {20216u, 0u},  {20216u, 0u},      {21404u, 0u}, {21404u, 0u}, {21904u, 0u}, {20525u, 0u}, {20525u, 0u},
      {19789u, 0u},  {19789u, 0u},      {19675u, 0u}, {19675u, 0u}, {18537u, 0u}, {18537u, 0u}, {18685u, 0u},
      {17697u, 0u},  {17697u, 0u},      {17697u, 0u}, {17697u, 0u}, {17697u, 0u}, {17697u, 0u}, {16953u, 0u},
      {16953u, 0u},  {16241u, 0u},      {16241u, 0u}, {16637u, 0u}, {16637u, 0u}, {16637u, 0u}, {16390u, 0u},
      {16390u, 0u},  {16115u, 0u},      {16115u, 0u}, {15263u, 0u}, {15263u, 0u}, {15263u, 0u}, {16440u, 0u},
      {16440u, 0u},  {15836u, 0u},      {15836u, 0u}, {15690u, 0u}, {15690u, 0u}, {15690u, 0u}, {16578u, 0u},
      {16578u, 0u},  {16794u, 0u},      {16794u, 0u}, {17045u, 0u}, {17045u, 0u}, {18601u, 0u}, {18601u, 0u},
      {17581u, 0u},  {17581u, 0u},      {18418u, 0u}, {18418u, 0u}, {17756u, 0u}, {17756u, 0u}, {17951u, 0u},
      {17951u, 0u},  {19440u, 0u},      {19440u, 0u}, {19084u, 0u}, {19084u, 0u}, {19390u, 0u}, {19390u, 0u},
      {18759u, 0u},  {18759u, 0u},      {17986u, 0u}, {17986u, 0u}, {18930u, 0u}, {20559u, 0u}, {20559u, 0u},
      {20787u, 0u},  {20787u, 0u},      {20833u, 0u}, {20833u, 0u}, {20270u, 0u}, {21539u, 0u}, {21539u, 0u},
      {22894u, 0u},  {22894u, 0u},      {21651u, 0u}, {21651u, 0u}, {20559u, 0u}, {20559u, 0u}, {21828u, 0u},
      {24147u, 0u},  {24147u, 0u},      {24303u, 0u}, {24303u, 0u}, {23794u, 0u}, {23794u, 0u}, {22992u, 0u},
      {25050u, 0u},  {25050u, 0u},      {25050u, 0u}, {25050u, 0u}, {23916u, 0u}, {23659u, 0u}, {23659u, 0u},
      {23570u, 0u},  {27056u, 0u},      {27056u, 0u}, {27213u, 0u}, {27213u, 0u}, {27594u, 0u}, {27594u, 0u},
      {26261u, 0u},  {26261u, 0u},      {28111u, 0u}, {28111u, 0u}, {28259u, 0u}, {27493u, 0u}, {27493u, 0u},
      {28132u, 0u},  {28132u, 0u},      {27452u, 0u}, {31095u, 0u}, {31095u, 0u}, {32552u, 0u}, {31069u, 0u},
      {30839u, 0u},  {30839u, 0u},      {30788u, 0u}, {29070u, 0u}, {29070u, 0u}, {32808u, 0u}, {31302u, 0u},
      {32024u, 0u},  {31807u, 0u},      {31807u, 0u}, {32866u, 0u}, {32694u, 0u}, {32189u, 0u}, {34467u, 0u},
      {35579u, 0u},  {37166u, 0u},      {35545u, 0u}, {35714u, 0u}, {35680u, 0u}, {35954u, 0u}, {37651u, 0u},
      {37651u, 0u},  {35579u, 0u},      {36372u, 0u}, {33011u, 0u}, {28388u, 0u}, {26205u, 0u}, {26205u, 0u},
      {22124u, 0u},  {22124u, 0u},      {22550u, 0u}, {22550u, 0u}, {20950u, 0u}, {20950u, 0u}, {20021u, 0u},
      {20021u, 0u},  {20961u, 0u},      {20961u, 0u}, {19634u, 0u}, {19737u, 0u}, {19737u, 0u}, {19007u, 0u},
      {19007u, 0u},  {17361u, 0u},      {17361u, 0u}, {17515u, 0u}, {17515u, 0u}, {16984u, 0u}, {16984u, 0u},
      {16326u, 0u},  {16326u, 0u},      {15554u, 0u}, {15756u, 0u}, {15756u, 0u}, {15756u, 0u}, {15201u, 0u},
      {15201u, 0u},  {14893u, 0u},      {14893u, 0u}, {15363u, 0u}, {15363u, 0u}, {15363u, 0u}, {15294u, 0u},
      {15294u, 0u},  {14689u, 0u},      {14689u, 0u}, {15717u, 0u}, {15717u, 0u}, {15717u, 0u}, {14869u, 0u},
      {14869u, 0u},  {14717u, 0u},      {14717u, 0u}, {14717u, 0u}, {13812u, 0u}, {13812u, 0u}, {16192u, 0u},
      {16192u, 0u},  {16192u, 0u},      {15951u, 0u}, {15951u, 0u}, {16150u, 0u}, {16150u, 0u}, {15863u, 0u},
      {16907u, 0u},  {16907u, 0u},      {16907u, 0u}, {16907u, 0u}, {16907u, 0u}, {16907u, 0u}, {17218u, 0u},
      {17218u, 0u},  {17345u, 0u},      {17345u, 0u}, {17265u, 0u}, {17265u, 0u}, {17564u, 0u}, {17564u, 0u},
      {16704u, 0u},  {16704u, 0u},      {17951u, 0u}, {17951u, 0u}, {17951u, 0u}, {18125u, 0u}, {18125u, 0u},
      {18592u, 0u},  {18592u, 0u},      {19552u, 0u}, {19552u, 0u}, {21355u, 0u}, {21355u, 0u}, {20718u, 0u},
      {20718u, 0u},  {19841u, 0u},      {19841u, 0u}, {21246u, 0u}, {21246u, 0u}, {21283u, 0u}, {21283u, 0u},
      {21198u, 0u},  {21198u, 0u},      {21355u, 0u}, {21355u, 0u}, {21879u, 0u}, {21879u, 0u}, {23263u, 0u},
      {23263u, 0u},  {22714u, 0u},      {21943u, 0u}, {21943u, 0u}, {22033u, 0u}, {22033u, 0u}, {24446u, 0u},
      {24834u, 0u},  {24834u, 0u},      {24671u, 0u}, {24671u, 0u}, {24162u, 0u}, {24162u, 0u}, {23644u, 0u},
      {26261u, 0u},  {26261u, 0u},      {25791u, 0u}, {25791u, 0u}, {25685u, 0u}, {25685u, 0u}, {25168u, 0u},
      {25168u, 0u},  {27614u, 0u},      {27614u, 0u}, {28153u, 0u}, {28736u, 0u}, {27312u, 0u}, {27312u, 0u},
      {27312u, 0u},  {28692u, 0u},      {28692u, 0u}, {30763u, 0u}, {30763u, 0u}, {29551u, 0u}, {29809u, 0u},
      {29809u, 0u},  {29691u, 0u},      {29551u, 0u}, {32024u, 0u}, {32024u, 0u}, {32694u, 0u}, {33215u, 0u},
      {32355u, 0u},  {32355u, 0u},      {31513u, 0u}, {30587u, 0u}, {32411u, 0u}, {35014u, 0u}, {35014u, 0u},
      {33215u, 0u},  {34626u, 0u},      {34435u, 0u}, {35344u, 0u}, {33998u, 0u}, {33998u, 0u}, {37726u, 0u},
      {35920u, 0u},  {36267u, 0u},      {30662u, 0u}, {30662u, 0u}, {23379u, 0u}, {23379u, 0u}, {20880u, 0u},
      {20880u, 0u},  {21210u, 0u},      {21210u, 0u}, {19644u, 0u}, {19644u, 0u}, {19065u, 0u}, {19065u, 0u},
      {19799u, 0u},  {19799u, 0u},      {18759u, 0u}, {18759u, 0u}, {18003u, 0u}, {18003u, 0u}, {17313u, 0u},
      {17313u, 0u},  {16659u, 0u},      {16659u, 0u}, {16622u, 0u}, {17139u, 0u}, {16290u, 0u}, {16290u, 0u},
      {16290u, 0u},  {16290u, 0u},      {16290u, 0u}, {16290u, 0u}, {15232u, 0u}, {15232u, 0u}, {14970u, 0u},
      {14970u, 0u},  {14970u, 0u},      {13946u, 0u}, {13946u, 0u}, {15776u, 0u}, {15776u, 0u}, {15776u, 0u},
      {14863u, 0u},  {14863u, 0u},      {13802u, 0u}, {13802u, 0u}, {13802u, 0u}, {14242u, 0u}, {14242u, 0u},
      {14401u, 0u},  {14401u, 0u},      {14401u, 0u}, {14462u, 0u}, {14462u, 0u}, {15426u, 0u}, {15426u, 0u},
      {15426u, 0u},  {16129u, 0u},      {16129u, 0u}, {16199u, 0u}, {16199u, 0u}, {16659u, 0u}, {16659u, 0u},
      {16659u, 0u},  {16383u, 0u},      {16383u, 0u}, {16319u, 0u}, {16319u, 0u}, {16945u, 0u}, {16945u, 0u},
      {17077u, 0u},  {17077u, 0u},      {17483u, 0u}, {17483u, 0u}, {17483u, 0u}, {17202u, 0u}, {17202u, 0u},
      {16644u, 0u},  {16644u, 0u},      {18797u, 0u}, {18788u, 0u}, {18788u, 0u}, {18437u, 0u}, {18437u, 0u},
      {18741u, 0u},  {18741u, 0u},      {19873u, 0u}, {19873u, 0u}, {21210u, 0u}, {21210u, 0u}, {19979u, 0u},
      {19644u, 0u},  {19644u, 0u},      {19270u, 0u}, {19270u, 0u}, {20764u, 0u}, {20764u, 0u}, {21307u, 0u},
      {21271u, 0u},  {21271u, 0u},      {21174u, 0u}, {21174u, 0u}, {20718u, 0u}, {22176u, 0u}, {22727u, 0u},
      {22727u, 0u},  {22727u, 0u},      {22727u, 0u}, {23394u, 0u}, {23394u, 0u}, {22455u, 0u}, {24131u, 0u},
      {24131u, 0u},  {24950u, 0u},      {24671u, 0u}, {24671u, 0u}, {24834u, 0u}, {23615u, 0u}, {23615u, 0u},
      {24558u, 0u},  {27174u, 0u},      {27174u, 0u}, {26187u, 0u}, {26187u, 0u}, {26297u, 0u}, {25844u, 0u},
      {25844u, 0u},  {28670u, 0u},      {28388u, 0u}, {28388u, 0u}, {27493u, 0u}, {27493u, 0u}, {27233u, 0u},
      {27233u, 0u},  {26334u, 0u},      {28582u, 0u}, {31433u, 0u}, {31433u, 0u}, {30072u, 0u}, {30890u, 0u},
      {30738u, 0u},  {30738u, 0u},      {29366u, 0u}, {33723u, 0u}, {32216u, 0u}, {32924u, 0u}, {32924u, 0u},
      {31460u, 0u},  {31726u, 0u},      {31355u, 0u}, {30738u, 0u}, {32895u, 0u}, {33906u, 0u}, {33723u, 0u},
      {33723u, 0u},  {34916u, 0u},      {34981u, 0u}, {35377u, 0u}, {34215u, 0u}, {37802u, 0u}, {35988u, 0u},
      {36585u, 0u},  {37092u, 0u},      {35748u, 0u}, {29976u, 0u}, {29976u, 0u}, {25597u, 0u}, {25597u, 0u},
      {22810u, 0u},  {22810u, 0u},      {20570u, 0u}, {20570u, 0u}, {19623u, 0u}, {19623u, 0u}, {20303u, 0u},
      {20303u, 0u},  {19430u, 0u},      {19430u, 0u}, {18428u, 0u}, {18428u, 0u}, {18346u, 0u}, {17672u, 0u},
      {17672u, 0u},  {17672u, 0u},      {17806u, 0u}, {17806u, 0u}, {16304u, 0u}, {16304u, 0u}, {15658u, 0u},
      {15658u, 0u},  {15509u, 0u},      {15509u, 0u}, {15509u, 0u}, {15451u, 0u}, {15451u, 0u}, {14462u, 0u},
      {14462u, 0u},  {14462u, 0u},      {14810u, 0u}, {14810u, 0u}, {14569u, 0u}, {14569u, 0u}, {14569u, 0u},
      {14340u, 0u},  {14340u, 0u},      {13863u, 0u}, {13863u, 0u}, {14468u, 0u}, {14468u, 0u}, {14468u, 0u},
      {14130u, 0u},  {14130u, 0u},      {14130u, 0u}, {13686u, 0u}, {13686u, 0u}, {14922u, 0u}, {14922u, 0u},
      {15502u, 0u},  {15250u, 0u},      {15250u, 0u}, {15250u, 0u}, {15250u, 0u}, {15250u, 0u}, {15750u, 0u},
      {15750u, 0u},  {15750u, 0u},      {16234u, 0u}, {16234u, 0u}, {16900u, 0u}, {16900u, 0u}, {16578u, 0u},
      {16578u, 0u},  {17038u, 0u},      {17038u, 0u}, {17038u, 0u}, {17155u, 0u}, {17155u, 0u}, {16319u, 0u},
      {16319u, 0u},  {16824u, 0u},      {16824u, 0u}, {18177u, 0u}, {18177u, 0u}, {18302u, 0u}, {18302u, 0u},
      {17622u, 0u},  {17622u, 0u},      {19789u, 0u}, {19789u, 0u}, {19758u, 0u}, {19758u, 0u}, {19172u, 0u},
      {19172u, 0u},  {18555u, 0u},      {18555u, 0u}, {19979u, 0u}, {19979u, 0u}, {20616u, 0u}, {20707u, 0u},
      {20707u, 0u},  {20414u, 0u},      {20414u, 0u}, {19758u, 0u}, {19758u, 0u}, {20950u, 0u}, {23006u, 0u},
      {23006u, 0u},  {22072u, 0u},      {21429u, 0u}, {21429u, 0u}, {21091u, 0u}, {21091u, 0u}, {23134u, 0u},
      {23134u, 0u},  {24023u, 0u},      {23885u, 0u}, {23885u, 0u}, {23779u, 0u}, {22964u, 0u}, {22964u, 0u},
      {24590u, 0u},  {26187u, 0u},      {26187u, 0u}, {25017u, 0u}, {25476u, 0u}, {24950u, 0u}, {27778u, 0u},
      {27778u, 0u},  {27778u, 0u},      {26748u, 0u}, {27798u, 0u}, {27798u, 0u}, {27312u, 0u}, {27312u, 0u},
      {26132u, 0u},  {26132u, 0u},      {28539u, 0u}, {28539u, 0u}, {28780u, 0u}, {28780u, 0u}, {29320u, 0u},
      {28802u, 0u},  {28802u, 0u},      {28913u, 0u}, {30813u, 0u}, {30813u, 0u}, {31460u, 0u}, {30941u, 0u},
      {30941u, 0u},  {31250u, 0u},      {30637u, 0u}, {29691u, 0u}, {29691u, 0u}, {31486u, 0u}, {32411u, 0u},
      {33906u, 0u},  {33542u, 0u},      {33542u, 0u}, {33482u, 0u}, {34278u, 0u}, {32837u, 0u}, {36302u, 0u},
      {34690u, 0u},  {35613u, 0u},      {36197u, 0u}, {35014u, 0u}, {28259u, 0u}, {28259u, 0u}, {26096u, 0u},
      {22659u, 0u},  {22659u, 0u},      {20673u, 0u}, {20673u, 0u}, {19664u, 0u}, {19664u, 0u}, {18355u, 0u},
      {18355u, 0u},  {18987u, 0u},      {18987u, 0u}, {19330u, 0u}, {16764u, 0u}, {16764u, 0u}, {16764u, 0u},
      {16764u, 0u},  {16764u, 0u},      {17401u, 0u}, {17401u, 0u}, {16108u, 0u}, {16108u, 0u}, {15573u, 0u},
      {15573u, 0u},  {15573u, 0u},      {16347u, 0u}, {16347u, 0u}, {15612u, 0u}, {15612u, 0u}, {15612u, 0u},
      {14706u, 0u},  {14706u, 0u},      {14857u, 0u}, {14857u, 0u}, {14857u, 0u}, {15580u, 0u}, {15580u, 0u},
      {14496u, 0u},  {14496u, 0u},      {14496u, 0u}, {13956u, 0u}, {13956u, 0u}, {14423u, 0u}, {14423u, 0u},
      {14423u, 0u},  {14092u, 0u},      {14092u, 0u}, {14092u, 0u}, {13726u, 0u}, {13726u, 0u}, {15803u, 0u},
      {15803u, 0u},  {15803u, 0u},      {15451u, 0u}, {15451u, 0u}, {16026u, 0u}, {16026u, 0u}, {15369u, 0u},
      {15369u, 0u},  {15369u, 0u},      {16462u, 0u}, {16462u, 0u}, {16556u, 0u}, {16556u, 0u}, {15599u, 0u},
      {15599u, 0u},  {16831u, 0u},      {16999u, 0u}, {16999u, 0u}, {16999u, 0u}, {17045u, 0u}, {17045u, 0u},
      {16411u, 0u},  {16411u, 0u},      {17329u, 0u}, {17329u, 0u}, {18930u, 0u}, {18930u, 0u}, {18564u, 0u},
      {18564u, 0u},  {17900u, 0u},      {17900u, 0u}, {19747u, 0u}, {19747u, 0u}, {19789u, 0u}, {19789u, 0u},
      {19270u, 0u},  {19270u, 0u},      {18675u, 0u}, {18675u, 0u}, {20281u, 0u}, {20281u, 0u}, {20938u, 0u},
      {21404u, 0u},  {20303u, 0u},      {20303u, 0u}, {20303u, 0u}, {20303u, 0u}, {21866u, 0u}, {21866u, 0u},
      {21739u, 0u},  {21739u, 0u},      {22124u, 0u}, {22428u, 0u}, {22428u, 0u}, {24209u, 0u}, {24209u, 0u},
      {24147u, 0u},  {24147u, 0u},      {24008u, 0u}, {24008u, 0u}, {24054u, 0u}, {24054u, 0u}, {23916u, 0u},
      {23916u, 0u},  {24884u, 0u},      {25791u, 0u}, {25791u, 0u}, {25667u, 0u}, {25667u, 0u}, {24606u, 0u},
      {24606u, 0u},  {27017u, 0u},      {27017u, 0u}, {28195u, 0u}, {28195u, 0u}, {26805u, 0u}, {26805u, 0u},
      {25597u, 0u},  {25597u, 0u},      {27840u, 0u}, {28758u, 0u},
  };
  RowingProbe rower(16);
  sensor::Sensor stroke_rate, drive_length;
  rower.set_stroke_rate_sensor(&stroke_rate);
  rower.set_drive_length_sensor(&drive_length);
  uint32_t now_ms = 10000;
  // The audit table: one line per drive the machine closed, with the same quantities the phase
  // machine decides on, read from outside. The trough is the lowest filtered rpm of the release that
  // preceded the drive (the release starts on the reading that closed the drive before it), the peak
  // the highest of the drive, and the rise is what the confirmation is measured against. Times run
  // from the pulse that ends the long quiet stop, so the row's first pull reads as ~0 s and the
  // capture's seven real pulls sit at 0.00, 4.21, 7.16, 11.11, 14.14, 17.97, 21.13 s after that.
  uint32_t row_start_ms = 0;
  uint32_t drive_start_ms = 0;
  float trough = INFINITY, peak = 0.0f;
  unsigned long drives = 0;
  for (const auto &pulse : REPLAY) {
    const bool driving = rower.in_drive_phase();
    if (pulse[1] > 0) {
      now_ms += pulse[1];
      rower.run_loop(now_ms);  // the long gap: the spell before rowing is over
      row_start_ms = now_ms;
    }
    now_ms += pulse[0] / 1000;
    rower.feed_pulse(now_ms, pulse[0]);
    rower.run_loop(now_ms);
    const float rpm = rower.flywheel_rpm();
    if (driving) {
      peak = std::max(peak, rpm);
      if (!rower.in_drive_phase()) {
        std::printf("  drive %2lu: start %5.2f s, %4lu ms, trough %6.1f rpm, peak %6.1f rpm, rise %+6.1f rpm\n",
                    ++drives, (static_cast<float>(drive_start_ms - row_start_ms)) / 1000.0f,
                    static_cast<unsigned long>(now_ms - drive_start_ms), trough, peak, peak - trough);
        trough = rpm;
      }
    } else {
      trough = std::min(trough, rpm);
      if (rower.in_drive_phase()) {
        peak = rpm;
        drive_start_ms = now_ms;
      }
    }
  }
  std::printf("cyclebroken replay: %lu strokes, %.1f strokes/min, last drivelength %.2f m of cord\n",
              static_cast<unsigned long>(rower.stroke_count()), stroke_rate.get_state(), drive_length.get_state());
  // The old machine flapped through 17 phase changes and 42 strokes/min on this very capture.
  //
  // This fixture has no edge clock: the widths stand in for the timing, and the edges the 25 ms
  // stream cap left out were re-inserted at a neighbouring width. So it answers how many strokes
  // there were and how fast they ran, not when each one started. Only the figures below are
  // pinned; the drive table above is read against the recording as a diagnostic, not as a gate.
  //
  // The seven real pulls sit 3.52 s apart on average = 17.0 strokes/min, and the replay counts six
  // of them. Four of its six starts land on a recorded pull (0.18/0.00, 3.72/4.21,
  // 7.24/7.16, 11.44/11.11 s). The other two, 8.60 s and 15.40 s, are where the fixture's own
  // resolution runs out: both fall inside long braking tails at ~200 rpm whose published samples
  // wobble +-10 rpm edge to edge (163.8, 173.2, 182.4 rpm at 20 ms spacing = +470 rpm/s), and a
  // reconstruction that puts a published rpm on a single 20 ms edge cannot tell that wobble from a
  // catch. Each phantom then waits out its drive until the next real wheel lift closes it, which is
  // why six drives carry seven pulls. Chasing those two starts needs a heuristic, not a constant.
  EXPECT_GE(rower.stroke_count(), 5u);
  EXPECT_LE(rower.stroke_count(), 8u);
  // The rate gate is against the stroke hum the old machine free-ran into on this capture (42/min),
  // not against when each drive lands: this fixture has no edge clock, so a few tens of ms of phase
  // shift moves the published rate by much more than it moves the strokes. The measured coast floor
  // closes drives earlier and took the rate from 21.9 to 26.3/min with the six strokes unchanged, so
  // the bound sits at 30 - clear of the hum, clear of where the phantom drives land.
  EXPECT_GT(stroke_rate.get_state(), 14.0f);
  EXPECT_LT(stroke_rate.get_state(), 30.0f);
  // The last drive is cut by the cord bound, not by its own wheel: 48 pulses at 0.0226 m each, the most
  // this 16 magnet wheel can pay out and stay inside the 1.1 m slide. The 134 pulses and 3.03 m it used
  // to publish were two pulls and the recovery between them, read as one drive.
  EXPECT_NEAR(drive_length.get_state(), 1.08f, 0.01f);
}

namespace {
/// Run the flywheel along a scripted rpm ramp, feeding one 16 magnet pulse per magnet gap: the rpm it
/// starts at, the rate it changes at in rpm per second, and how long in milliseconds. `now_ms` ends at
/// the last edge; the return is the rpm reached.
float run_rpm_ramp(RowingProbe &rower, uint32_t &now_ms, float from_rpm, float rate_rpm_s, uint32_t duration_ms) {
  float rpm = from_rpm;
  uint32_t elapsed_ms = 0;
  while (elapsed_ms < duration_ms) {
    const uint32_t period_us = static_cast<uint32_t>(60000000.0f / (16.0f * rpm));
    now_ms += period_us / 1000;
    elapsed_ms += period_us / 1000;
    rpm += rate_rpm_s * static_cast<float>(period_us) / 1000000.0f;
    rower.feed_pulse(now_ms, period_us);
    rower.run_loop(now_ms);
  }
  return rpm;
}
}  // namespace

TEST(RowingPhase, AGentleDriveClosesOnTheBackstopAndOnlyACatchCountsIt) {
  // A warm-up pull at a slow wheel: below ~90 rpm the drag floor caps the braking well under the close
  // band, so the fit never ends the drive and without the backstop no stroke is ever counted here. 100
  // rpm on a 16 magnet wheel is a pulse every 37.5 ms, and a +50 rpm/s pull lifts it 30 rpm - above
  // the rise confirmation, nowhere near what a hard brake looks like.
  RowingProbe rower(16);
  uint32_t now_ms = 10000;
  float rpm = run_rpm_ramp(rower, now_ms, 100.0f, 0.0f, 2000);  // the wheel steady: no drive, no stroke
  EXPECT_FALSE(rower.in_drive_phase());
  rpm = run_rpm_ramp(rower, now_ms, rpm, 50.0f, 700);  // the catch: the fit opens the drive
  EXPECT_TRUE(rower.in_drive_phase());
  rpm = run_rpm_ramp(rower, now_ms, rpm, -6.0f, 3000);  // a release the close band never reaches
  EXPECT_FALSE(rower.in_drive_phase()) << "the backstop should have ended the drive at 2 s";
  EXPECT_EQ(rower.stroke_count(), 0u);                 // and it counted nothing by itself
  rpm = run_rpm_ramp(rower, now_ms, rpm, 50.0f, 600);  // the catch after it is what counts that drive
  EXPECT_EQ(rower.stroke_count(), 1u);
  rpm = run_rpm_ramp(rower, now_ms, rpm, -6.0f, 3000);  // the second drive closes the same way
  run_rpm_ramp(rower, now_ms, rpm, -2.0f, 1500);        // and no third catch means no third stroke
  EXPECT_EQ(rower.stroke_count(), 1u);

  // The same shape with no rise behind the wobble: closing a drive and counting it ride the same rise
  // confirmation, so the clock does not close an unconfirmed drive either. It sits open, the quiet
  // spell never hands it a catch, and the whole spell counts nothing.
  RowingProbe quiet(16);
  now_ms = 10000;
  rpm = run_rpm_ramp(quiet, now_ms, 100.0f, 0.0f, 1000);
  rpm = run_rpm_ramp(quiet, now_ms, rpm, 45.0f, 200);  // 9 rpm of wheel: under the confirmation
  EXPECT_TRUE(quiet.in_drive_phase());
  rpm = run_rpm_ramp(quiet, now_ms, rpm, -4.0f, 2500);
  // The clock on its own still will not end it, but the cord will: this wobble has paid out more cord
  // than a pull on this machine can take out. Ending the phase is not counting a stroke, which the next
  // two lines confirm.
  EXPECT_FALSE(quiet.in_drive_phase()) << "a drive that ran past a pull's cord ends at the bound";
  run_rpm_ramp(quiet, now_ms, rpm, 15.0f, 500);  // bumps under the band that opens a drive
  run_rpm_ramp(quiet, now_ms, rpm + 7.0f, -3.0f, 500);
  EXPECT_EQ(quiet.stroke_count(), 0u) << "a drive needs a catch to count, not just a closing clock";
}

TEST(RowingPhase, ADriveUnderTheCordFloorEndsItsPhaseAndEarnsNothing) {
  // A catch and a brake that ends the drive thirteen pulses later is 0.29 m of cord: under
  // MIN_DRIVE_CORD_M, so it is noise and not a pull. The wheel really turned over - 110 rpm of lift, so
  // the rise confirmation is not what refuses it - and the phase really ends, because a phase left open
  // swallows the next pull. What it must not do is leave anything behind: no stroke, no published
  // length, no drag figure, no drive-mean watts, no stroke rate.
  //
  // 200 rpm on a 16 magnet wheel is a pulse every 18.8 ms. +1500 rpm/s for 80 ms is the catch; -80 rpm/s is
  // the brake, inside the deceleration floor at the wheel speed the catch reached, and the fit turns under
  // the close band inside it.
  RowingProbe rower(16);
  sensor::Sensor drive_length, stroke_rate, handle_power, drag;
  rower.set_drive_length_sensor(&drive_length);
  rower.set_stroke_rate_sensor(&stroke_rate);
  rower.set_handle_power_sensor(&handle_power);
  rower.set_drag_sensor(&drag);
  uint32_t now_ms = 10000;
  float rpm = run_rpm_ramp(rower, now_ms, 200.0f, 0.0f, 1000);
  rpm = run_rpm_ramp(rower, now_ms, rpm, 1500.0f, 80.0f);  // the catch
  EXPECT_TRUE(rower.in_drive_phase());
  rpm = run_rpm_ramp(rower, now_ms, rpm, -80.0f, 900.0f);  // the brake ends the drive under the floor
  EXPECT_FALSE(rower.in_drive_phase()) << "a braking wheel ends the phase whatever its length";
  EXPECT_EQ(rower.stroke_count(), 0u);
  EXPECT_FALSE(drive_length.has_state());
  EXPECT_FALSE(stroke_rate.has_state());
  EXPECT_FALSE(handle_power.has_state());
  EXPECT_FALSE(drag.has_state());
  // The pull after it is a real one: the wheel is only held, not braked, so the drive runs on until the
  // slide's cord stops it - 48 pulses, 1.08 m.
  rpm = run_rpm_ramp(rower, now_ms, rpm, 1500.0f, 80.0f);
  EXPECT_EQ(rower.stroke_count(), 0u) << "the short drive paid for nothing";
  rpm = run_rpm_ramp(rower, now_ms, rpm, -6.0f, 500.0f);
  EXPECT_NEAR(drive_length.get_state(), 48 * TWO_PI_RAD * DEFAULT_DRUM_RADIUS / 16.0f, 1e-3f);
  // A recovery the release gate can see, then the catch that counts the drive behind it.
  rpm = run_rpm_ramp(rower, now_ms, rpm, -80.0f, 900.0f);
  run_rpm_ramp(rower, now_ms, rpm, 1500.0f, 80.0f);
  EXPECT_EQ(rower.stroke_count(), 1u);
  EXPECT_TRUE(handle_power.has_state());
  // The session's watt hours are the joules of the drives that counted: a counted drive adds some,
  // and the uncounted ones above added none.
  EXPECT_GT(rower.work_wh(), 0.0f);

  // The same thirteen-pulse drive on a rig with no slide: set_max_drive_cord_m(0) says the cord a drive
  // pays out means nothing here, which turns both bounds off, and the drive counts on its lift alone.
  RowingProbe slideless(16);
  slideless.set_max_drive_cord_m(0.0f);
  now_ms = 10000;
  rpm = run_rpm_ramp(slideless, now_ms, 200.0f, 0.0f, 1000);
  rpm = run_rpm_ramp(slideless, now_ms, rpm, 1500.0f, 80.0f);
  rpm = run_rpm_ramp(slideless, now_ms, rpm, -80.0f, 900.0f);
  EXPECT_FALSE(slideless.in_drive_phase());
  run_rpm_ramp(slideless, now_ms, rpm, 1500.0f, 80.0f);
  EXPECT_EQ(slideless.stroke_count(), 1u) << "with no slide the drive counts on its lift alone";
}

TEST(RowingPhase, TheMetronomeCaptureReplaysOneDrivePerPull) {
  // A `pulse/debug` capture taken while a 16 spm metronome ran, replayed as edges: the gaps the device
  // logged between edges, in milliseconds. It is the reference for the cycle machine because the
  // metronome says how many strokes there were: 3447 gaps spanning 96.4 s, of which 81.1 s has the
  // flywheel turning, and the filtered rpm rises and falls 21 times, a median 3.74 s apart. The widths
  // the device logged are not replayed: 56 of them disagree with the edge clock by over 5 ms.
  static constexpr uint16_t GAP_MS[3447] = {
      336, 85,  63,  52,  44,  39,  37,  35,  32,  32,  30,  29,  26,  27,  25,  24,  23,  22,  22,  23,  21,  22,  21,
      23,  21,  22,  20,  19,  17,  18,  17,  18,  17,  18,  18,  20,  18,  18,  18,  19,  18,  19,  19,  19,  17,  18,
      17,  18,  19,  18,  20,  20,  20,  21,  20,  20,  20,  21,  20,  21,  20,  22,  22,  22,  23,  23,  23,  24,  22,
      22,  22,  22,  22,  22,  24,  25,  23,  26,  24,  24,  27,  26,  26,  27,  26,  25,  26,  26,  26,  28,  29,  29,
      28,  28,  29,  30,  29,  29,  29,  30,  29,  29,  29,  31,  29,  33,  33,  34,  32,  33,  33,  33,  34,  33,  34,
      36,  32,  34,  34,  36,  36,  38,  36,  38,  37,  39,  37,  39,  38,  38,  38,  40,  38,  38,  39,  41,  40,  41,
      34,  37,  30,  28,  24,  23,  23,  23,  22,  22,  20,  20,  20,  21,  20,  20,  20,  20,  19,  19,  18,  18,  18,
      17,  18,  17,  17,  16,  17,  17,  16,  17,  16,  16,  16,  16,  15,  16,  16,  16,  16,  16,  15,  16,  15,  16,
      16,  16,  16,  16,  16,  17,  17,  17,  18,  19,  18,  19,  17,  17,  17,  18,  17,  18,  18,  19,  18,  20,  19,
      19,  19,  19,  19,  20,  19,  19,  19,  20,  20,  22,  22,  22,  21,  22,  22,  22,  22,  22,  22,  24,  21,  22,
      22,  24,  23,  24,  25,  24,  24,  25,  23,  25,  25,  24,  25,  27,  26,  26,  25,  28,  27,  29,  28,  29,  27,
      29,  27,  28,  28,  29,  29,  31,  29,  29,  30,  31,  31,  31,  32,  32,  31,  33,  32,  32,  33,  34,  33,  36,
      33,  35,  34,  36,  35,  36,  31,  30,  29,  28,  25,  24,  23,  23,  22,  22,  21,  20,  21,  20,  20,  21,  20,
      20,  18,  20,  18,  18,  18,  18,  18,  18,  17,  16,  17,  18,  17,  17,  17,  17,  16,  17,  16,  16,  16,  16,
      17,  17,  16,  17,  16,  16,  16,  17,  16,  17,  17,  17,  17,  18,  18,  20,  19,  19,  17,  18,  18,  18,  18,
      19,  19,  19,  19,  20,  19,  20,  20,  20,  20,  21,  19,  20,  20,  22,  21,  22,  22,  22,  22,  24,  22,  23,
      23,  22,  23,  24,  23,  23,  24,  24,  24,  25,  25,  25,  25,  26,  25,  25,  25,  26,  26,  28,  27,  27,  27,
      29,  28,  29,  29,  30,  29,  29,  29,  29,  29,  30,  31,  32,  30,  31,  31,  33,  32,  33,  33,  32,  32,  34,
      34,  34,  34,  35,  35,  37,  35,  36,  36,  37,  37,  38,  38,  38,  36,  39,  31,  31,  32,  28,  26,  25,  22,
      23,  21,  23,  21,  21,  22,  22,  20,  21,  20,  20,  20,  19,  19,  19,  19,  17,  18,  18,  17,  18,  18,  18,
      16,  18,  16,  17,  16,  17,  17,  17,  16,  16,  16,  17,  16,  17,  17,  17,  15,  17,  16,  17,  17,  17,  18,
      19,  18,  19,  18,  18,  18,  18,  19,  19,  17,  20,  18,  20,  19,  20,  21,  21,  19,  20,  19,  20,  20,  21,
      21,  21,  21,  22,  22,  22,  24,  22,  24,  24,  22,  22,  22,  24,  23,  24,  25,  25,  24,  24,  25,  26,  25,
      26,  25,  27,  24,  25,  26,  27,  27,  29,  29,  29,  28,  29,  29,  30,  29,  29,  30,  30,  29,  29,  29,  32,
      31,  33,  33,  32,  32,  33,  32,  33,  34,  34,  33,  36,  33,  34,  35,  36,  35,  38,  38,  38,  37,  39,  37,
      38,  37,  38,  39,  40,  38,  34,  30,  34,  29,  27,  26,  24,  23,  24,  22,  22,  22,  21,  22,  21,  20,  20,
      20,  20,  19,  19,  19,  19,  18,  18,  18,  17,  18,  18,  18,  17,  17,  16,  16,  17,  16,  17,  17,  17,  16,
      17,  16,  17,  16,  17,  17,  16,  16,  16,  16,  17,  17,  18,  18,  18,  18,  20,  18,  18,  18,  19,  18,  19,
      19,  18,  19,  19,  19,  20,  20,  21,  19,  21,  20,  20,  20,  20,  21,  23,  21,  22,  21,  23,  23,  23,  23,
      24,  22,  24,  22,  22,  24,  24,  25,  25,  25,  24,  24,  26,  24,  26,  26,  26,  25,  26,  26,  27,  27,  29,
      28,  30,  29,  28,  28,  29,  28,  30,  30,  30,  29,  31,  30,  31,  32,  31,  33,  34,  31,  32,  32,  33,  33,
      33,  35,  34,  34,  37,  35,  36,  36,  37,  37,  39,  36,  37,  36,  38,  37,  39,  40,  39,  39,  40,  40,  35,
      33,  34,  30,  27,  24,  24,  23,  23,  21,  22,  22,  21,  20,  22,  20,  20,  20,  20,  20,  19,  19,  18,  17,
      19,  17,  19,  18,  18,  17,  18,  17,  17,  17,  17,  17,  17,  16,  16,  16,  16,  16,  17,  17,  16,  16,  17,
      16,  17,  17,  17,  17,  18,  17,  18,  18,  19,  18,  19,  19,  18,  18,  19,  19,  18,  20,  19,  20,  21,  19,
      20,  19,  20,  20,  20,  21,  21,  20,  22,  22,  22,  22,  23,  23,  24,  23,  22,  22,  23,  23,  24,  24,  24,
      24,  24,  24,  26,  25,  25,  26,  26,  25,  24,  26,  26,  26,  28,  29,  28,  28,  28,  28,  30,  30,  28,  31,
      30,  28,  29,  29,  30,  31,  32,  32,  32,  31,  33,  32,  33,  33,  34,  33,  35,  34,  33,  34,  36,  34,  37,
      37,  38,  36,  39,  37,  38,  37,  38,  38,  40,  37,  38,  38,  40,  40,  41,  43,  39,  30,  36,  29,  27,  24,
      24,  23,  24,  21,  21,  21,  22,  21,  21,  21,  21,  19,  21,  19,  19,  18,  19,  18,  18,  18,  17,  16,  18,
      17,  17,  17,  16,  16,  16,  16,  16,  16,  16,  17,  16,  15,  16,  15,  17,  16,  16,  16,  16,  16,  16,  16,
      17,  17,  17,  18,  19,  18,  17,  18,  17,  18,  17,  18,  19,  17,  19,  19,  18,  19,  20,  20,  20,  19,  19,
      18,  20,  19,  21,  22,  21,  21,  22,  21,  22,  22,  22,  23,  23,  21,  22,  21,  23,  22,  25,  24,  24,  23,
      25,  24,  25,  24,  25,  25,  25,  25,  24,  25,  28,  27,  28,  28,  29,  27,  28,  28,  28,  29,  28,  28,  30,
      28,  28,  30,  31,  31,  31,  32,  32,  30,  32,  31,  32,  33,  32,  34,  35,  33,  33,  34,  36,  35,  36,  38,
      36,  36,  37,  36,  36,  36,  37,  38,  39,  38,  38,  38,  40,  40,  43,  42,  42,  34,  34,  31,  27,  24,  23,
      23,  23,  21,  20,  20,  21,  21,  20,  21,  20,  19,  20,  19,  19,  19,  18,  18,  18,  17,  17,  16,  17,  17,
      17,  17,  17,  16,  16,  16,  16,  15,  15,  16,  16,  15,  15,  15,  16,  16,  16,  17,  16,  15,  16,  16,  16,
      16,  17,  17,  18,  18,  17,  17,  18,  17,  18,  17,  18,  17,  18,  18,  18,  19,  19,  19,  20,  19,  19,  19,
      19,  19,  20,  20,  21,  20,  21,  21,  21,  22,  22,  22,  23,  21,  21,  21,  22,  22,  24,  23,  24,  23,  23,
      24,  24,  24,  24,  25,  25,  24,  23,  25,  26,  26,  28,  27,  28,  27,  27,  27,  28,  28,  28,  28,  29,  27,
      27,  28,  30,  30,  31,  31,  32,  30,  31,  30,  32,  32,  32,  33,  34,  32,  32,  33,  35,  33,  36,  36,  37,
      34,  37,  35,  35,  36,  36,  37,  38,  36,  37,  37,  40,  38,  41,  42,  41,  40,  43,  40,  40,  34,  35,  33,
      28,  24,  22,  21,  22,  20,  21,  21,  21,  19,  21,  20,  20,  19,  20,  19,  20,  17,  18,  17,  17,  17,  18,
      17,  17,  16,  17,  16,  16,  16,  16,  15,  16,  15,  15,  15,  15,  15,  16,  16,  16,  15,  16,  16,  15,  16,
      16,  16,  16,  16,  16,  17,  17,  17,  18,  18,  17,  17,  17,  17,  17,  18,  18,  18,  19,  18,  18,  19,  19,
      19,  19,  19,  19,  18,  20,  20,  20,  21,  20,  22,  21,  21,  21,  22,  22,  21,  21,  22,  21,  22,  24,  22,
      23,  23,  23,  23,  25,  23,  23,  24,  24,  24,  25,  25,  26,  25,  27,  27,  27,  27,  27,  27,  28,  26,  27,
      26,  29,  27,  29,  30,  29,  29,  30,  30,  30,  31,  31,  30,  33,  30,  31,  31,  32,  31,  34,  35,  34,  34,
      35,  35,  35,  34,  35,  35,  36,  35,  34,  36,  36,  37,  38,  40,  39,  38,  41,  34,  31,  33,  26,  25,  22,
      21,  21,  20,  21,  20,  20,  20,  21,  19,  19,  19,  19,  20,  18,  18,  19,  17,  16,  17,  17,  17,  17,  17,
      17,  16,  16,  16,  16,  16,  16,  16,  15,  15,  15,  15,  16,  15,  16,  16,  16,  15,  16,  15,  16,  16,  16,
      16,  17,  17,  16,  18,  18,  16,  18,  17,  17,  17,  18,  17,  18,  18,  18,  19,  19,  18,  19,  18,  20,  18,
      19,  20,  20,  20,  20,  20,  21,  21,  21,  22,  22,  21,  21,  21,  21,  22,  22,  23,  23,  22,  23,  23,  23,
      24,  23,  24,  25,  22,  24,  23,  25,  25,  27,  26,  27,  26,  27,  27,  27,  27,  27,  28,  28,  27,  26,  27,
      29,  28,  30,  31,  30,  29,  31,  29,  31,  31,  31,  31,  33,  31,  31,  32,  34,  32,  35,  35,  35,  34,  36,
      34,  35,  34,  36,  35,  37,  35,  36,  36,  38,  37,  37,  31,  34,  28,  26,  22,  22,  22,  22,  21,  21,  19,
      20,  19,  20,  19,  20,  19,  20,  18,  19,  17,  18,  17,  17,  17,  18,  16,  16,  16,  17,  16,  16,  17,  16,
      15,  16,  16,  15,  16,  16,  15,  17,  15,  15,  15,  16,  15,  16,  15,  16,  16,  16,  16,  17,  18,  17,  19,
      18,  17,  16,  17,  17,  17,  18,  18,  18,  18,  19,  18,  19,  19,  20,  18,  20,  18,  18,  19,  21,  20,  21,
      21,  21,  20,  22,  22,  21,  22,  21,  22,  22,  21,  22,  22,  23,  23,  24,  23,  24,  23,  24,  24,  24,  24,
      24,  24,  26,  24,  26,  26,  28,  26,  28,  27,  28,  26,  28,  28,  27,  27,  28,  29,  30,  28,  29,  29,  31,
      31,  31,  31,  31,  30,  31,  31,  32,  33,  32,  34,  35,  33,  33,  34,  35,  34,  36,  36,  36,  34,  37,  35,
      36,  37,  37,  38,  39,  37,  38,  33,  32,  31,  27,  25,  23,  21,  22,  21,  21,  20,  20,  21,  21,  19,  19,
      19,  19,  19,  19,  18,  18,  17,  18,  17,  17,  17,  16,  17,  17,  16,  16,  15,  16,  16,  16,  16,  16,  15,
      16,  15,  16,  16,  15,  16,  16,  15,  15,  15,  16,  16,  16,  17,  17,  16,  18,  18,  18,  17,  17,  18,  17,
      17,  18,  17,  18,  18,  18,  19,  19,  18,  20,  18,  19,  19,  18,  20,  20,  20,  20,  20,  21,  21,  22,  22,
      22,  21,  22,  21,  21,  22,  22,  23,  23,  23,  23,  22,  24,  23,  23,  25,  24,  23,  24,  24,  24,  26,  26,
      27,  28,  26,  26,  27,  27,  27,  27,  28,  28,  27,  28,  28,  28,  29,  30,  30,  31,  30,  29,  30,  31,  30,
      31,  31,  32,  32,  33,  33,  34,  33,  34,  35,  36,  33,  35,  34,  35,  34,  36,  36,  37,  35,  38,  37,  37,
      39,  36,  32,  34,  29,  25,  22,  23,  21,  22,  22,  21,  19,  21,  19,  20,  20,  19,  20,  19,  18,  18,  18,
      17,  17,  18,  17,  17,  16,  17,  16,  16,  16,  16,  16,  16,  15,  15,  15,  15,  15,  16,  16,  15,  15,  16,
      16,  15,  16,  15,  15,  16,  16,  15,  15,  17,  16,  18,  18,  17,  17,  17,  17,  16,  17,  17,  18,  19,  17,
      17,  18,  19,  18,  19,  19,  19,  18,  19,  19,  19,  20,  20,  20,  21,  21,  20,  21,  21,  21,  22,  21,  21,
      21,  22,  21,  22,  23,  23,  22,  24,  23,  23,  23,  23,  23,  24,  24,  25,  24,  25,  26,  26,  26,  27,  26,
      28,  26,  26,  26,  27,  25,  28,  28,  29,  28,  29,  29,  29,  30,  30,  31,  31,  29,  29,  30,  31,  31,  32,
      32,  33,  33,  34,  34,  34,  34,  34,  34,  36,  33,  33,  34,  35,  34,  37,  38,  38,  37,  39,  38,  35,  30,
      32,  27,  25,  21,  21,  21,  22,  20,  21,  20,  21,  19,  21,  19,  20,  19,  19,  19,  19,  18,  17,  17,  17,
      17,  17,  17,  17,  16,  17,  16,  16,  16,  17,  15,  16,  15,  15,  15,  16,  15,  16,  16,  16,  15,  16,  15,
      16,  16,  15,  16,  17,  16,  16,  17,  18,  17,  18,  17,  18,  16,  18,  17,  17,  18,  18,  19,  18,  18,  19,
      18,  19,  19,  19,  19,  19,  19,  21,  20,  20,  21,  21,  21,  23,  21,  22,  21,  22,  21,  21,  22,  23,  21,
      24,  22,  23,  23,  23,  24,  25,  24,  23,  24,  24,  24,  25,  26,  26,  26,  27,  27,  26,  27,  28,  28,  28,
      27,  27,  27,  28,  28,  29,  29,  31,  29,  31,  29,  30,  31,  30,  32,  33,  30,  31,  32,  33,  33,  34,  33,
      35,  34,  36,  35,  34,  36,  35,  35,  37,  35,  35,  35,  37,  37,  38,  40,  40,  38,  40,  33,  32,  33,  29,
      26,  24,  22,  22,  21,  22,  21,  21,  21,  21,  20,  21,  19,  20,  20,  19,  19,  19,  18,  17,  17,  18,  17,
      17,  18,  17,  16,  16,  16,  17,  16,  16,  16,  16,  15,  15,  16,  16,  15,  16,  16,  17,  15,  16,  15,  16,
      16,  16,  17,  17,  16,  17,  17,  18,  17,  18,  18,  17,  17,  18,  17,  18,  18,  18,  20,  19,  18,  19,  19,
      19,  19,  19,  19,  20,  19,  21,  21,  20,  22,  21,  22,  22,  22,  22,  21,  22,  21,  22,  23,  23,  22,  24,
      23,  23,  23,  24,  25,  25,  23,  24,  24,  25,  24,  26,  26,  28,  26,  28,  26,  27,  28,  27,  28,  29,  27,
      28,  27,  29,  28,  30,  30,  31,  29,  32,  30,  31,  31,  31,  32,  33,  31,  32,  32,  33,  34,  34,  35,  36,
      34,  37,  34,  36,  35,  36,  36,  37,  35,  36,  37,  37,  38,  40,  40,  40,  39,  42,  39,  40,  41,  38,  32,
      37,  29,  25,  23,  23,  21,  22,  22,  21,  19,  21,  20,  20,  20,  19,  20,  20,  18,  18,  18,  17,  17,  18,
      17,  17,  16,  17,  17,  16,  16,  16,  17,  16,  15,  15,  15,  16,  15,  15,  16,  16,  15,  16,  15,  15,  16,
      16,  15,  17,  15,  15,  16,  17,  16,  18,  17,  18,  17,  17,  17,  17,  17,  18,  18,  18,  17,  18,  18,  18,
      18,  19,  20,  19,  18,  19,  19,  20,  20,  20,  20,  22,  20,  21,  20,  22,  21,  22,  22,  21,  21,  22,  21,
      22,  22,  23,  23,  24,  23,  23,  24,  24,  23,  24,  24,  25,  24,  26,  25,  26,  26,  27,  27,  27,  27,  27,
      26,  28,  26,  28,  28,  29,  27,  30,  29,  29,  30,  30,  31,  31,  31,  29,  31,  31,  31,  32,  33,  33,  32,
      35,  34,  34,  34,  35,  35,  36,  34,  34,  34,  35,  35,  38,  37,  38,  37,  39,  38,  39,  39,  40,  40,  41,
      35,  31,  32,  28,  23,  23,  22,  22,  21,  21,  20,  20,  21,  20,  21,  20,  19,  19,  19,  19,  19,  18,  18,
      18,  16,  18,  17,  17,  17,  16,  17,  17,  16,  15,  16,  15,  16,  16,  15,  16,  16,  16,  16,  16,  16,  15,
      16,  16,  15,  16,  15,  16,  16,  17,  17,  17,  17,  18,  18,  17,  17,  18,  18,  18,  17,  17,  18,  18,  18,
      19,  19,  19,  19,  19,  19,  19,  19,  19,  20,  22,  20,  20,  20,  22,  21,  22,  22,  22,  21,  22,  21,  22,
      22,  22,  23,  24,  23,  23,  23,  24,  24,  24,  24,  25,  23,  25,  24,  26,  25,  27,  27,  28,  27,  26,  27,
      28,  27,  27,  29,  28,  27,  29,  28,  29,  30,  30,  31,  31,  31,  30,  30,  31,  31,  32,  32,  32,  32,  34,
      34,  34,  34,  34,  36,  36,  34,  35,  34,  35,  35,  37,  37,  37,  37,  38,  38,  38,  39,  39,  41,  33,  33,
      30,  26,  23,  22,  22,  21,  21,  20,  20,  20,  20,  20,  19,  20,  20,  18,  19,  18,  18,  17,  18,  18,  17,
      16,  17,  16,  17,  16,  16,  17,  16,  16,  15,  15,  16,  15,  15,  16,  15,  15,  16,  15,  16,  15,  15,  16,
      16,  15,  15,  16,  16,  16,  16,  18,  17,  17,  17,  17,  17,  17,  17,  18,  18,  17,  17,  18,  18,  17,  19,
      19,  19,  18,  19,  19,  19,  19,  19,  21,  21,  20,  20,  20,  21,  21,  21,  22,  22,  20,  22,  21,  22,  21,
      23,  22,  24,  23,  22,  23,  24,  23,  24,  24,  24,  23,  26,  24,  25,  26,  26,  27,  28,  26,  26,  26,  28,
      26,  28,  27,  28,  27,  29,  28,  29,  29,  30,  30,  31,  29,  30,  30,  31,  30,  32,  32,  32,  31,  34,  34,
      33,  35,  34,  35,  35,  34,  34,  34,  35,  34,  36,  37,  38,  36,  38,  37,  38,  39,  38,  40,  39,  31,  33,
      29,  26,  23,  22,  22,  22,  20,  20,  20,  20,  20,  19,  20,  20,  19,  18,  19,  18,  18,  18,  18,  17,  16,
      17,  17,  16,  17,  16,  16,  17,  15,  15,  16,  15,  15,  16,  16,  16,  15,  16,  15,  16,  15,  16,  15,  16,
      15,  16,  15,  16,  17,  17,  17,  18,  17,  18,  16,  17,  17,  18,  18,  18,  17,  17,  18,  18,  18,  19,  19,
      19,  18,  19,  19,  19,  19,  20,  21,  21,  20,  21,  20,  22,  21,  22,  22,  22,  20,  22,  22,  22,  22,  22,
      23,  25,  22,  23,  23,  24,  23,  24,  24,  25,  23,  25,  25,  26,  26,  27,  27,  29,  26,  26,  27,  27,  27,
      27,  29,  28,  27,  30,  28,  29,  30,  30,  31,  32,  29,  30,  30,  31,  30,  33,  32,  33,  32,  35,  33,  34,
      34,  35,  35,  36,  34,  34,  34,  35,  35,  37,  37,  38,  36,  39,  37,  38,  40,  37,  30,  36,  28,  24,  23,
      22,  21,  21,  21,  21,  19,  20,  20,  19,  20,  19,  20,  19,  18,  18,  17,  18,  17,  17,  17,  17,  16,  16,
      16,  16,  16,  16,  16,  16,  15,  15,  15,  15,  15,  15,  16,  15,  15,  16,  15,  15,  16,  15,  15,  16,  15,
      15,  15,  17,  16,  17,  17,  18,  16,  17,  17,  16,  17,  18,  17,  18,  17,  17,  17,  18,  18,  19,  19,  19,
      18,  18,  19,  19,  20,  19,  20,  21,  20,  20,  21,  21,  21,  21,  22,  21,  20,  22,  21,  22,  22,  22,  23,
      24,  22,  23,  23,  23,  23,  24,  24,  24,  24,  25,  25,  25,  26,  26,  27,  27,  26,  26,  26,  27,  27,  26,
      28,  29,  27,  29,  28,  29,  29,  30,  30,  31,  30,  29,  30,  30,  31,  32,  32,  32,  32,  34,  33,  34,  33,
      35,  34,  36,  33,  33,  34,  35,  35,  36,  38,  37,  36,  39,  37,  38,  38,  39,  40,  36,  30,  32,  27,  25,
      21,  22,  22,  21,  20,  20,  19,  20,  20,  19,  20,  19,  19,  18,  18,  18,  17,  17,  18,  16,  16,  17,  16,
      16,  17,  16,  16,  16,  15,  16,  15,  15,  15,  15,  16,  15,  15,  15,  15,  15,  16,  15,  15,  16,  15,  15,
      15,  16,  15,  17,  16,  17,  16,  18,  17,  16,  17,  17,  18,  18,  16,  17,  17,  18,  17,  19,  18,  19,  17,
      19,  19,  18,  19,  19,  20,  21,  19,  20,  20,  20,  21,  21,  21,  22,  20,  22,  20,  21,  22,  22,  22,  23,
      22,  23,  22,  23,  23,  23,  24,  24,  23,  24,  24,  25,  25,  26,  26,  27,  25,  26,  26,  27,  26,  27,  28,
      27,  27,  28,  27,  28,  29,  29,  29,  31,  29,  29,  29,  31,  29,  32,  32,  32,  30,  34,  31,  33,  33,  34,
      35,  36,  33,  33,  34,  35,  34,  36,  36,  36,  35,  38,  36,  38,  38,  39,  40,  40,  39,  37,  39,  41,  40,
      41,  42,  42,  40,  44,  42,  43,  44,  45,  45,  46,  44,  42,  45,  46,  44,  47,  48,  47,  46,  49,  47,  50,
      50,  51,  51,  53,  50,  49,  51,  53,  51,  54,  54,  53,  52,  55,  54,  54,  58,  57,  59,  60,  56,  56,  57,
      61,  59,  60,  61,  60,  58,  63,  61,  63,  65,  65,  66,  69,  65,  62,  66,  68,  65,  68,  68,  68,  66,  71,
      69,  71,  73,  75,  77,  78,  74,  71,  73,  76,  74,  77,  79,  79,  77,  83,  81,  82,  85,  87,  86,  88,  82,
      79,  84,  88,  87,  92,  94,  94,  90,  95,  92,  93,  97,  97,  100, 106, 101, 97,  106, 108, 103, 107, 109, 110,
      105, 114, 112, 119, 123, 125, 127, 128, 122, 121, 134, 140, 134, 139, 141, 139, 136, 154, 155, 152, 162, 171, 175,
      188, 187, 174, 177, 197, 202, 212, 217, 210, 234, 254, 251, 283, 357, 380, 489, 540, 558, 619, 889};
  RowingProbe rower(16);
  sensor::Sensor drive_length;
  rower.set_drive_length_sensor(&drive_length);
  // The capture starts mid-session, with the flywheel already turning and its edges long behind the boot
  // clock: the first gap stands in for that silence, so the machine reads it as the stop before rowing
  // started rather than as a slow pulse.
  static constexpr uint32_t FIRST_GAP_MS = 1249469u;
  uint32_t now_ms = FIRST_GAP_MS;
  // The cord is read as each stroke is counted, which happens when the drive after it opens: by then the
  // drive that earned the stroke has published its own length.
  std::vector<float> cords;
  uint32_t counted = 0;
  for (const uint16_t gap_ms : GAP_MS) {
    now_ms += gap_ms;
    rower.feed_pulse(now_ms, static_cast<uint32_t>(gap_ms) * 1000u);
    rower.run_loop(now_ms);
    if (rower.stroke_count() != counted) {
      counted = rower.stroke_count();
      cords.push_back(drive_length.get_state());
    }
  }
  // One stroke per pull, and the capture holds 21 of them. Before this the machine answered 3.
  EXPECT_GE(rower.stroke_count(), 20u);
  EXPECT_LE(rower.stroke_count(), 22u);
  ASSERT_EQ(cords.size(), static_cast<size_t>(rower.stroke_count()));
  // A pull on this machine takes out 0.8-1.1 m of cord and cannot pass 1.2 m, so no drive that was
  // counted may be longer, and none of them may be a rounding artefact either.
  float shortest = cords.front();
  float longest = cords.front();
  for (const float cord_m : cords) {
    shortest = std::min(shortest, cord_m);
    longest = std::max(longest, cord_m);
  }
  // The 0.65 m floor only says a counted drive is not a rounding artefact; the machine's own bound is
  // MIN_DRIVE_CORD_M (0.50 m). The measured coast floor closes this capture's shortest drive four
  // edges earlier, 0.768 to 0.677 m, which is still a 30-edge pull and not an artefact.
  EXPECT_GE(shortest, 0.65f);
  EXPECT_LE(longest, MAX_DRIVE_CORD_M);
  // Nothing was lost reaching the phase machine: the capture's own Pulse-seq difference is constant
  // across all 3448 lines, and the replay never overfilled the queue either (3447 feeds, because the
  // gap array is the intervals between the logged edges).
  EXPECT_EQ(rower.pulse_count(), 3447u);
  EXPECT_EQ(rower.edges_dropped(), 0u);
  std::printf("metronome replay: %lu strokes, cord %.3f-%.3f m\n", static_cast<unsigned long>(rower.stroke_count()),
              shortest, longest);
}

TEST(RowingPhase, TheDragFloorIsWhatMakesTheStrokeRateReadTrue) {
  // The on-device clamp A/B (model.md §12) pinned as a host guard. These are the device's own raw edges
  // from one steady six-stroke span of the A/B capture's clamp-OFF rowing run (`ab-5aa71dbb1.RAW.jsonl`,
  // strokes 8..14): edge gap in ms and the logged pulse width, 16 magnets. Feed them both ways and the
  // only thing that moves is the drag floor:
  //   with the floor (the shipped default) the published stroke rate lands on the cadence the raw-edge
  //     counter implies for this span (19.65 spm);
  //   without it the measured cycle collapses and the rate overshoots that cadence by over 20 %.
  // Drop the floor and the default run stops reading true, so the first EXPECT fails. The widths agree
  // with the gaps here (unlike the metronome captures), so they are replayed as logged.
  static constexpr size_t AB_EDGES = 726;
  static constexpr uint16_t AB_GAP_MS[AB_EDGES] = {
      18, 16, 17, 16, 16, 16, 16, 16, 17, 15, 16, 16, 15, 16, 15, 16, 16, 15, 15, 15, 16, 15, 15, 16, 15, 14, 16, 15,
      15, 15, 15, 16, 16, 16, 16, 16, 17, 17, 17, 17, 16, 17, 17, 17, 17, 18, 19, 18, 19, 18, 18, 18, 19, 18, 19, 19,
      19, 18, 20, 19, 20, 20, 20, 20, 22, 20, 21, 20, 22, 20, 22, 21, 22, 22, 23, 22, 22, 22, 23, 23, 25, 23, 23, 22,
      24, 24, 24, 26, 25, 25, 26, 26, 25, 26, 26, 27, 28, 27, 26, 26, 28, 27, 28, 29, 29, 29, 30, 28, 29, 30, 29, 30,
      32, 29, 31, 30, 32, 31, 33, 34, 34, 27, 28, 28, 24, 22, 20, 20, 20, 18, 19, 18, 18, 19, 18, 19, 19, 17, 19, 17,
      18, 17, 17, 17, 17, 16, 15, 16, 16, 15, 16, 16, 16, 14, 16, 14, 15, 15, 15, 16, 16, 15, 15, 15, 15, 15, 15, 15,
      15, 14, 16, 15, 15, 16, 15, 16, 17, 17, 16, 17, 16, 16, 16, 17, 17, 17, 17, 17, 18, 18, 19, 18, 19, 18, 18, 18,
      18, 18, 20, 19, 20, 19, 20, 20, 20, 21, 20, 21, 21, 20, 20, 21, 21, 21, 22, 23, 22, 22, 23, 22, 23, 22, 23, 23,
      24, 23, 23, 24, 25, 24, 25, 26, 26, 25, 27, 25, 25, 26, 26, 27, 28, 27, 26, 27, 28, 28, 29, 30, 29, 29, 29, 29,
      29, 29, 31, 30, 32, 31, 31, 31, 32, 33, 33, 34, 34, 32, 29, 26, 28, 24, 22, 20, 21, 19, 19, 19, 19, 18, 19, 20,
      19, 18, 18, 18, 18, 18, 18, 17, 17, 17, 16, 15, 17, 15, 17, 16, 16, 15, 16, 15, 15, 16, 15, 16, 16, 15, 16, 15,
      16, 14, 16, 15, 16, 14, 16, 15, 16, 15, 16, 17, 17, 16, 17, 17, 17, 16, 17, 17, 17, 17, 18, 17, 18, 18, 19, 19,
      19, 18, 19, 18, 18, 19, 20, 20, 20, 19, 20, 20, 21, 20, 21, 21, 22, 20, 21, 21, 21, 22, 22, 22, 23, 22, 23, 23,
      22, 23, 23, 24, 25, 23, 23, 24, 25, 24, 27, 26, 27, 25, 27, 26, 26, 27, 26, 28, 29, 26, 27, 27, 29, 28, 29, 30,
      30, 29, 30, 29, 30, 30, 31, 31, 32, 31, 31, 32, 33, 32, 34, 34, 29, 27, 29, 23, 22, 21, 20, 20, 20, 19, 18, 18,
      19, 18, 19, 19, 18, 18, 18, 18, 17, 17, 17, 16, 17, 16, 15, 15, 17, 15, 17, 16, 15, 15, 16, 15, 15, 15, 16, 15,
      16, 15, 15, 15, 15, 15, 16, 15, 15, 15, 16, 15, 16, 16, 17, 17, 17, 17, 17, 16, 16, 17, 17, 18, 17, 17, 18, 17,
      18, 19, 19, 19, 19, 18, 18, 19, 19, 19, 20, 20, 20, 19, 21, 21, 20, 21, 21, 21, 22, 20, 21, 21, 22, 21, 23, 23,
      23, 21, 24, 22, 23, 24, 23, 24, 25, 24, 24, 24, 26, 24, 27, 26, 27, 25, 27, 26, 26, 27, 27, 28, 28, 27, 27, 28,
      29, 28, 30, 30, 29, 29, 31, 30, 30, 31, 31, 31, 33, 31, 32, 32, 33, 33, 30, 27, 29, 23, 22, 19, 19, 19, 19, 19,
      19, 18, 18, 18, 18, 18, 18, 18, 18, 17, 17, 17, 16, 16, 16, 16, 16, 15, 16, 15, 16, 15, 16, 15, 15, 15, 16, 15,
      15, 16, 15, 16, 15, 15, 15, 14, 15, 15, 15, 16, 16, 15, 16, 16, 16, 16, 18, 17, 17, 16, 17, 16, 17, 17, 18, 17,
      18, 18, 18, 18, 18, 19, 19, 18, 19, 19, 18, 19, 20, 19, 20, 21, 20, 20, 21, 21, 20, 20, 21, 21, 23, 21, 21, 22,
      22, 22, 23, 23, 23, 23, 23, 23, 23, 23, 24, 24, 26, 25, 24, 25, 25, 26, 26, 27, 26, 26, 27, 26, 26, 28, 28, 28,
      29, 28, 28, 28, 28, 29, 30, 30, 30, 29, 31, 31, 31, 31, 32, 32, 33, 32, 32, 33, 33, 27, 28, 28, 25, 21, 21, 20,
      19, 20, 19, 19, 20, 18, 19, 18, 19, 18, 19, 19, 18, 17, 18, 17, 17, 16, 17, 16, 17, 16, 16, 16, 17, 15,
  };
  static constexpr uint16_t AB_WIDTH_US[AB_EDGES] = {
      16356, 16909, 16949, 17616, 16408, 16383, 15698, 15868, 15105, 16802, 15728, 15848, 16108, 15361, 15386, 14939,
      14369, 15301, 15750, 16633, 15589, 15655, 14936, 15139, 14219, 15662, 14847, 15189, 15613, 15148, 15262, 15064,
      14619, 15652, 16363, 17560, 16673, 17109, 16590, 16459, 15700, 17657, 16993, 17300, 17741, 17028, 18199, 18161,
      16889, 18078, 18637, 19404, 18529, 18757, 18511, 18500, 17673, 19865, 19058, 19427, 20227, 19534, 19617, 20021,
      19635, 20700, 20960, 22326, 21315, 21040, 20667, 21290, 20200, 22864, 22274, 22723, 22936, 21931, 22125, 22546,
      21904, 23525, 23829, 24938, 23688, 24131, 23209, 24394, 23749, 26868, 25424, 26025, 26294, 25029, 26058, 25842,
      25231, 27054, 27483, 28693, 27350, 27850, 27329, 27282, 26995, 30281, 29196, 29616, 30126, 28877, 29404, 28931,
      28365, 30242, 31209, 32709, 31266, 31902, 31908, 32627, 31343, 33459, 25732, 29663, 26724, 22408, 20489, 19467,
      18440, 19345, 19365, 19826, 18572, 18876, 18203, 18306, 17327, 18960, 17931, 18208, 18299, 17169, 16930, 16350,
      15624, 16311, 16295, 16827, 15798, 16127, 15426, 15495, 14537, 15882, 14967, 15193, 15347, 14677, 14877, 14780,
      14412, 15499, 15783, 16392, 15406, 15414, 14671, 14670, 13750, 15357, 14822, 15262, 15673, 15184, 15494, 15541,
      15244, 16523, 16919, 18083, 16398, 16304, 15879, 16329, 15931, 17759, 17024, 17452, 17924, 17498, 18525, 18140,
      17100, 18238, 18616, 19137, 18165, 18576, 18808, 19058, 18475, 20510, 19366, 20033, 20800, 20085, 20353, 20322,
      19283, 20071, 20764, 22022, 21275, 21380, 21567, 21545, 20986, 23273, 22637, 22803, 23096, 21837, 22380, 22483,
      21717, 23241, 23758, 25740, 24518, 25062, 23960, 25188, 24390, 27282, 25647, 26034, 26127, 24985, 25878, 25707,
      24921, 26907, 27532, 29501, 28023, 28586, 28012, 27931, 27504, 30509, 29144, 29379, 30079, 28920, 29615, 29434,
      28969, 30992, 31980, 33619, 32196, 32702, 32443, 33066, 31507, 34561, 31149, 26161, 29670, 25291, 22548, 20461,
      19156, 19895, 19984, 20585, 19174, 19264, 18390, 18471, 17654, 19382, 18321, 18640, 18716, 17707, 17466, 16824,
      15971, 16768, 16842, 17409, 16164, 16358, 15752, 15862, 14998, 16364, 15379, 15723, 15777, 15085, 15250, 15168,
      14716, 15569, 15892, 16602, 15626, 15536, 14876, 14942, 14206, 15807, 15122, 15640, 15914, 15364, 15704, 15639,
      15449, 16611, 17178, 18429, 16921, 16780, 16352, 16716, 16162, 18068, 17153, 17559, 18037, 17672, 18781, 18222,
      17385, 18580, 18971, 19594, 18623, 19013, 19124, 19314, 18760, 20635, 19610, 20077, 20934, 20348, 20507, 20763,
      19842, 20611, 21326, 22411, 21368, 21664, 21688, 21540, 21070, 23574, 22792, 22992, 23203, 22057, 23109, 22962,
      22259, 23613, 24482, 25919, 24677, 25168, 24255, 25571, 25022, 27691, 25951, 26391, 26606, 26056, 26733, 26218,
      25776, 27489, 28073, 29614, 28142, 28654, 27385, 28971, 28073, 31244, 29601, 30080, 30746, 29394, 30306, 29958,
      29311, 31357, 32222, 33777, 32483, 32999, 32643, 33275, 30229, 28241, 29209, 25980, 23443, 20848, 20311, 19516,
      18579, 19336, 19302, 19958, 18800, 18994, 18143, 18060, 17220, 19118, 17931, 18093, 17775, 16707, 16746, 16327,
      15514, 16161, 16195, 16933, 16050, 16157, 15530, 15470, 14675, 16144, 15252, 15463, 15567, 15007, 15299, 15035,
      14547, 15464, 15619, 16188, 15256, 15377, 14801, 14839, 14298, 15970, 15241, 15695, 16058, 15734, 16215, 16279,
      16040, 17037, 17640, 17522, 16587, 16847, 16594, 16800, 16245, 18168, 17397, 17886, 18334, 17907, 18793, 18424,
      17444, 18627, 18938, 19692, 19011, 19636, 19055, 19370, 18820, 20711, 19889, 20864, 21350, 20755, 20640, 20082,
      19598, 20926, 21615, 22877, 21946, 22097, 21205, 22039, 21605, 23711, 22432, 22950, 23143, 23150, 23460, 22929,
      22573, 24117, 25279, 26311, 25075, 24689, 25350, 25950, 25001, 27538, 25985, 26449, 26708, 26272, 26748, 26225,
      25883, 27687, 28395, 29996, 28649, 28973, 27646, 29068, 28029, 31163, 29683, 30410, 31138, 29987, 30832, 30438,
      29798, 31863, 32718, 34309, 32811, 33498, 31698, 25816, 27899, 27061, 22274, 20517, 20073, 19011, 18993, 18330,
      17402, 18391, 18827, 19529, 18285, 18337, 17631, 17761, 16700, 18264, 16862, 16806, 16963, 16086, 16097, 15549,
      14786, 15686, 16092, 16783, 15658, 15652, 15000, 15057, 14276, 15809, 14917, 15309, 15831, 15337, 15551, 15144,
      14318, 15231, 15497, 15859, 14834, 14974, 14656, 15106, 14481, 16191, 15430, 16026, 16603, 16189, 16966, 17138,
      15838, 16461, 16804, 17670, 16997, 17257, 16869, 17230, 16643, 18684, 17722, 18211, 18777, 18596, 18745, 17842,
      17197, 18457, 19195, 20385, 19408, 19924, 19652, 19538, 18993, 21320, 20659, 21003, 21239, 19841, 20312, 20382,
      20002, 21292, 22875, 23462, 22134, 21899, 22101, 22692, 21603, 23974, 22578, 23039, 23621, 22802, 23808, 23687,
      23163, 25088, 25509, 26721, 24584, 26145, 25672, 25828, 24899, 27398, 25916, 26605, 27116, 26480, 27673, 27592,
      25961, 28891, 28990, 30193, 28857, 28595, 28619, 29444, 28168, 31388, 29955, 30934, 31776, 30503, 31489, 31141,
      30378, 32451, 33258, 34637, 33052, 30931, 25872, 29242, 24317, 23773, 20832, 20575, 20601, 19419, 19362, 18732,
      17929, 18921, 19274, 19986, 18707, 18983, 18391, 18334, 17177, 18490, 17132, 17335, 17555, 16628, 16554, 16043,
      15534, 16446, 16706, 17351, 16165, 16317,
  };
  // Cadence the recorder's stroke-count rises imply over this span, strokes/min.
  static constexpr float TRUE_SPM = 19.65f;
  const auto published = [&](float max_deceleration) {
    RowingProbe rower(16, TEST_FILTER_US, TEST_TIMEOUT_US, max_deceleration);
    sensor::Sensor stroke_rate;
    rower.set_stroke_rate_sensor(&stroke_rate);
    uint32_t now_ms = 1000000u;
    for (size_t i = 0; i < AB_EDGES; i++) {
      now_ms += AB_GAP_MS[i];
      rower.feed_pulse(now_ms, AB_WIDTH_US[i]);
      rower.run_loop(now_ms);
    }
    return stroke_rate.get_state();
  };
  // With the floor the published rate is within ~10 % of the cadence the raw edges imply.
  const float with_floor = published(TEST_MAX_DECELERATION);
  // Without the floor the measured cycle shortens and the rate overshoots true by well over 20 %.
  const float without_floor = published(0.0f);
  EXPECT_NEAR(with_floor, TRUE_SPM, 2.0f) << "the floor keeps the published stroke rate true";
  EXPECT_GT(without_floor, TRUE_SPM * 1.2f) << "without it the stroke rate overshoots";
  std::printf("stroke-rate floor guard: with floor %.1f, without %.1f, true %.2f spm\n", with_floor, without_floor,
              TRUE_SPM);
}

TEST(RowingPhase, ASecondMetronomeCaptureReplaysOneDrivePerPull) {
  // A second 16 spm capture, taken with this branch's cord bound already on the device: 2177 edges over
  // 54.6 s with the flywheel turning, 14.7 metronome pulls inside that span. The device answered 14
  // strokes and published 15 cord lengths of 0.93-1.15 m, five of them at or past 1.10 m - the drives
  // the new 1.1 m bound now cuts. As in the first capture, the widths the device logged are not
  // replayed: rpm comes from the edge clock.
  static constexpr uint16_t GAP_MS[2176] = {
      143, 63, 57, 49, 49, 45, 43, 42, 40, 38, 38, 35, 35, 33, 33, 31, 31, 30, 29, 26, 28, 27, 27, 27, 25, 26, 26, 25,
      24,  24, 25, 24, 25, 25, 26, 23, 25, 23, 24, 23, 22, 23, 24, 23, 22, 23, 24, 23, 25, 26, 28, 25, 26, 25, 27, 27,
      27,  27, 29, 28, 27, 28, 30, 29, 29, 30, 28, 28, 30, 28, 30, 29, 31, 31, 32, 31, 32, 31, 33, 31, 34, 34, 34, 32,
      36,  33, 36, 36, 36, 38, 38, 36, 35, 37, 38, 37, 39, 38, 39, 36, 40, 39, 40, 41, 40, 41, 43, 41, 41, 41, 42, 43,
      44,  45, 44, 42, 34, 37, 32, 31, 28, 28, 28, 26, 25, 25, 25, 24, 25, 25, 24, 23, 24, 23, 23, 22, 22, 21, 22, 21,
      20,  20, 20, 21, 20, 21, 20, 18, 20, 18, 19, 19, 18, 18, 19, 17, 18, 17, 18, 18, 18, 19, 19, 18, 19, 18, 19, 18,
      19,  19, 20, 19, 20, 21, 21, 20, 21, 21, 21, 20, 21, 20, 21, 22, 21, 23, 23, 22, 22, 22, 23, 22, 23, 23, 23, 23,
      25,  24, 24, 25, 25, 26, 27, 26, 26, 25, 27, 25, 26, 27, 28, 26, 28, 27, 28, 29, 29, 29, 30, 29, 28, 29, 29, 29,
      31,  32, 32, 30, 33, 32, 33, 33, 34, 33, 35, 33, 32, 32, 34, 33, 36, 36, 36, 35, 37, 36, 37, 38, 38, 38, 39, 37,
      37,  38, 39, 39, 37, 33, 37, 31, 32, 28, 28, 27, 26, 26, 26, 25, 24, 24, 25, 24, 25, 24, 24, 23, 23, 22, 22, 22,
      21,  22, 21, 20, 21, 20, 21, 20, 20, 20, 20, 18, 20, 18, 19, 19, 18, 19, 19, 18, 18, 18, 19, 18, 19, 20, 19, 18,
      19,  19, 19, 19, 20, 20, 22, 21, 20, 21, 21, 21, 21, 21, 21, 21, 22, 21, 22, 22, 22, 24, 23, 22, 23, 22, 23, 23,
      24,  24, 25, 24, 25, 25, 26, 26, 27, 26, 28, 26, 26, 25, 27, 26, 29, 28, 28, 28, 29, 29, 30, 29, 29, 30, 30, 29,
      30,  30, 31, 31, 33, 33, 33, 33, 34, 34, 33, 34, 34, 33, 36, 34, 34, 34, 36, 35, 37, 37, 38, 37, 39, 38, 38, 39,
      38,  39, 41, 38, 39, 39, 42, 40, 43, 42, 34, 35, 34, 29, 27, 27, 26, 25, 25, 24, 23, 22, 24, 23, 24, 23, 23, 22,
      23,  22, 21, 20, 21, 21, 21, 19, 19, 20, 20, 19, 20, 19, 19, 18, 19, 18, 18, 18, 18, 18, 19, 18, 17, 18, 19, 18,
      18,  19, 18, 18, 18, 18, 19, 19, 19, 20, 21, 21, 20, 20, 21, 20, 20, 20, 21, 20, 22, 21, 21, 22, 22, 23, 23, 22,
      22,  21, 23, 22, 23, 24, 24, 24, 25, 24, 25, 26, 26, 26, 26, 25, 24, 25, 26, 27, 27, 28, 28, 27, 28, 28, 29, 28,
      28,  29, 29, 28, 29, 29, 31, 31, 32, 32, 32, 32, 34, 32, 33, 32, 32, 33, 34, 33, 34, 33, 35, 35, 36, 36, 37, 36,
      39,  36, 37, 37, 37, 38, 39, 37, 38, 39, 40, 40, 42, 43, 43, 40, 35, 34, 33, 29, 27, 26, 26, 24, 23, 23, 24, 22,
      24,  23, 23, 21, 23, 21, 22, 21, 21, 20, 21, 19, 19, 19, 20, 19, 19, 20, 19, 17, 19, 18, 18, 17, 18, 17, 18, 17,
      17,  17, 18, 17, 19, 18, 18, 17, 18, 17, 18, 18, 18, 19, 19, 19, 19, 20, 20, 19, 20, 20, 19, 19, 20, 20, 20, 21,
      21,  21, 22, 21, 21, 21, 22, 21, 22, 23, 22, 23, 24, 23, 24, 24, 24, 26, 25, 25, 24, 24, 24, 24, 26, 26, 27, 25,
      28,  26, 27, 28, 26, 29, 28, 27, 26, 27, 29, 29, 30, 31, 31, 29, 32, 32, 31, 32, 31, 32, 32, 30, 32, 31, 34, 32,
      35,  35, 33, 35, 36, 36, 35, 36, 36, 35, 38, 35, 36, 36, 38, 38, 40, 41, 40, 40, 41, 40, 40, 41, 35, 33, 35, 29,
      26,  25, 25, 24, 24, 24, 23, 23, 23, 22, 22, 23, 21, 22, 23, 20, 20, 20, 20, 19, 20, 20, 19, 18, 20, 18, 19, 18,
      18,  18, 18, 17, 18, 17, 17, 17, 18, 17, 18, 16, 18, 17, 18, 17, 18, 18, 18, 17, 18, 17, 19, 18, 19, 20, 20, 19,
      20,  19, 19, 19, 20, 21, 20, 20, 20, 20, 21, 20, 21, 22, 22, 20, 22, 21, 22, 23, 22, 23, 24, 23, 24, 23, 25, 25,
      25,  25, 25, 23, 25, 25, 25, 26, 26, 26, 28, 25, 27, 27, 27, 28, 28, 28, 27, 28, 30, 29, 29, 31, 30, 31, 33, 30,
      31,  30, 32, 31, 32, 32, 33, 32, 34, 33, 33, 35, 34, 36, 38, 33, 35, 35, 36, 36, 36, 38, 38, 37, 40, 38, 39, 39,
      40,  40, 42, 39, 40, 40, 41, 40, 41, 33, 37, 30, 29, 26, 26, 24, 24, 24, 24, 22, 22, 22, 22, 22, 22, 22, 21, 21,
      21,  20, 19, 20, 19, 20, 20, 18, 19, 18, 19, 18, 18, 18, 18, 17, 18, 17, 17, 18, 17, 17, 18, 16, 17, 17, 17, 17,
      18,  18, 17, 17, 18, 18, 18, 18, 19, 19, 21, 19, 19, 19, 19, 19, 19, 20, 20, 19, 21, 20, 20, 21, 21, 21, 22, 21,
      21,  20, 22, 21, 23, 23, 24, 22, 24, 23, 24, 24, 25, 24, 25, 24, 24, 24, 25, 24, 26, 27, 27, 25, 27, 26, 27, 27,
      28,  27, 29, 27, 27, 27, 30, 29, 31, 31, 31, 30, 31, 31, 32, 31, 31, 32, 32, 30, 32, 33, 33, 34, 34, 36, 34, 33,
      37,  36, 35, 36, 36, 36, 38, 36, 36, 37, 38, 38, 41, 40, 41, 39, 41, 40, 39, 33, 34, 33, 30, 25, 24, 24, 24, 23,
      23,  23, 23, 21, 22, 22, 21, 21, 21, 21, 22, 19, 19, 19, 19, 18, 19, 20, 18, 18, 19, 17, 18, 18, 17, 18, 17, 17,
      16,  17, 17, 16, 17, 17, 17, 17, 17, 17, 17, 17, 17, 18, 17, 17, 17, 18, 18, 19, 19, 20, 19, 18, 19, 19, 18, 20,
      19,  20, 20, 20, 19, 20, 21, 20, 21, 21, 21, 20, 21, 21, 22, 23, 22, 23, 24, 23, 23, 23, 25, 23, 24, 23, 25, 23,
      25,  24, 25, 25, 25, 26, 27, 26, 26, 25, 27, 26, 27, 27, 29, 27, 29, 29, 28, 30, 30, 31, 31, 30, 29, 30, 31, 29,
      31,  33, 32, 31, 33, 33, 33, 33, 35, 35, 35, 33, 34, 34, 36, 34, 37, 37, 38, 36, 39, 37, 38, 39, 39, 39, 40, 38,
      39,  38, 37, 30, 34, 29, 26, 23, 24, 23, 23, 22, 21, 22, 22, 21, 20, 20, 21, 20, 21, 20, 20, 18, 19, 18, 18, 19,
      18,  18, 18, 17, 17, 17, 18, 16, 18, 17, 17, 15, 17, 16, 16, 17, 16, 16, 17, 16, 16, 16, 16, 16, 17, 17, 16, 16,
      17,  17, 18, 17, 19, 19, 19, 17, 18, 18, 18, 18, 18, 19, 19, 18, 20, 19, 19, 21, 20, 20, 20, 19, 20, 20, 21, 21,
      21,  22, 22, 21, 23, 23, 22, 23, 22, 23, 23, 22, 23, 23, 24, 24, 24, 25, 25, 24, 26, 25, 25, 25, 25, 26, 27, 26,
      27,  27, 28, 27, 29, 29, 29, 28, 29, 29, 28, 29, 29, 30, 31, 31, 29, 31, 32, 31, 32, 33, 33, 32, 33, 32, 33, 33,
      34,  35, 36, 34, 35, 35, 37, 36, 37, 38, 38, 36, 38, 35, 28, 34, 28, 26, 25, 22, 22, 22, 22, 20, 22, 21, 22, 20,
      21,  20, 20, 20, 20, 20, 20, 18, 18, 18, 19, 17, 19, 18, 18, 17, 18, 17, 17, 17, 16, 17, 18, 16, 16, 16, 16, 16,
      17,  17, 16, 16, 17, 16, 17, 16, 17, 16, 18, 16, 17, 17, 19, 18, 19, 18, 19, 18, 18, 18, 18, 19, 20, 19, 20, 19,
      19,  19, 20, 20, 20, 20, 20, 20, 21, 21, 21, 22, 21, 23, 23, 23, 22, 23, 23, 22, 23, 23, 24, 23, 24, 23, 25, 25,
      24,  25, 27, 25, 24, 24, 26, 25, 27, 27, 27, 26, 29, 27, 29, 29, 29, 30, 30, 28, 27, 29, 30, 29, 31, 31, 31, 31,
      32,  31, 33, 33, 32, 33, 34, 32, 32, 32, 34, 34, 36, 36, 37, 35, 38, 36, 36, 38, 37, 37, 39, 29, 31, 31, 28, 24,
      24,  23, 23, 21, 22, 21, 20, 21, 21, 21, 21, 19, 20, 19, 19, 19, 19, 18, 18, 17, 19, 17, 17, 18, 17, 17, 17, 17,
      16,  15, 17, 15, 17, 16, 17, 16, 16, 16, 17, 16, 16, 16, 16, 16, 15, 16, 17, 16, 17, 17, 18, 16, 19, 18, 18, 18,
      17,  18, 19, 17, 18, 18, 19, 18, 19, 20, 20, 18, 20, 19, 20, 20, 19, 21, 21, 20, 21, 21, 22, 21, 23, 22, 23, 22,
      22,  21, 22, 23, 23, 24, 25, 22, 24, 24, 24, 25, 25, 25, 24, 24, 26, 25, 26, 27, 26, 28, 29, 27, 28, 27, 28, 28,
      28,  29, 29, 28, 30, 29, 29, 31, 30, 32, 33, 30, 31, 31, 32, 31, 32, 34, 33, 33, 35, 33, 35, 35, 35, 36, 37, 35,
      36,  35, 36, 36, 38, 38, 38, 31, 32, 31, 27, 24, 23, 23, 23, 21, 21, 21, 21, 21, 21, 22, 21, 19, 21, 20, 20, 20,
      19,  19, 20, 18, 18, 17, 19, 18, 18, 18, 17, 17, 17, 16, 17, 17, 17, 17, 17, 16, 17, 16, 17, 16, 18, 16, 17, 16,
      17,  16, 17, 17, 18, 17, 19, 17, 18, 19, 19, 18, 18, 19, 18, 18, 20, 19, 19, 20, 20, 20, 21, 20, 19, 20, 20, 20,
      21,  21, 22, 21, 22, 22, 22, 23, 23, 23, 25, 23, 22, 23, 23, 22, 25, 25, 25, 24, 26, 24, 24, 26, 26, 26, 27, 25,
      26,  25, 26, 27, 29, 29, 29, 28, 30, 29, 29, 30, 29, 30, 31, 29, 28, 30, 32, 31, 33, 33, 33, 30, 34, 33, 34, 33,
      34,  33, 36, 33, 34, 34, 36, 36, 38, 38, 38, 37, 38, 38, 37, 38, 38, 36, 32, 34, 29, 27, 25, 23, 24, 23, 23, 21,
      22,  21, 21, 21, 21, 21, 21, 20, 19, 20, 19, 18, 19, 19, 18, 18, 18, 18, 17, 18, 18, 17, 17, 17, 16, 16, 17, 17,
      17,  17, 16, 16, 17, 16, 17, 16, 17, 16, 18, 16, 16, 16, 17, 17, 18, 19, 18, 19, 19, 18, 18, 18, 19, 19, 19, 18,
      19,  19, 19, 19, 20, 21, 20, 20, 20, 20, 20, 20, 21, 22, 22, 22, 22, 21, 23, 23, 24, 23, 23, 22, 24, 22, 24, 23,
      24,  25, 26, 24, 25, 25, 25, 25, 26, 26, 27, 25, 27, 26, 27, 28, 29, 29, 30, 29, 28, 29, 29, 28, 30, 31, 30, 29,
      31,  30, 31, 33, 32, 33, 33, 33, 32, 32, 32, 33, 34, 35, 35, 35, 36, 35, 36, 37, 37, 38, 39, 36, 37, 36, 38, 37,
      32,  33, 32, 27, 26, 23, 23, 22, 22, 22, 22, 20, 20, 21, 21, 20, 20, 20, 20, 19, 20, 18, 18, 19, 17, 18, 19, 17,
      17,  17, 17, 17, 17, 17, 16, 16, 17, 17, 16, 16, 17, 16, 17, 16, 16, 16, 16, 16, 17, 17, 16, 16, 17, 17, 17, 18,
      18,  19, 20, 18, 17, 17, 19, 18, 19, 19, 18, 19, 19, 19, 20, 20, 20, 20, 21, 19, 20, 20, 21, 21, 21, 22, 22, 21,
      23,  22, 23, 23, 23, 23, 24, 22, 22, 23, 24, 24, 25, 25, 25, 24, 25, 25, 26, 25, 26, 26, 27, 25, 27, 27, 28, 28,
      29,  29, 28, 28, 31, 29, 29, 29, 29, 31, 30, 30, 31, 31, 32, 31, 33, 32, 33, 32, 34, 33, 33, 33, 35, 34, 36, 35,
      35,  34, 37, 36, 38, 39, 38, 36, 39, 37, 36, 30, 33, 30, 27, 23, 22, 22, 23, 21, 21, 22, 21, 20, 21, 20, 21, 20,
      20,  20, 20, 19, 18, 18, 18, 18, 18, 18, 18, 18, 17, 17, 17, 17, 17, 17, 17, 16, 16, 16, 17, 16, 16, 17, 17, 16,
      16,  16, 17, 16, 17, 17, 17, 16, 17, 17, 18, 18, 19, 19, 18, 18, 18, 18, 19, 18, 20, 19, 19, 19, 19, 19, 20, 20,
      20,  21, 20, 19, 22, 20, 22, 21, 22, 22, 24, 22, 22, 23, 22, 22, 24, 23, 23, 23, 24, 24, 24, 25, 25, 24, 27, 24,
      25,  23, 26, 25, 27, 27, 27, 27, 29, 27, 29, 29, 29, 29, 30, 28, 27, 29, 30, 29};
  RowingProbe rower(16);
  sensor::Sensor drive_length;
  rower.set_drive_length_sensor(&drive_length);
  // The log's own clock: the first pulse of the boot, stamped 430 s after it. The 430 s of silence in
  // front of it is what the component reads as the stop before this spell.
  uint32_t now_ms = 430049;
  rower.feed_pulse(now_ms, 0);  // the first edge has no earlier one to measure a width against
  rower.run_loop(now_ms);
  std::vector<float> cords;
  uint32_t counted = 0;
  for (const uint16_t gap_ms : GAP_MS) {
    now_ms += gap_ms;
    rower.feed_pulse(now_ms, static_cast<uint32_t>(gap_ms) * 1000u);
    rower.run_loop(now_ms);
    if (rower.stroke_count() != counted) {
      counted = rower.stroke_count();
      cords.push_back(drive_length.get_state());
    }
  }
  // 14.7 metronome pulls, the capture's 14, and a drive cut a pulse earlier must not invent one:
  // 13-15 is the band the operator's gates allow.
  EXPECT_GE(rower.stroke_count(), 13u);
  EXPECT_LE(rower.stroke_count(), 15u);
  ASSERT_EQ(cords.size(), static_cast<size_t>(rower.stroke_count()));
  float shortest = cords.front();
  float longest = cords.front();
  for (const float cord_m : cords) {
    shortest = std::min(shortest, cord_m);
    longest = std::max(longest, cord_m);
  }
  EXPECT_GE(shortest, MIN_DRIVE_CORD_M);
  EXPECT_LE(longest, MAX_DRIVE_CORD_M);
  EXPECT_EQ(rower.pulse_count(), 2177u);
  EXPECT_EQ(rower.edges_dropped(), 0u);
  std::printf("cord-bound capture replay: %lu strokes, cord %.3f-%.3f m\n",
              static_cast<unsigned long>(rower.stroke_count()), shortest, longest);
}

// The last 24 seconds of a 10-pull field capture, replayed with the device's own numbers: the
// `Pulse .. at <ms> ms .. width <us> us` lines it logged, as two parallel arrays. It starts mid-spell and
// ends with the last pulse before the flywheel went silent, so it holds both defects the capture showed -
// the drives a coasting wheel invents for itself, and the spell's last closed drive, which no later open
// ever credits. Two of the drives here are the wheel's own (15 and 17 pulses of cord, 0.339 and 0.384 m,
// in the 264-290 ms before the braking fit ended them) and two are the hand's (23 and 24 pulses at 0.520
// and 0.543 m). The widths are the device's, not the ones the millisecond clock implies: the clock smooths
// this tail into a different set of drives.
static constexpr size_t COAST_PULSES = 530;
static constexpr uint32_t COAST_EDGE_MS[COAST_PULSES] = {
    1392601, 1392622, 1392645, 1392668, 1392691, 1392714, 1392738, 1392761, 1392784, 1392807, 1392831, 1392854, 1392879,
    1392905, 1392930, 1392955, 1392981, 1393006, 1393031, 1393057, 1393083, 1393109, 1393136, 1393162, 1393189, 1393215,
    1393243, 1393270, 1393297, 1393319, 1393342, 1393361, 1393379, 1393396, 1393412, 1393429, 1393445, 1393461, 1393478,
    1393493, 1393509, 1393524, 1393540, 1393556, 1393572, 1393587, 1393603, 1393617, 1393632, 1393647, 1393661, 1393675,
    1393688, 1393702, 1393715, 1393728, 1393741, 1393754, 1393767, 1393779, 1393792, 1393805, 1393818, 1393830, 1393843,
    1393855, 1393868, 1393881, 1393894, 1393907, 1393921, 1393933, 1393946, 1393958, 1393970, 1393982, 1393995, 1394008,
    1394021, 1394033, 1394046, 1394059, 1394072, 1394085, 1394098, 1394111, 1394125, 1394138, 1394151, 1394164, 1394178,
    1394192, 1394206, 1394221, 1394235, 1394249, 1394264, 1394279, 1394293, 1394309, 1394324, 1394339, 1394355, 1394370,
    1394384, 1394399, 1394415, 1394431, 1394447, 1394463, 1394479, 1394494, 1394511, 1394527, 1394544, 1394560, 1394577,
    1394593, 1394611, 1394627, 1394644, 1394662, 1394680, 1394698, 1394716, 1394734, 1394752, 1394770, 1394789, 1394808,
    1394826, 1394844, 1394863, 1394882, 1394902, 1394921, 1394941, 1394961, 1394981, 1395001, 1395021, 1395042, 1395062,
    1395082, 1395104, 1395124, 1395145, 1395167, 1395188, 1395210, 1395234, 1395256, 1395278, 1395301, 1395324, 1395347,
    1395370, 1395393, 1395416, 1395439, 1395464, 1395487, 1395512, 1395536, 1395561, 1395587, 1395613, 1395638, 1395663,
    1395688, 1395714, 1395740, 1395767, 1395794, 1395821, 1395847, 1395875, 1395902, 1395930, 1395959, 1395988, 1396016,
    1396041, 1396065, 1396087, 1396106, 1396124, 1396140, 1396157, 1396175, 1396191, 1396207, 1396224, 1396240, 1396256,
    1396272, 1396289, 1396305, 1396321, 1396337, 1396352, 1396367, 1396382, 1396396, 1396411, 1396425, 1396439, 1396452,
    1396466, 1396479, 1396492, 1396505, 1396518, 1396532, 1396545, 1396557, 1396570, 1396582, 1396595, 1396608, 1396621,
    1396634, 1396647, 1396659, 1396673, 1396685, 1396698, 1396711, 1396724, 1396737, 1396750, 1396762, 1396774, 1396787,
    1396800, 1396812, 1396825, 1396839, 1396852, 1396865, 1396878, 1396892, 1396905, 1396919, 1396933, 1396948, 1396962,
    1396976, 1396990, 1397004, 1397019, 1397033, 1397048, 1397063, 1397079, 1397093, 1397109, 1397124, 1397139, 1397155,
    1397170, 1397186, 1397202, 1397218, 1397234, 1397250, 1397266, 1397282, 1397299, 1397316, 1397333, 1397349, 1397367,
    1397383, 1397400, 1397418, 1397436, 1397454, 1397473, 1397491, 1397509, 1397526, 1397544, 1397563, 1397582, 1397602,
    1397621, 1397639, 1397659, 1397678, 1397698, 1397717, 1397738, 1397758, 1397779, 1397799, 1397820, 1397840, 1397861,
    1397881, 1397903, 1397925, 1397948, 1397969, 1397992, 1398014, 1398036, 1398059, 1398082, 1398105, 1398129, 1398151,
    1398174, 1398198, 1398222, 1398246, 1398271, 1398296, 1398321, 1398345, 1398371, 1398396, 1398422, 1398448, 1398474,
    1398501, 1398528, 1398555, 1398581, 1398607, 1398635, 1398663, 1398691, 1398720, 1398749, 1398777, 1398807, 1398835,
    1398865, 1398895, 1398924, 1398955, 1398987, 1399017, 1399047, 1399078, 1399110, 1399141, 1399174, 1399207, 1399240,
    1399273, 1399307, 1399339, 1399373, 1399408, 1399442, 1399478, 1399515, 1399550, 1399584, 1399619, 1399656, 1399692,
    1399730, 1399768, 1399806, 1399843, 1399882, 1399920, 1399958, 1399998, 1400038, 1400079, 1400121, 1400160, 1400199,
    1400240, 1400282, 1400324, 1400367, 1400411, 1400454, 1400496, 1400541, 1400584, 1400629, 1400674, 1400720, 1400767,
    1400815, 1400860, 1400905, 1400951, 1400999, 1401046, 1401095, 1401145, 1401195, 1401242, 1401293, 1401342, 1401393,
    1401444, 1401496, 1401550, 1401605, 1401656, 1401707, 1401759, 1401814, 1401868, 1401923, 1401979, 1402035, 1402089,
    1402146, 1402202, 1402259, 1402318, 1402377, 1402438, 1402499, 1402558, 1402615, 1402674, 1402736, 1402797, 1402859,
    1402922, 1402986, 1403047, 1403112, 1403175, 1403240, 1403307, 1403374, 1403443, 1403514, 1403581, 1403646, 1403713,
    1403784, 1403851, 1403922, 1403994, 1404065, 1404135, 1404209, 1404281, 1404355, 1404431, 1404508, 1404587, 1404668,
    1404744, 1404817, 1404894, 1404973, 1405051, 1405133, 1405217, 1405301, 1405382, 1405468, 1405551, 1405638, 1405727,
    1405817, 1405908, 1406001, 1406089, 1406174, 1406264, 1406360, 1406454, 1406552, 1406652, 1406750, 1406844, 1406943,
    1407040, 1407141, 1407245, 1407351, 1407463, 1407578, 1407687, 1407791, 1407901, 1408015, 1408126, 1408244, 1408366,
    1408488, 1408606, 1408732, 1408855, 1408981, 1409114, 1409253, 1409401, 1409554, 1409699, 1409838, 1409986, 1410141,
    1410296, 1410464, 1410632, 1410796, 1410956, 1411136, 1411312, 1411504, 1411716, 1411935, 1412182, 1412447, 1412711,
    1412977, 1413285, 1413612, 1413953, 1414318, 1414697, 1415111, 1415538, 1416057, 1416674};
static constexpr uint32_t COAST_WIDTH_US[COAST_PULSES] = {
    21949,  22242,  22997,  22532,  22980,  22261,  21968,  23106,  23768,  24970,  23460,  24240,  23880,  24653,
    23752,  26465,  25044,  25653,  25993,  25149,  25731,  25441,  24904,  26472,  27236,  28415,  27264,  28010,
    27683,  22216,  22299,  21979,  18398,  17262,  17119,  16239,  16218,  15863,  15119,  15893,  16295,  16889,
    15977,  16179,  15428,  15424,  14435,  15754,  14744,  14741,  14724,  13756,  13518,  13101,  12561,  13179,
    13523,  13978,  13210,  13184,  12422,  12413,  11646,  12917,  12424,  12899,  13158,  12587,  12779,  12787,
    12363,  13091,  12944,  13263,  12633,  12629,  12204,  12271,  11749,  13104,  12673,  13025,  13247,  12701,
    13022,  13119,  12556,  13437,  13501,  13944,  13802,  14401,  13687,  13931,  13477,  14931,  14473,  14776,
    15184,  14755,  15705,  14693,  14063,  14926,  15152,  15937,  15542,  16099,  15575,  15805,  15157,  16835,
    15816,  16533,  16922,  16262,  16242,  16251,  15736,  16502,  17514,  18592,  18065,  18146,  17805,  18104,
    16874,  18978,  18331,  18852,  19024,  18100,  18298,  18366,  17967,  19467,  20172,  21257,  20267,  20507,
    19900,  19706,  18947,  21693,  20736,  21147,  21472,  20862,  21182,  21473,  20675,  22427,  23286,  24566,
    22939,  23339,  22874,  22798,  21452,  23982,  23524,  24213,  24907,  24037,  24737,  24545,  23987,  25535,
    26069,  27002,  25916,  26352,  25938,  26192,  25292,  28187,  26962,  27746,  28362,  27782,  28452,  28417,
    26460,  21188,  25796,  21928,  18694,  17681,  16586,  16566,  15571,  17118,  16000,  16430,  16756,  16263,
    16423,  16010,  15119,  15924,  15764,  16155,  15155,  15050,  14245,  13986,  12939,  14182,  13224,  13537,
    13647,  13210,  13341,  12901,  12267,  12795,  12833,  13478,  12992,  13012,  12463,  12575,  11879,  13430,
    12832,  13181,  13364,  12806,  12763,  12574,  11906,  12495,  12808,  13257,  12866,  12994,  12600,  12768,
    12150,  13787,  13187,  13658,  13818,  13376,  13751,  14731,  13120,  14085,  14516,  15258,  14821,  14664,
    14346,  14554,  14077,  15951,  15040,  15379,  15895,  14761,  15254,  15181,  14949,  15858,  16572,  17447,
    16239,  16283,  15779,  16354,  16216,  17823,  16768,  17040,  17370,  17116,  17429,  17632,  17221,  18385,
    18621,  19128,  17877,  18615,  18525,  18872,  18203,  20018,  18894,  19472,  19920,  19092,  19993,  20056,
    19209,  20748,  21172,  21801,  20772,  20506,  21049,  21422,  21074,  23247,  21911,  22451,  22869,  22094,
    22567,  22521,  21597,  23181,  23684,  24988,  24031,  24692,  23944,  24291,  23428,  26040,  24925,  25544,
    26056,  25350,  26103,  25746,  25209,  26754,  27368,  28570,  27736,  27900,  27436,  27954,  27057,  29991,
    28739,  29256,  30001,  29166,  29634,  29759,  28861,  30625,  31217,  32644,  31865,  32056,  31622,  32024,
    31117,  34576,  32983,  33704,  34652,  33625,  34350,  34260,  33331,  35450,  35710,  37845,  36849,  36942,
    36220,  36784,  35680,  39549,  37667,  38623,  39633,  38510,  39739,  39364,  38251,  40473,  41264,  42770,
    42086,  42446,  41751,  42293,  40681,  45162,  43163,  44265,  45489,  44329,  45204,  45052,  43779,  46332,
    47167,  49188,  47796,  48219,  47323,  48056,  46204,  51321,  48973,  50248,  51539,  50246,  51714,  51431,
    50060,  52826,  52289,  56672,  54554,  54912,  53633,  54391,  52148,  57657,  55137,  56893,  58594,  57213,
    58840,  58262,  56370,  59602,  60517,  62781,  61557,  62244,  60454,  61056,  58788,  65430,  62677,  64657,
    66368,  65132,  66756,  66305,  64299,  68144,  68580,  72569,  69681,  70050,  68114,  69060,  66749,  74569,
    71561,  73651,  75556,  73884,  76202,  75914,  73866,  77990,  76063,  83183,  78922,  79350,  78205,  80853,
    78501,  87203,  82922,  85536,  87720,  86610,  89191,  88051,  85251,  89818,  91230,  93676,  94131,  96315,
    94903,  96320,  92339,  101319, 95894,  98720,  102015, 100669, 104923, 106088, 105033, 111214, 108803, 118505,
    113185, 114105, 112612, 116619, 113681, 126767, 121418, 125469, 128652, 127056, 134744, 139972, 140201, 147241,
    144996, 159493, 153327, 156062, 159080, 164927, 154652, 169664, 168941, 178425, 188836, 200924, 212723, 224415,
    239160, 259177, 282242, 302855, 324410, 332905, 357243, 351454, 371773, 439726, 475680, 533203};
// The pulse that closes the spell's last drive. Everything after it is the flywheel coasting down.
static constexpr size_t COAST_LAST_DRIVE_CLOSE = 221;

/// Feed the coast capture's edges in [from, to), collecting each drive length as it is published.
static void feed_coast_capture(RowingProbe &rower, sensor::Sensor &drive_length, std::vector<float> &lengths,
                               size_t from, size_t to) {
  for (size_t i = from; i < to; i++) {
    // The edge in front of the fixture's first one is not in the table, so the width the device measured
    // across it has no interval of its own here: the first pulse joins the spell without one, as it does
    // at boot.
    rower.feed_pulse(COAST_EDGE_MS[i], i == 0 ? 0u : COAST_WIDTH_US[i]);
    rower.run_loop(COAST_EDGE_MS[i]);
    if (i >= COAST_LAST_DRIVE_CLOSE) {
      EXPECT_FALSE(rower.in_drive_phase()) << "the coasting wheel opened a drive at edge " << i;
    }
  }
}

TEST(RowingPhase, TheLastDriveBeforeAStopIsStillCounted) {
  RowingProbe rower(16);
  sensor::Sensor drive_length;
  rower.set_drive_length_sensor(&drive_length);
  std::vector<float> lengths;
  drive_length.add_on_state_callback([&lengths](float length_m) { lengths.push_back(length_m); });
  feed_coast_capture(rower, drive_length, lengths, 0, COAST_PULSES);
  ASSERT_EQ(lengths.size(), 2u);
  // 23 edges, one fewer than the 24 the exponential floor let this drive run: the table floor ends
  // the braking wheel's phase one edge earlier. Both cords are now the same length.
  EXPECT_NEAR(lengths[0], 0.5193f, 1e-3f);
  EXPECT_NEAR(lengths[1], 0.5202f, 1e-3f);
  ASSERT_EQ(rower.stroke_count(), 1u) << "only the drive that had another open after it was credited";
  // The stroke a drive earns is normally paid when the next drive opens. This spell's last drive has no
  // next one, so the stop pays it - and brings the release measurement a normal credit carries with it.
  const float release_ms = rower.release_length_ms();
  const uint32_t silence_ms = COAST_EDGE_MS[COAST_PULSES - 1] + TEST_TIMEOUT_US / MICROSECONDS_PER_MILLISECOND + 1;
  rower.run_loop(silence_ms);
  EXPECT_FALSE(rower.running());
  EXPECT_EQ(rower.stroke_count(), 2u) << "the closed drive the spell ended on is counted by the stop";
  EXPECT_GT(rower.release_length_ms(), release_ms) << "and its release behind it reached the length filter";
  // Paid once, not per pass of the loop and not twice for a drive that was already credited on the open.
  rower.run_loop(silence_ms + 10000);
  EXPECT_EQ(rower.stroke_count(), 2u);
  std::printf("coast replay: %lu strokes after the stop, lengths %.3f and %.3f m\n",
              static_cast<unsigned long>(rower.stroke_count()), lengths[0], lengths[1]);
}

TEST(RowingPhase, AStoppedCoastInventsNoDrives) {
  RowingProbe rower(16);
  sensor::Sensor drive_length;
  rower.set_drive_length_sensor(&drive_length);
  std::vector<float> lengths;
  drive_length.add_on_state_callback([&lengths](float length_m) { lengths.push_back(length_m); });
  // Up to and including the last drive's close, with the wheel still near 250 rpm.
  feed_coast_capture(rower, drive_length, lengths, 0, COAST_LAST_DRIVE_CLOSE + 1);
  ASSERT_EQ(lengths.size(), 2u);
  ASSERT_EQ(rower.stroke_count(), 1u);
  // 308 more edges, 20 s of the flywheel throwing itself down to 7 rpm with no catch in any of
  // them: no drive opens, no length is published, no stroke is counted.
  feed_coast_capture(rower, drive_length, lengths, COAST_LAST_DRIVE_CLOSE + 1, COAST_PULSES);
  EXPECT_EQ(rower.stroke_count(), 1u);
  EXPECT_EQ(lengths.size(), 2u);
  // The silence adds back exactly the stroke that was already owed from before the coast.
  rower.run_loop(COAST_EDGE_MS[COAST_PULSES - 1] + TEST_TIMEOUT_US / MICROSECONDS_PER_MILLISECOND + 1);
  EXPECT_EQ(rower.stroke_count(), 2u);
  // The two drives the wheel invented paid 0.339 and 0.384 m of cord. None of the lengths that came
  // through the floor sits in that band, because a drive under 0.50 m ends its phase and earns nothing.
  for (const float length_m : lengths) {
    EXPECT_FALSE(length_m > 0.30f && length_m < MIN_DRIVE_CORD_M)
        << "a drive the coast invented came through the cord floor";
  }
}

// --- block 3 of the 2026-11-23 field capture: twenty pulls someone counted -------
//
// Everything the device logged after its third `schlaege` reset, replayed edge for edge:
// `Pulse .. at <ms> ms .. width <us> us` lines, as the millisecond gap since the previous
// accepted pulse and the edge period the device itself measured. The clock starts at
// 3788270 ms of device time, the block spans 87.6 s, and the
// widths are the device's own, not the ones its millisecond clock implies: at these wheel
// speeds the clock rounds a 12 ms edge to 20 ms and hides exactly what the cycle machine sees.
//
// The hardware truth: the operator pulled TWENTY strokes and then let the wheel run down to
// a dead stop with the water still. The device closed a drive for each of them, published a
// cord length for each, credited 19 of them when the next drive opened, and owed the 20th to
// the stop that ended the spell. This is the regression gate for counting that last drive.
static constexpr size_t BLOCK3_PULSES = 3051;
static constexpr uint32_t BLOCK3_START_MS = 3788270u;
static constexpr uint16_t BLOCK3_GAP_MS[3051] = {
    0,   116, 82,  66,  60,  52,  49,  46,  43,  38,  40,  36,  35,  35,  34,   32,  32,  27,  27,  26,  25,  24,  24,
    25,  24,  23,  24,  24,  23,  24,  23,  23,  23,  21,  21,  21,  21,  21,   21,  21,  21,  20,  21,  21,  21,  21,
    21,  22,  22,  21,  21,  21,  23,  23,  24,  25,  24,  24,  25,  24,  24,   26,  25,  25,  26,  25,  25,  25,  26,
    27,  27,  27,  27,  26,  28,  27,  27,  28,  28,  28,  30,  29,  30,  29,   32,  30,  31,  32,  32,  31,  32,  31,
    32,  33,  33,  33,  36,  33,  33,  33,  36,  35,  36,  35,  36,  35,  36,   35,  38,  38,  36,  40,  40,  38,  38,
    39,  40,  40,  41,  41,  42,  39,  43,  36,  32,  36,  31,  28,  29,  25,   25,  25,  26,  24,  25,  24,  24,  22,
    24,  23,  22,  23,  22,  21,  22,  21,  20,  20,  20,  20,  20,  20,  20,   19,  19,  18,  19,  19,  18,  19,  18,
    18,  17,  18,  18,  17,  18,  19,  19,  18,  18,  18,  19,  19,  18,  20,   20,  19,  20,  20,  21,  20,  21,  21,
    21,  20,  21,  20,  21,  21,  22,  22,  23,  22,  22,  22,  23,  22,  23,   24,  23,  23,  24,  24,  24,  26,  25,
    26,  27,  24,  26,  26,  27,  26,  26,  27,  27,  26,  28,  27,  28,  28,   29,  29,  31,  27,  29,  29,  30,  29,
    31,  32,  31,  31,  33,  32,  32,  34,  33,  34,  33,  33,  33,  32,  34,   34,  34,  36,  36,  35,  37,  36,  37,
    38,  37,  38,  39,  32,  31,  31,  29,  25,  25,  24,  24,  22,  22,  22,   21,  22,  21,  22,  21,  21,  20,  20,
    21,  19,  20,  20,  19,  18,  19,  18,  18,  19,  18,  18,  19,  17,  17,   17,  17,  17,  18,  18,  17,  17,  18,
    17,  17,  17,  18,  17,  18,  16,  17,  17,  18,  18,  19,  19,  20,  19,   20,  19,  19,  19,  20,  20,  20,  19,
    20,  20,  20,  21,  21,  21,  21,  21,  21,  21,  21,  22,  21,  23,  24,   23,  23,  23,  24,  24,  25,  25,  25,
    23,  24,  24,  24,  26,  26,  25,  27,  26,  26,  25,  27,  26,  28,  27,   27,  27,  28,  28,  29,  30,  30,  30,
    32,  30,  29,  30,  31,  31,  32,  31,  32,  31,  32,  32,  33,  34,  34,   34,  36,  33,  34,  33,  35,  34,  36,
    37,  37,  36,  38,  38,  37,  39,  35,  31,  35,  28,  25,  24,  24,  23,   23,  23,  22,  21,  22,  22,  21,  21,
    21,  21,  22,  20,  19,  19,  20,  18,  19,  19,  19,  17,  19,  18,  18,   18,  17,  18,  18,  17,  17,  16,  17,
    17,  17,  18,  17,  17,  17,  17,  17,  17,  17,  17,  18,  17,  17,  17,   18,  19,  19,  20,  19,  19,  19,  18,
    19,  19,  20,  21,  20,  20,  19,  20,  21,  20,  21,  21,  21,  20,  22,   21,  21,  21,  23,  23,  24,  23,  23,
    23,  25,  23,  24,  24,  24,  23,  25,  25,  24,  25,  26,  26,  27,  25,   27,  25,  27,  26,  27,  27,  28,  26,
    30,  28,  29,  30,  30,  30,  31,  30,  28,  30,  31,  31,  31,  32,  31,   31,  33,  32,  34,  34,  33,  35,  35,
    33,  33,  33,  35,  35,  36,  37,  38,  36,  38,  37,  38,  39,  36,  29,   34,  26,  23,  22,  23,  21,  21,  21,
    21,  20,  20,  20,  20,  21,  20,  19,  20,  19,  18,  18,  18,  17,  17,   18,  17,  16,  18,  16,  17,  17,  16,
    17,  17,  15,  16,  15,  16,  16,  16,  17,  16,  16,  16,  15,  16,  16,   16,  16,  16,  16,  16,  17,  17,  17,
    18,  18,  19,  17,  17,  17,  18,  18,  18,  20,  19,  18,  18,  19,  19,   19,  20,  19,  20,  18,  20,  20,  20,
    20,  21,  21,  22,  21,  22,  21,  23,  22,  22,  22,  22,  21,  24,  23,   23,  23,  24,  24,  24,  24,  24,  24,
    25,  24,  24,  26,  26,  25,  28,  26,  27,  28,  27,  28,  28,  28,  28,   27,  28,  28,  29,  30,  29,  29,  31,
    31,  30,  31,  32,  31,  32,  31,  31,  31,  33,  32,  33,  35,  35,  33,   36,  35,  35,  36,  35,  37,  37,  35,
    35,  29,  30,  28,  26,  23,  22,  21,  21,  21,  21,  20,  20,  21,  21,   19,  20,  19,  19,  19,  19,  19,  19,
    17,  18,  17,  18,  17,  17,  18,  17,  17,  16,  16,  16,  17,  16,  17,   17,  15,  17,  16,  17,  16,  16,  17,
    16,  16,  16,  15,  17,  17,  17,  18,  18,  17,  19,  18,  19,  18,  18,   18,  19,  18,  18,  18,  19,  19,  19,
    20,  20,  19,  20,  19,  20,  20,  20,  21,  22,  20,  22,  21,  22,  22,   23,  24,  23,  21,  23,  22,  23,  23,
    23,  25,  25,  24,  23,  24,  25,  24,  26,  25,  25,  24,  26,  27,  26,   27,  27,  29,  29,  28,  28,  28,  29,
    28,  29,  29,  30,  28,  30,  30,  30,  31,  32,  32,  34,  30,  31,  31,   33,  31,  33,  34,  35,  33,  36,  34,
    34,  37,  36,  36,  38,  36,  36,  36,  37,  37,  34,  29,  32,  25,  25,   22,  22,  23,  21,  22,  21,  21,  20,
    20,  21,  20,  20,  21,  20,  18,  20,  18,  18,  18,  18,  18,  18,  18,   17,  17,  17,  17,  17,  16,  17,  16,
    16,  17,  16,  17,  17,  16,  18,  16,  16,  16,  16,  16,  17,  17,  16,   17,  17,  18,  18,  18,  19,  20,  19,
    17,  18,  17,  18,  18,  19,  20,  19,  19,  20,  20,  20,  20,  20,  21,   20,  19,  20,  20,  22,  21,  22,  23,
    23,  22,  23,  22,  23,  23,  23,  22,  24,  23,  24,  23,  24,  24,  26,   26,  25,  25,  25,  25,  25,  26,  25,
    26,  28,  27,  27,  28,  30,  28,  30,  29,  29,  28,  30,  29,  28,  30,   29,  31,  32,  31,  31,  32,  33,  32,
    33,  33,  32,  32,  35,  32,  34,  34,  35,  36,  37,  35,  36,  36,  37,   37,  39,  38,  38,  37,  37,  29,  32,
    28,  25,  24,  24,  22,  21,  22,  22,  21,  21,  22,  21,  21,  21,  20,   20,  20,  19,  19,  20,  18,  17,  18,
    18,  18,  18,  18,  18,  17,  17,  17,  17,  16,  17,  17,  17,  16,  16,   16,  17,  17,  17,  17,  17,  15,  17,
    17,  16,  17,  18,  18,  18,  18,  18,  19,  19,  18,  18,  19,  18,  18,   19,  19,  19,  20,  20,  20,  21,  20,
    20,  19,  21,  19,  21,  21,  22,  21,  23,  22,  22,  23,  23,  24,  24,   23,  23,  22,  23,  22,  25,  25,  25,
    23,  26,  24,  26,  26,  25,  26,  26,  25,  25,  26,  27,  27,  29,  29,   29,  28,  31,  28,  29,  29,  29,  30,
    30,  29,  30,  30,  31,  31,  32,  33,  32,  32,  34,  33,  32,  33,  33,   34,  35,  34,  34,  34,  37,  36,  37,
    39,  38,  36,  39,  32,  29,  31,  27,  24,  24,  22,  21,  22,  21,  21,   22,  21,  21,  20,  21,  19,  20,  20,
    20,  20,  19,  18,  18,  18,  18,  18,  18,  19,  18,  17,  18,  17,  17,   16,  17,  17,  17,  16,  16,  16,  16,
    16,  17,  17,  17,  16,  17,  17,  16,  17,  17,  17,  18,  17,  18,  18,   19,  19,  19,  18,  19,  17,  19,  18,
    19,  19,  20,  20,  20,  20,  20,  19,  21,  19,  21,  20,  21,  21,  22,   22,  22,  23,  22,  24,  24,  23,  23,
    22,  24,  22,  23,  24,  24,  24,  25,  25,  25,  25,  25,  26,  27,  25,   25,  25,  26,  26,  28,  29,  28,  28,
    30,  28,  30,  29,  29,  30,  31,  28,  28,  30,  30,  31,  31,  33,  32,   32,  32,  33,  34,  33,  33,  33,  35,
    33,  33,  34,  35,  35,  37,  38,  38,  36,  39,  37,  38,  37,  33,  30,   31,  26,  22,  22,  22,  22,  22,  22,
    21,  20,  21,  21,  20,  21,  20,  20,  20,  19,  18,  18,  18,  18,  18,   19,  17,  17,  19,  17,  17,  17,  17,
    17,  17,  16,  16,  16,  16,  16,  16,  17,  17,  16,  16,  16,  17,  16,   17,  16,  17,  17,  16,  17,  18,  18,
    18,  20,  18,  18,  18,  18,  18,  18,  19,  19,  20,  18,  19,  19,  20,   20,  20,  20,  20,  19,  21,  20,  21,
    22,  22,  22,  22,  22,  23,  22,  24,  22,  23,  23,  23,  22,  25,  23,   24,  24,  25,  24,  26,  25,  25,  25,
    25,  25,  26,  26,  27,  27,  28,  27,  29,  29,  28,  29,  30,  28,  29,   27,  30,  28,  31,  31,  31,  30,  32,
    30,  32,  33,  33,  32,  34,  32,  32,  32,  34,  33,  35,  36,  36,  35,   38,  36,  36,  38,  36,  34,  30,  31,
    26,  24,  23,  22,  22,  22,  21,  21,  21,  20,  21,  21,  20,  20,  21,   20,  19,  18,  19,  18,  19,  18,  18,
    17,  18,  17,  18,  17,  17,  17,  18,  16,  16,  16,  17,  16,  17,  17,   17,  16,  16,  17,  16,  16,  16,  17,
    17,  16,  16,  17,  17,  17,  19,  18,  20,  18,  18,  18,  17,  19,  19,   19,  19,  19,  19,  19,  19,  20,  20,
    20,  20,  19,  20,  20,  20,  22,  21,  22,  23,  22,  22,  22,  24,  22,   23,  23,  23,  22,  24,  23,  24,  24,
    24,  25,  26,  24,  25,  24,  26,  24,  26,  26,  26,  25,  28,  27,  28,   29,  29,  28,  30,  29,  28,  28,  29,
    28,  30,  31,  30,  30,  32,  30,  32,  32,  33,  31,  34,  32,  31,  32,   33,  32,  35,  36,  35,  35,  37,  36,
    36,  37,  37,  37,  38,  28,  31,  28,  25,  23,  22,  22,  22,  20,  22,   20,  20,  21,  20,  21,  20,  20,  19,
    18,  20,  18,  18,  19,  18,  16,  18,  17,  17,  17,  17,  18,  17,  16,   16,  16,  17,  16,  16,  17,  16,  16,
    16,  16,  16,  16,  16,  16,  17,  16,  16,  16,  17,  17,  17,  18,  18,   18,  19,  17,  18,  18,  19,  18,  19,
    18,  18,  19,  19,  19,  19,  20,  20,  18,  20,  19,  20,  21,  20,  22,   22,  21,  21,  22,  23,  22,  23,  22,
    23,  21,  23,  23,  23,  23,  24,  24,  25,  24,  24,  24,  25,  24,  25,   25,  26,  24,  27,  25,  27,  28,  28,
    28,  29,  28,  28,  27,  28,  28,  30,  30,  29,  29,  30,  30,  31,  31,   32,  31,  33,  31,  30,  31,  32,  32,
    33,  35,  34,  34,  35,  35,  35,  36,  36,  37,  37,  36,  31,  27,  31,   26,  24,  23,  22,  20,  22,  20,  21,
    20,  20,  20,  21,  19,  19,  19,  20,  18,  19,  18,  19,  17,  18,  17,   17,  17,  17,  17,  18,  17,  16,  16,
    16,  16,  17,  17,  16,  16,  17,  16,  16,  16,  16,  16,  17,  16,  16,   16,  17,  16,  18,  18,  17,  18,  19,
    18,  17,  18,  19,  18,  19,  18,  19,  18,  19,  19,  19,  20,  20,  19,   20,  19,  20,  20,  21,  21,  22,  21,
    21,  21,  23,  22,  23,  23,  23,  21,  23,  23,  23,  23,  23,  25,  24,   24,  24,  25,  25,  24,  25,  26,  25,
    25,  26,  26,  26,  28,  28,  29,  28,  28,  28,  28,  28,  28,  30,  30,   29,  28,  31,  29,  31,  31,  32,  32,
    32,  31,  31,  31,  33,  31,  33,  35,  35,  33,  36,  34,  35,  36,  36,   37,  38,  35,  33,  27,  32,  26,  24,
    22,  22,  21,  21,  20,  20,  20,  20,  20,  21,  19,  19,  19,  20,  18,   19,  19,  18,  17,  18,  17,  17,  17,
    18,  17,  17,  16,  16,  16,  17,  15,  17,  16,  16,  16,  17,  16,  16,   16,  16,  16,  17,  16,  15,  16,  16,
    16,  17,  18,  17,  17,  19,  18,  18,  18,  18,  18,  18,  18,  17,  18,   19,  18,  20,  19,  20,  19,  20,  19,
    19,  20,  20,  20,  21,  21,  21,  21,  22,  21,  23,  23,  23,  21,  22,   22,  22,  23,  23,  23,  25,  23,  24,
    24,  24,  24,  25,  25,  25,  24,  26,  24,  25,  27,  27,  29,  28,  28,   27,  27,  29,  27,  29,  29,  29,  28,
    29,  29,  29,  31,  31,  31,  32,  31,  31,  31,  32,  30,  33,  33,  34,   33,  34,  34,  34,  35,  35,  36,  38,
    35,  35,  34,  27,  31,  27,  24,  23,  20,  22,  20,  21,  20,  20,  20,   20,  20,  19,  19,  20,  19,  19,  19,
    18,  18,  18,  17,  18,  17,  17,  18,  18,  16,  17,  16,  17,  16,  16,   17,  16,  16,  17,  16,  16,  17,  16,
    16,  17,  15,  16,  16,  16,  16,  17,  18,  17,  17,  18,  18,  18,  20,   18,  18,  18,  18,  18,  18,  18,  19,
    19,  20,  19,  19,  20,  20,  19,  21,  19,  20,  21,  21,  21,  21,  21,   22,  23,  23,  23,  22,  22,  22,  23,
    23,  22,  24,  24,  23,  24,  24,  25,  25,  25,  25,  25,  25,  25,  25,   25,  26,  27,  28,  30,  27,  27,  28,
    29,  27,  30,  29,  29,  28,  29,  29,  29,  31,  30,  32,  33,  30,  31,   32,  32,  31,  33,  33,  34,  32,  35,
    33,  34,  36,  35,  36,  38,  35,  36,  36,  36,  27,  32,  28,  24,  22,   22,  21,  21,  20,  21,  20,  21,  20,
    19,  20,  20,  19,  20,  19,  19,  18,  18,  18,  17,  18,  17,  17,  18,   17,  16,  17,  16,  16,  17,  17,  16,
    16,  17,  16,  16,  16,  16,  17,  16,  16,  16,  15,  17,  15,  17,  17,   17,  16,  18,  17,  18,  18,  19,  18,
    19,  17,  18,  17,  19,  18,  19,  19,  19,  19,  19,  20,  19,  20,  20,   20,  21,  19,  21,  20,  22,  21,  22,
    23,  22,  22,  23,  21,  23,  22,  22,  24,  24,  22,  24,  23,  25,  24,   25,  24,  25,  24,  26,  24,  25,  26,
    25,  27,  29,  27,  28,  27,  28,  28,  28,  29,  29,  28,  29,  29,  29,   29,  30,  30,  33,  31,  31,  30,  32,
    31,  32,  33,  33,  32,  34,  33,  33,  35,  34,  36,  37,  35,  35,  35,   37,  36,  37,  30,  31,  26,  26,  22,
    22,  22,  21,  21,  21,  20,  20,  20,  20,  20,  21,  20,  20,  18,  20,   18,  18,  18,  18,  18,  18,  17,  17,
    16,  18,  16,  17,  17,  17,  15,  17,  16,  16,  17,  16,  17,  17,  16,   16,  15,  17,  15,  17,  16,  17,  15,
    17,  17,  17,  18,  18,  19,  20,  17,  17,  17,  19,  17,  19,  19,  18,   19,  19,  19,  20,  20,  20,  20,  20,
    19,  19,  20,  21,  21,  22,  22,  21,  21,  23,  22,  23,  22,  22,  23,   23,  22,  22,  23,  24,  24,  25,  24,
    25,  24,  25,  25,  25,  25,  24,  26,  26,  26,  27,  27,  29,  27,  29,   29,  28,  27,  30,  28,  28,  29,  29,
    29,  31,  30,  30,  31,  32,  31,  32,  32,  32,  32,  33,  32,  33,  33,   34,  35,  36,  34,  35,  34,  37,  36,
    37,  38,  37,  34,  28,  31,  27,  25,  22,  23,  22,  20,  21,  20,  21,   19,  21,  21,  20,  19,  20,  20,  19,
    19,  18,  19,  19,  17,  17,  17,  18,  17,  17,  18,  17,  16,  16,  17,   16,  17,  16,  17,  17,  16,  15,  16,
    17,  15,  17,  16,  17,  15,  17,  16,  17,  17,  17,  17,  19,  17,  18,   18,  18,  17,  19,  18,  18,  18,  19,
    18,  19,  20,  19,  20,  21,  19,  19,  19,  20,  20,  21,  21,  21,  21,   22,  22,  22,  22,  23,  23,  23,  22,
    22,  22,  23,  22,  24,  25,  24,  23,  25,  24,  25,  25,  25,  25,  26,   24,  25,  26,  27,  27,  28,  28,  28,
    28,  29,  29,  28,  29,  28,  29,  30,  28,  30,  29,  31,  30,  31,  32,   32,  31,  33,  32,  31,  33,  32,  34,
    34,  33,  34,  34,  36,  35,  37,  37,  37,  34,  29,  30,  28,  24,  23,   22,  22,  20,  21,  20,  20,  20,  21,
    20,  20,  20,  20,  19,  19,  19,  18,  18,  19,  17,  17,  16,  18,  16,   18,  17,  17,  16,  17,  16,  17,  16,
    16,  17,  17,  16,  16,  16,  16,  16,  16,  16,  16,  16,  16,  16,  16,   17,  17,  17,  18,  17,  18,  18,  18,
    17,  18,  18,  18,  17,  19,  18,  19,  19,  20,  19,  20,  20,  19,  19,   19,  19,  20,  21,  22,  20,  22,  22,
    21,  22,  22,  23,  23,  22,  22,  22,  22,  22,  24,  24,  24,  24,  24,   24,  24,  24,  25,  25,  26,  24,  24,
    25,  27,  26,  28,  28,  29,  27,  27,  28,  29,  28,  28,  29,  30,  27,   28,  30,  30,  30,  32,  32,  31,  30,
    33,  31,  32,  32,  32,  33,  34,  33,  33,  33,  35,  35,  37,  37,  36,   35,  37,  36,  36,  30,  29,  30,  27,
    22,  22,  21,  21,  21,  21,  21,  21,  20,  20,  20,  20,  20,  20,  20,   20,  18,  18,  17,  18,  18,  17,  18,
    18,  17,  17,  17,  17,  16,  17,  16,  17,  16,  16,  16,  17,  16,  16,   17,  17,  15,  17,  15,  17,  16,  16,
    16,  18,  16,  16,  17,  18,  17,  18,  19,  18,  17,  19,  17,  18,  19,   19,  19,  19,  19,  18,  19,  20,  19,
    20,  20,  20,  19,  21,  20,  22,  21,  21,  22,  23,  21,  22,  22,  23,   22,  22,  23,  23,  23,  23,  23,  24,
    24,  24,  25,  26,  24,  24,  23,  25,  25,  26,  27,  27,  26,  28,  26,   28,  28,  29,  28,  30,  28,  27,  27,
    29,  29,  30,  31,  30,  30,  31,  31,  31,  32,  31,  33,  33,  32,  31,   32,  34,  33,  35,  36,  36,  34,  37,
    35,  36,  37,  37,  37,  38,  37,  35,  37,  38,  38,  40,  40,  41,  39,   42,  40,  41,  42,  43,  43,  44,  42,
    41,  42,  44,  44,  45,  47,  46,  44,  48,  45,  47,  48,  49,  49,  51,   48,  46,  48,  51,  49,  51,  52,  52,
    50,  54,  52,  53,  56,  55,  56,  58,  55,  52,  55,  57,  56,  58,  58,   58,  57,  60,  58,  61,  62,  63,  63,
    66,  62,  60,  62,  65,  63,  65,  65,  66,  64,  68,  66,  69,  71,  72,   72,  75,  70,  68,  70,  72,  71,  73,
    75,  76,  74,  79,  75,  80,  81,  83,  83,  84,  79,  75,  80,  84,  82,   87,  89,  89,  86,  91,  87,  90,  91,
    92,  94,  98,  94,  91,  98,  103, 100, 102, 103, 102, 99,  105, 104, 107,  114, 118, 121, 124, 112, 108, 116, 124,
    123, 130, 132, 130, 123, 132, 130, 137, 150, 160, 162, 160, 153, 153, 170,  178, 171, 172, 177, 188, 188, 197, 194,
    202, 245, 275, 276, 347, 337, 336, 409, 409, 470, 456, 509, 585, 618, 1007,
};
static constexpr uint32_t BLOCK3_WIDTH_US[BLOCK3_PULSES] = {
    632018016, 1477453, 102480, 79870,  63556,  55988,  49357,  46407,  41567,  42493,  38483,  37672,  37469,  35057,
    34198,     32025,   29285,  29439,  28431,  28634,  25670,  25021,  23783,  23576,  22792,  24988,  23264,  24049,
    24339,     23243,   23115,  22200,  21133,  22151,  22243,  22906,  21144,  21163,  20637,  20622,  19592,  21501,
    20263,     20933,   21619,  20998,  21393,  20870,  19941,  21387,  21869,  22991,  22148,  22956,  23301,  24029,
    22986,     25619,   24310,  24650,  24896,  24321,  25494,  24020,  23357,  25308,  25880,  26964,  26003,  26874,
    26319,     26818,   25503,  28119,  26692,  27516,  27904,  27133,  27645,  27325,  26205,  29402,  30774,  32242,
    31053,     31274,   30065,  31018,  30056,  32762,  31181,  31787,  32702,  31481,  33089,  32455,  31696,  34086,
    35071,     36220,   34133,  35616,  34894,  34922,  33160,  36819,  35234,  36230,  37829,  37094,  37480,  36828,
    36549,     38704,   39861,  41686,  39967,  40613,  38956,  40376,  38951,  42877,  41074,  41068,  33928,  33985,
    32498,     29204,   26242,  26876,  26734,  27204,  25513,  25341,  24013,  23858,  22363,  24306,  23018,  23357,
    23440,     22122,   21922,  21296,  20193,  21172,  21161,  21649,  20440,  20496,  19704,  19737,  18513,  20124,
    18887,     19012,   19215,  18336,  18454,  18037,  17138,  18055,  18296,  18886,  18017,  18095,  17494,  17885,
    17264,     19165,   18291,  18525,  19031,  18240,  18480,  18508,  17971,  19545,  20289,  21948,  20517,  20885,
    20437,     20672,   19758,  21563,  20289,  20630,  21229,  20734,  21796,  21240,  20469,  21957,  22685,  23651,
    22659,     22959,   22685,  22865,  21737,  24320,  23213,  24217,  25147,  24899,  25170,  24875,  24580,  25401,
    26086,     27819,   26820,  26445,  25731,  26204,  24570,  28051,  27234,  27975,  28712,  27574,  28039,  27997,
    27298,     29185,   29501,  31628,  29647,  29798,  29313,  30746,  29390,  32855,  31474,  32372,  33332,  32144,
    33355,     33153,   31183,  33448,  33949,  35127,  33353,  34030,  33006,  34563,  33595,  37404,  35962,  36941,
    37961,     36683,   37253,  36894,  36108,  36424,  30244,  35333,  29588,  27075,  24733,  24108,  22443,  23987,
    22234,     22350,   22427,  21233,  21286,  20781,  20027,  21125,  21222,  21741,  20263,  20240,  19452,  19286,
    18083,     19533,   18455,  18805,  18972,  18166,  18185,  17739,  17089,  17810,  17730,  18241,  17231,  17578,
    17108,     17115,   16311,  18112,  17246,  17691,  17933,  17147,  17071,  16677,  16191,  17213,  17469,  18259,
    17461,     18010,   18018,  18648,  18206,  20719,  19602,  19704,  19804,  18856,  19230,  19364,  18512,  19574,
    20167,     21386,   20260,  20645,  20317,  20818,  19901,  22198,  20889,  21146,  21654,  20981,  21281,  21632,
    21419,     23186,   23792,  25086,  24038,  24831,  23923,  23878,  23177,  25626,  23754,  24239,  24646,  24459,
    25351,     25218,   24616,  26307,  27028,  27736,  25776,  26992,  26558,  26796,  25450,  28085,  26892,  28201,
    29330,     29303,   29976,  29423,  28963,  30623,  31182,  31359,  30751,  31458,  30917,  30787,  29361,  32777,
    31437,     32526,   33810,  33308,  33741,  32600,  32565,  34172,  34892,  36301,  34563,  34575,  34729,  35596,
    34485,     38506,   37003,  37880,  38788,  37862,  37962,  31586,  30506,  31276,  27731,  26325,  24237,  23853,
    22885,     22498,   21083,  22968,  21466,  21768,  21897,  21146,  21117,  20689,  19654,  20279,  20347,  20958,
    19699,     19407,   18380,  18324,  17555,  19262,  18083,  18398,  18506,  17738,  17712,  17182,  16387,  17211,
    17385,     18196,   17228,  17098,  16649,  16890,  16207,  17878,  16931,  17221,  17112,  16812,  17026,  16764,
    16115,     17078,   17572,  18628,  18148,  18472,  18509,  18982,  18419,  20231,  18836,  18976,  19284,  18703,
    19383,     20236,   18506,  19607,  20260,  21315,  20355,  20793,  20345,  20692,  19612,  21827,  20519,  21151,
    21647,     21229,   22034,  21964,  21591,  23152,  24049,  25271,  24350,  24556,  23393,  23019,  22393,  25129,
    23919,     24840,   24999,  24343,  25423,  25043,  24200,  26543,  27212,  27908,  25833,  26798,  26334,  26359,
    25570,     28673,   27548,  28691,  29821,  29660,  30018,  29170,  28406,  30265,  30776,  31082,  30309,  31080,
    30656,     30584,   29353,  32856,  31576,  32788,  34155,  33639,  33961,  32788,  32126,  33813,  34536,  35953,
    34642,     34664,   35124,  36059,  34797,  38835,  37047,  37973,  38712,  37441,  38087,  32720,  28989,  29529,
    25661,     24361,   22333,  22033,  20975,  20815,  19531,  21389,  20189,  20479,  20660,  19774,  19958,  19464,
    18389,     19100,   18906,  19333,  18107,  17962,  17087,  17007,  16044,  17889,  16904,  17200,  17240,  16291,
    16443,     16226,   15442,  16083,  16071,  16697,  16070,  16300,  15523,  15817,  15254,  17094,  15739,  15900,
    16229,     15541,   15831,  15562,  15024,  16098,  16465,  17475,  16946,  17589,  17278,  17590,  16898,  19061,
    17290,     17471,   18028,  17496,  18008,  18976,  17323,  18374,  19049,  20065,  19034,  19313,  18841,  19173,
    18132,     20138,   19217,  19928,  20578,  19905,  20357,  20179,  19783,  21386,  22104,  23311,  22398,  22503,
    21639,     21517,   20713,  22976,  22331,  23341,  23712,  23153,  23442,  22964,  22182,  23841,  25007,  26093,
    24495,     25057,   23972,  24146,  24195,  27437,  26141,  26801,  27333,  26991,  27175,  27144,  25823,  28241,
    29000,     29676,   27509,  28396,  28221,  28897,  27519,  30838,  29626,  30640,  31427,  30312,  31184,  30983,
    28897,     31837,   32179,  33558,  32092,  32768,  31857,  33625,  32394,  36299,  34485,  35503,  36244,  34847,
    35760,     35114,   33785,  35856,  36583,  35943,  27454,  31549,  25687,  23310,  21128,  22734,  21192,  21290,
    21486,     20518,   20411,  19769,  18943,  20019,  20198,  21029,  19656,  19551,  18558,  18387,  17365,  19002,
    17648,     17727,   17801,  17202,  17341,  16945,  16166,  16776,  16971,  17616,  16445,  16546,  15962,  16193,
    15519,     17165,   16169,  16597,  16986,  16406,  16304,  15684,  14970,  15887,  16344,  17300,  16441,  16722,
    16392,     16959,   16640,  18970,  17911,  18574,  19382,  18017,  18014,  17431,  17106,  18386,  18853,  19619,
    18710,     19117,   18733,  19137,  18469,  20631,  19454,  19740,  20103,  19705,  20083,  19826,  19494,  21071,
    21855,     22884,   21994,  22512,  22297,  22822,  21539,  23596,  21993,  22484,  23033,  22542,  23500,  23443,
    22812,     24360,   24718,  25163,  24506,  25064,  24843,  24747,  23445,  26084,  25031,  26147,  27072,  26784,
    27262,     26974,   26143,  28401,  29296,  30189,  28802,  29000,  27933,  27973,  27798,  31026,  29199,  29898,
    30362,     30281,   31278,  30975,  30435,  31944,  32136,  33994,  32017,  32380,  31837,  32216,  31975,  35994,
    34307,     35222,   35987,  34910,  35757,  35347,  34497,  36614,  37244,  38660,  36791,  37257,  36384,  29145,
    29890,     29875,   24813,  23283,  23100,  22003,  21808,  21050,  19990,  21130,  21371,  21972,  20524,  20404,
    19853,     19979,   18811,  20334,  18644,  18737,  18952,  18125,  17975,  17460,  16774,  17869,  17997,  18554,
    17279,     17167,   16413,  16419,  15358,  16975,  15951,  16547,  17107,  16569,  16635,  16242,  15684,  16826,
    16920,     17376,   16335,  16293,  15964,  16170,  15592,  17391,  16707,  17518,  18268,  18025,  18529,  19061,
    17920,     18299,   18272,  18842,  18039,  18522,  18202,  18635,  18070,  20327,  19386,  19952,  20505,  19848,
    20523,     19668,   18649,  19620,  20255,  21656,  21018,  21630,  21447,  21905,  21337,  23641,  22196,  23034,
    23544,     22457,   22425,  21732,  21678,  23276,  24467,  25262,  24158,  24512,  24563,  24822,  23760,  26331,
    24968,     25429,   26011,  25078,  25025,  25448,  25069,  26948,  27679,  30054,  29320,  29037,  28382,  28886,
    27141,     30235,   29011,  29347,  30014,  28796,  29343,  29238,  28820,  30775,  32572,  33994,  32201,  32925,
    32349,     32251,   30369,  34135,  32866,  33546,  34593,  33473,  34952,  34339,  33665,  36003,  36986,  38782,
    37319,     37159,   37069,  37523,  35520,  39055,  37340,  34650,  29668,  30636,  26236,  23311,  21856,  22796,
    23003,     23713,   21909,  21985,  21032,  20958,  19990,  21753,  20388,  20734,  20840,  19768,  19419,  18736,
    17879,     18730,   18766,  19232,  17970,  18387,  17778,  17791,  16687,  18011,  16901,  17114,  17300,  16576,
    16480,     16213,   15720,  16596,  16836,  17500,  16672,  17228,  16552,  16451,  15602,  17092,  16263,  16848,
    17125,     16502,   16929,  17032,  16836,  18200,  18818,  19917,  18996,  18809,  18107,  17906,  17076,  19258,
    18598,     18981,   19641,  19174,  19992,  19536,  18866,  20150,  20688,  21325,  20002,  20078,  19861,  20316,
    20175,     22708,   21962,  22782,  22914,  22292,  22815,  22460,  22262,  23559,  23936,  24171,  22454,  23145,
    23373,     24077,   23146,  25839,  24457,  25034,  25933,  25626,  25294,  25032,  24281,  25418,  25322,  27400,
    27056,     27580,   27461,  28350,  26737,  30296,  29266,  29711,  30126,  28873,  28841,  28233,  27212,  29183,
    30748,     32378,   30704,  31611,  31240,  31507,  30098,  33964,  33015,  33383,  34048,  32482,  32930,  32398,
    31798,     34163,   35296,  37150,  35351,  36650,  36465,  37051,  35687,  39548,  37121,  36864,  29434,  32020,
    28212,     24513,   22106,  22659,  22657,  23357,  21758,  21595,  20901,  20839,  19602,  21517,  20144,  20541,
    20726,     19763,   19635,  18919,  17964,  18816,  18972,  19576,  18165,  18195,  17724,  17912,  16956,  18687,
    17299,     17485,   17576,  16653,  16658,  16259,  15510,  16427,  16620,  17372,  16357,  16637,  16336,  16542,
    15768,     17334,   16350,  16753,  17012,  16450,  16709,  16420,  16166,  17515,  18435,  19411,  18837,  18831,
    18422,     18461,   17491,  19025,  18016,  18518,  19221,  18697,  19488,  19401,  18536,  19733,  20409,  21215,
    20223,     20366,   19777,  20004,  19270,  21940,  21102,  21807,  23314,  21981,  22449,  22310,  21805,  23347,
    23882,     24886,   23072,  23354,  22546,  22444,  22550,  25541,  24712,  24978,  25592,  24284,  25038,  24989,
    24394,     25831,   26662,  27135,  25187,  26356,  26755,  27403,  26734,  29833,  28477,  28949,  30232,  29524,
    29269,     28677,   27868,  29368,  29343,  30815,  30168,  31118,  30830,  31001,  30053,  33667,  32237,  33062,
    34192,     32964,   33013,  32203,  31460,  33596,  34626,  36337,  34987,  35293,  35602,  36563,  35388,  39209,
    37209,     37909,   38708,  37174,  36346,  28226,  30566,  27910,  24815,  23996,  22211,  22381,  21434,  21290,
    19985,     21931,   20596,  21043,  21189,  20029,  20178,  19641,  18682,  19308,  19203,  19610,  18581,  18590,
    17590,     17562,   16699,  18627,  17579,  17810,  17824,  16792,  16890,  16434,  15656,  16406,  16433,  17257,
    16418,     16587,   15807,  16035,  15436,  17330,  16373,  16453,  16650,  16141,  16436,  16136,  15564,  16602,
    16994,     17981,   17500,  18261,  17808,  18522,  17477,  19218,  17895,  18128,  18598,  17920,  18649,  18548,
    17792,     18936,   19527,  20409,  19536,  19944,  19447,  19652,  18696,  20839,  19824,  20573,  21243,  21562,
    21579,     20908,   20611,  22222,  23032,  24392,  23224,  23148,  22479,  22674,  21182,  24003,  23271,  24139,
    24759,     23816,   23842,  23608,  23295,  25184,  25975,  27094,  25509,  25056,  24603,  25900,  25185,  28144,
    27094,     27689,   28960,  27950,  28830,  28372,  26970,  29153,  29339,  30575,  28505,  29473,  29223,  29726,
    28716,     32201,   30548,  31612,  32496,  32271,  32720,  31434,  30566,  32487,  33324,  34839,  33266,  33667,
    33967,     34860,   33638,  37539,  35858,  37024,  37593,  36462,  36781,  35255,  29121,  30673,  29784,  26836,
    23134,     22682,   21843,  21657,  20332,  22111,  20702,  21144,  21318,  20368,  20174,  19822,  19098,  20059,
    19989,     20195,   18775,  18879,  18145,  17870,  16804,  18355,  17532,  17891,  18122,  17224,  17057,  16684,
    15881,     16738,   16833,  17356,  16464,  16791,  16344,  16386,  15657,  17372,  16445,  16671,  16819,  15933,
    16035,     15867,   15404,  16446,  16675,  17672,  17098,  17591,  17705,  18202,  17510,  19828,  18106,  18176,
    18417,     17862,   18596,  18562,  17863,  18890,  19414,  20276,  19507,  19826,  19352,  19614,  18730,  20739,
    19447,     20012,   20701,  21039,  21349,  20809,  20508,  22007,  22704,  24183,  23111,  23152,  22515,  22763,
    21022,     23676,   22851,  23871,  24581,  23657,  23754,  23555,  23274,  25065,  25577,  26904,  25410,  24740,
    24539,     25397,   24473,  27266,  26447,  27252,  28589,  27764,  28758,  28726,  26982,  29172,  29405,  30477,
    27933,     29380,   28924,  29436,  28521,  31655,  30258,  31302,  31952,  31819,  32545,  31370,  30357,  32123,
    32680,     34183,   32637,  32932,  33191,  34517,  33346,  37307,  35456,  36661,  37475,  35975,  36718,  36128,
    34858,     34152,   29070,  33393,  26467,  23873,  22082,  21754,  20541,  22146,  20701,  20998,  21304,  20148,
    20278,     19758,   18894,  20039,  20166,  20620,  19038,  18766,  18008,  17950,  16927,  18283,  17090,  17461,
    17912,     17075,   17068,  16462,  15655,  16634,  16853,  17558,  16444,  16521,  16045,  16139,  15238,  16843,
    16020,     16525,   16689,  15710,  15782,  15548,  15067,  16126,  16648,  17357,  16529,  16884,  16941,  17442,
    17077,     18785,   18138,  18204,  18341,  17550,  18228,  18269,  17413,  18391,  18874,  19616,  18886,  19225,
    18865,     19197,   18325,  20407,  19285,  19637,  20081,  20278,  20216,  20139,  19879,  21475,  22047,  23260,
    22448,     22616,   22172,  22492,  21131,  23140,  22126,  22964,  23701,  23053,  23203,  22899,  22582,  24313,
    25064,     26190,   24771,  24755,  23727,  24837,  23908,  26461,  25227,  25989,  27388,  26856,  27688,  27863,
    26290,     28406,   28889,  29793,  27583,  28842,  28390,  28679,  27524,  30780,  29225,  30245,  31069,  30615,
    31685,     31195,   29236,  31874,  31983,  33189,  31709,  31902,  32036,  33260,  32176,  36123,  34354,  35443,
    36381,     34833,   35885,  35304,  34062,  36378,  36340,  30065,  30912,  27938,  24139,  22712,  20953,  22717,
    21013,     21061,   21252,  20283,  20143,  19603,  18757,  19838,  20102,  20842,  19326,  19026,  18050,  18124,
    17102,     18731,   17301,  17502,  17814,  17129,  17171,  16769,  16067,  16906,  17100,  17647,  16469,  16430,
    15779,     16091,   15413,  17181,  16353,  16572,  16878,  16061,  15914,  15567,  15039,  16017,  16589,  17330,
    16621,     16847,   16516,  17197,  16806,  18947,  17900,  18614,  18382,  17741,  18372,  17898,  17356,  18342,
    18820,     19626,   18770,  19143,  18792,  19169,  18438,  20692,  19490,  19733,  20066,  19955,  20367,  20128,
    19689,     21147,   21853,  23056,  22231,  22895,  22248,  22438,  21240,  23580,  22071,  22659,  23565,  22976,
    23469,     23357,   22385,  23735,  24989,  26309,  24765,  25374,  24260,  24526,  23988,  26801,  25360,  25909,
    26563,     26763,   27544,  27482,  27028,  28078,  29414,  30062,  27986,  28602,  28578,  28987,  27334,  30538,
    29232,     29833,   31164,  30241,  31356,  31342,  29618,  31916,  32351,  33447,  31772,  32330,  31718,  33361,
    32203,     36081,   34338,  35358,  36197,  34764,  36000,  35397,  34255,  36471,  36990,  31990,  30130,  28592,
    24340,     22578,   20717,  22383,  20741,  20857,  20918,  20018,  20043,  19507,  18647,  19761,  20050,  20768,
    19474,     19403,   18241,  18227,  17144,  18776,  17390,  17496,  17614,  17126,  17154,  16675,  15855,  16579,
    16871,     17529,   16239,  16207,  15559,  15816,  15247,  16896,  15968,  16431,  16942,  16369,  16143,  15513,
    14968,     15809,   16227,  16928,  16109,  16472,  16219,  16630,  16339,  18571,  17662,  18465,  19215,  17716,
    17643,     17195,   16740,  17905,  18371,  19222,  18415,  18800,  18582,  19047,  18264,  20491,  19444,  19680,
    19780,     19297,   19653,  19295,  19127,  20591,  21451,  22532,  21739,  22378,  21773,  22189,  21152,  23489,
    21858,     22214,   22686,  22100,  22651,  22659,  21969,  23455,  24530,  25813,  24371,  24967,  24140,  23913,
    23350,     26298,   24594,  25136,  25639,  25508,  26910,  26850,  26467,  27724,  29025,  29716,  27757,  27972,
    28104,     28456,   26853,  29723,  28392,  28901,  30038,  29452,  30561,  30872,  29490,  31613,  32129,  33205,
    31451,     31653,   30948,  32327,  31129,  34932,  33460,  34481,  35509,  33960,  35288,  34702,  33859,  35993,
    36484,     37943,   30678,  29490,  28175,  24698,  21631,  22779,  21059,  21020,  21210,  20141,  20244,  19612,
    18718,     19831,   19997,  20860,  19582,  19668,  18747,  18414,  17211,  18959,  17780,  17846,  17919,  17197,
    17403,     17008,   16276,  17169,  17218,  17826,  16577,  16572,  15987,  16014,  15342,  17064,  16043,  16455,
    16835,     16319,   16407,  15904,  15055,  16017,  16248,  17128,  16219,  16489,  16162,  16472,  16049,  18175,
    17732,     18075,   18652,  18807,  18627,  17547,  16874,  17948,  18458,  19319,  18450,  18813,  18536,  18905,
    18258,     20475,   19564,  19940,  20314,  19458,  20159,  19265,  18747,  20334,  21315,  22397,  21695,  22244,
    21955,     22291,   21254,  23608,  22402,  22578,  23128,  22393,  22445,  22803,  22135,  23447,  24091,  25942,
    24996,     24696,   24678,  24421,  23516,  26420,  25028,  25371,  25790,  24931,  26428,  26520,  26377,  27942,
    28979,     30412,   28416,  28461,  27569,  28674,  27618,  30085,  28441,  29031,  29581,  29598,  30253,  30462,
    29835,     31516,   32539,  33911,  31956,  32076,  30792,  32176,  31259,  34994,  33458,  34476,  35293,  34474,
    35186,     34837,   33927,  36228,  37044,  38493,  36570,  32130,  29004,  29502,  24136,  23808,  21575,  21583,
    21880,     20599,   20461,  20003,  19271,  20247,  20437,  20948,  19637,  19944,  19294,  19156,  17699,  19062,
    17854,     18153,   18205,  17310,  17231,  17019,  16391,  17389,  17390,  17780,  16522,  16681,  15983,  16197,
    15280,     16936,   16156,  16455,  16744,  15929,  16208,  16109,  15410,  16049,  16174,  16875,  15963,  16397,
    15986,     16215,   15577,  17399,  17028,  17785,  18336,  17789,  18703,  17913,  16788,  17690,  18157,  19109,
    18274,     18597,   18100,  18394,  17882,  20074,  19154,  19662,  20109,  19284,  20137,  19360,  18544,  19928,
    20708,     21958,   21281,  21882,  21455,  21776,  20832,  23190,  22201,  22591,  22851,  22176,  22227,  22089,
    21932,     23349,   23408,  25238,  24506,  24684,  23814,  24434,  23095,  25816,  24756,  25365,  25676,  24782,
    25283,     25637,   25366,  27523,  28389,  29655,  28295,  28593,  27705,  27619,  27040,  30209,  28682,  29047,
    29715,     28271,   29516,  29420,  28815,  31379,  32221,  33414,  31887,  32102,  31239,  30727,  30571,  34166,
    33044,     33805,   34785,  33590,  34456,  34153,  33442,  35689,  36520,  38130,  36367,  36786,  35936,  32796,
    26621,     32177,   25889,  23593,  22704,  21461,  21497,  20708,  19661,  20525,  21012,  21734,  20312,  20363,
    19520,     19800,   18761,  20437,  18773,  18697,  18737,  17962,  17988,  17306,  16545,  17392,  17794,  18495,
    17271,     17068,   16281,  16388,  15518,  17032,  15908,  16137,  16692,  16260,  16519,  16104,  15639,  16534,
    16942,     17143,   15989,  16149,  15602,  15998,  15282,  17027,  16313,  16782,  17535,  17268,  17885,  17867,
    17514,     19104,   18096,  18618,  17675,  18229,  17849,  18162,  17523,  19737,  18882,  19475,  19990,  19344,
    20165,     19667,   18542,  19446,  19678,  20903,  20352,  21178,  20975,  21353,  20559,  22728,  21525,  22423,
    23049,     22096,   22588,  21801,  20913,  22532,  23224,  23943,  23563,  24255,  24191,  24340,  22898,  25530,
    24227,     25241,   25808,  24585,  24741,  24724,  23974,  25525,  27271,  29147,  28246,  28036,  27771,  28230,
    26410,     29505,   28393,  28982,  29496,  28246,  28553,  28236,  27378,  29846,  31547,  33125,  31247,  32135,
    31546,     31557,   29663,  33267,  32177,  32948,  33947,  32478,  33690,  33274,  32599,  34989,  35835,  37470,
    35894,     36620,   36228,  36479,  34684,  38065,  31368,  29483,  30333,  25284,  23098,  21788,  20509,  21347,
    21429,     22107,   20707,  20849,  19939,  19987,  18990,  20702,  19594,  19905,  20003,  18859,  18480,  17953,
    17206,     17985,   18040,  18560,  17449,  17756,  16997,  16930,  15914,  17359,  16375,  16642,  16888,  16225,
    16259,     16081,   15469,  16428,  16574,  17176,  16426,  16505,  15777,  15873,  15120,  16811,  16228,  16602,
    16928,     16403,   16720,  16927,  16521,  17907,  18516,  19632,  17961,  17999,  17502,  17785,  17078,  19188,
    18399,     18815,   19291,  18780,  19616,  19341,  18384,  19552,  20039,  20794,  19678,  19939,  19874,  20369,
    20189,     22354,   21506,  21872,  22457,  21739,  22336,  21992,  21745,  22664,  23110,  23696,  22064,  23150,
    23030,     23565,   22718,  25062,  23903,  24358,  25365,  24867,  24640,  24684,  23716,  24500,  25574,  27452,
    26930,     27213,   26889,  27715,  26223,  29304,  28459,  29130,  29614,  28147,  28276,  27777,  26746,  28861,
    30308,     31665,   30111,  31081,  30642,  30853,  29286,  33129,  31991,  32541,  33079,  31614,  32447,  32063,
    31419,     33762,   34821,  36489,  34733,  35930,  35650,  35983,  34476,  38101,  31840,  29030,  30578,  25536,
    23178,     21560,   20281,  21141,  21259,  22008,  20549,  20768,  19911,  19982,  18888,  20619,  19492,  19765,
    19838,     18769,   18448,  17741,  16914,  17710,  17814,  18350,  17189,  17441,  16775,  16768,  15955,  17383,
    16377,     16753,   16970,  16104,  16037,  15783,  15280,  16406,  16680,  17474,  16547,  16513,  15654,  15722,
    14879,     16390,   15823,  16234,  16765,  16186,  16571,  16512,  16256,  17625,  18194,  19175,  18214,  17811,
    17090,     17330,   16903,  18961,  18114,  18619,  19063,  18505,  19240,  19390,  18396,  19371,  19944,  20565,
    19294,     19478,   19367,  20114,  19666,  22240,  21007,  21768,  22373,  21276,  22148,  21872,  21278,  22095,
    23203,     23528,   22373,  22277,  22514,  23509,  22695,  24992,  23668,  23941,  24840,  23965,  24938,  24371,
    23383,     25000,   25394,  25812,  25799,  27025,  27177,  27382,  26182,  29141,  27528,  28018,  29101,  28118,
    27972,     27831,   26983,  28568,  28393,  30772,  30326,  31106,  30072,  30688,  29715,  32826,  31023,  32287,
    32773,     31501,   31718,  31776,  31085,  33273,  34340,  35792,  34344,  35589,  35050,  35793,  34450,  37753,
    35825,     36347,   36852,  33684,  26960,  31459,  25911,  24495,  22882,  23107,  21599,  21577,  20563,  20441,
    19409,     21462,   20145,  20487,  20609,  19615,  19843,  19332,  18310,  18898,  18702,  19198,  18027,  18027,
    17172,     17205,   16577,  18459,  17124,  17207,  17107,  16366,  16509,  16151,  15500,  16275,  16421,  17427,
    16439,     16668,   16049,  16211,  15568,  16976,  15936,  16150,  16400,  15935,  16172,  16016,  15524,  16494,
    16906,     17989,   17454,  17906,  17542,  17876,  17324,  18792,  17550,  17973,  18673,  18025,  18484,  18353,
    17764,     18899,   19463,  20209,  19326,  19768,  19241,  19409,  18502,  20785,  19889,  20428,  22036,  20834,
    21169,     20963,   20598,  21735,  22930,  24112,  22529,  22148,  21659,  22347,  21603,  23935,  22768,  23386,
    24235,     23448,   24172,  24013,  23281,  24869,  25042,  25129,  24843,  25368,  25034,  25789,  24840,  27845,
    26677,     27353,   28206,  27877,  28568,  27746,  26735,  28472,  28847,  30094,  27673,  29184,  29021,  29366,
    28563,     31865,   30326,  31085,  32041,  31197,  31448,  31177,  30293,  32151,  32853,  34555,  33023,  33956,
    33650,     34313,   33137,  36912,  35379,  36089,  37043,  36049,  36834,  36114,  34944,  36962,  37700,  38695,
    37858,     38620,   38198,  38978,  37909,  42107,  40315,  41312,  42180,  41146,  42010,  41673,  40296,  42760,
    43351,     44768,   43657,  44799,  43912,  44496,  42926,  47815,  45767,  47055,  48049,  46882,  48198,  47682,
    46204,     48830,   48280,  51930,  49870,  50291,  49465,  50167,  48492,  54147,  51584,  53026,  54537,  53771,
    55152,     54441,   52607,  55744,  56561,  57668,  56516,  57139,  55825,  56405,  54346,  60510,  58138,  59794,
    61598,     60555,   62232,  61580,  59524,  63225,  63719,  66547,  64172,  64718,  62819,  63252,  61027,  68438,
    65833,     67952,   69933,  68532,  70997,  70211,  68103,  72077,  70259,  75916,  72235,  72529,  70702,  72089,
    70309,     79174,   75793,  78097,  80133,  79243,  81578,  80557,  77481,  81180,  81462,  83186,  82233,  83929,
    83371,     85514,   83166,  92513,  88215,  89976,  91077,  89075,  91675,  90806,  88470,  94743,  94857,  104054,
    101581,    103419,  99355,  99369,  95560,  106130, 101191, 105160, 109532, 109061, 115907, 116155, 113099, 117251,
    112361,    123445,  121496, 125703, 124695, 127460, 122552, 133765, 126364, 131615, 137137, 141362, 154653, 159045,
    148209,    154150,  159314, 174667, 176226, 177164, 169089, 168175, 169164, 199294, 191924, 196945, 203288, 216459,
    265282,    266030,  273174, 351885, 333972, 416099, 401449, 470721, 428740, 492275, 459711, 642460, 766257,
};
// The edge the twentieth (last) drive closed on. Every edge behind it is a coasting wheel.
static constexpr size_t BLOCK3_LAST_DRIVE_CLOSE = 2775;

TEST(RowingPhase, TwentyCountedPullsCountTwentyWhenTheWheelStops) {
  RowingProbe rower(16);
  sensor::Sensor drive_length;
  rower.set_drive_length_sensor(&drive_length);
  std::vector<float> lengths;
  drive_length.add_on_state_callback([&lengths](float length_m) { lengths.push_back(length_m); });
  uint32_t now_ms = BLOCK3_START_MS;
  uint16_t tail_opens = 0;
  bool was_drive = false;
  for (size_t i = 0; i < BLOCK3_PULSES; i++) {
    now_ms += BLOCK3_GAP_MS[i];
    // The first edge has no earlier edge to have been measured against, exactly as at boot.
    rower.feed_pulse(now_ms, i == 0 ? 0u : BLOCK3_WIDTH_US[i]);
    rower.run_loop(now_ms);
    const bool in_drive = rower.in_drive_phase();
    if (i > BLOCK3_LAST_DRIVE_CLOSE && !was_drive && in_drive) {
      tail_opens++;
    }
    was_drive = in_drive;
  }
  // Twenty pulls in, twenty drives closed and published: no drive the wheel invented for
  // itself, and none of the twenty swallowed another.
  EXPECT_EQ(lengths.size(), 20u);
  EXPECT_EQ(tail_opens, 0u) << "a drive opened in the 21.6 s of wheel coasting behind the last pull";
  // The stroke a drive earns is normally paid when the next drive opens. The 20th has no next
  // one: on the machine it arrived 51.6 s later, once the silence had ended the spell - the fixture's
  // stop pass is the 5 s timeout these tests clock with.
  EXPECT_EQ(rower.stroke_count(), 19u) << "the last closed drive is still owed";
  // The 20th pull's cord, which the machine also measured: 0.93 m from catch to finish, one edge
  // (0.0226 m) shorter than the 42-edge 0.948 m the exponential floor reported - the table floor ends
  // the drive one pulse earlier. The pull the operator counted is the same pull either way.
  EXPECT_NEAR(lengths.back(), 0.9258f, 1e-3f);
  rower.run_loop(now_ms + TEST_TIMEOUT_US / MICROSECONDS_PER_MILLISECOND + 1);
  EXPECT_FALSE(rower.running());
  EXPECT_EQ(rower.stroke_count(), 20u) << "the twentieth pull the operator counted";
  // Once, not per pass of the loop: a 21st here is the phantom this fixture exists to catch.
  rower.run_loop(now_ms + TEST_TIMEOUT_US / MICROSECONDS_PER_MILLISECOND + 10000);
  EXPECT_EQ(rower.stroke_count(), 20u) << "the stop counted the 20th pull exactly once";
}

}  // namespace esphome::rowing_machine::testing

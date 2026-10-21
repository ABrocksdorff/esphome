#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <string>

#include "esphome/components/rowing_machine/rowing_machine.h"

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
  const size_t len = format_curve_json(buf, sizeof(buf), 12, 850, 250);
  EXPECT_EQ(len, 25u);
  EXPECT_EQ(std::string(buf, len), R"({"p":12,"ms":850,"N":250})");
}

TEST(FormatCurveJson, NegativeForceIsKept) {
  char buf[CURVE_JSON_MAX_LEN];
  format_curve_json(buf, sizeof(buf), 0, 0, -7);
  EXPECT_EQ(std::string(buf), R"({"p":0,"ms":0,"N":-7})");
}

TEST(FormatCurveJson, TooSmallBufferYieldsNothing) {
  char buf[8];
  EXPECT_EQ(format_curve_json(buf, sizeof(buf), 12, 850, 250), 0u);
}

TEST(FormatTargetJson, WritesThePassedSplit) {
  char buf[TARGET_JSON_MAX_LEN];
  const size_t len = format_target_json(buf, sizeof(buf), 500, 1234);
  EXPECT_EQ(len, 19u);
  EXPECT_EQ(std::string(buf, len), R"({"m":500,"ms":1234})");
}

TEST(FormatTargetJson, DistancesAboveTheUint16RangeDoNotWrap) {
  char buf[TARGET_JSON_MAX_LEN];
  format_target_json(buf, sizeof(buf), 70000, 1);
  EXPECT_EQ(std::string(buf), R"({"m":70000,"ms":1})");
}

TEST(FormatTargetJson, TooSmallBufferYieldsNothing) {
  char buf[4];
  EXPECT_EQ(format_target_json(buf, sizeof(buf), 500, 1234), 0u);
}

}  // namespace esphome::rowing_machine::testing

#include <gtest/gtest.h>

#include <cstdint>

#include "esphome/components/gcodestreamer/gcodestreamer.h"

namespace esphome::gcodestreamer::testing {

// --- parse_trailing_uint ---

TEST(ParseTrailingUint, EmptyString) { EXPECT_FALSE(parse_trailing_uint("").has_value()); }

TEST(ParseTrailingUint, NoTrailingDigits) { EXPECT_FALSE(parse_trailing_uint("Resend:").has_value()); }

TEST(ParseTrailingUint, TrailingSingleDigit) {
  auto v = parse_trailing_uint("Resend: 5");
  ASSERT_TRUE(v.has_value());
  EXPECT_EQ(*v, 5u);
}

TEST(ParseTrailingUint, TrailingMultiDigit) {
  auto v = parse_trailing_uint("Resend:1234");
  ASSERT_TRUE(v.has_value());
  EXPECT_EQ(*v, 1234u);
}

TEST(ParseTrailingUint, OnlyDigitsParsesWholeString) {
  auto v = parse_trailing_uint("42");
  ASSERT_TRUE(v.has_value());
  EXPECT_EQ(*v, 42u);
}

TEST(ParseTrailingUint, ZeroIsAccepted) {
  auto v = parse_trailing_uint("0");
  ASSERT_TRUE(v.has_value());
  EXPECT_EQ(*v, 0u);
}

TEST(ParseTrailingUint, DigitsFollowedByNonDigitAreIgnored) {
  EXPECT_FALSE(parse_trailing_uint("Error:Line:5:").has_value());
}

TEST(ParseTrailingUint, LeadingZerosAreKeptInsideTheDigitRun) {
  auto v = parse_trailing_uint("line007");
  ASSERT_TRUE(v.has_value());
  EXPECT_EQ(*v, 7u);
}

TEST(ParseTrailingUint, ElevenDigitsRejectedBeforeParse) {
  EXPECT_FALSE(parse_trailing_uint("12345678901").has_value());
}

TEST(ParseTrailingUint, MaxUint32Accepted) {
  auto v = parse_trailing_uint("4294967295");
  ASSERT_TRUE(v.has_value());
  EXPECT_EQ(*v, UINT32_MAX);
}

TEST(ParseTrailingUint, OverflowBeyondUint32Rejected) { EXPECT_FALSE(parse_trailing_uint("4294967296").has_value()); }

TEST(ParseTrailingUint, NoTrailingRunForMidStringDigits) {
  EXPECT_FALSE(parse_trailing_uint("N5:G1 X100:").has_value());
}

// --- starts_with ---

TEST(StartsWith, EmptyPrefixAlwaysTrue) {
  EXPECT_TRUE(starts_with("", ""));
  EXPECT_TRUE(starts_with("anything", ""));
}

TEST(StartsWith, ExactMatch) { EXPECT_TRUE(starts_with(";EXIT", ";EXIT")); }

TEST(StartsWith, PrefixLongerThanLine) { EXPECT_FALSE(starts_with(";EX", ";EXIT")); }

TEST(StartsWith, MismatchAtFirstByte) { EXPECT_FALSE(starts_with(";EXIT", ";NOEXIT")); }

TEST(StartsWith, PrefixMatchAtStart) {
  EXPECT_TRUE(starts_with(";EXIT now", ";EXIT"));
  EXPECT_TRUE(starts_with("ok 10", "ok"));
}

TEST(StartsWith, MatchOnlyFromStartNotAnywhere) {
  EXPECT_FALSE(starts_with("nok", "ok"));
  EXPECT_FALSE(starts_with("Resend:12", "12"));
}

TEST(StartsWith, CaseSensitive) { EXPECT_FALSE(starts_with("Ok 1", "ok")); }

TEST(StartsWith, EmptyLineWithNonEmptyPrefix) { EXPECT_FALSE(starts_with("", "ok")); }

// --- checksum_line ---

TEST(ChecksumLine, EmptyStringIsZero) { EXPECT_EQ(checksum_line(""), 0); }

TEST(ChecksumLine, SingleByteIsByteValue) { EXPECT_EQ(checksum_line("A"), static_cast<uint8_t>('A')); }

TEST(ChecksumLine, TwoByteXor) { EXPECT_EQ(checksum_line("AB"), static_cast<uint8_t>('A' ^ 'B')); }

TEST(ChecksumLine, KnownMarlinFrame) {
  // "N1G1" XOR'd byte-by-byte: 0x4E ^ 0x31 ^ 0x47 ^ 0x31.
  EXPECT_EQ(checksum_line("N1G1"), static_cast<uint8_t>(0x4E ^ 0x31 ^ 0x47 ^ 0x31));
}

TEST(ChecksumLine, RepeatedPairCancels) { EXPECT_EQ(checksum_line("AA"), 0); }

TEST(ChecksumLine, WhitespaceIsIncludedInChecksum) {
  EXPECT_EQ(checksum_line("A B"), static_cast<uint8_t>('A' ^ ' ' ^ 'B'));
}

TEST(ChecksumLine, TruncatedAtFirstNull) {
  const char buf[] = {'A', 'B', '\0', 'C', '\0'};
  EXPECT_EQ(checksum_line(buf), static_cast<uint8_t>('A' ^ 'B'));
}

}  // namespace esphome::gcodestreamer::testing

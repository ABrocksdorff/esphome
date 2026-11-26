#include <cstring>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "esphome/components/hoymiles/hoymiles.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/time/real_time_clock.h"
#include "esphome/core/helpers.h"

namespace esphome::hoymiles::testing {

namespace {

constexpr uint64_t SERIAL = 0x112100000000ULL;
constexpr uint64_t DTU_SERIAL = 0x1121ffffffffULL;
constexpr uint8_t HEADER_SIZE = 10;
constexpr uint8_t HM_1CH_STATS_SIZE = 30;
constexpr uint8_t HM_4CH_STATS_SIZE = 62;
constexpr uint8_t FRAGMENT_DATA_SIZE = 20;
constexpr time_t DAY_ONE_EPOCH = 1767268800;  // 2026-01-01 12:00 UTC

/// A clock the test drives; the component only ever reads now() from it.
class FakeClock : public time::RealTimeClock {
 public:
  void update() override {}
  time_t timestamp_now() override { return this->epoch_; }
  time_t epoch_{DAY_ONE_EPOCH};
};

/// Grants the tests the parts of the component they drive directly.
class StatsProbe : public HoymilesStats {
 public:
  explicit StatsProbe(uint8_t model) : HoymilesStats(SERIAL, model, 3) {}

  using HoymilesStats::add_rx_fragment_;
  using HoymilesStats::assign_model_;
  using HoymilesStats::convert_serial_to_radio_id_;
  using HoymilesStats::get_channel_field_;
  using HoymilesStats::is_complete_transaction_;
  using HoymilesStats::publish_sensors_;
  using HoymilesStats::reset_daily_maxes_;
  using HoymilesStats::store_response_;
  using HoymilesStats::verify_response_;

  /// The tail of handle_timeout_() once every fragment is in, without the radio resend path.
  bool finish_read() {
    const bool ok = this->verify_response_() && this->store_response_();
    this->stats_valid_ = ok;
    return ok;
  }

  const ByteAssign *assignment() const { return this->assignment_; }
  uint8_t assignment_size() const { return this->assignment_size_; }
  uint8_t expected_stats_size() const { return this->expected_stats_size_; }
  uint8_t dc_channel_count() const { return this->dc_channel_count_; }
  uint8_t stats_size() const { return this->stats_size_; }
  float max_daily_power() const { return this->max_daily_power_; }
  void set_max_daily_power(float value) { this->max_daily_power_ = value; }
};

/// One fragment as the inverter sends it: header, payload slice and the CRC8 trailer.
std::vector<uint8_t> make_fragment(uint8_t id, bool last, const uint8_t *data, uint8_t len) {
  std::vector<uint8_t> out(HEADER_SIZE + len + 1, 0);
  out[0] = STATS_RESPONSE_CMD;
  out[9] = static_cast<uint8_t>(id | (last ? 0x80 : 0x00));
  std::memcpy(&out[HEADER_SIZE], data, len);
  const uint8_t framed = static_cast<uint8_t>(HEADER_SIZE + len);
  out[framed] = crc8(out.data(), framed, 0x00, 0x01, true);
  return out;
}

void put_be16(uint8_t *out, uint8_t at, uint16_t value) {
  out[at] = static_cast<uint8_t>(value >> 8);
  out[at + 1] = static_cast<uint8_t>(value & 0xff);
}

void put_be32(uint8_t *out, uint8_t at, uint32_t value) {
  out[at] = static_cast<uint8_t>(value >> 24);
  out[at + 1] = static_cast<uint8_t>(value >> 16);
  out[at + 2] = static_cast<uint8_t>(value >> 8);
  out[at + 3] = static_cast<uint8_t>(value & 0xff);
}

/// A HM-300/350/400-1T statistics payload with a value in every field of the model table.
std::array<uint8_t, HM_1CH_STATS_SIZE> build_payload() {
  std::array<uint8_t, HM_1CH_STATS_SIZE> payload{};
  put_be16(payload.data(), 2, 3500);    // panel voltage    -> 350.0 V
  put_be16(payload.data(), 4, 1234);    // panel current    -> 12.34 A
  put_be16(payload.data(), 6, 400);     // panel power      -> 40.0 W
  put_be32(payload.data(), 8, 0x1617);  // panel total      -> 5.655 kWh
  put_be16(payload.data(), 12, 5432);   // panel daily      -> 5432.0 Wh
  put_be16(payload.data(), 14, 2311);   // ac voltage       -> 231.1 V
  put_be16(payload.data(), 16, 5003);   // grid frequency   -> 50.03 Hz
  put_be16(payload.data(), 18, 1987);   // ac power         -> 198.7 W
  put_be16(payload.data(), 20, 0xff88);  // reactive power, signed -> -12.0 var
  put_be16(payload.data(), 22, 872);    // ac current       -> 8.72 A
  put_be16(payload.data(), 24, 999);    // power factor     -> 0.999
  put_be16(payload.data(), 26, 427);    // temperature      -> 42.7 C
  return payload;
}

/// Sends the payload as radio fragments of FRAGMENT_DATA_SIZE bytes, the last one carrying
/// the response CRC16. A byte of the first fragment can be damaged to test the CRC check.
void feed_response(StatsProbe &probe, const uint8_t *payload, uint8_t size, int corrupt_first_at = -1) {
  const uint16_t crc = crc16(payload, size, 0xffff, 0xa001);
  uint8_t id = 1;
  for (uint8_t offset = 0; offset < size; offset += FRAGMENT_DATA_SIZE, ++id) {
    const bool last = offset + FRAGMENT_DATA_SIZE >= size;
    const uint8_t chunk = last ? static_cast<uint8_t>(size - offset) : FRAGMENT_DATA_SIZE;
    std::vector<uint8_t> data(payload + offset, payload + offset + chunk);
    if (last) {
      data.push_back(static_cast<uint8_t>(crc >> 8));
      data.push_back(static_cast<uint8_t>(crc & 0xff));
    }
    auto fragment = make_fragment(id, last, data.data(), static_cast<uint8_t>(data.size()));
    if (id == 1 && corrupt_first_at >= 0) {
      fragment[HEADER_SIZE + static_cast<size_t>(corrupt_first_at)] ^= 0xff;  // damage after the CRCs
    }
    probe.add_rx_fragment_(fragment.data(), static_cast<uint8_t>(fragment.size()));
  }
}

}  // namespace

TEST(FragmentCrc, AcceptsAWellFormedFragment) {
  const auto fragment = make_fragment(1, true, reinterpret_cast<const uint8_t *>("\x01\x02"), 2);
  EXPECT_TRUE(check_fragment_crc(fragment.data(), static_cast<uint8_t>(fragment.size())));
}

TEST(FragmentCrc, RejectsACorruptedFragment) {
  auto fragment = make_fragment(1, true, reinterpret_cast<const uint8_t *>("\x01\x02"), 2);
  fragment[HEADER_SIZE] = 0x03;
  EXPECT_FALSE(check_fragment_crc(fragment.data(), static_cast<uint8_t>(fragment.size())));
}

TEST(FragmentCrc, RejectsWrongSizedFragment) {
  EXPECT_FALSE(check_fragment_crc(nullptr, 0));
  const std::array<uint8_t, MAX_RF_PAYLOAD_SIZE + 1> long_fragment{};
  EXPECT_FALSE(check_fragment_crc(long_fragment.data(), static_cast<uint8_t>(long_fragment.size())));
}

TEST(RadioAddress, PutsTheConstantMarkerInTheTopByte) {
  std::array<uint8_t, 5> address{};
  radio_address_array(address.data(), 0xffffffff01ULL);
  EXPECT_EQ(address[0], 0x01);
  EXPECT_EQ(address[1], 0xff);
  EXPECT_EQ(address[4], 0xff);
}

TEST(RadioAddress, DerivesTheReadingPipeFromTheDtuSerial) {
  StatsProbe probe(MODEL_HM_1CH);
  std::array<uint8_t, 5> address{};
  radio_address_array(address.data(), probe.convert_serial_to_radio_id_(DTU_SERIAL));
  EXPECT_EQ(address[0], 0x01);
  EXPECT_EQ(address[1], 0xff);
  EXPECT_EQ(address[2], 0xff);
  EXPECT_EQ(address[3], 0xff);
  EXPECT_EQ(address[4], 0xff);
}

TEST(ModelTable, FillsTheByteTableAndPacketSize) {
  StatsProbe probe(MODEL_HM_1CH);
  probe.assign_model_();
  ASSERT_NE(probe.assignment(), nullptr);
  EXPECT_GT(probe.assignment_size(), 0);
  EXPECT_EQ(probe.expected_stats_size(), HM_1CH_STATS_SIZE);
}

TEST(ModelTable, LeavesAnUnsupportedModelUnset) {
  StatsProbe probe(99);
  probe.assign_model_();
  EXPECT_EQ(probe.assignment(), nullptr);
  EXPECT_EQ(probe.assignment_size(), 0);
  EXPECT_EQ(probe.expected_stats_size(), 0);
}

TEST(FindAssignment, FindsAFieldOfTheModelAndMissesOneItLacks) {
  StatsProbe probe(MODEL_HM_1CH);
  probe.assign_model_();
  const auto *pac = find_assignment(probe.assignment(), probe.assignment_size(), ChannelType::CHANNEL_TYPE_AC,
                                    ChannelNumber::CHANNEL_NUMBER_CH0, FieldId::FIELD_ID_PAC);
  ASSERT_NE(pac, nullptr);
  EXPECT_EQ(pac->start, 18);
  EXPECT_EQ(find_assignment(probe.assignment(), probe.assignment_size(), ChannelType::CHANNEL_TYPE_DC,
                            ChannelNumber::CHANNEL_NUMBER_CH1, FieldId::FIELD_ID_UDC),
            nullptr);
}

TEST(ModelTable, SizesThePacketAndThePanelCountForEachModel) {
  struct Expectation {
    uint8_t model;
    uint8_t stats_size;
    uint8_t channels;
  };
  constexpr Expectation EXPECTATIONS[] = {
      {MODEL_HM_1CH, 30, 1},   {MODEL_HM_2CH, 42, 2},   {MODEL_HM_4CH, 62, 4},
      {MODEL_HERF_1CH, 42, 1}, {MODEL_HERF_2CH, 42, 2}, {MODEL_HERF_4CH, 62, 4},
  };
  for (const auto &expectation : EXPECTATIONS) {
    StatsProbe probe(expectation.model);
    probe.assign_model_();
    const std::string context = "model " + std::to_string(expectation.model);
    EXPECT_NE(probe.assignment(), nullptr) << context;
    EXPECT_EQ(probe.expected_stats_size(), expectation.stats_size) << context;
    EXPECT_EQ(probe.dc_channel_count(), expectation.channels) << context;
  }
}

TEST(Reassembly, TreatsTheTransactionAsIncompleteUntilTheLastFragment) {
  StatsProbe probe(MODEL_HM_1CH);
  probe.assign_model_();
  const auto payload = build_payload();
  const auto first = make_fragment(1, false, payload.data(), 20);
  probe.add_rx_fragment_(first.data(), static_cast<uint8_t>(first.size()));
  EXPECT_FALSE(probe.is_complete_transaction_());

  std::vector<uint8_t> tail(payload.begin() + 20, payload.end());
  tail.push_back(0);
  tail.push_back(0);
  const auto last = make_fragment(2, true, tail.data(), static_cast<uint8_t>(tail.size()));
  probe.add_rx_fragment_(last.data(), static_cast<uint8_t>(last.size()));
  EXPECT_TRUE(probe.is_complete_transaction_());
}

TEST(Response, DecodesEveryFieldOfTheModelTable) {
  StatsProbe probe(MODEL_HM_1CH);
  probe.assign_model_();
  const auto payload = build_payload();
  feed_response(probe, payload.data(), payload.size());
  ASSERT_TRUE(probe.finish_read());
  EXPECT_EQ(probe.stats_size(), HM_1CH_STATS_SIZE + 2);

  EXPECT_FLOAT_EQ(probe.get_channel_field_(ChannelType::CHANNEL_TYPE_DC, 0, FieldId::FIELD_ID_UDC), 350.0f);
  EXPECT_FLOAT_EQ(probe.get_channel_field_(ChannelType::CHANNEL_TYPE_DC, 0, FieldId::FIELD_ID_IDC), 12.34f);
  EXPECT_FLOAT_EQ(probe.get_channel_field_(ChannelType::CHANNEL_TYPE_DC, 0, FieldId::FIELD_ID_PDC), 40.0f);
  EXPECT_FLOAT_EQ(probe.get_channel_field_(ChannelType::CHANNEL_TYPE_DC, 0, FieldId::FIELD_ID_YT), 5.655f);
  EXPECT_FLOAT_EQ(probe.get_channel_field_(ChannelType::CHANNEL_TYPE_DC, 0, FieldId::FIELD_ID_YD), 5432.0f);
  EXPECT_FLOAT_EQ(probe.get_channel_field_(ChannelType::CHANNEL_TYPE_AC, 0, FieldId::FIELD_ID_UAC), 231.1f);
  EXPECT_FLOAT_EQ(probe.get_channel_field_(ChannelType::CHANNEL_TYPE_AC, 0, FieldId::FIELD_ID_F), 50.03f);
  EXPECT_FLOAT_EQ(probe.get_channel_field_(ChannelType::CHANNEL_TYPE_AC, 0, FieldId::FIELD_ID_PAC), 198.7f);
  EXPECT_FLOAT_EQ(probe.get_channel_field_(ChannelType::CHANNEL_TYPE_AC, 0, FieldId::FIELD_ID_Q), -12.0f);
  EXPECT_FLOAT_EQ(probe.get_channel_field_(ChannelType::CHANNEL_TYPE_AC, 0, FieldId::FIELD_ID_IAC), 8.72f);
  EXPECT_FLOAT_EQ(probe.get_channel_field_(ChannelType::CHANNEL_TYPE_AC, 0, FieldId::FIELD_ID_PF), 0.999f);
  EXPECT_FLOAT_EQ(probe.get_channel_field_(ChannelType::CHANNEL_TYPE_INV, 0, FieldId::FIELD_ID_T), 42.7f);
}

TEST(Response, SumsThePerChannelTotals) {
  StatsProbe probe(MODEL_HM_1CH);
  probe.assign_model_();
  const auto payload = build_payload();
  feed_response(probe, payload.data(), payload.size());
  ASSERT_TRUE(probe.finish_read());

  // The inverter-level power is the calculated sum of the panel inputs, one here.
  EXPECT_FLOAT_EQ(probe.get_channel_field_(ChannelType::CHANNEL_TYPE_INV, 0, FieldId::FIELD_ID_PDC), 40.0f);
}

TEST(Response, RejectsACorruptedPayload) {
  StatsProbe probe(MODEL_HM_1CH);
  probe.assign_model_();
  const auto payload = build_payload();
  feed_response(probe, payload.data(), payload.size(), 8);
  EXPECT_FALSE(probe.finish_read());
}

TEST(Response, ReassemblesAFourChannelPacketAcrossFourFragments) {
  StatsProbe probe(MODEL_HM_4CH);
  probe.assign_model_();
  std::array<uint8_t, HM_4CH_STATS_SIZE> payload{};
  put_be16(payload.data(), 2, 3500);    // panel 0 voltage -> 350.0 V
  put_be16(payload.data(), 24, 3400);   // panel 2 voltage -> 340.0 V
  put_be16(payload.data(), 8, 400);     // panel 0 power   -> 40.0 W
  put_be16(payload.data(), 10, 380);    // panel 1 power   -> 38.0 W
  put_be16(payload.data(), 30, 360);    // panel 2 power   -> 36.0 W
  put_be16(payload.data(), 32, 340);    // panel 3 power   -> 34.0 W
  put_be16(payload.data(), 46, 2311);   // ac voltage      -> 231.1 V
  put_be16(payload.data(), 50, 1480);   // ac power        -> 148.0 W
  put_be16(payload.data(), 58, 431);    // temperature     -> 43.1 C
  feed_response(probe, payload.data(), payload.size());
  ASSERT_TRUE(probe.finish_read());
  EXPECT_EQ(probe.stats_size(), HM_4CH_STATS_SIZE + 2);

  EXPECT_FLOAT_EQ(probe.get_channel_field_(ChannelType::CHANNEL_TYPE_DC, 2, FieldId::FIELD_ID_UDC), 340.0f);
  EXPECT_FLOAT_EQ(probe.get_channel_field_(ChannelType::CHANNEL_TYPE_AC, 0, FieldId::FIELD_ID_UAC), 231.1f);
  EXPECT_FLOAT_EQ(probe.get_channel_field_(ChannelType::CHANNEL_TYPE_INV, 0, FieldId::FIELD_ID_T), 43.1f);
  // The pair of a four input inverter shares one connector, and the total sums every panel.
  EXPECT_FLOAT_EQ(probe.get_channel_field_(ChannelType::CHANNEL_TYPE_DC, 1, FieldId::FIELD_ID_UDC), 350.0f);
  EXPECT_FLOAT_EQ(probe.get_channel_field_(ChannelType::CHANNEL_TYPE_INV, 0, FieldId::FIELD_ID_PDC), 148.0f);
}

TEST(Publish, SendsTheDecodedValuesToTheConfiguredSensors) {
  StatsProbe probe(MODEL_HM_1CH);
  FakeClock clock;
  probe.assign_model_();
  probe.set_time(&clock);
  sensor::Sensor ac_power;
  probe.set_ac_power(&ac_power);
  const auto payload = build_payload();
  feed_response(probe, payload.data(), payload.size());
  ASSERT_TRUE(probe.finish_read());

  probe.publish_sensors_();
  EXPECT_FLOAT_EQ(ac_power.state, 198.7f);
}

TEST(DailyMaxima, KeepsThemThroughADayAndDropsThemAtMidnight) {
  StatsProbe probe(MODEL_HM_1CH);
  FakeClock clock;
  probe.set_time(&clock);

  probe.reset_daily_maxes_();  // first pass just records the date
  probe.set_max_daily_power(250.0f);
  clock.epoch_ += 3600;
  probe.reset_daily_maxes_();
  EXPECT_FLOAT_EQ(probe.max_daily_power(), 250.0f);

  clock.epoch_ += 86400;
  probe.reset_daily_maxes_();
  EXPECT_FLOAT_EQ(probe.max_daily_power(), 0.0f);
}

}  // namespace esphome::hoymiles::testing

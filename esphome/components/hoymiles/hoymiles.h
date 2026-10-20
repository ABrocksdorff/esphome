#pragma once

#include "esphome/core/application.h"
#include "esphome/core/component.h"
#include "esphome/core/gpio.h"
#include "esphome/core/gpio_pin.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/time/real_time_clock.h"
#include "esphome/core/time.h"

#include <array>
#include <cmath>
#include <cinttypes>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <limits>
#include <memory>

#if defined(USE_ARDUINO) && defined(USE_ESP32) && defined(USE_HOYMILES_RF24)
#include <RF24.h>
#include <SPI.h>
#endif

namespace esphome::hoymiles {

ESPHOME_LOG_TAG(TAG, "hoymiles");

static constexpr uint8_t MAX_RF_PAYLOAD_SIZE = 32;
static constexpr uint8_t MAX_RF_FRAGMENT_COUNT = 13;
static constexpr uint8_t STATISTIC_PACKET_SIZE = 112;
static constexpr uint8_t MAX_DC_CHANNELS = 6;
static constexpr uint8_t MAX_RESEND_COUNT = 4;
static constexpr uint8_t MAX_RETRANSMIT_COUNT = 5;
static constexpr uint16_t CALC_MARKER = 0xffff;
static constexpr uint8_t STATS_REQUEST_CMD = 0x15;
static constexpr uint8_t STATS_RESPONSE_CMD = 0x95;
static constexpr uint8_t STATS_DATA_TYPE = 0x0B;
static constexpr uint8_t STATS_PAYLOAD_SIZE = 26;
static constexpr uint8_t REQUEST_PAYLOAD_SIZE = 10;
static constexpr uint32_t CHANNEL_HOPPING_MICROS = 5192;
static constexpr uint32_t STATS_RX_TIMEOUT_MS = 500;
static constexpr uint32_t REQUEST_RX_TIMEOUT_MS = 100;

static constexpr uint8_t MODEL_HM_1CH = 0;
static constexpr uint8_t MODEL_HM_2CH = 1;
static constexpr uint8_t MODEL_HM_4CH = 2;
static constexpr uint8_t MODEL_HMS_1CH = 3;
static constexpr uint8_t MODEL_HMS_1CH_V2 = 4;
static constexpr uint8_t MODEL_HMS_2CH = 5;
static constexpr uint8_t MODEL_HMS_4CH = 6;
static constexpr uint8_t MODEL_HERF_1CH = 7;
static constexpr uint8_t MODEL_HERF_2CH = 8;
static constexpr uint8_t MODEL_HERF_4CH = 9;
static constexpr uint8_t MODEL_HMT_4CH = 10;
static constexpr uint8_t MODEL_HMT_6CH = 11;

enum class ChannelType : uint8_t {
  CHANNEL_TYPE_AC = 0,
  CHANNEL_TYPE_DC,
  CHANNEL_TYPE_INV,
};

enum class ChannelNumber : uint8_t {
  CHANNEL_NUMBER_CH0 = 0,
  CHANNEL_NUMBER_CH1,
  CHANNEL_NUMBER_CH2,
  CHANNEL_NUMBER_CH3,
  CHANNEL_NUMBER_CH4,
  CHANNEL_NUMBER_CH5,
};

enum class FieldId : uint8_t {
  FIELD_ID_UDC = 0,
  FIELD_ID_IDC,
  FIELD_ID_PDC,
  FIELD_ID_YD,
  FIELD_ID_YT,
  FIELD_ID_UAC,
  FIELD_ID_IAC,
  FIELD_ID_PAC,
  FIELD_ID_MPAC,
  FIELD_ID_F,
  FIELD_ID_T,
  FIELD_ID_MT,
  FIELD_ID_PF,
  FIELD_ID_EFF,
  FIELD_ID_Q,
  FIELD_ID_EVT_LOG,
  FIELD_ID_IRR,
  FIELD_ID_UAC_1N,
  FIELD_ID_UAC_2N,
  FIELD_ID_UAC_3N,
  FIELD_ID_UAC_12,
  FIELD_ID_UAC_23,
  FIELD_ID_UAC_31,
  FIELD_ID_IAC_1,
  FIELD_ID_IAC_2,
  FIELD_ID_IAC_3,
};

enum class CalcId : uint8_t {
  CALC_ID_TOTAL_YT = 0,
  CALC_ID_TOTAL_YD,
  CALC_ID_CH_UDC,
  CALC_ID_TOTAL_PDC,
  CALC_ID_TOTAL_EFF,
  CALC_ID_TOTAL_IAC,
  CALC_ID_MAX_TEMPERATURE,
  CALC_ID_MAX_PAC,
  CALC_ID_CH_IRR,
};

struct ByteAssign {
  uint16_t start;
  uint16_t num;
  uint16_t div;
  ChannelType type;
  ChannelNumber ch;
  FieldId field;
  bool is_signed;
};

class HoymilesStats : public PollingComponent {
 public:
  explicit HoymilesStats(uint64_t serial, uint8_t model, uint8_t spi_host);

  void setup() override;
  void loop() override;
  void update() override;
  void dump_config() override;

  void set_serial(uint64_t serial) { this->serial_ = serial; }
  void set_dtu_serial(uint64_t dtu_serial) { this->dtu_serial_ = dtu_serial; }
  void set_ce_pin(uint8_t pin) { this->ce_pin_ = pin; }
  void set_irq_pin(InternalGPIOPin *pin) { this->irq_pin_ = pin; }
  /// Local clock: its epoch is sent to the inverter and its date change resets the daily maxima.
  void set_time(time::RealTimeClock *time) { this->time_ = time; }

  void set_dc_voltage(uint8_t channel, sensor::Sensor *value) {
    this->set_dc_sensor_(this->dc_voltage_sensors_, channel, value);
  }
  void set_dc_current(uint8_t channel, sensor::Sensor *value) {
    this->set_dc_sensor_(this->dc_current_sensors_, channel, value);
  }
  void set_dc_power(uint8_t channel, sensor::Sensor *value) {
    this->set_dc_sensor_(this->dc_power_sensors_, channel, value);
  }
  void set_dc_yield_day(uint8_t channel, sensor::Sensor *value) {
    this->set_dc_sensor_(this->dc_yield_day_sensors_, channel, value);
  }
  void set_dc_yield_total(uint8_t channel, sensor::Sensor *value) {
    this->set_dc_sensor_(this->dc_yield_total_sensors_, channel, value);
  }
  void set_dc_voltage0(sensor::Sensor *value) { this->set_dc_voltage(0, value); }
  void set_dc_voltage1(sensor::Sensor *value) { this->set_dc_voltage(1, value); }
  void set_dc_voltage2(sensor::Sensor *value) { this->set_dc_voltage(2, value); }
  void set_dc_voltage3(sensor::Sensor *value) { this->set_dc_voltage(3, value); }
  void set_dc_current0(sensor::Sensor *value) { this->set_dc_current(0, value); }
  void set_dc_current1(sensor::Sensor *value) { this->set_dc_current(1, value); }
  void set_dc_current2(sensor::Sensor *value) { this->set_dc_current(2, value); }
  void set_dc_current3(sensor::Sensor *value) { this->set_dc_current(3, value); }
  void set_dc_power0(sensor::Sensor *value) { this->set_dc_power(0, value); }
  void set_dc_power1(sensor::Sensor *value) { this->set_dc_power(1, value); }
  void set_dc_power2(sensor::Sensor *value) { this->set_dc_power(2, value); }
  void set_dc_power3(sensor::Sensor *value) { this->set_dc_power(3, value); }
  void set_dc_yield_day0(sensor::Sensor *value) { this->set_dc_yield_day(0, value); }
  void set_dc_yield_day1(sensor::Sensor *value) { this->set_dc_yield_day(1, value); }
  void set_dc_yield_day2(sensor::Sensor *value) { this->set_dc_yield_day(2, value); }
  void set_dc_yield_day3(sensor::Sensor *value) { this->set_dc_yield_day(3, value); }
  void set_dc_yield_total0(sensor::Sensor *value) { this->set_dc_yield_total(0, value); }
  void set_dc_yield_total1(sensor::Sensor *value) { this->set_dc_yield_total(1, value); }
  void set_dc_yield_total2(sensor::Sensor *value) { this->set_dc_yield_total(2, value); }
  void set_dc_yield_total3(sensor::Sensor *value) { this->set_dc_yield_total(3, value); }
  void set_dc_voltage4(sensor::Sensor *value) { this->set_dc_voltage(4, value); }
  void set_dc_voltage5(sensor::Sensor *value) { this->set_dc_voltage(5, value); }
  void set_dc_current4(sensor::Sensor *value) { this->set_dc_current(4, value); }
  void set_dc_current5(sensor::Sensor *value) { this->set_dc_current(5, value); }
  void set_dc_power4(sensor::Sensor *value) { this->set_dc_power(4, value); }
  void set_dc_power5(sensor::Sensor *value) { this->set_dc_power(5, value); }
  void set_dc_yield_day4(sensor::Sensor *value) { this->set_dc_yield_day(4, value); }
  void set_dc_yield_day5(sensor::Sensor *value) { this->set_dc_yield_day(5, value); }
  void set_dc_yield_total4(sensor::Sensor *value) { this->set_dc_yield_total(4, value); }
  void set_dc_yield_total5(sensor::Sensor *value) { this->set_dc_yield_total(5, value); }

  void set_ac_voltage(sensor::Sensor *value) { this->ac_voltage_sensor_ = value; }
  void set_ac_current(sensor::Sensor *value) { this->ac_current_sensor_ = value; }
  void set_ac_power(sensor::Sensor *value) { this->ac_power_sensor_ = value; }
  void set_ac_max_daily_power(sensor::Sensor *value) { this->ac_max_daily_power_sensor_ = value; }
  void set_ac_frequency(sensor::Sensor *value) { this->ac_frequency_sensor_ = value; }
  void set_ac_power_factor(sensor::Sensor *value) { this->ac_power_factor_sensor_ = value; }
  void set_ac_reactive_power(sensor::Sensor *value) { this->ac_reactive_power_sensor_ = value; }
  void set_inv_temperature(sensor::Sensor *value) { this->inv_temperature_sensor_ = value; }
  void set_inv_max_temperature(sensor::Sensor *value) { this->inv_max_temperature_sensor_ = value; }
  void set_inv_efficiency(sensor::Sensor *value) { this->inv_efficiency_sensor_ = value; }

 protected:
  void set_dc_sensor_(std::array<sensor::Sensor *, MAX_DC_CHANNELS> &sensors, uint8_t channel, sensor::Sensor *value) {
    if (channel < sensors.size()) {
      sensors[channel] = value;
    }
  }

  uint64_t serial_{0};
  uint64_t dtu_serial_{0};
  uint8_t model_{0};
  uint8_t spi_host_{0};
  uint8_t ce_pin_{0};
  InternalGPIOPin *irq_pin_{nullptr};

  const ByteAssign *assignment_{nullptr};
  uint8_t assignment_size_{0};
  uint8_t expected_stats_size_{0};
  uint8_t dc_channel_count_{1};
  bool radio_ok_{false};

  std::array<sensor::Sensor *, MAX_DC_CHANNELS> dc_voltage_sensors_{nullptr};
  std::array<sensor::Sensor *, MAX_DC_CHANNELS> dc_current_sensors_{nullptr};
  std::array<sensor::Sensor *, MAX_DC_CHANNELS> dc_power_sensors_{nullptr};
  std::array<sensor::Sensor *, MAX_DC_CHANNELS> dc_yield_day_sensors_{nullptr};
  std::array<sensor::Sensor *, MAX_DC_CHANNELS> dc_yield_total_sensors_{nullptr};

  sensor::Sensor *ac_voltage_sensor_{nullptr};
  sensor::Sensor *ac_current_sensor_{nullptr};
  sensor::Sensor *ac_power_sensor_{nullptr};
  sensor::Sensor *ac_max_daily_power_sensor_{nullptr};
  sensor::Sensor *ac_frequency_sensor_{nullptr};
  sensor::Sensor *ac_power_factor_sensor_{nullptr};
  sensor::Sensor *ac_reactive_power_sensor_{nullptr};

  sensor::Sensor *inv_temperature_sensor_{nullptr};
  sensor::Sensor *inv_max_temperature_sensor_{nullptr};
  sensor::Sensor *inv_efficiency_sensor_{nullptr};

  std::array<uint8_t, STATISTIC_PACKET_SIZE> stats_buffer_{};
  uint8_t stats_size_{0};
  bool stats_valid_{false};

  struct Fragment {
    std::array<uint8_t, MAX_RF_PAYLOAD_SIZE> data{};
    uint8_t len{0};
    uint8_t main_cmd{0};
    bool received{false};
  };
  std::array<Fragment, MAX_RF_FRAGMENT_COUNT> fragments_{};
  uint8_t fragment_last_id_{0};
  uint8_t fragment_max_id_{0};
  uint8_t retransmit_count_{0};

  std::array<uint8_t, 5> rx_channels_{3, 23, 40, 61, 75};
  uint8_t rx_channel_index_{0};
  uint32_t ref_micros_{0};
  volatile bool packet_received_{false};
  bool busy_{false};
  uint32_t busy_until_ms_{0};
  uint8_t resend_count_{0};

  float max_temperature_{0.0f};
  float max_daily_power_{0.0f};

  void reset_daily_maxes_();
  time::RealTimeClock *time_{nullptr};
  int32_t date_key_{0};

  static void intr(HoymilesStats *arg) { arg->packet_received_ = true; }

#if defined(USE_ARDUINO) && defined(USE_ESP32) && defined(USE_HOYMILES_RF24)
  std::unique_ptr<SPIClass> spi_{};
  std::unique_ptr<RF24> radio_{};

  bool init_radio_();
  void open_reading_pipe_();
  void open_writing_pipe_(uint64_t serial);
  bool send_payload_(const uint8_t *payload, uint8_t len, uint64_t target_serial, uint32_t timeout_ms);
  void request_stats_(time_t now);
  void request_frame_(uint8_t frame_no);
  void switch_rx_channel_(bool immediately);
  uint8_t get_tx_next_channel_();
  uint8_t get_ard_(uint8_t payload_size);
  void process_radio_packets_();
  void handle_timeout_();
#endif

  void reset_fragments_();
  void add_rx_fragment_(const uint8_t *fragment, uint8_t len);
  bool verify_response_();
  bool store_response_();
  void assign_model_();
  uint64_t convert_serial_to_radio_id_(uint64_t serial) const;
  void convert_serial_to_packet_id_(uint8_t buffer[4], uint64_t serial) const;
  float calculate_(uint8_t calc_id, uint8_t arg);
  float get_channel_field_(ChannelType type, uint8_t channel, FieldId field);
  float sum_channel_field_(ChannelType type, FieldId field) const;
  void publish_sensors_();
  bool is_complete_transaction_() const;
};

}  // namespace esphome::hoymiles

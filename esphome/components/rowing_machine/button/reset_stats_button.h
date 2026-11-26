#pragma once

#include "esphome/components/button/button.h"
#include "../rowing_machine.h"

namespace esphome::rowing_machine {

#if defined(USE_ESP32) || defined(USE_ESP8266) || defined(USE_HOST)
/// Clears the session counters, integrators and filters of the rowing machine.
class ResetStatsButton final : public button::Button {
 public:
  explicit ResetStatsButton(RowingMachine *parent) : parent_(parent) {}

 protected:
  void press_action() override { this->parent_->reset(); }

  RowingMachine *parent_;
};
#endif  // USE_ESP32 || USE_ESP8266 || USE_HOST

}  // namespace esphome::rowing_machine

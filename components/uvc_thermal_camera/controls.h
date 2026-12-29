#pragma once

#include "esphome/core/defines.h"

#ifdef USE_ESP32_VARIANT_ESP32P4

#include <cmath>

#ifdef USE_NUMBER
#include "esphome/components/number/number.h"
#endif
#ifdef USE_SELECT
#include "esphome/components/select/select.h"
#endif
#ifdef USE_SWITCH
#include "esphome/components/switch/switch.h"
#endif
#include "uvc_thermal_camera.h"

namespace esphome::uvc_thermal_camera {

// The configuration gives the camera its initial settings. Each control then applies the last
// state it stored, if any.

#ifdef USE_SWITCH
class SettingSwitch final : public switch_::Switch, public Component, public Parented<UvcThermalCamera> {
 public:
  explicit SettingSwitch(Toggle toggle) : toggle_(toggle) {}
  void setup() override {
    if (auto state = this->get_initial_state_with_restore_mode())
      this->write_state(*state);
  }

 protected:
  void write_state(bool state) override {
    this->parent_->set_toggle(this->toggle_, state);
    this->publish_state(state);
  }

  Toggle toggle_;
};
#endif

#ifdef USE_SELECT
/// The options are in the order of the enum that belongs to the choice.
class SettingSelect final : public select::Select, public Component, public Parented<UvcThermalCamera> {
 public:
  explicit SettingSelect(Choice choice) : choice_(choice) {}
  void setup() override {
    this->preference_ = this->make_entity_preference<uint8_t>();
    uint8_t stored;
    if (this->preference_.load(&stored) && this->has_index(stored))
      this->parent_->set_choice(this->choice_, stored);
    this->publish_state(static_cast<size_t>(this->parent_->get_choice(this->choice_)));
  }

 protected:
  void control(size_t index) override {
    const uint8_t value = index;
    this->parent_->set_choice(this->choice_, value);
    this->preference_.save(&value);
    this->publish_state(index);
  }

  Choice choice_;
  ESPPreferenceObject preference_;
};
#endif

#ifdef USE_NUMBER
/// One end of the fixed colour range. Pushes the other end along to keep the range open.
class RangeNumber final : public number::Number, public Component, public Parented<UvcThermalCamera> {
 public:
  explicit RangeNumber(bool upper) : upper_(upper) {}
  void set_other(RangeNumber *other) { this->other_ = other; }
  void setup() override {
    this->preference_ = this->make_entity_preference<float>();
    float stored;
    if (this->preference_.load(&stored) && std::isfinite(stored))
      this->apply_(stored);
    this->publish_state(this->current_());
  }

 protected:
  void control(float value) override {
    this->apply_(value);
    this->preference_.save(&value);
    this->publish_state(value);
  }
  float current_() const { return this->upper_ ? this->parent_->get_range_high() : this->parent_->get_range_low(); }
  void apply_(float value) {
    if (this->upper_) {
      this->parent_->set_range_high(value);
    } else {
      this->parent_->set_range_low(value);
    }
    // Before its setup the other end has nothing to correct yet
    if (this->other_ != nullptr && this->other_->has_state())
      this->other_->follow_();
  }
  void follow_() {
    const float value = this->current_();
    if (value == this->state)
      return;
    this->preference_.save(&value);
    this->publish_state(value);
  }

  RangeNumber *other_{nullptr};
  bool upper_;
  ESPPreferenceObject preference_;
};
#endif

}  // namespace esphome::uvc_thermal_camera

#endif  // USE_ESP32_VARIANT_ESP32P4

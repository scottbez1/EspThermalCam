#pragma once

#include "esphome/core/defines.h"

#if defined(USE_ESP32_VARIANT_ESP32P4) && defined(USE_SWITCH)

#include "esphome/components/switch/switch.h"
#include "uvc_thermal_camera.h"

namespace esphome::uvc_thermal_camera {

class CameraSwitch final : public switch_::Switch, public Component, public Parented<UvcThermalCamera> {
 public:
  void setup() override {
    if (auto state = this->get_initial_state_with_restore_mode())
      this->write_state(*state);
  }

 protected:
  void write_state(bool state) override {
    this->parent_->set_enabled(state);
    this->publish_state(state);
  }
};

}  // namespace esphome::uvc_thermal_camera

#endif

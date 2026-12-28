#pragma once

#include "esphome/core/defines.h"

#if defined(USE_ESP32_VARIANT_ESP32P4) && defined(USE_SELECT)

#include "esphome/components/select/select.h"
#include "uvc_thermal_camera.h"

namespace esphome::uvc_thermal_camera {

/// The options are all palettes, in the order of the Palette enum.
class PaletteSelect final : public select::Select, public Component, public Parented<UvcThermalCamera> {
 public:
  void setup() override {
    uint8_t index = this->parent_->get_palette();
    this->preference_ = this->make_entity_preference<uint8_t>();
    uint8_t stored;
    if (this->preference_.load(&stored) && stored < PALETTE_COUNT)
      index = stored;
    this->parent_->set_palette(static_cast<Palette>(index));
    this->publish_state(static_cast<size_t>(index));
  }

 protected:
  void control(size_t index) override {
    const uint8_t value = index;
    this->parent_->set_palette(static_cast<Palette>(value));
    this->preference_.save(&value);
    this->publish_state(index);
  }

  ESPPreferenceObject preference_;
};

}  // namespace esphome::uvc_thermal_camera

#endif

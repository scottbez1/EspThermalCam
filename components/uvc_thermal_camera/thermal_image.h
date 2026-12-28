#pragma once

#include "esphome/core/defines.h"

#if defined(USE_ESP32_VARIANT_ESP32P4) && defined(USE_IMAGE)

#include <vector>

#include "esphome/components/image/image.h"
#include "uvc_thermal_camera.h"

namespace esphome::uvc_thermal_camera {

/// The live picture as an ESPHome image, for LVGL image widgets and display lambdas.
class ThermalImage final : public image::Image, public FrameListener {
 public:
  ThermalImage(int width, int height)
      : image::Image(nullptr, width, height, image::IMAGE_TYPE_RGB565, image::TRANSPARENCY_OPAQUE) {}

  void on_frame(const uint16_t *pixels) override;
  void draw(int x, int y, display::Display *display, Color color_on, Color color_off) override;
#ifdef USE_LVGL_IMAGE
  void add_lvgl_widget(lv_obj_t *obj) override;

 protected:
  static void widget_deleted(lv_event_t *event);

  std::vector<lv_obj_t *> widgets_;
#endif
};

}  // namespace esphome::uvc_thermal_camera

#endif

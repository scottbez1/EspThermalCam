#include "thermal_image.h"

#if defined(USE_ESP32_VARIANT_ESP32P4) && defined(USE_IMAGE)

#include <algorithm>

namespace esphome::uvc_thermal_camera {

void ThermalImage::on_frame(const uint16_t *pixels) {
  this->data_start_ = reinterpret_cast<const uint8_t *>(pixels);
#ifdef USE_LVGL_IMAGE
  lv_image_dsc_t *descriptor = this->get_lv_image_dsc();
  for (size_t i = 0; i < this->widgets_.size();) {
    lv_obj_t *widget = this->widgets_[i];
    if (lv_image_get_src(widget) == descriptor) {
      // The same source again: the widget reads the descriptor anew and redraws
      ::lv_image_set_src(widget, descriptor);
      i++;
    } else {
      // It shows something else now
      lv_obj_remove_event_cb_with_user_data(widget, &ThermalImage::widget_deleted, this);
      this->widgets_.erase(this->widgets_.begin() + i);
    }
  }
#endif
}

void ThermalImage::draw(int x, int y, display::Display *display, Color color_on, Color color_off) {
  if (this->data_start_ != nullptr)
    image::Image::draw(x, y, display, color_on, color_off);
}

#ifdef USE_LVGL_IMAGE
void ThermalImage::add_lvgl_widget(lv_obj_t *obj) {
  if (std::find(this->widgets_.begin(), this->widgets_.end(), obj) != this->widgets_.end())
    return;
  this->widgets_.push_back(obj);
  lv_obj_add_event_cb(obj, &ThermalImage::widget_deleted, LV_EVENT_DELETE, this);
}

void ThermalImage::widget_deleted(lv_event_t *event) {
  auto &widgets = static_cast<ThermalImage *>(lv_event_get_user_data(event))->widgets_;
  widgets.erase(std::remove(widgets.begin(), widgets.end(), lv_event_get_target_obj(event)), widgets.end());
}
#endif

}  // namespace esphome::uvc_thermal_camera

#endif

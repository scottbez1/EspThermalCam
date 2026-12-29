#include "uvc_thermal_camera.h"

#ifdef USE_ESP32_VARIANT_ESP32P4

#include <cinttypes>

#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <sdkconfig.h>

#include "esphome/core/application.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::uvc_thermal_camera {

ESPHOME_LOG_TAG(TAG, "uvc_thermal_camera");

// The main loop, and with it LVGL, runs on core 1, so everything else goes to core 0.
static constexpr BaseType_t WORKER_CORE = 0;
static constexpr UBaseType_t USB_TASK_PRIORITY = 10;
static constexpr UBaseType_t PROCESSING_TASK_PRIORITY = 4;
static constexpr uint32_t USB_TASK_STACK = 5 * 1024;
static constexpr uint32_t PROCESSING_TASK_STACK = 6 * 1024;

/// One frame arriving, one queued, one being processed
static constexpr int USB_FRAME_BUFFERS = 3;
/// Isochronous data that is not collected in time is lost; 4 x 16 KiB rides out several milliseconds
static constexpr int USB_TRANSFERS = 4;
static constexpr size_t USB_TRANSFER_SIZE = 16 * 1024;

static constexpr uint32_t DEVICE_WAIT_MS = 1000;
static constexpr uint32_t OPEN_RETRY_MS = 5000;
static constexpr uint32_t IDLE_POLL_MS = 500;
static constexpr uint32_t FRAME_TIMEOUT_MS = 5000;
static constexpr uint32_t STATISTICS_INTERVAL_MS = 10000;

/// What these cameras deliver; max_framerate thins this out for the JPEG stream
static constexpr uint8_t NATIVE_FRAMERATE = 25;
/// Narrowest automatic colour range (2 K), so that a uniform scene is not amplified into noise
static constexpr float MIN_AUTO_SPAN = 2.0f * RAW_PER_KELVIN;
static constexpr float AUTO_RANGE_SMOOTHING = 0.15f;

/* ---------------- setup ---------------- */

void UvcThermalCamera::setup() {
  if (!this->allocate_()) {
    this->mark_failed(LOG_STR("Out of memory"));
    return;
  }

  ppa_client_config_t ppa_config{};
  ppa_config.oper_type = PPA_OPERATION_SRM;
  ppa_config.max_pending_trans_num = 1;
  esp_err_t err = ppa_register_client(&ppa_config, &this->ppa_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Picture scaler setup failed: %s", esp_err_to_name(err));
    this->mark_failed();
    return;
  }

  jpeg_encode_engine_cfg_t jpeg_config{};
  jpeg_config.timeout_ms = 1000;
  err = jpeg_new_encoder_engine(&jpeg_config, &this->jpeg_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "JPEG encoder setup failed: %s", esp_err_to_name(err));
    this->mark_failed();
    return;
  }

  uvc_host_driver_config_t driver_config{};
  driver_config.driver_task_stack_size = USB_TASK_STACK;
  driver_config.driver_task_priority = USB_TASK_PRIORITY;
  driver_config.xCoreID = WORKER_CORE;
  driver_config.create_background_task = true;
  err = uvc_host_install(&driver_config);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "USB video driver setup failed: %s", esp_err_to_name(err));
    this->mark_failed();
    return;
  }

  if (xTaskCreatePinnedToCore(&UvcThermalCamera::processing_task, "thermal", PROCESSING_TASK_STACK, this,
                              PROCESSING_TASK_PRIORITY, &this->task_, WORKER_CORE) != pdPASS) {
    this->mark_failed(LOG_STR("Could not start the processing task"));
    return;
  }

#ifdef USE_BINARY_SENSOR
  if (this->connected_sensor_ != nullptr)
    this->connected_sensor_->publish_initial_state(false);
#endif
}

bool UvcThermalCamera::allocate_() {
  // The scaler writes by DMA: address and size have to be whole cache lines
  constexpr size_t alignment = CONFIG_CACHE_L2_CACHE_LINE_SIZE;
  const auto allocate = [](size_t size) {
    return static_cast<uint16_t *>(heap_caps_aligned_calloc(alignment, 1, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  };
  const auto round_up = [](size_t size) { return (size + alignment - 1) / alignment * alignment; };

  this->colored_ = allocate(round_up(SENSOR_PIXELS * sizeof(uint16_t)));
  if (this->colored_ == nullptr)
    return false;

  const size_t raw_size = this->view_.width * this->total_height_() * sizeof(uint16_t);
  this->picture_size_ = round_up(raw_size);
  for (auto &picture : this->pictures_) {
    picture = allocate(this->picture_size_);
    if (picture == nullptr)
      return false;
  }

  jpeg_encode_memory_alloc_cfg_t memory_config{};
  memory_config.buffer_direction = JPEG_ENC_ALLOC_OUTPUT_BUFFER;
  for (auto &jpeg : this->jpegs_) {
    jpeg = std::make_shared<ThermalCameraImage>();
    jpeg->data = static_cast<uint8_t *>(jpeg_alloc_encoder_mem(raw_size, &memory_config, &jpeg->capacity));
    if (jpeg->data == nullptr)
      return false;
  }

  this->stats_ = std::make_unique<FrameStats>();
  this->frame_queue_ = xQueueCreate(1, sizeof(uvc_host_frame_t *));
  this->jpeg_queue_ = xQueueCreate(JPEG_COUNT, sizeof(uint8_t));
  return this->frame_queue_ != nullptr && this->jpeg_queue_ != nullptr;
}

void UvcThermalCamera::dump_config() {
  ESP_LOGCONFIG(TAG,
                "USB thermal camera '%s':\n"
                "  Picture: %dx%d from %s, rotated %d degrees%s\n"
                "  JPEG: quality %u, up to %u fps\n"
                "  Measurement interval: %" PRIu32 " ms",
                LOG_STR_ARG(this->get_log_name()), this->view_.width, this->total_height_(),
                this->image_source_ == IMAGE_SOURCE_PREVIEW ? "the camera's picture" : "temperatures",
                this->view_.rotation, this->view_.mirror ? ", mirrored" : "", this->jpeg_quality_, this->max_framerate_,
                this->update_interval_);
  if (this->vid_ != 0 || this->pid_ != 0) {
    ESP_LOGCONFIG(TAG, "  USB device: %04X:%04X", this->vid_, this->pid_);
  }
}

/* ---------------- USB driver task ---------------- */

bool UvcThermalCamera::frame_callback(const uvc_host_frame_t *frame, void *arg) {
  auto *self = static_cast<UvcThermalCamera *>(arg);
  // false keeps the buffer until uvc_host_frame_return()
  if (xQueueSend(self->frame_queue_, &frame, 0) == pdTRUE)
    return false;
  self->dropped_++;
  return true;
}

void UvcThermalCamera::stream_callback(const uvc_host_stream_event_data_t *event, void *arg) {
  auto *self = static_cast<UvcThermalCamera *>(arg);
  switch (event->type) {
    case UVC_HOST_DEVICE_DISCONNECTED:
      // Closing waits for this very task to give frames back, so leave it to the processing task
      self->device_gone_ = true;
      break;
    case UVC_HOST_TRANSFER_ERROR:
      self->transfer_errors_++;
      break;
    case UVC_HOST_FRAME_BUFFER_OVERFLOW:
    case UVC_HOST_FRAME_BUFFER_UNDERFLOW:
      self->dropped_++;
      break;
    default:
      break;
  }
}

/* ---------------- processing task ---------------- */

void UvcThermalCamera::processing_task(void *arg) { static_cast<UvcThermalCamera *>(arg)->run_(); }

void UvcThermalCamera::run_() {
  while (true) {
    if (!this->enabled_) {
      this->close_stream_();
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(IDLE_POLL_MS));
      continue;
    }
    if (this->stream_ == nullptr && !this->open_stream_())
      continue;

    uvc_host_frame_t *frame;
    if (xQueueReceive(this->frame_queue_, &frame, pdMS_TO_TICKS(IDLE_POLL_MS)) == pdTRUE) {
      const int64_t start = esp_timer_get_time();
      this->process_frame_(frame);
      uvc_host_frame_return(this->stream_, frame);
      this->processing_us_ += esp_timer_get_time() - start;
      this->log_statistics_();
    }

    if (this->device_gone_) {
      ESP_LOGW(TAG, "Camera disconnected");
      this->close_stream_();
    } else if (millis() - this->last_frame_ > FRAME_TIMEOUT_MS) {
      ESP_LOGW(TAG, "No usable frame for %" PRIu32 " s, restarting the stream", FRAME_TIMEOUT_MS / 1000);
      this->close_stream_();
    }
  }
}

bool UvcThermalCamera::open_stream_() {
  uvc_host_stream_config_t config{};
  config.event_cb = &UvcThermalCamera::stream_callback;
  config.frame_cb = &UvcThermalCamera::frame_callback;
  config.user_ctx = this;
  config.usb.dev_addr = UVC_HOST_ANY_DEV_ADDR;
  config.usb.vid = this->vid_;
  config.usb.pid = this->pid_;
  config.vs_format.h_res = SENSOR_WIDTH;
  config.vs_format.v_res = FRAME_HEIGHT;
  config.vs_format.fps = 0;  // the camera's own rate
  config.vs_format.format = UVC_VS_FORMAT_YUY2;
  config.advanced.number_of_frame_buffers = USB_FRAME_BUFFERS;
  config.advanced.frame_size = FRAME_BYTES;
  config.advanced.frame_heap_caps = MALLOC_CAP_SPIRAM;
  config.advanced.number_of_urbs = USB_TRANSFERS;
  config.advanced.urb_size = USB_TRANSFER_SIZE;

  this->device_gone_ = false;
  const uint32_t start = millis();
  esp_err_t err = uvc_host_stream_open(&config, pdMS_TO_TICKS(DEVICE_WAIT_MS), &this->stream_);
  if (err != ESP_OK) {
    this->stream_ = nullptr;
    // Without a camera this waits out DEVICE_WAIT_MS; an earlier answer is about a camera that is there
    if (err != ESP_ERR_NOT_FOUND || millis() - start < DEVICE_WAIT_MS) {
      ESP_LOGW(TAG, "Cannot use the connected USB camera: %s. It has to offer %dx%d YUY2.", esp_err_to_name(err),
               SENSOR_WIDTH, FRAME_HEIGHT);
      ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(OPEN_RETRY_MS));
    }
    return false;
  }

  this->last_frame_ = millis();
  err = uvc_host_stream_start(this->stream_);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "Starting the video stream failed: %s", esp_err_to_name(err));
    this->close_stream_();
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(OPEN_RETRY_MS));
    return false;
  }

  uvc_host_stream_format_t format{};
  uvc_host_stream_format_get(this->stream_, &format);
  ESP_LOGI(TAG, "Streaming %ux%u at %.1f fps", format.h_res, format.v_res, format.fps);
  this->auto_low_ = this->auto_high_ = NAN;
  this->histogram_.reset();
  this->last_log_ = millis();
  this->logged_frames_ = 0;
  this->processing_us_ = 0;
  return true;
}

void UvcThermalCamera::close_stream_() {
  if (this->stream_ == nullptr)
    return;
  this->streaming_ = false;
  if (!this->device_gone_)
    uvc_host_stream_stop(this->stream_);
  // No more frames arrive now; the driver only closes with all buffers returned
  uvc_host_frame_t *frame;
  while (xQueueReceive(this->frame_queue_, &frame, 0) == pdTRUE)
    uvc_host_frame_return(this->stream_, frame);
  esp_err_t err = uvc_host_stream_close(this->stream_);
  if (err != ESP_OK) {
    // Keep the handle: the next round tries again
    ESP_LOGW(TAG, "Closing the video stream failed: %s", esp_err_to_name(err));
    vTaskDelay(pdMS_TO_TICKS(IDLE_POLL_MS));
  } else {
    this->stream_ = nullptr;
  }
  App.wake_loop_threadsafe();
}

void UvcThermalCamera::process_frame_(const uvc_host_frame_t *frame) {
  // The first frame after a start is often cut short
  if (frame->data_len < FRAME_BYTES) {
    this->bad_frames_++;
    return;
  }
  const uint32_t now = millis();
  this->last_frame_ = now;
  this->streaming_ = true;
  this->frames_++;
  this->logged_frames_++;

  const uint16_t *raw = radiometric_plane(frame->data);
  this->stats_->compute(raw);
  if (now - this->last_measurement_ >= this->update_interval_) {
    this->last_measurement_ = now;
    this->measure_(raw);
  }

  uint8_t stream = this->stream_requesters_;
  if (stream != 0) {
    // Spread the skipped frames evenly
    this->frame_credit_ += this->max_framerate_;
    if (this->frame_credit_ >= NATIVE_FRAMERATE) {
      this->frame_credit_ -= NATIVE_FRAMERATE;
    } else {
      stream = 0;
    }
  }
  const bool show = !this->frame_listeners_.empty() || this->has_frame_callback_;
  if (!show && stream == 0 && this->single_requesters_ == 0)
    return;

  uint16_t *picture = this->pictures_[this->drawing_];
  if (!this->render_(frame->data, picture))
    return;
  this->draw_overlay_(raw, picture);
  if (this->histogram_height_ != 0)
    this->draw_histogram_(picture);

  const uint8_t single = this->single_requesters_.exchange(0);
  if ((single | stream) != 0)
    this->encode_(picture, single, stream);
  if (show) {
    // Hand the picture over and take back the one the main loop is done with
    this->drawing_ = this->latest_.exchange(this->drawing_ | PICTURE_NEW) & ~PICTURE_NEW;
    App.wake_loop_threadsafe();
  }
}

void UvcThermalCamera::measure_(const uint16_t *raw) {
#ifdef USE_SENSOR
  const FrameStats &stats = *this->stats_;
  for (auto &probe : this->probes_) {
    float value = NAN;
    if (stats.is_valid()) {
      switch (probe->type) {
        case MEASUREMENT_CENTER:
          value = raw[SENSOR_WIDTH * (SENSOR_HEIGHT / 2) + SENSOR_WIDTH / 2];
          break;
        case MEASUREMENT_MIN:
          value = stats.min;
          break;
        case MEASUREMENT_MAX:
          value = stats.max;
          break;
        case MEASUREMENT_AVERAGE:
          value = stats.average();
          break;
        case MEASUREMENT_P50:
          value = stats.percentile(50.0f);
          break;
        case MEASUREMENT_P90:
          value = stats.percentile(90.0f);
          break;
        case MEASUREMENT_REGION_MIN:
          value = region_stats(raw, probe->region).min;
          break;
        case MEASUREMENT_REGION_MAX:
          value = region_stats(raw, probe->region).max;
          break;
        case MEASUREMENT_REGION_AVERAGE:
          value = region_stats(raw, probe->region).average;
          break;
      }
    }
    probe->value = raw_to_celsius(value);
  }
#endif
  this->measurements_ready_ = true;
  App.wake_loop_threadsafe();
}

bool UvcThermalCamera::render_(const uint8_t *frame, uint16_t *picture) {
  const Palette palette = this->palette_;
  const ImageSource source = this->image_source_;
  if (palette != this->lut_palette_ || source != this->lut_source_) {
    if (source == IMAGE_SOURCE_PREVIEW) {
      build_preview_lut(this->lut_, palette);
    } else {
      build_linear_lut(this->lut_, palette);
    }
    this->lut_palette_ = palette;
    this->lut_source_ = source;
  }

  if (source == IMAGE_SOURCE_PREVIEW) {
    this->auto_low_ = this->auto_high_ = NAN;
    this->shown_low_ = this->stats_->min;
    this->shown_high_ = this->stats_->max;
    colorize_preview(this->colored_, preview_plane(frame), this->lut_, this->view_.mirror);
  } else {
    float low, high;
    if (this->fixed_range_) {
      low = celsius_to_raw(this->range_low_);
      high = celsius_to_raw(this->range_high_);
      // Start afresh when it becomes automatic again
      this->auto_low_ = this->auto_high_ = NAN;
    } else {
      // Leave out the extremes, and follow the scene gently so that the colours do not flicker
      low = this->stats_->percentile(0.5f);
      high = this->stats_->percentile(99.5f);
      const float missing = MIN_AUTO_SPAN - (high - low);
      if (missing > 0) {
        low -= missing / 2;
        high += missing / 2;
      }
      if (!std::isnan(this->auto_low_)) {
        low = this->auto_low_ + (low - this->auto_low_) * AUTO_RANGE_SMOOTHING;
        high = this->auto_high_ + (high - this->auto_high_) * AUTO_RANGE_SMOOTHING;
      }
      this->auto_low_ = low;
      this->auto_high_ = high;
    }
    this->shown_low_ = low;
    this->shown_high_ = high;
    colorize_radiometric(this->colored_, radiometric_plane(frame), std::clamp(low, 0.0f, 65535.0f),
                         std::clamp(high, 0.0f, 65535.0f), this->lut_, this->view_.mirror);
  }

  ppa_srm_oper_config_t operation{};
  operation.in.buffer = this->colored_;
  operation.in.pic_w = operation.in.block_w = SENSOR_WIDTH;
  operation.in.pic_h = operation.in.block_h = SENSOR_HEIGHT;
  operation.in.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
  operation.out.buffer = picture;
  operation.out.buffer_size = this->picture_size_;
  operation.out.pic_w = this->view_.width;
  operation.out.pic_h = this->view_.height;
  operation.out.srm_cm = PPA_SRM_COLOR_MODE_RGB565;
  operation.scale_x = operation.scale_y = this->view_.scale16 / 16.0f;
  // The scaler turns counter-clockwise
  switch (this->view_.rotation) {
    case 90:
      operation.rotation_angle = PPA_SRM_ROTATION_ANGLE_270;
      break;
    case 180:
      operation.rotation_angle = PPA_SRM_ROTATION_ANGLE_180;
      break;
    case 270:
      operation.rotation_angle = PPA_SRM_ROTATION_ANGLE_90;
      break;
    default:
      operation.rotation_angle = PPA_SRM_ROTATION_ANGLE_0;
      break;
  }
  operation.mode = PPA_TRANS_MODE_BLOCKING;
  esp_err_t err = ppa_do_scale_rotate_mirror(this->ppa_, &operation);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "Scaling failed: %s", esp_err_to_name(err));
    return false;
  }
  return true;
}

void UvcThermalCamera::draw_histogram_(uint16_t *picture) {
  View strip{};
  strip.pixels = picture + this->view_.width * this->view_.height;
  strip.width = this->view_.width;
  strip.height = this->histogram_height_;
  if (!this->stats_->is_valid()) {
    strip.fill(0, 0, strip.width, strip.height, COLOR_BLACK);
    return;
  }
  const bool fahrenheit = this->fahrenheit_;
  this->histogram_.update(*this->stats_, this->shown_low_, this->shown_high_, fahrenheit, strip.width);
  // The preview's colours do not stand for temperatures
  const uint16_t *lut = this->lut_source_ == IMAGE_SOURCE_RADIOMETRIC ? this->lut_ : nullptr;
  draw_histogram(strip, this->histogram_, lut, raw_to_celsius(this->shown_low_), raw_to_celsius(this->shown_high_),
                 fahrenheit, std::max(1, this->view_.scale16 / 16));
}

void UvcThermalCamera::draw_overlay_(const uint16_t *raw, uint16_t *picture) {
  const FrameStats &stats = *this->stats_;
  if (!stats.is_valid())
    return;
  View view = this->view_;
  view.pixels = picture;
  const int size = std::max(1, view.scale16 / 16);
  int x, y;

  if (this->show_markers_) {
    const float average = stats.average();
    const float threshold = this->marker_threshold_ * RAW_PER_KELVIN;
    const auto mark = [&](int index, uint16_t value, uint16_t color) {
      view.locate(index, x, y);
      draw_marker(view, x, y, color, size);
      if (this->show_labels_)
        draw_label(view, x, y, raw_to_celsius(value), this->fahrenheit_, size);
    };
    if (stats.min < average - threshold)
      mark(stats.min_index, stats.min, COLOR_BLUE);
    if (stats.max > average + threshold)
      mark(stats.max_index, stats.max, COLOR_RED);
  }
  if (this->show_crosshair_) {
    const int center = SENSOR_WIDTH * (SENSOR_HEIGHT / 2) + SENSOR_WIDTH / 2;
    view.locate(center, x, y);
    draw_crosshair(view, x, y, size);
    if (this->show_labels_)
      draw_label(view, x, y, raw_to_celsius(raw[center]), this->fahrenheit_, size);
  }
}

void UvcThermalCamera::encode_(const uint16_t *picture, uint8_t single, uint8_t stream) {
  for (uint8_t i = 0; i < JPEG_COUNT; i++) {
    auto &jpeg = this->jpegs_[i];
    // Still queued for the main loop, or a client is sending it
    if (jpeg->queued || jpeg.use_count() != 1)
      continue;
    // Pairs with the release of the last reference on another task
    std::atomic_thread_fence(std::memory_order_acquire);

    jpeg_encode_cfg_t config{};
    config.src_type = JPEG_ENCODE_IN_FORMAT_RGB565;
    config.sub_sample = JPEG_DOWN_SAMPLING_YUV422;
    config.image_quality = this->jpeg_quality_;
    config.width = this->view_.width;
    config.height = this->total_height_();
    uint32_t length = 0;
    esp_err_t err = jpeg_encoder_process(
        this->jpeg_, &config, reinterpret_cast<const uint8_t *>(picture),
        this->view_.width * this->total_height_() * sizeof(uint16_t), jpeg->data, jpeg->capacity, &length);
    if (err != ESP_OK) {
      ESP_LOGW(TAG, "JPEG encoding failed: %s", esp_err_to_name(err));
      break;
    }
    jpeg->length = length;
    jpeg->requesters = single | stream;
    jpeg->queued = true;
    xQueueSend(this->jpeg_queue_, &i, 0);  // has room for every image
    App.wake_loop_threadsafe();
    return;
  }
  // The clients are behind. A stream just skips this frame, but a single image is still owed.
  this->single_requesters_ |= single;
}

void UvcThermalCamera::log_statistics_() {
  const uint32_t elapsed = millis() - this->last_log_;
  if (elapsed < STATISTICS_INTERVAL_MS)
    return;
  if (this->logged_frames_ != 0) {
    ESP_LOGD(TAG, "%.1f fps, %.1f ms per frame; dropped %" PRIu32 ", incomplete %" PRIu32 ", USB errors %" PRIu32,
             this->logged_frames_ * 1000.0f / elapsed, this->processing_us_ / 1000.0f / this->logged_frames_,
             this->dropped_.exchange(0), this->bad_frames_, this->transfer_errors_.exchange(0));
  }
  this->last_log_ += elapsed;
  this->logged_frames_ = 0;
  this->processing_us_ = 0;
  this->bad_frames_ = 0;
}

/* ---------------- main loop ---------------- */

void UvcThermalCamera::loop() {
  const uint32_t now = App.get_loop_component_start_time();

  this->publish_states_();

  if (this->was_streaming_ && (this->latest_ & PICTURE_NEW) != 0) {
    this->shown_ = this->latest_.exchange(this->shown_) & ~PICTURE_NEW;
    for (auto *listener : this->frame_listeners_)
      listener->on_frame(this->pictures_[this->shown_]);
    this->frame_callback_.call();
  }

  this->deliver_jpegs_();

  // Keep Home Assistant's still image fresh while nobody is watching
  if (this->idle_interval_ != 0 && this->was_streaming_ && this->stream_requesters_ == 0 &&
      now - this->last_idle_request_ >= this->idle_interval_) {
    this->last_idle_request_ = now;
    this->request_image(camera::IDLE);
  }
}

void UvcThermalCamera::publish_states_() {
  const bool streaming = this->streaming_;
  const bool changed = streaming != this->was_streaming_;
  this->was_streaming_ = streaming;
  if (changed) {
#ifdef USE_BINARY_SENSOR
    if (this->connected_sensor_ != nullptr)
      this->connected_sensor_->publish_state(streaming);
#endif
    if (!streaming) {
      // An old picture or temperature must not pass for a current one
      this->measurements_ready_ = false;
      this->latest_.fetch_and(static_cast<uint8_t>(~PICTURE_NEW));
      for (auto *listener : this->frame_listeners_)
        listener->on_frame(nullptr);
#ifdef USE_SENSOR
      for (auto &probe : this->probes_)
        probe->sensor->publish_state(NAN);
#endif
    }
  }

#ifdef USE_SENSOR
  if (this->measurements_ready_.exchange(false)) {
    for (auto &probe : this->probes_)
      probe->sensor->publish_state(probe->value);
  }
  const uint32_t now = App.get_loop_component_start_time();
  const uint32_t elapsed = now - this->last_framerate_;
  if (this->framerate_sensor_ != nullptr && elapsed >= std::max<uint32_t>(this->update_interval_, 1000)) {
    const uint32_t frames = this->frames_;
    this->framerate_sensor_->publish_state((frames - this->published_frames_) * 1000.0f / elapsed);
    this->published_frames_ = frames;
    this->last_framerate_ = now;
  }
#endif
}

void UvcThermalCamera::deliver_jpegs_() {
  uint8_t index;
  while (xQueueReceive(this->jpeg_queue_, &index, 0) == pdTRUE) {
    auto &jpeg = this->jpegs_[index];
    for (auto *listener : this->listeners_)
      listener->on_camera_image(jpeg);
    // From here on only the listeners' references keep the buffer in use
    jpeg->queued = false;
  }
}

void UvcThermalCamera::set_enabled(bool enabled) {
  this->enabled_ = enabled;
  if (this->task_ != nullptr)
    xTaskNotifyGive(this->task_);
}

void UvcThermalCamera::set_toggle(Toggle toggle, bool state) {
  switch (toggle) {
    case TOGGLE_STREAMING:
      this->set_enabled(state);
      break;
    case TOGGLE_CROSSHAIR:
      this->show_crosshair_ = state;
      break;
    case TOGGLE_MARKERS:
      this->show_markers_ = state;
      break;
    case TOGGLE_LABELS:
      this->show_labels_ = state;
      break;
    case TOGGLE_FIXED_RANGE:
      this->fixed_range_ = state;
      break;
  }
}

void UvcThermalCamera::set_choice(Choice choice, uint8_t index) {
  switch (choice) {
    case CHOICE_PALETTE:
      this->palette_ = static_cast<Palette>(index);
      break;
    case CHOICE_IMAGE_SOURCE:
      this->image_source_ = static_cast<ImageSource>(index);
      break;
    case CHOICE_TEMPERATURE_UNIT:
      this->fahrenheit_ = index != 0;
      break;
  }
}

uint8_t UvcThermalCamera::get_choice(Choice choice) const {
  switch (choice) {
    case CHOICE_PALETTE:
      return this->palette_;
    case CHOICE_IMAGE_SOURCE:
      return this->image_source_;
    case CHOICE_TEMPERATURE_UNIT:
      return this->fahrenheit_ ? 1 : 0;
  }
  return 0;
}

void UvcThermalCamera::set_range_low(float celsius) {
  this->range_low_ = celsius;
  if (this->range_high_ < celsius + MIN_FIXED_SPAN)
    this->range_high_ = celsius + MIN_FIXED_SPAN;
}

void UvcThermalCamera::set_range_high(float celsius) {
  this->range_high_ = celsius;
  if (this->range_low_ > celsius - MIN_FIXED_SPAN)
    this->range_low_ = celsius - MIN_FIXED_SPAN;
}

// The requests also come from the web server's task

void UvcThermalCamera::request_image(camera::CameraRequester requester) {
  this->single_requesters_ |= 1U << requester;
}

void UvcThermalCamera::start_stream(camera::CameraRequester requester) {
  this->defer([this]() {
    for (auto *listener : this->listeners_)
      listener->on_stream_start();
  });
  this->stream_requesters_ |= 1U << requester;
}

void UvcThermalCamera::stop_stream(camera::CameraRequester requester) {
  this->defer([this]() {
    for (auto *listener : this->listeners_)
      listener->on_stream_stop();
  });
  this->stream_requesters_ &= ~(1U << requester);
}

}  // namespace esphome::uvc_thermal_camera

#endif  // USE_ESP32_VARIANT_ESP32P4

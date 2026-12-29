#pragma once

#include "esphome/core/defines.h"

#ifdef USE_ESP32_VARIANT_ESP32P4

#include <atomic>
#include <memory>
#include <vector>

#include <driver/jpeg_encode.h>
#include <driver/ppa.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <usb/uvc_host.h>

#include "esphome/components/camera/camera.h"
#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif

#include "thermal_frame.h"

namespace esphome::uvc_thermal_camera {

enum ImageSource : uint8_t { IMAGE_SOURCE_PREVIEW, IMAGE_SOURCE_RADIOMETRIC };

/// Settings that are on or off
enum Toggle : uint8_t {
  TOGGLE_STREAMING,
  TOGGLE_CROSSHAIR,
  TOGGLE_MARKERS,
  TOGGLE_LABELS,
  TOGGLE_FIXED_RANGE,
};

/// Settings with a list of options
enum Choice : uint8_t { CHOICE_PALETTE, CHOICE_IMAGE_SOURCE, CHOICE_TEMPERATURE_UNIT };

/// Narrowest fixed colour range in degrees
static constexpr float MIN_FIXED_SPAN = 1.0f;

enum Measurement : uint8_t {
  MEASUREMENT_CENTER,
  MEASUREMENT_MIN,
  MEASUREMENT_MAX,
  MEASUREMENT_AVERAGE,
  MEASUREMENT_P50,
  MEASUREMENT_P90,
  MEASUREMENT_REGION_MIN,
  MEASUREMENT_REGION_MAX,
  MEASUREMENT_REGION_AVERAGE,
};

/// Receives the finished picture on the main loop.
class FrameListener {
 public:
  /// @p pixels stays valid until the next call; nullptr when the camera stops.
  virtual void on_frame(const uint16_t *pixels) = 0;
};

class ThermalCameraImage : public camera::CameraImage {
 public:
  uint8_t *get_data_buffer() override { return this->data; }
  size_t get_data_length() override { return this->length; }
  bool was_requested_by(camera::CameraRequester requester) const override {
    return (this->requesters & (1U << requester)) != 0;
  }

  uint8_t *data{nullptr};
  size_t capacity{0};
  size_t length{0};
  uint8_t requesters{0};
  /// Encoded, but the main loop has not passed it on yet
  std::atomic<bool> queued{false};
};

class ThermalCameraImageReader : public camera::CameraImageReader {
 public:
  void set_image(std::shared_ptr<camera::CameraImage> image) override {
    this->image_ = std::move(image);
    this->offset_ = 0;
  }
  size_t available() const override { return this->image_ ? this->image_->get_data_length() - this->offset_ : 0; }
  uint8_t *peek_data_buffer() override { return this->image_->get_data_buffer() + this->offset_; }
  void consume_data(size_t consumed) override { this->offset_ += consumed; }
  void return_image() override { this->image_.reset(); }

 protected:
  std::shared_ptr<camera::CameraImage> image_;
  size_t offset_{0};
};

/** USB thermal camera (Topdon TC001 / InfiRay P2 Pro family) on the ESP32-P4's high speed port.
 *
 * Three contexts share the work:
 *  - the UVC driver's task receives frames and queues the newest one;
 *  - the processing task owns the USB stream and does all the per-frame work;
 *  - the main loop swaps finished pictures in and publishes states.
 */
class UvcThermalCamera final : public camera::Camera {
 public:
  void set_usb_ids(uint16_t vid, uint16_t pid) {
    this->vid_ = vid;
    this->pid_ = pid;
  }
  void set_view(int width, int height, int scale16, int rotation, bool mirror) {
    this->view_ = View{nullptr, width, height, scale16, rotation, mirror};
  }
  /// Rows below the camera's picture for the histogram, 0 for none.
  void set_histogram_height(int height) { this->histogram_height_ = height; }
  void set_image_source(ImageSource source) { this->image_source_ = source; }
  void set_temperature_range(float low, float high, bool fixed) {
    this->range_low_ = low;
    this->range_high_ = high;
    this->fixed_range_ = fixed;
  }
  void set_overlay(bool crosshair, bool markers, bool labels, bool fahrenheit, float threshold) {
    this->show_crosshair_ = crosshair;
    this->show_markers_ = markers;
    this->show_labels_ = labels;
    this->fahrenheit_ = fahrenheit;
    this->marker_threshold_ = threshold;
  }
  void set_jpeg_quality(uint8_t quality) { this->jpeg_quality_ = quality; }
  void set_max_framerate(uint8_t framerate) { this->max_framerate_ = framerate; }
  void set_idle_interval(uint32_t interval) { this->idle_interval_ = interval; }
  void set_update_interval(uint32_t interval) { this->update_interval_ = interval; }

  void set_palette(Palette palette) { this->palette_ = palette; }
  Palette get_palette() const { return this->palette_; }
  /// Stops or starts the USB stream; takes effect within about a second.
  void set_enabled(bool enabled);
  bool is_enabled() const { return this->enabled_; }

  // Settings that may change at any time; the next frame uses them
  void set_toggle(Toggle toggle, bool state);
  void set_choice(Choice choice, uint8_t index);
  uint8_t get_choice(Choice choice) const;
  /// Both keep the range at least MIN_FIXED_SPAN wide by moving the other end
  void set_range_low(float celsius);
  void set_range_high(float celsius);
  float get_range_low() const { return this->range_low_; }
  float get_range_high() const { return this->range_high_; }
  /// True while valid frames arrive.
  bool is_streaming() const { return this->streaming_; }

  void add_frame_listener(FrameListener *listener) { this->frame_listeners_.push_back(listener); }
  template<typename F> void add_on_frame_callback(F &&callback) {
    this->has_frame_callback_ = true;
    this->frame_callback_.add(std::forward<F>(callback));
  }
#ifdef USE_SENSOR
  void add_measurement(sensor::Sensor *sensor, Measurement type, int x, int y, int width, int height) {
    auto probe = std::make_unique<Probe>();
    probe->sensor = sensor;
    probe->type = type;
    probe->region = Region{static_cast<int16_t>(x), static_cast<int16_t>(y), static_cast<int16_t>(width),
                           static_cast<int16_t>(height)};
    this->probes_.push_back(std::move(probe));
  }
  void set_framerate_sensor(sensor::Sensor *sensor) { this->framerate_sensor_ = sensor; }
#endif
#ifdef USE_BINARY_SENSOR
  void set_connected_sensor(binary_sensor::BinarySensor *sensor) { this->connected_sensor_ = sensor; }
#endif

  void setup() override;
  void loop() override;
  void dump_config() override;
  // After usb_host has installed the host library
  float get_setup_priority() const override { return setup_priority::DATA; }

  void add_listener(camera::CameraListener *listener) override { this->listeners_.push_back(listener); }
  camera::CameraImageReader *create_image_reader() override { return new ThermalCameraImageReader(); }  // NOLINT
  void request_image(camera::CameraRequester requester) override;
  void start_stream(camera::CameraRequester requester) override;
  void stop_stream(camera::CameraRequester requester) override;

 protected:
#ifdef USE_SENSOR
  struct Probe {
    sensor::Sensor *sensor;
    Measurement type;
    Region region;
    std::atomic<float> value{NAN};
  };
#endif
  static constexpr int PICTURE_COUNT = 3;
  static constexpr int JPEG_COUNT = 2;
  /// Marks a picture in latest_ that the main loop has not taken yet
  static constexpr uint8_t PICTURE_NEW = 0x80;

  bool allocate_();

  // USB driver task
  static bool frame_callback(const uvc_host_frame_t *frame, void *arg);
  static void stream_callback(const uvc_host_stream_event_data_t *event, void *arg);

  // Processing task
  static void processing_task(void *arg);
  void run_();
  bool open_stream_();
  void close_stream_();
  void process_frame_(const uvc_host_frame_t *frame);
  void measure_(const uint16_t *raw);
  bool render_(const uint8_t *frame, uint16_t *picture);
  void draw_histogram_(uint16_t *picture);
  void draw_overlay_(const uint16_t *raw, uint16_t *picture);
  int total_height_() const { return this->view_.height + this->histogram_height_; }
  void encode_(const uint16_t *picture, uint8_t single, uint8_t stream);
  void log_statistics_();

  // Main loop
  void publish_states_();
  void deliver_jpegs_();

  // Configuration
  View view_{};  // without the histogram
  int histogram_height_{0};
  uint32_t idle_interval_{0};
  uint32_t update_interval_{1000};
  float marker_threshold_{2.0f};
  uint16_t vid_{0};
  uint16_t pid_{0};
  uint8_t jpeg_quality_{80};
  uint8_t max_framerate_{25};
  bool has_frame_callback_{false};

  // Shared between tasks
  std::atomic<Palette> palette_{PALETTE_ID_IRONBOW};
  std::atomic<ImageSource> image_source_{IMAGE_SOURCE_PREVIEW};
  std::atomic<float> range_low_{15.0f};  // degrees Celsius
  std::atomic<float> range_high_{40.0f};
  std::atomic<bool> fixed_range_{false};
  std::atomic<bool> show_crosshair_{true};
  std::atomic<bool> show_markers_{true};
  std::atomic<bool> show_labels_{true};
  std::atomic<bool> fahrenheit_{false};
  std::atomic<bool> enabled_{true};
  std::atomic<bool> streaming_{false};
  std::atomic<bool> device_gone_{false};
  std::atomic<bool> measurements_ready_{false};
  std::atomic<uint8_t> single_requesters_{0};
  std::atomic<uint8_t> stream_requesters_{0};
  std::atomic<uint8_t> latest_{1};  // picture index, possibly with PICTURE_NEW
  std::atomic<uint32_t> frames_{0};
  std::atomic<uint32_t> dropped_{0};
  std::atomic<uint32_t> transfer_errors_{0};
  QueueHandle_t frame_queue_{nullptr};
  QueueHandle_t jpeg_queue_{nullptr};
  TaskHandle_t task_{nullptr};

  // Processing task only
  uvc_host_stream_hdl_t stream_{nullptr};
  ppa_client_handle_t ppa_{nullptr};
  jpeg_encoder_handle_t jpeg_{nullptr};
  std::unique_ptr<FrameStats> stats_;
  uint16_t lut_[256];
  uint16_t *colored_{nullptr};
  uint16_t *pictures_[PICTURE_COUNT]{};
  size_t picture_size_{0};
  std::shared_ptr<ThermalCameraImage> jpegs_[JPEG_COUNT];
  uint32_t last_frame_{0};
  uint32_t last_measurement_{0};
  uint32_t last_log_{0};
  uint32_t logged_frames_{0};
  uint32_t processing_us_{0};
  uint32_t bad_frames_{0};
  float auto_low_{NAN};
  float auto_high_{NAN};
  float shown_low_{0};  // raw values at the ends of the colours, or of the frame for the preview
  float shown_high_{0};
  Histogram histogram_;
  uint8_t drawing_{0};
  uint8_t frame_credit_{0};
  uint8_t lut_palette_{PALETTE_COUNT};
  ImageSource lut_source_{IMAGE_SOURCE_PREVIEW};

  // Main loop only
  std::vector<camera::CameraListener *> listeners_;
  std::vector<FrameListener *> frame_listeners_;
  CallbackManager<void()> frame_callback_;
#ifdef USE_SENSOR
  std::vector<std::unique_ptr<Probe>> probes_;
  sensor::Sensor *framerate_sensor_{nullptr};
#endif
#ifdef USE_BINARY_SENSOR
  binary_sensor::BinarySensor *connected_sensor_{nullptr};
#endif
  uint32_t last_idle_request_{0};
  uint32_t last_framerate_{0};
  uint32_t published_frames_{0};
  uint8_t shown_{2};
  bool was_streaming_{false};
};

}  // namespace esphome::uvc_thermal_camera

#endif  // USE_ESP32_VARIANT_ESP32P4

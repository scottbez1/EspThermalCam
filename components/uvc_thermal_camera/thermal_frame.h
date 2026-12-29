#pragma once

// Decoding, statistics and drawing. Free of ESP-IDF and ESPHome includes, so tests/ can run it on a PC.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "palettes.h"

namespace esphome::uvc_thermal_camera {

// Topdon TC001, InfiRay P2 Pro and relatives send one 256x384 "YUY2" frame that is really two stacked 256x192
// planes: the camera's own grey picture (YUY2) and below it one little endian uint16 per pixel, in Kelvin * 64.
static constexpr int SENSOR_WIDTH = 256;
static constexpr int SENSOR_HEIGHT = 192;
static constexpr int SENSOR_PIXELS = SENSOR_WIDTH * SENSOR_HEIGHT;
static constexpr int FRAME_HEIGHT = SENSOR_HEIGHT * 2;
static constexpr size_t FRAME_BYTES = SENSOR_WIDTH * FRAME_HEIGHT * 2;

static constexpr float RAW_PER_KELVIN = 64.0f;
inline float raw_to_celsius(float raw) { return raw / RAW_PER_KELVIN - 273.15f; }
inline float celsius_to_raw(float celsius) { return (celsius + 273.15f) * RAW_PER_KELVIN; }

inline const uint8_t *preview_plane(const uint8_t *frame) { return frame; }
inline const uint16_t *radiometric_plane(const uint8_t *frame) {
  return reinterpret_cast<const uint16_t *>(frame + SENSOR_PIXELS * 2);
}

struct FrameStats {
  static constexpr int BINS = 1024;

  uint16_t min{0};
  uint16_t max{0};
  int min_index{0};
  int max_index{0};
  uint32_t sum{0};
  uint8_t bin_shift{0};
  uint32_t bins[BINS];

  /// A booting camera sends every pixel as the same value; that is not a measurement.
  bool is_valid() const { return this->max > this->min; }
  float average() const { return static_cast<float>(this->sum) / SENSOR_PIXELS; }

  void compute(const uint16_t *raw) {
    this->min = this->max = raw[0];
    this->min_index = this->max_index = 0;
    this->sum = 0;
    for (int i = 0; i < SENSOR_PIXELS; i++) {
      const uint16_t value = raw[i];
      this->sum += value;
      if (value > this->max) {
        this->max = value;
        this->max_index = i;
      } else if (value < this->min) {
        this->min = value;
        this->min_index = i;
      }
    }
    // The histogram covers just this frame's span: 1/64 K bins for a scene spanning up to 16 K
    this->bin_shift = 0;
    while (((this->max - this->min) >> this->bin_shift) >= BINS)
      this->bin_shift++;
    memset(this->bins, 0, sizeof(this->bins));
    for (int i = 0; i < SENSOR_PIXELS; i++)
      this->bins[(raw[i] - this->min) >> this->bin_shift]++;
  }

  /// Raw value below which @p percent of the pixels lie, exact to one histogram bin.
  float percentile(float percent) const {
    const float target = percent / 100.0f * (SENSOR_PIXELS - 1);
    uint32_t below = 0;
    for (int bin = 0; bin < BINS; bin++) {
      const uint32_t count = this->bins[bin];
      if (count != 0 && below + count > target) {
        const int width = 1 << this->bin_shift;
        // Spread the pixels of a bin evenly over the values it holds
        const float inside = width == 1 ? 0.0f : (target - below) / count * width;
        return std::min<float>(this->max, this->min + bin * width + inside);
      }
      below += count;
    }
    return this->max;
  }
};

/// Smallest step of 1, 2 or 5 times a power of ten, in whole numbers, that is at least @p minimum.
inline int tick_step(float minimum) {
  for (int power = 1; power < 10000; power *= 10) {
    for (const int factor : {1, 2, 5}) {
      if (factor * power >= minimum)
        return factor * power;
    }
  }
  return 10000;
}

/// Bars for drawing: how the pixels spread over a range of raw values, taken from FrameStats' fine bins.
/// Each bar stands for a fixed span between round temperatures, so it keeps its meaning while the range moves.
struct Histogram {
  static constexpr int MIN_BAR_WIDTH = 2;  // picture pixels
  static constexpr int MAX_BARS = 640;     // for the widest picture, 1024 pixels, with bars 15% too narrow
  static constexpr float SMOOTHING = 0.3f;
  /// The cameras do not use all raw values. The one tested sends only multiples of 4, without every fifth of those, at
  /// room temperature. Spreading each value over that whole cycle keeps the holes out of the bars.
  static constexpr float VALUE_SPREAD = 20.0f;

  float heights[MAX_BARS]{};  // 0 to 1
  int count{0};
  int first{0};  // the first bar starts at first * step
  int step{0};   // hundredths of a degree per bar
  bool fahrenheit{false};

  void reset() { this->count = this->step = 0; }

  static float from_celsius(float celsius, bool fahrenheit) { return fahrenheit ? celsius * 1.8f + 32.0f : celsius; }
  /// Where a bar starts, in degrees of the unit shown.
  float start_of(int bar) const { return (this->first + bar) * (this->step / 100.0f); }

  /// Pixels outside the range count towards the first or last bar, like they get the first or last colour.
  /// @param width of the drawing in pixels
  void update(const FrameStats &stats, float low, float high, bool use_fahrenheit, int width) {
    high = std::max(high, low + 1.0f);
    const float start = from_celsius(raw_to_celsius(low), use_fahrenheit);
    const float raw_per_degree = use_fahrenheit ? RAW_PER_KELVIN / 1.8f : RAW_PER_KELVIN;
    const float degrees = (high - low) / raw_per_degree;
    const int new_step = this->choose_step_(degrees, use_fahrenheit, width);
    const float bar_degrees = new_step / 100.0f;
    const int new_first = static_cast<int>(std::floor(start / bar_degrees));
    const int new_count =
        std::clamp(static_cast<int>(std::ceil((start + degrees) / bar_degrees)) - new_first, 1, MAX_BARS);

    std::fill_n(this->counts_, new_count, 0.0f);
    const float bars_per_raw = 1.0f / (bar_degrees * raw_per_degree);
    const float bin_bars = (1 << stats.bin_shift) * bars_per_raw;
    const float spread = std::max(bin_bars, VALUE_SPREAD * bars_per_raw);
    const float origin = start / bar_degrees - new_first + (stats.min - low) * bars_per_raw;
    const int last_bin = (stats.max - stats.min) >> stats.bin_shift;
    for (int bin = 0; bin <= last_bin; bin++) {
      if (stats.bins[bin] == 0)
        continue;
      // Spread a bin over all bars it touches: bins and bars rarely line up, which would show as a comb
      const float from = origin + (bin + 0.5f) * bin_bars - spread / 2;
      const float to = from + spread;
      const float density = stats.bins[bin] / spread;
      const int first_bar = std::clamp(static_cast<int>(std::floor(from)), 0, new_count - 1);
      const int last_bar = std::clamp(static_cast<int>(std::floor(to)), 0, new_count - 1);
      for (int bar = first_bar; bar <= last_bar; bar++) {
        const float left = bar == 0 ? from : std::max<float>(from, bar);
        const float right = bar == new_count - 1 ? to : std::min<float>(to, bar + 1);
        this->counts_[bar] += std::max(0.0f, right - left) * density;
      }
    }
    // Scale to the inner bars, so that a pile of pixels outside the range does not flatten the rest
    float highest = 0.0f;
    for (int bar = 1; bar < new_count - 1; bar++)
      highest = std::max(highest, this->counts_[bar]);
    if (highest <= 0.0f)
      highest = std::max({this->counts_[0], this->counts_[new_count - 1], 1.0f});

    // Smooth each temperature on its own, also when it has moved to another bar
    const bool same_bars = new_step == this->step && use_fahrenheit == this->fahrenheit;
    std::copy_n(this->heights, MAX_BARS, this->previous_);
    for (int bar = 0; bar < new_count; bar++) {
      // The square root keeps small spots visible next to a large background
      const float height = std::sqrt(std::min(1.0f, this->counts_[bar] / highest));
      const int old = bar + new_first - this->first;
      const bool known = same_bars && old >= 0 && old < this->count;
      this->heights[bar] = known ? this->previous_[old] + (height - this->previous_[old]) * SMOOTHING : height;
    }
    this->count = new_count;
    this->first = new_first;
    this->step = new_step;
    this->fahrenheit = use_fahrenheit;
  }

 protected:
  int choose_step_(float degrees, bool use_fahrenheit, int width) const {
    // The values the tested camera really sends are about 5 raw units apart, 0.08 °C or 0.14 °F
    const int finest = use_fahrenheit ? 20 : 10;
    const float wanted = degrees * 100.0f * MIN_BAR_WIDTH / width;
    // Stay with the current step near the limit, or a range that wavers there would make the bars flicker
    if (use_fahrenheit == this->fahrenheit) {
      for (const float slack : {0.85f, 1.15f}) {
        if (std::max(tick_step(wanted * slack), finest) == this->step)
          return this->step;
      }
    }
    return std::max(tick_step(wanted), finest);
  }

  // Too large for the stack of the task
  float counts_[MAX_BARS];
  float previous_[MAX_BARS];
};

/// Rectangle in sensor pixels.
struct Region {
  int16_t x, y, width, height;
};
struct RegionStats {
  uint16_t min, max;
  float average;
};

inline RegionStats region_stats(const uint16_t *raw, const Region &region) {
  RegionStats stats{UINT16_MAX, 0, 0.0f};
  uint32_t sum = 0;
  for (int y = region.y; y < region.y + region.height; y++) {
    for (int x = region.x; x < region.x + region.width; x++) {
      const uint16_t value = raw[y * SENSOR_WIDTH + x];
      stats.min = std::min(stats.min, value);
      stats.max = std::max(stats.max, value);
      sum += value;
    }
  }
  stats.average = static_cast<float>(sum) / (region.width * region.height);
  return stats;
}

/// Lookup table from the grey picture's video range luma (16-235) to RGB565.
inline void build_preview_lut(uint16_t *lut, Palette palette) {
  for (int y = 0; y < 256; y++)
    lut[y] = to_rgb565(palette_color(palette, std::clamp((y - 16) * 255 / 219, 0, 255)));
}
/// Lookup table from a position 0-255 within the temperature range to RGB565.
inline void build_linear_lut(uint16_t *lut, Palette palette) {
  for (int i = 0; i < 256; i++)
    lut[i] = to_rgb565(palette_color(palette, i));
}

/// Colours a plane, one output pixel per sensor pixel, optionally mirrored left to right.
template<typename Index> void colorize(uint16_t *out, bool mirror, Index &&color_of) {
  for (int y = 0; y < SENSOR_HEIGHT; y++) {
    const int row = y * SENSOR_WIDTH;
    if (mirror) {
      for (int x = 0; x < SENSOR_WIDTH; x++)
        out[row + SENSOR_WIDTH - 1 - x] = color_of(row + x);
    } else {
      for (int x = 0; x < SENSOR_WIDTH; x++)
        out[row + x] = color_of(row + x);
    }
  }
}

inline void colorize_preview(uint16_t *out, const uint8_t *yuyv, const uint16_t *lut, bool mirror) {
  colorize(out, mirror, [=](int i) { return lut[yuyv[i * 2]]; });
}

inline void colorize_radiometric(uint16_t *out, const uint16_t *raw, uint16_t low, uint16_t high, const uint16_t *lut,
                                 bool mirror) {
  const uint32_t span = high > low ? high - low : 1;
  const uint32_t scale = (255U << 16) / span;
  colorize(out, mirror, [=](int i) {
    const uint32_t value = std::clamp<int32_t>(raw[i] - low, 0, span);
    return lut[(value * scale) >> 16];
  });
}

/// The finished picture: scaled by scale16 / 16 and rotated clockwise.
struct View {
  uint16_t *pixels;
  int width, height;
  int scale16;
  int rotation;  // 0, 90, 180 or 270, clockwise
  bool mirror;

  void set(int x, int y, uint16_t color) {
    if (x >= 0 && x < this->width && y >= 0 && y < this->height)
      this->pixels[y * this->width + x] = color;
  }
  void fill(int x, int y, int w, int h, uint16_t color) {
    for (int row = y; row < y + h; row++) {
      for (int col = x; col < x + w; col++)
        this->set(col, row, color);
    }
  }

  /// Where the middle of a sensor pixel ends up in the picture.
  void locate(int index, int &x, int &y) const {
    int sx = index % SENSOR_WIDTH, sy = index / SENSOR_WIDTH;
    if (this->mirror)
      sx = SENSOR_WIDTH - 1 - sx;
    int rx = sx, ry = sy;
    switch (this->rotation) {
      case 90:
        rx = SENSOR_HEIGHT - 1 - sy;
        ry = sx;
        break;
      case 180:
        rx = SENSOR_WIDTH - 1 - sx;
        ry = SENSOR_HEIGHT - 1 - sy;
        break;
      case 270:
        rx = sy;
        ry = SENSOR_WIDTH - 1 - sx;
        break;
      default:
        break;
    }
    x = (rx * 2 + 1) * this->scale16 / 32;
    y = (ry * 2 + 1) * this->scale16 / 32;
  }
};

static constexpr int GLYPH_WIDTH = 5;
static constexpr int GLYPH_HEIGHT = 7;

/// 5x7 glyph, one byte per row, bit 4 leftmost. Only what a temperature label needs.
inline const uint8_t *glyph(char c) {
  static constexpr uint8_t DIGITS[10][GLYPH_HEIGHT] = {
      {0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E}, {0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E},
      {0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F}, {0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E},
      {0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02}, {0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E},
      {0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E}, {0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08},
      {0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E}, {0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C},
  };
  static constexpr uint8_t MINUS[GLYPH_HEIGHT] = {0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00};
  static constexpr uint8_t DOT[GLYPH_HEIGHT] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C};
  static constexpr uint8_t LETTER_C[GLYPH_HEIGHT] = {0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E};
  static constexpr uint8_t LETTER_F[GLYPH_HEIGHT] = {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10};
  if (c >= '0' && c <= '9')
    return DIGITS[c - '0'];
  switch (c) {
    case '-':
      return MINUS;
    case '.':
      return DOT;
    case 'C':
      return LETTER_C;
    case 'F':
      return LETTER_F;
    default:
      return nullptr;
  }
}

inline void draw_text(View &view, int x, int y, const char *text, int size, uint16_t color) {
  for (; *text != '\0'; text++, x += (GLYPH_WIDTH + 1) * size) {
    const uint8_t *rows = glyph(*text);
    if (rows == nullptr)
      continue;
    for (int row = 0; row < GLYPH_HEIGHT; row++) {
      for (int col = 0; col < GLYPH_WIDTH; col++) {
        if (rows[row] & (0x10 >> col))
          view.fill(x + col * size, y + row * size, size, size, color);
      }
    }
  }
}

static constexpr uint16_t COLOR_BLACK = 0x0000;
static constexpr uint16_t COLOR_WHITE = 0xFFFF;
static constexpr uint16_t COLOR_DARK_GREY = 0x39E7;
static constexpr uint16_t COLOR_GREY = 0x7BEF;
static constexpr uint16_t COLOR_RED = 0xF800;
static constexpr uint16_t COLOR_BLUE = 0x001F;

inline void format_temperature(char (&text)[16], float celsius, bool fahrenheit) {
  snprintf(text, sizeof(text), "%.1f%c", fahrenheit ? celsius * 1.8f + 32.0f : celsius, fahrenheit ? 'F' : 'C');
}

/// Draws a temperature beside a point, on a black box and moved inward where it would leave the picture.
inline void draw_label(View &view, int x, int y, float celsius, bool fahrenheit, int size) {
  char text[16];
  format_temperature(text, celsius, fahrenheit);
  const int width = (static_cast<int>(strlen(text)) * (GLYPH_WIDTH + 1) + 1) * size;
  const int height = (GLYPH_HEIGHT + 2) * size;
  const int gap = 6 * size;
  int left = x + gap;
  if (left + width > view.width)
    left = x - gap - width;
  left = std::max(0, left);
  const int top = std::clamp(y - gap - height / 2, 0, std::max(0, view.height - height));
  view.fill(left, top, width, height, COLOR_BLACK);
  draw_text(view, left + size, top + size, text, size, COLOR_WHITE);
}

inline void draw_crosshair(View &view, int x, int y, int size) {
  const int arm = 7 * size;
  view.fill(x - arm - 1, y - 1, arm * 2 + size + 2, size + 2, COLOR_BLACK);
  view.fill(x - 1, y - arm - 1, size + 2, arm * 2 + size + 2, COLOR_BLACK);
  view.fill(x - arm, y, arm * 2 + size, size, COLOR_WHITE);
  view.fill(x, y - arm, size, arm * 2 + size, COLOR_WHITE);
}

inline void draw_marker(View &view, int x, int y, uint16_t color, int size) {
  const int radius = 2 * size;
  view.fill(x - radius - size, y - radius - size, (radius + size) * 2 + 1, (radius + size) * 2 + 1, COLOR_BLACK);
  view.fill(x - radius, y - radius, radius * 2 + 1, radius * 2 + 1, color);
}

/// Fills a strip with the bars and, below them, a temperature scale.
/// @param lut colours of the bars from low to high, or nullptr for white
inline void draw_histogram(View &strip, const Histogram &histogram, const uint16_t *lut, float low, float high,
                           bool fahrenheit, int size) {
  static constexpr int TICK_HEIGHT = 3;
  // Not black, which the first colours of most palettes are close to
  strip.fill(0, 0, strip.width, strip.height, COLOR_DARK_GREY);
  const int text_top = strip.height - (GLYPH_HEIGHT + 1) * size;
  const int base = text_top - TICK_HEIGHT - 1;

  // Both ends to a tenth of a degree
  char text[16];
  format_temperature(text, low, fahrenheit);
  const int char_width = (GLYPH_WIDTH + 1) * size;
  const int text_left = size + static_cast<int>(strlen(text)) * char_width;
  draw_text(strip, size, text_top, text, size, COLOR_WHITE);
  format_temperature(text, high, fahrenheit);
  const int text_right = strip.width - static_cast<int>(strlen(text)) * char_width;
  draw_text(strip, text_right, text_top, text, size, COLOR_WHITE);

  // Ticks at round temperatures in the unit shown, far enough apart to stay uncluttered
  const float first = Histogram::from_celsius(low, fahrenheit);
  const float last = Histogram::from_celsius(high, fahrenheit);
  if (last <= first)
    return;
  const float pixels_per_degree = strip.width / (last - first);
  const int step = tick_step(10 * char_width / pixels_per_degree);
  for (int tick = static_cast<int>(std::ceil(first / step)) * step; tick <= last; tick += step) {
    const int x = std::min(static_cast<int>((tick - first) * pixels_per_degree), strip.width - 1);
    strip.fill(x, 0, 1, base, COLOR_GREY);  // behind the bars
    strip.fill(x, base, 1, TICK_HEIGHT, COLOR_WHITE);
    snprintf(text, sizeof(text), "%d", tick);
    const int width = static_cast<int>(strlen(text)) * char_width - size;
    const int left = x - width / 2;
    // The ends have their own labels
    if (left >= text_left + char_width && left + width + char_width <= text_right)
      draw_text(strip, left, text_top, text, size, COLOR_WHITE);
  }

  // Not yet updated for this unit
  if (histogram.fahrenheit != fahrenheit)
    return;
  const auto edge = [&](int bar) {
    const float x = (histogram.start_of(bar) - first) * pixels_per_degree;
    return static_cast<int>(std::clamp<float>(x, 0, strip.width));
  };
  // The same for all bars, whose widths differ by a pixel when the step is not a whole number of them
  const int gap = histogram.step / 100.0f * pixels_per_degree >= 3 ? 1 : 0;
  for (int bar = 0; bar < histogram.count; bar++) {
    const int left = edge(bar);
    const int pitch = edge(bar + 1) - left;
    const int width = std::max(pitch - gap, 0);
    const int height = std::lround(std::clamp(histogram.heights[bar], 0.0f, 1.0f) * (base - 2));
    if (height == 0)
      continue;
    const int color = (left + pitch / 2) * 255 / strip.width;
    strip.fill(left, base - height, width, height, lut == nullptr ? COLOR_WHITE : lut[std::min(color, 255)]);
    strip.fill(left, base - height, width, 1, COLOR_WHITE);
  }
}

}  // namespace esphome::uvc_thermal_camera

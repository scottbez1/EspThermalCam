// Host test: g++ -std=c++20 -O2 -Wall -Wextra -I components/uvc_thermal_camera tests/test_thermal_frame.cpp -o /tmp/t && /tmp/t
#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "thermal_frame.h"

using namespace esphome::uvc_thermal_camera;

static int failures = 0;
#define CHECK(condition) \
  do { \
    if (!(condition)) { \
      printf("FAILED line %d: %s\n", __LINE__, #condition); \
      failures++; \
    } \
  } while (0)
#define CHECK_NEAR(a, b, tolerance) \
  do { \
    const double left = (a), right = (b); \
    if (!(std::abs(left - right) <= (tolerance))) { \
      printf("FAILED line %d: %s = %f, expected %f\n", __LINE__, #a, left, right); \
      failures++; \
    } \
  } while (0)

/// numpy.percentile's default method, which the Python version used
static double exact_percentile(std::vector<uint16_t> values, double percent) {
  std::sort(values.begin(), values.end());
  const double rank = percent / 100 * (values.size() - 1);
  const size_t low = static_cast<size_t>(rank);
  const size_t high = std::min(low + 1, values.size() - 1);
  return values[low] + (rank - low) * (values[high] - values[low]);
}

static std::vector<uint16_t> scene(float ambient, float peak, unsigned seed) {
  std::mt19937 random(seed);
  std::normal_distribution<float> noise(0, 0.05f);
  std::vector<uint16_t> raw(SENSOR_PIXELS);
  for (int y = 0; y < SENSOR_HEIGHT; y++) {
    for (int x = 0; x < SENSOR_WIDTH; x++) {
      const float d = std::hypot(x - 180.0f, y - 60.0f) / 25.0f;
      raw[y * SENSOR_WIDTH + x] = celsius_to_raw(ambient + x * 0.01f + (peak - ambient) * std::exp(-d * d) + noise(random));
    }
  }
  return raw;
}

static void test_conversion() {
  CHECK_NEAR(raw_to_celsius(19082), 25.006, 0.01);
  CHECK_NEAR(raw_to_celsius(celsius_to_raw(-12.5f)), -12.5, 0.001);
  // Little endian, below the preview
  std::vector<uint16_t> storage(FRAME_BYTES / 2);
  auto *frame = reinterpret_cast<uint8_t *>(storage.data());
  const int center = (SENSOR_HEIGHT + 96) * SENSOR_WIDTH + 128;  // thdata[96][128] in PyThermalCamera
  frame[center * 2] = 0x8A;
  frame[center * 2 + 1] = 0x4A;
  CHECK(radiometric_plane(frame)[96 * SENSOR_WIDTH + 128] == 0x4A8A);
}

static void test_stats() {
  auto stats = std::make_unique<FrameStats>();
  // Narrow, room-like, and wider than the histogram's finest bins
  for (const float peak : {21.0f, 60.0f, 400.0f}) {
    const auto raw = scene(20.0f, peak, 1);
    stats->compute(raw.data());
    const auto low = std::min_element(raw.begin(), raw.end()), high = std::max_element(raw.begin(), raw.end());
    CHECK(stats->min == *low && stats->max == *high);
    CHECK(raw[stats->min_index] == *low && raw[stats->max_index] == *high);
    double sum = 0;
    for (const uint16_t value : raw)
      sum += value;
    CHECK_NEAR(stats->average(), sum / SENSOR_PIXELS, 0.01);
    for (const double percent : {0.0, 0.5, 50.0, 90.0, 99.5, 100.0})
      CHECK_NEAR(stats->percentile(percent), exact_percentile(raw, percent), 1 << stats->bin_shift);
    CHECK(stats->is_valid());
  }
  // The hottest possible frame must not overflow the sum
  std::vector<uint16_t> flat(SENSOR_PIXELS, 0xFFFF);
  stats->compute(flat.data());
  CHECK_NEAR(stats->average(), 0xFFFF, 0.01);
  CHECK(!stats->is_valid());
  // Full range
  flat[7] = 0;
  stats->compute(flat.data());
  CHECK(stats->min_index == 7 && stats->is_valid());
  CHECK_NEAR(stats->percentile(50), 0xFFFF, 1 << stats->bin_shift);
}

static void test_histogram() {
  auto stats = std::make_unique<FrameStats>();
  std::vector<uint16_t> raw(SENSOR_PIXELS);
  const auto settle = [&](Histogram &histogram, float low, float high, bool fahrenheit) {
    for (int i = 0; i < 100; i++)
      histogram.update(*stats, low, high, fahrenheit, 480);
  };
  // Evenly spread values give even bars, however bins and bars line up; the bars are round and cover the range
  for (const int span : {97, 128, 1000, 1024, 8192}) {
    for (const bool fahrenheit : {false, true}) {
      for (int i = 0; i < SENSOR_PIXELS; i++)
        raw[i] = 19000 + i % span;
      stats->compute(raw.data());
      Histogram histogram;
      settle(histogram, 19000, 19000 + span, fahrenheit);
      const float margin = Histogram::VALUE_SPREAD / RAW_PER_KELVIN;  // the ends fade out
      for (int bar = 1; bar < histogram.count - 1; bar++) {
        if (histogram.start_of(bar) > Histogram::from_celsius(raw_to_celsius(19000) + margin, fahrenheit) &&
            histogram.start_of(bar + 1) < Histogram::from_celsius(raw_to_celsius(19000 + span) - margin, fahrenheit))
          CHECK_NEAR(histogram.heights[bar], 1.0, 0.03);
      }
      const float low = Histogram::from_celsius(raw_to_celsius(19000), fahrenheit);
      const float high = Histogram::from_celsius(raw_to_celsius(19000 + span), fahrenheit);
      const float width = histogram.step / 100.0f;
      CHECK(histogram.start_of(0) <= low + 0.01f && histogram.start_of(1) > low - 0.01f);
      CHECK(histogram.start_of(histogram.count) >= high - 0.01f);
      CHECK(histogram.start_of(histogram.count - 1) < high + 0.01f);
      CHECK(width >= (fahrenheit ? 0.199f : 0.099f) && width / (high - low) * 480 >= 1.65f);
    }
  }
  // A quarter of the pixels is half as high; what is outside the range ends up in the outer bars
  const auto at = [](float celsius) { return static_cast<uint16_t>(std::lround(celsius_to_raw(celsius))); };
  for (int i = 0; i < SENSOR_PIXELS; i++)
    raw[i] = i % 10 == 0 ? at(5) : i % 10 == 1 ? at(90) : at(i % 10 < 4 ? 25.05f : 35.05f);
  stats->compute(raw.data());
  Histogram histogram;
  settle(histogram, celsius_to_raw(20), celsius_to_raw(40), false);
  CHECK(histogram.step == 10);
  const auto sum = [&](float from, float to) {
    float total = 0;
    for (int bar = 1; bar < histogram.count - 1; bar++) {
      if (histogram.start_of(bar) > from && histogram.start_of(bar) < to)
        total += histogram.heights[bar] * histogram.heights[bar];
    }
    return total;
  };
  CHECK_NEAR(sum(34, 36) / sum(24, 26), 3.0, 0.1);
  CHECK(histogram.heights[0] > 0.3f && histogram.heights[histogram.count - 1] > 0.3f);
  CHECK_NEAR(sum(29, 31), 0, 0.001);
  // A moving range takes the bars along, without smearing them
  const float before = sum(34, 36);
  histogram.update(*stats, celsius_to_raw(21), celsius_to_raw(41), false, 480);
  CHECK_NEAR(sum(34, 36), before, 0.001);
  CHECK_NEAR(sum(29, 31), 0, 0.001);
  // The step does not flip back and forth around its limit, 24 degrees here
  histogram.update(*stats, celsius_to_raw(20), celsius_to_raw(44.5f), false, 480);
  CHECK(histogram.step == 10);
  histogram.update(*stats, celsius_to_raw(20), celsius_to_raw(60), false, 480);
  CHECK(histogram.step == 20);
  histogram.update(*stats, celsius_to_raw(20), celsius_to_raw(43.5f), false, 480);
  CHECK(histogram.step == 20);
  // The full range of the example's sliders, 0 to 250 °F
  Histogram wide;
  wide.update(*stats, celsius_to_raw(-17.78f), celsius_to_raw(121.11f), true, 480);
  CHECK(wide.step == 200);

  CHECK(tick_step(0.3f) == 1 && tick_step(1.5f) == 2 && tick_step(5) == 5 && tick_step(5.1f) == 10);
  CHECK(tick_step(130) == 200 && tick_step(1e9f) == 10000);
  // Everything beyond the range, an empty range, and the widest one, for the narrowest and widest pictures
  settle(histogram, 30000, 31000, false);
  CHECK_NEAR(histogram.heights[0], 1, 0.001);
  for (const int width : {192, 480, 1024}) {
    for (const bool fahrenheit : {false, true}) {
      for (int high = 0; high <= 65535; high += 13) {
        histogram.update(*stats, 0, high, fahrenheit, width);
        CHECK(histogram.count >= 1 && histogram.count < Histogram::MAX_BARS);
      }
    }
  }
  settle(histogram, 19000, 19000, true);
  for (int bar = 0; bar < histogram.count; bar++)
    CHECK(histogram.heights[bar] >= 0 && histogram.heights[bar] <= 1.001f);
}

/// Pixels per raw value of a real frame, around its median. The camera leaves out most values, in a cycle of 20.
static void test_histogram_of_real_values() {
  static constexpr int COUNTS[][2] = {{0, 995}, {4, 2308}, {12, 1262}, {16, 1295}, {20, 2596}, {28, 2888}, {32, 2802}, {36, 1338}, {40, 2653}, {48, 1567}, {52, 1761}, {56, 3522}, {64, 2982}, {68, 1165}, {72, 2199}, {80, 1110}, {84, 2142}, {88, 961}, {92, 1971}};
  std::vector<uint16_t> raw;
  for (const auto &[offset, count] : COUNTS)
    raw.insert(raw.end(), count, 18204 + offset);
  CHECK(raw.size() <= SENSOR_PIXELS);
  raw.resize(SENSOR_PIXELS, 18104);  // the rest of the frame, below the range
  auto stats = std::make_unique<FrameStats>();
  stats->compute(raw.data());
  for (const bool fahrenheit : {false, true}) {
    Histogram histogram;
    histogram.update(*stats, 18204, 18300, fahrenheit, 480);
    float lowest = 1.0f;
    for (int bar = 2; bar < histogram.count - 2; bar++)
      lowest = std::min(lowest, histogram.heights[bar]);
    printf("real values: %d bars, lowest %.2f\n", histogram.count, lowest);
    CHECK(lowest > 0.6f);
  }
}

static void test_region() {
  std::vector<uint16_t> raw(SENSOR_PIXELS, 1000);
  raw[191 * SENSOR_WIDTH + 255] = 5000;
  raw[190 * SENSOR_WIDTH + 254] = 200;
  const auto corner = region_stats(raw.data(), {254, 190, 2, 2});
  CHECK(corner.min == 200 && corner.max == 5000);
  CHECK_NEAR(corner.average, 1800, 0.01);
  const auto single = region_stats(raw.data(), {255, 191, 1, 1});
  CHECK(single.min == 5000 && single.max == 5000);
}

static void test_palettes() {
  for (int palette = 0; palette < PALETTE_COUNT; palette++) {
    // No jumps between neighbouring colours
    for (int i = 1; i < 256; i++) {
      const uint32_t a = palette_color(static_cast<Palette>(palette), i - 1);
      const uint32_t b = palette_color(static_cast<Palette>(palette), i);
      for (int shift = 0; shift <= 16; shift += 8)
        CHECK(std::abs(static_cast<int>((a >> shift) & 0xFF) - static_cast<int>((b >> shift) & 0xFF)) <= 8);
    }
  }
  CHECK(palette_color(PALETTE_ID_INFERNO, 0) == 0x000004);
  CHECK(palette_color(PALETTE_ID_INFERNO, 255) == 0xFCFFA4);
  CHECK(palette_color(PALETTE_ID_WHITE_HOT, 255) == 0xFFFFFF);
  CHECK(palette_color(PALETTE_ID_BLACK_HOT, 255) == 0);
  CHECK(to_rgb565(0xFF0000) == 0xF800 && to_rgb565(0x00FF00) == 0x07E0 && to_rgb565(0x0000FF) == 0x001F);
}

static void test_colorize() {
  uint16_t lut[256];
  std::vector<uint16_t> out(SENSOR_PIXELS);
  build_preview_lut(lut, PALETTE_ID_WHITE_HOT);
  std::vector<uint8_t> yuyv(SENSOR_PIXELS * 2, 128);
  yuyv[0] = 235;
  yuyv[2] = 16;
  colorize_preview(out.data(), yuyv.data(), lut, false);
  CHECK(out[0] == 0xFFFF && out[1] == 0);
  colorize_preview(out.data(), yuyv.data(), lut, true);
  CHECK(out[255] == 0xFFFF && out[254] == 0);

  for (int i = 0; i < 256; i++)
    lut[i] = i;
  std::vector<uint16_t> raw(SENSOR_PIXELS, 19000);
  raw[0] = 0;
  raw[1] = 0xFFFF;
  raw[2] = 18000;
  raw[3] = 20000;
  colorize_radiometric(out.data(), raw.data(), 18000, 20000, lut, false);
  CHECK(out[0] == 0 && out[1] >= 254 && out[1] <= 255 && out[2] == 0 && out[3] >= 254 && out[3] <= 255);
  CHECK(out[4] >= 126 && out[4] <= 128);
  // Extreme spans stay inside the table
  colorize_radiometric(out.data(), raw.data(), 0, 0xFFFF, lut, false);
  CHECK(*std::max_element(out.begin(), out.end()) <= 255);
  colorize_radiometric(out.data(), raw.data(), 500, 500, lut, false);
  CHECK(*std::max_element(out.begin(), out.end()) <= 255);
}

/// What the hardware scaler does, by nearest neighbour.
static void scale(const std::vector<uint16_t> &in, View &view) {
  for (int y = 0; y < view.height; y++) {
    for (int x = 0; x < view.width; x++) {
      const int rx = x * 16 / view.scale16, ry = y * 16 / view.scale16;
      int sx = rx, sy = ry;
      if (view.rotation == 90) {
        sx = ry;
        sy = SENSOR_HEIGHT - 1 - rx;
      } else if (view.rotation == 180) {
        sx = SENSOR_WIDTH - 1 - rx;
        sy = SENSOR_HEIGHT - 1 - ry;
      } else if (view.rotation == 270) {
        sx = SENSOR_WIDTH - 1 - ry;
        sy = rx;
      }
      view.pixels[y * view.width + x] = in[sy * SENSOR_WIDTH + sx];
    }
  }
}

static void test_locate() {
  uint16_t lut[256];
  for (int i = 0; i < 256; i++)
    lut[i] = i;
  for (const int scale16 : {16, 28, 32, 40, 64}) {
    for (const int rotation : {0, 90, 180, 270}) {
      for (const bool mirror : {false, true}) {
        const bool swap = rotation == 90 || rotation == 270;
        const int w = SENSOR_WIDTH * scale16 / 16, h = SENSOR_HEIGHT * scale16 / 16;
        std::vector<uint16_t> pixels(w * h), colored(SENSOR_PIXELS);
        View view{pixels.data(), swap ? h : w, swap ? w : h, scale16, rotation, mirror};
        for (const int index : {0, 255, 191 * 256, 191 * 256 + 255, 60 * 256 + 180}) {
          std::vector<uint16_t> raw(SENSOR_PIXELS, 100);
          raw[index] = 1000;
          colorize_radiometric(colored.data(), raw.data(), 100, 1000, lut, mirror);
          scale(colored, view);
          int x, y;
          view.locate(index, x, y);
          CHECK(x >= 0 && x < view.width && y >= 0 && y < view.height);
          CHECK(view.pixels[y * view.width + x] >= 254);
        }
      }
    }
  }
}

static void test_overlay_bounds() {
  // Guard rows around the picture catch any write outside it
  const int w = 480, h = 360, guard = 8;
  std::vector<uint16_t> memory(w * (h + 2 * guard), 0x1234);
  View view{memory.data() + w * guard, w, h, 30, 0, false};
  for (const int x : {0, 1, 240, 478, 479}) {
    for (const int y : {0, 1, 180, 358, 359}) {
      draw_marker(view, x, y, COLOR_RED, 4);
      draw_crosshair(view, x, y, 4);
      draw_label(view, x, y, -273.1f, true, 4);
      draw_label(view, x, y, 750.9f, false, 4);
    }
  }
  uint16_t lut[256];
  build_linear_lut(lut, PALETTE_ID_IRONBOW);
  Histogram histogram;
  auto stats = std::make_unique<FrameStats>();
  stats->compute(scene(20.0f, 60.0f, 2).data());
  for (const float high : {20.0f, 20.5f, 33.3f, 750.9f}) {
    for (const bool fahrenheit : {false, true}) {
      histogram.update(*stats, celsius_to_raw(-12.3f), celsius_to_raw(high), fahrenheit, w);
      std::fill_n(histogram.heights, histogram.count, 2.0f);
      for (const int size : {1, 4}) {
        draw_histogram(view, histogram, lut, -12.3f, high, fahrenheit, size);
        draw_histogram(view, histogram, nullptr, 20.0f, high, fahrenheit, size);
        draw_histogram(view, histogram, lut, -12.3f, high, !fahrenheit, size);
      }
    }
  }
  CHECK(std::all_of(memory.begin(), memory.begin() + w * guard, [](uint16_t v) { return v == 0x1234; }));
  CHECK(std::all_of(memory.end() - w * guard, memory.end(), [](uint16_t v) { return v == 0x1234; }));
}

/// A synthetic picture to look at, as PPM.
static void write_sample(const char *path, Palette palette, int rotation, bool fahrenheit) {
  const auto raw = scene(21.0f, 63.0f, 3);
  auto stats = std::make_unique<FrameStats>();
  stats->compute(raw.data());
  uint16_t lut[256];
  build_linear_lut(lut, palette);
  std::vector<uint16_t> colored(SENSOR_PIXELS);
  colorize_radiometric(colored.data(), raw.data(), stats->percentile(0.5f), stats->percentile(99.5f), lut, false);
  const bool swap = rotation % 180 != 0;
  const int scale16 = 32, w = 512, h = 384;
  const int strip_height = ((swap ? w : h) + 55) / 56 * 8;
  std::vector<uint16_t> pixels(w * h + (swap ? h : w) * strip_height);
  View view{pixels.data(), swap ? h : w, swap ? w : h, scale16, rotation, false};
  scale(colored, view);
  const int size = scale16 / 16, center = 96 * 256 + 128;
  Histogram histogram;
  for (int i = 0; i < 100; i++)
    histogram.update(*stats, stats->percentile(0.5f), stats->percentile(99.5f), fahrenheit, view.width);
  View strip = view;
  strip.pixels += view.width * view.height;
  strip.height = strip_height;
  draw_histogram(strip, histogram, lut, raw_to_celsius(stats->percentile(0.5f)),
                 raw_to_celsius(stats->percentile(99.5f)), fahrenheit, size);
  int x, y;
  view.locate(stats->min_index, x, y);
  draw_marker(view, x, y, COLOR_BLUE, size);
  draw_label(view, x, y, raw_to_celsius(stats->min), false, size);
  view.locate(stats->max_index, x, y);
  draw_marker(view, x, y, COLOR_RED, size);
  draw_label(view, x, y, raw_to_celsius(stats->max), false, size);
  view.locate(center, x, y);
  draw_crosshair(view, x, y, size);
  draw_label(view, x, y, raw_to_celsius(raw[center]), false, size);
  std::ofstream file(path, std::ios::binary);
  file << "P6 " << view.width << " " << view.height + strip_height << " 255\n";
  for (const uint16_t p : pixels) {
    const char rgb[3] = {static_cast<char>((p >> 8) & 0xF8), static_cast<char>((p >> 3) & 0xFC), static_cast<char>(p << 3)};
    file.write(rgb, 3);
  }
}

int main(int argc, char **argv) {
  test_conversion();
  test_stats();
  test_histogram();
  test_histogram_of_real_values();
  test_region();
  test_palettes();
  test_colorize();
  test_locate();
  test_overlay_bounds();
  if (argc > 1) {
    write_sample((std::string(argv[1]) + "/ironbow.ppm").c_str(), PALETTE_ID_IRONBOW, 0, true);
    write_sample((std::string(argv[1]) + "/rainbow90.ppm").c_str(), PALETTE_ID_RAINBOW, 90, false);
  }
  printf(failures == 0 ? "all tests passed\n" : "%d checks failed\n", failures);
  return failures != 0;
}

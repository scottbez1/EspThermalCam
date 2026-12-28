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
  CHECK(std::all_of(memory.begin(), memory.begin() + w * guard, [](uint16_t v) { return v == 0x1234; }));
  CHECK(std::all_of(memory.end() - w * guard, memory.end(), [](uint16_t v) { return v == 0x1234; }));
}

/// A synthetic picture to look at, as PPM.
static void write_sample(const char *path, Palette palette, int rotation) {
  const auto raw = scene(21.0f, 63.0f, 3);
  auto stats = std::make_unique<FrameStats>();
  stats->compute(raw.data());
  uint16_t lut[256];
  build_linear_lut(lut, palette);
  std::vector<uint16_t> colored(SENSOR_PIXELS);
  colorize_radiometric(colored.data(), raw.data(), stats->percentile(0.5f), stats->percentile(99.5f), lut, false);
  const bool swap = rotation % 180 != 0;
  const int scale16 = 32, w = 512, h = 384;
  std::vector<uint16_t> pixels(w * h);
  View view{pixels.data(), swap ? h : w, swap ? w : h, scale16, rotation, false};
  scale(colored, view);
  const int size = scale16 / 16, center = 96 * 256 + 128;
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
  file << "P6 " << view.width << " " << view.height << " 255\n";
  for (const uint16_t p : pixels) {
    const char rgb[3] = {static_cast<char>((p >> 8) & 0xF8), static_cast<char>((p >> 3) & 0xFC), static_cast<char>(p << 3)};
    file.write(rgb, 3);
  }
}

int main(int argc, char **argv) {
  test_conversion();
  test_stats();
  test_region();
  test_palettes();
  test_colorize();
  test_locate();
  test_overlay_bounds();
  if (argc > 1) {
    write_sample((std::string(argv[1]) + "/ironbow.ppm").c_str(), PALETTE_ID_IRONBOW, 0);
    write_sample((std::string(argv[1]) + "/rainbow90.ppm").c_str(), PALETTE_ID_RAINBOW, 90);
  }
  printf(failures == 0 ? "all tests passed\n" : "%d checks failed\n", failures);
  return failures != 0;
}

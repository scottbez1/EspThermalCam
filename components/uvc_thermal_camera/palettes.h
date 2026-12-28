#pragma once

#include <cstdint>

namespace esphome::uvc_thermal_camera {

// Order must match PALETTES in __init__.py
enum Palette : uint8_t {
  PALETTE_ID_IRONBOW = 0,
  PALETTE_ID_INFERNO,
  PALETTE_ID_MAGMA,
  PALETTE_ID_PLASMA,
  PALETTE_ID_VIRIDIS,
  PALETTE_ID_JET,
  PALETTE_ID_HOT,
  PALETTE_ID_RAINBOW,
  PALETTE_ID_WHITE_HOT,
  PALETTE_ID_BLACK_HOT,
  PALETTE_COUNT,
};

/// Evenly spaced 0xRRGGBB stops, cold to hot; palette_color() interpolates between them.
static constexpr int PALETTE_STOPS = 17;

inline constexpr uint32_t PALETTE_IRONBOW[PALETTE_STOPS] = {
    0x000008, 0x12003C, 0x2A0068, 0x480084, 0x680092, 0x880098, 0xA40894, 0xBC1E84, 0xD0386A,
    0xE0524A, 0xEC6C2C, 0xF48614, 0xFAA208, 0xFEBE14, 0xFFD840, 0xFFEC88, 0xFFFFF0,
};
// Sampled from the matplotlib colormaps of the same names
inline constexpr uint32_t PALETTE_INFERNO[PALETTE_STOPS] = {
    0x000004, 0x0B0724, 0x210C4A, 0x3D0965, 0x57106E, 0x71196E, 0x8A226A, 0xA32C61, 0xBC3754,
    0xD24644, 0xE45A31, 0xF1731D, 0xF98E09, 0xFCAC11, 0xF9CB35, 0xF2EA69, 0xFCFFA4,
};
inline constexpr uint32_t PALETTE_MAGMA[PALETTE_STOPS] = {
    0x000004, 0x0A0822, 0x1D1147, 0x36106B, 0x51127C, 0x6A1C81, 0x832681, 0x9C2E7F, 0xB73779,
    0xD0416F, 0xE75263, 0xF56B5C, 0xFC8961, 0xFEA772, 0xFEC488, 0xFDE2A3, 0xFCFDBF,
};
inline constexpr uint32_t PALETTE_PLASMA[PALETTE_STOPS] = {
    0x0D0887, 0x310597, 0x4C02A1, 0x6600A7, 0x7E03A8, 0x9511A1, 0xAA2395, 0xBC3587, 0xCC4778,
    0xDA5A6A, 0xE66C5C, 0xF0804E, 0xF89540, 0xFDAC33, 0xFDC527, 0xF8DF25, 0xF0F921,
};
inline constexpr uint32_t PALETTE_VIRIDIS[PALETTE_STOPS] = {
    0x440154, 0x48186A, 0x472D7B, 0x424086, 0x3B528B, 0x33638D, 0x2C728E, 0x26828E, 0x21918C,
    0x1FA088, 0x28AE80, 0x3FBC73, 0x5EC962, 0x84D44B, 0xADDC30, 0xD8E219, 0xFDE725,
};
inline constexpr uint32_t PALETTE_JET[PALETTE_STOPS] = {
    0x000080, 0x0000C8, 0x0000FF, 0x0040FF, 0x0080FF, 0x00C0FF, 0x16FFE1, 0x49FFAD, 0x7DFF7A,
    0xB1FF46, 0xE4FF13, 0xFFD000, 0xFF9400, 0xFF5900, 0xFF1E00, 0xC40000, 0x800000,
};
inline constexpr uint32_t PALETTE_HOT[PALETTE_STOPS] = {
    0x0B0000, 0x350000, 0x5F0000, 0x890000, 0xB30000, 0xDD0000, 0xFF0800, 0xFF3200, 0xFF5C00,
    0xFF8600, 0xFFB000, 0xFFDA00, 0xFFFF07, 0xFFFF46, 0xFFFF85, 0xFFFFC4, 0xFFFFFF,
};
inline constexpr uint32_t PALETTE_RAINBOW[PALETTE_STOPS] = {
    0x8000FF, 0x6032FE, 0x4062FA, 0x208EF4, 0x00B5EB, 0x20D5E1, 0x40ECD4, 0x60FAC5, 0x80FFB4,
    0xA0FAA1, 0xC0EB8D, 0xE0D377, 0xFFB360, 0xFF8C49, 0xFF5F30, 0xFF2F18, 0xFF0000,
};

/// Colour of @p index (0 cold, 255 hot) as 0xRRGGBB.
inline uint32_t palette_color(Palette palette, uint8_t index) {
  const uint32_t *stops;
  switch (palette) {
    case PALETTE_ID_INFERNO:
      stops = PALETTE_INFERNO;
      break;
    case PALETTE_ID_MAGMA:
      stops = PALETTE_MAGMA;
      break;
    case PALETTE_ID_PLASMA:
      stops = PALETTE_PLASMA;
      break;
    case PALETTE_ID_VIRIDIS:
      stops = PALETTE_VIRIDIS;
      break;
    case PALETTE_ID_JET:
      stops = PALETTE_JET;
      break;
    case PALETTE_ID_HOT:
      stops = PALETTE_HOT;
      break;
    case PALETTE_ID_RAINBOW:
      stops = PALETTE_RAINBOW;
      break;
    case PALETTE_ID_WHITE_HOT:
      return index * 0x010101U;
    case PALETTE_ID_BLACK_HOT:
      return (255U - index) * 0x010101U;
    default:
      stops = PALETTE_IRONBOW;
      break;
  }
  const uint32_t position = index * (PALETTE_STOPS - 1U);
  const uint32_t stop = position / 255U, fraction = position % 255U;
  if (fraction == 0)
    return stops[stop];
  uint32_t color = 0;
  for (int shift = 0; shift <= 16; shift += 8) {
    const uint32_t a = (stops[stop] >> shift) & 0xFF, b = (stops[stop + 1] >> shift) & 0xFF;
    color |= ((a * (255U - fraction) + b * fraction + 127U) / 255U) << shift;
  }
  return color;
}

inline uint16_t to_rgb565(uint32_t rgb) {
  return ((rgb >> 8) & 0xF800) | ((rgb >> 5) & 0x07E0) | ((rgb >> 3) & 0x001F);
}

}  // namespace esphome::uvc_thermal_camera

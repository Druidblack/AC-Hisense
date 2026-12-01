#pragma once

#include <cstdint>

namespace esphome {
namespace ac_hi {

// Swing8 mapping for the QH35XV0AG: raw 0x0E is a fixed upper position,
// while SWEEP is encoded as 0. Top retains the existing 0x0C control.
// 0x0E is a receive-only alias, canonicalized to 0x0C for writes.
constexpr uint8_t VERTICAL_SWING_CODE = 0x00;

inline const char *vertical_vane_option(uint8_t code) {
  switch (code) {
    case VERTICAL_SWING_CODE: return "Vertical Swing";
    case 0x04: return "Bottom";
    case 0x06: return "Mid-Bottom";
    case 0x08: return "Middle";
    case 0x0A: return "Mid-Top";
    case 0x0C:
    case 0x0E: return "Top";
    default: return nullptr;
  }
}

constexpr bool vertical_vane_is_swing(uint8_t code) {
  return code == VERTICAL_SWING_CODE;
}

constexpr uint8_t canonical_vertical_vane(uint8_t code) {
  return code == 0x0E ? 0x0C : code;
}

constexpr uint8_t encode_vertical_vane(uint8_t code) {
  return static_cast<uint8_t>(canonical_vertical_vane(code) + 1);
}

// Stock t_purify status field: byte 36 bit 7. The write field remains
// byte 34, bit 6 as the change marker and bit 7 as the requested value.
constexpr bool decode_purify(uint8_t status_byte36) {
  return (status_byte36 & 0x80) != 0;
}

constexpr uint8_t encode_purify(bool enabled) {
  return enabled ? 0xC0 : 0x40;
}

}  // namespace ac_hi
}  // namespace esphome

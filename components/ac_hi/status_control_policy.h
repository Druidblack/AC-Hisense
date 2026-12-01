#pragma once
#include <cstdint>

namespace esphome {
namespace ac_hi {

// RX[66] bit 7 is not sufficient evidence: normal 26 C OFF status can
// contain it. Only a powered HEAT state with a primary or setpoint marker
// is accepted as active frost protection.
constexpr bool decode_heat8(bool power, bool heat_mode, bool primary, int16_t target_c) {
  return power && heat_mode && (primary || target_c == 8);
}

// Allow a slow indoor unit to apply a command. No automatic re-send:
// repeated action writes can interfere with other presets or IR commands.
struct AuxiliaryConfirmation {
  bool pending{false};
  uint8_t target{0};
  uint8_t mismatches{0};
  uint32_t sent_at{0};
  static constexpr uint32_t WINDOW_MS = 8000;
  enum Result { NONE, WAIT, CONFIRMED, REJECTED };
  void start(uint8_t value, uint32_t now) {
    pending = true; target = value; mismatches = 0; sent_at = now;
  }
  Result observe(uint8_t value, uint32_t now) {
    if (!pending) return NONE;
    if (value == target) { pending = false; return CONFIRMED; }
    ++mismatches;
    if (mismatches >= 3 || now - sent_at >= WINDOW_MS) {
      pending = false; return REJECTED;
    }
    return WAIT;
  }
  bool expire(uint32_t now) {
    if (!pending || now - sent_at < WINDOW_MS) return false;
    pending = false; return true;
  }
};

}  // namespace ac_hi
}  // namespace esphome

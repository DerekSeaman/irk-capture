#pragma once
// The BLE advertising profiles and their names. The names are the options of
// the Home Assistant select (select.py reads them from here) and the values in
// the wizard's JSON, which wizard_page.html compares, so they are part of the
// external contract. Free of ESPHome and ESP-IDF includes so CI can test it.

#include <cstdint>
#include <string>

namespace esphome {
namespace irk_capture {

enum class BLEProfile : uint8_t {
  HEART_SENSOR = 0,  // Heart Rate Sensor
  KEYBOARD = 1,      // Logitech K380 Keyboard
};

static constexpr char HEART_SENSOR_PROFILE_NAME[] = "Heart Sensor";
static constexpr char KEYBOARD_PROFILE_NAME[] = "Keyboard";

inline const char* ble_profile_name(BLEProfile profile) {
  return profile == BLEProfile::KEYBOARD ? KEYBOARD_PROFILE_NAME : HEART_SENSOR_PROFILE_NAME;
}

// Leaves `profile` alone and returns false for any other text, rather than
// defaulting: a wrong profile switch triggers a reboot and loses the session.
inline bool parse_ble_profile(const std::string& name, BLEProfile& profile) {
  for (const BLEProfile candidate : { BLEProfile::HEART_SENSOR, BLEProfile::KEYBOARD }) {
    if (name == ble_profile_name(candidate)) {
      profile = candidate;
      return true;
    }
  }
  return false;
}

}  // namespace irk_capture
}  // namespace esphome

# Release Notes v1.8.0

IRK Capture v1.8.0 adds a Wi-Fi channel sensor and keeps the wizard password out of `esphome config` output on ESPHome 2026.12. There are no new Status values, and the wizard API is unchanged.

## What's new for you

- **Wi-Fi Channel sensor.** The base package now includes a diagnostic **Wi-Fi Channel** sensor. It updates when the ESP32 connects or roams to an access point, and every 60 seconds.
- **Wizard password stays hidden.** ESPHome 2026.12 no longer hides values by key name, so a wizard password written inline in YAML was printed in clear text by `esphome config`. The wizard now marks the password as sensitive, and the value is masked in that output. Keeping the password in `secrets.yaml` with `!secret` is still the better option.

### Behind the scenes

- The Wi-Fi Channel sensor is a template sensor. ESPHome 2026.12 adds a built-in channel option for Wi-Fi sensors, which this release doesn't use.
- The shipped packages are build-tested on ESP-IDF 5.5.6 and 6.1.1 for ESP32, ESP32-C3, ESP32-C5, ESP32-C6 and ESP32-S3.

## Wizard API

No changes. Request and reply formats are the same as in the previous release.

## Upgrading

- **ESPHome 2026.12 or newer is required.** Tested with 2026.12.1.
- **ESP-IDF 6.x is the preferred framework.** Tested with 6.1.1. ESP-IDF 5.x still builds.
- **Home Assistant 2026.9.0 or newer** should be installed before you update the device to ESPHome 2026.12. An older Home Assistant removes and recreates the device's entities when the device updates.
- **Remove any other "Wi-Fi Channel" sensor.** Entity names must be unique. If your device YAML or another package defines its own "Wi-Fi Channel" sensor, such as an older Seeed XIAO ESP32 IRK add-on, delete it before you build.
- **Rebuild as usual.** Devices that track `main` pick up this version on their next build.

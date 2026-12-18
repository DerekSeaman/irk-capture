# Release Notes v1.8.1

IRK Capture v1.8.1 switches the Wi-Fi Channel sensor to ESPHome's built-in channel sensor. There are no new Status values, and the wizard API is unchanged.

## What's new for you

- **Wi-Fi Channel uses the built-in sensor.** The base package now uses ESPHome 2026.12's `wifi_info` channel sensor instead of a custom template sensor. The entity name is still **Wi-Fi Channel**, and it is still diagnostic.
- **Wi-Fi Channel updates on connect and roam.** It no longer updates every 60 seconds. It updates when the ESP32 connects to an access point or roams to another one.

### Behind the scenes

- The base package no longer refreshes the channel sensor from `on_connect`, because the built-in sensor updates itself.

## Wizard API

No changes. Request and reply formats are the same as in the previous release.

## Upgrading

- **ESPHome 2026.12 or newer is required.** Tested with 2026.12.1.
- **ESP-IDF 6.x is the preferred framework.** Tested with 6.1.1. ESP-IDF 5.x still builds.
- **Home Assistant 2026.9.0 or newer** should be installed before you update the device to ESPHome 2026.12. An older Home Assistant removes and recreates the device's entities when the device updates.
- **Remove any other "Wi-Fi Channel" sensor.** Entity names must be unique. If your device YAML or another package defines its own "Wi-Fi Channel" sensor, such as an older Seeed XIAO ESP32 IRK add-on, delete it before you build.
- **Rebuild as usual.** Devices that track `main` pick up this version on their next build.

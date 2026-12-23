# Release Notes v1.8.2

IRK Capture v1.8.2 fixes label, advertising and Bluetooth recovery problems, and makes the firmware smaller on the ESP32-C3 and ESP32-S3. There are no new Status values, and the wizard API has one optional addition.

## What's new for you

- **Express Capture labels save as you type.** A label is saved shortly after you stop typing, or when you press Enter. Before, a phone that paired while you were still in the field was recorded without its label, and the next device got it instead. The box now also clears once a capture has used the label, even if your cursor is still in it. A label that reaches the ESP32 only after a capture has finished, or after a restart, is refused instead of going to the next device. The page tells you, and you can still choose to use it.
- **Curly apostrophes are kept in labels.** Phone keyboards often type a curly apostrophe, as in "Derek’s iPhone". It is now stored as a plain one instead of being dropped.
- **Advertising stays off when you turn it off.** On every supported chip except the original ESP32, the Bluetooth stack could restart advertising by itself after a connection failed to establish. That is now disabled.
- **Recovery works when Bluetooth never starts.** Status now shows `failed` after 30 seconds, and the ESP32 restarts after 5 minutes if nothing has been captured. Before, repeated Bluetooth resets kept restarting both timers.
- **A failed rename keeps the old name.** If the ESP32 can't switch to a new **BLE Device Name**, Home Assistant and the wizard go back to the name it is still advertising. Before, they showed the new one. If Bluetooth restarts partway through, the rename still goes through and is no longer reported as failed.
- **The wizard says when a reboot wasn't sent.** If the ESP32 doesn't respond when you press **Reboot ESP32** or change the device type, the page now says the request was not sent. The message clears once the ESP32 is back. Before, it only said that a request timed out.
- **Smaller firmware.** Unused Bluetooth features are left out, which saves about 30 KB of flash and 8 KB of RAM on an ESP32-C3, and about 25 KB and 7 KB on an ESP32-S3.

### Behind the scenes

- The base package and the component now both ask for an ESPHome update if yours is older than 2026.12, instead of failing with an unclear error.
- CI checks the IRK verification math against published test vectors, and also runs weekly to catch breaking ESPHome releases.

## Wizard API

Existing requests work as before. There is one optional addition:

- `GET /api/status` returns `label_slot`, a number that changes with every new capture, re-pairing or restart. Send it back as a quoted `label_slot` with `POST /api/label`, and the device replies `409` instead of storing the label if it has changed.

## Upgrading

- **Replace the old README example key and password.** Earlier README examples contained a working API encryption key and a fallback hotspot password that anyone can read. If your device YAML still has the key starting with `UkVQTEFD` or the password `CHANGE_ME_AP_PASSWORD`, replace each one you still use. The examples now read them from your secrets. To replace a published key:
  1. Generate a new key for each affected device, for example with `openssl rand -base64 32`, and put it in your secrets.
  2. Clean the build files and install **over USB** once. A wireless install fails, because the device still expects the old key. Don't use ESPHome's `old_key` option here: it would send firmware containing the new key over a connection protected only by the published one.
  3. When Home Assistant asks for it, enter the new key, and check that the device reconnects.

  To replace only the hotspot password, set a strong new one and install as usual. If your key was already private, keep it. You can move it into your secrets unchanged, and wireless installs keep working.
- **ESPHome 2026.12 or newer is required.** This now also applies if you use the component without the base package.
- **ESP-IDF 6.x is the preferred framework.** ESP-IDF 5.x still builds.
- **Home Assistant 2026.9.0 or newer** should be installed before you update the device to ESPHome 2026.12. An older Home Assistant removes and recreates the device's entities when the device updates.
- **Do a clean build.** In ESPHome Device Builder, choose **Clean Build Files**, then **Install**. Devices that track `main` pick up this version on that build.
- **Custom lambdas:** `get_next_capture_label()`, `get_bond_clear_result()` and `build_history_json()` were removed. If your YAML calls one, use the `next_capture_label`, `bond_clear` or `history_json` field of `get_session_state()` instead. `begin_capture()` was removed too; call `arm_capture()` and then `start_advertising()`. The wizard's `set_profile()` now takes `esphome::irk_capture::BLEProfile::KEYBOARD` or `HEART_SENSOR` instead of `true` or `false`, and `irk_wizard::parse_profile_name()` was replaced by `irk_capture::parse_ble_profile()`.

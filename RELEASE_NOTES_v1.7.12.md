# Release Notes v1.7.12

IRK Capture v1.7.12 makes wizard runs, Clear Pairings and Bluetooth recovery more reliable. There are no new entities, options or Status values.

## What's new for you

- **Each wizard run starts clean.** Pressing **Next: Start Pairing** now disconnects any device still connected from before and drops its unfinished capture. It can no longer take the label you typed for the next device or turn advertising off. The previous run's "Failed" or "No IRK" status no longer shows briefly either.
- **Backing out of a pairing no longer affects later runs.** If you press Back, Stop or Exit before a capture is accepted, the ESP32 discards the unfinished pairing, and that device's key won't be captured in a later run unless you pair it again. Choose **Forget This Device** on the device before you pair it again. A capture the ESP32 had already accepted is kept, along with its history row and its Home Assistant event.
- **Clear Pairings stays cleared.** A pairing finished before the clear, or while it was being carried out, could put its row back in the history afterwards. That no longer happens. The wizard also waits for the result before it lets you start pairing.
- **Pairing a device again can rename it.** If you enter a label and then deliberately re-pair a device that is already in the history, or its key has changed, the new label replaces the old one. With no label entered, the old one stays. A background reconnect never uses up the label.
- **Late captures still reach Home Assistant.** If a capture finishes after a newer device's result, its `esphome.irk_captured` event is now sent, while the sensors keep showing the newer device. Use the values in the event, not the sensors, in your automations.
- **Quick reconnects no longer lose a capture.** A device that disconnected and came straight back while its key was still being read could be unpaired without being captured.
- **A pairing whose key couldn't be read now shows "Failed".** Before, Status could go back to normal with no sign that the capture hadn't worked. A device that pairs but doesn't provide an IRK still shows "No IRK".
- **The wizard's web server no longer gives up.** If it couldn't start within about 10 seconds of the network coming up, the wizard stayed unavailable until you restarted the ESP32. It now keeps trying once a minute.

### Behind the scenes

- A leftover Bluetooth connection that blocks new pairings is now retried and, if it still won't close, cleared by rebooting the ESP32. As with any reboot, this clears the session history and stored pairings.
- The ESP32 no longer reboots over a timed-out connection that has already closed.
- If Bluetooth doesn't start and nothing has been captured, the recovery reboot now comes after five minutes instead of about five and a half.
- Renaming the ESP32 while a device is connected no longer risks a memory error. The ESP32 now disconnects that device before it applies the new name.
- Advertising pauses for five seconds after any pairing that gives no IRK, including one found only after the device disconnects.
- An IRK sensor showing "Failed: IRK not used" is updated when a device captured earlier reconnects, even after the status has cleared.
- The shipped packages are now also build-tested with ESPHome 2026.9.0, the oldest supported version.

### Wizard API

For scripts that call the wizard's HTTP API. Request and reply formats are unchanged.

- **`POST /api/advertising` now always ends the wizard's run.** Sending `on: true` changes a `pending` or `ready` `capture_start` to `cancelled`, as `on: false` already did. To start a run, use `/api/capture/start`, and don't send `/api/advertising` while you wait for its result.
- **Repeating a stop is safe.** Sending `/api/capture/stop` again with the `operation_id` and `boot_id` of a run that is already cancelled still replies `"stopped":true`, but no longer turns off advertising that was turned back on since. A stop sent as `{}` still stops whatever is running.

## Upgrading

- **No YAML changes are needed.**
- **ESPHome 2026.9.0 or newer** is still required. Tested with 2026.11.2 on ESP-IDF 5.5.6 and 6.1.1.
- **Rebuild as usual.** Devices that track `main` pick up this version on their next build.

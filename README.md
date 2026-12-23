# IRK Capture for ESPHome

![Linting Status](https://github.com/DerekSeaman/irk-capture/actions/workflows/lint.yml/badge.svg) [![Buy Me a Coffee](https://img.shields.io/badge/Buy%20Me%20a%20Coffee-donate-yellow?logo=buy-me-a-coffee&logoColor=white)](https://buymeacoffee.com/vdereks)

This ESPHome package turns an ESP32 into a tool for capturing the Bluetooth Identity Resolving Keys (IRKs) of Apple and Android devices. Once you add a captured IRK to Home Assistant's [Private BLE Device](https://www.home-assistant.io/integrations/private_ble_device/) integration, Home Assistant can recognize that device even as its Bluetooth address changes. I pair it with the [Bermuda BLE Trilateration](https://github.com/agittins/bermuda?tab=readme-ov-file) integration for reliable room-level presence detection.

You can capture IRKs through two interfaces: the ESP32's ESPHome device page in Home Assistant, or an optional standalone web wizard served by the ESP32. The wizard guides you through the capture process in your browser without needing Home Assistant. See [Optional: The Capture Wizard Package](#optional-the-capture-wizard-package) later in this README for setup instructions.

Each capture also fires an `esphome.irk_captured` event in Home Assistant with the IRK, the device's BLE MAC, and the result of the IRK check. You can use it to trigger automations, such as a notification, or to publish new IRKs to MQTT for other systems. See [Optional: Home Assistant Events and MQTT Publishing](#optional-home-assistant-events-and-mqtt-publishing).

This ESPHome IRK capture package is only designed to capture IRKs and can NOT pull double duty as a Bluetooth proxy. You can either flash this to a spare ESP32 device and keep it in a sock drawer when not being used, or temporarily flash this package to an ESP32 then flash back to your generic Bluetooth proxy ESPHome configuration. IRKs are generally permanent and do not change over time.

## What is a BLE IRK and Why Is It Needed?

Modern Apple and Android devices use **BLE privacy features** that randomize their MAC addresses periodically to prevent tracking. This creates a problem for ESPHome Bluetooth Proxy tracking in Home Assistant - your device appears as a different device every time its MAC address changes. This can happen as often as every 15 minutes.

The **Identity Resolving Key (IRK)** is a cryptographic key exchanged during BLE pairing that allows authorized devices to resolve these random MAC addresses back to the original device. By capturing a device's IRK, you can reliably track it for presence detection even as it randomizes its MAC address.

Capturing IRKs from devices can be very tricky, as the Bluetooth stack can vary widely among OS versions and device vendors. Some devices may not play well with this package, or need pairing code tweaks to successfully capture the IRK. I have added a lot of debugging code which could help your favorite vibe coding LLM read the debug logs and provide suggested code changes.

## Track Who's in Each Room with ESPHome + Bermuda BLE

For a complete guide for room-level presence detection using Bermuda BLE Trilateration with Home Assistant, check out my post: [Track Who's in Each Room with ESPHome + Bermuda BLE](https://www.derekseaman.com/2025/12/home-assistant-track-whos-in-each-room-with-esphome-bermuda-ble.html)

## BLE Identity

The ESP32's BLE identity is the name and MAC address your phone or watch sees when it looks for devices to pair with. After every boot, the ESP32 advertises under the default name for the selected profile:

| Profile | Default name |
| :--- | :--- |
| Heart Sensor | `IRK Capture` |
| Keyboard | `Logitech K380` |

The MAC address is a **random static address** that is regenerated each time the ESP32 boots. The current address is shown in the **ESP32 BLE MAC** sensor.

**Refresh BLE Identity.** Pressing this button gives the ESP32 a new MAC address and a matching new name, without a reboot. The name shows the active profile, followed by the last four characters of the new MAC address:

| Profile | Name after a refresh |
| :--- | :--- |
| Heart Sensor | `IRK HR 7F3A` |
| Keyboard | `IRK KB 7F3A` |

The name changes along with the address because devices may hide an accessory whose name they've already seen, even on a new MAC address. If the ESP32 doesn't show up on your phone or watch, turn Bluetooth off and back on there. Because the suffix matches the end of ESP32 BLE MAC, you can tell which entry on your phone is the current one.

**Custom names.** You can also change the advertising name yourself, in either profile. Type a new name into **BLE Device Name** and press Enter, and the ESP32 switches to it with a new MAC address, as a refresh does. It advertises the new name only while **BLE Advertising** is on, so turn the switch on when you're ready to pair. Custom names are limited to 12 characters; letters, numbers, spaces, `-` and `_` are kept and anything else is removed. In Keyboard mode, you can also enter the exact default `Logitech K380` to restore it. Saving the current name leaves an active pairing connected.

**After a reboot**, whether from Restart Device, a power cycle, or changing the BLE profile, the ESP32 goes back to the default name for its profile and a new random MAC address. A refreshed or custom name only lasts until then.

If your phone or watch has paired with the ESP32 before, **forget the pairing** on it before pairing again.

## What This Package Does

This IRK capture component turns your ESP32 into a BLE peripheral that can emulate different device types to capture IRKs from various platforms. It supports two BLE profiles:

- **Heart Sensor Profile** (for Apple devices, Android watches, GrapheneOS): Advertises as a heart rate monitor, which Apple devices and many Android watches can discover (may need third party Android watch app)
- **Keyboard Profile** (for Android phones): Advertises as a "Logitech K380" keyboard by default, which bypasses Samsung's aggressive BLE filtering on Galaxy phones

When your Apple or Android device pairs with the ESP32:

1. The ESP32 presents itself as the selected BLE device type (heart rate sensor or keyboard)
2. Your device initiates a secure pairing process
3. During pairing, the device shares its IRK with the ESP32
4. The IRK is captured and exposed as a Home Assistant text sensor
5. The ESP32 checks the IRK and reports the result in the **IRK Check** sensor
6. You can then use this IRK with the Private BLE Device integration for presence tracking

**IRK check.** Phones and watches that use BLE privacy connect from a private address generated from their IRK. After each capture, the ESP32 confirms that the captured IRK generates the address the device connected from. **IRK Check** shows `verified` when it does, which proves the key is correct. `unverified` means the key could not be checked against the address the device connected from, usually because that address is not one an IRK generates; the key is usually still correct. `mismatch` means you should capture the device again. See [Checking a captured IRK](#checking-a-captured-irk) for details.

![ESPHome IRK Capture device page in Home Assistant, with the IRK and IRK Check sensors highlighted](docs/screenshot-1.jpg)

## Requirements

- **ESP32 board** with Bluetooth and Wi-Fi support (any variant: ESP32, ESP32-C3, ESP32-C6, ESP32-S3, etc.)
- **ESP-IDF framework**, 6.x preferred (tested with 6.1.1); 5.x still supported (required - this component does NOT support Arduino framework)
- **ESPHome** 2026.12 or newer (required) - Tested with 2026.12.2.
- **Home Assistant** (optional, but recommended for using the captured IRK with Private BLE Device integration). Before you build with ESPHome 2026.12 or newer, update Home Assistant to 2026.9.0 or newer; an older version removes and recreates all of the device's entities
- **ESPHome Device Builder** (optional, but makes managing ESPHome devices in Home Assistant easier)

## Installation Instructions

I’ve written a detailed blog post that covers the installation and usage of ESPHome Device Builder. It shows you how to build a device profile for your ESP32 and capture your device IRKs. You can find it here:
[How-To: Using my ESPHome Bluetooth IRK Capture Package](https://www.derekseaman.com/2026/01/how-to-using-my-bluetooth-irk-capture-package.html)

The super abbreviated installation instructions are as follows:

- Build a new ESPHome device specific to your ESP32 board
- Add the shown **packages:** section at the bottom
- Connect your ESP32 device and flash it

ESPHome Device Builder pulls the package and component from the `main` branch, so clean builds always get the latest version.

![Device YAML Configuration](docs/YAML-screenshot.jpg)

Here's the same thing as plain, copyable YAML — a generic ESPHome Device Builder device with the **packages:** section added at the bottom. It reads its passwords from your ESPHome Builder Secrets registry, and won't compile until all four of these exist:

- `wifi_ssid` and `wifi_password`: your Wi-Fi network
- `api_encryption_key`: a key for this device. ESPHome Device Builder generates one when you create a device, or run `openssl rand -base64 32`. It also protects wireless updates
- `ap_password`: a password you choose for the fallback hotspot, at least 8 characters. Anyone who joins that hotspot can install firmware on the ESP32, so don't use an easy one

```yaml
# Board: Seeed XIAO ESP32C3 (Seeed Studio)
# Definition: definitions/boards/seeed-xiao-esp32c3/manifest.yaml

esphome:
  name: test-irk
  friendly_name: test IRK

esp32:
  variant: esp32c3
  flash_size: 4MB
  framework:
    type: esp-idf

logger:

api:
  encryption:
    key: !secret api_encryption_key

ota:
  - platform: esphome
    encryption:

wifi:
  ssid: !secret wifi_ssid
  password: !secret wifi_password
  ap:
    ssid: test Fallback Hotspot
    password: !secret ap_password

captive_portal:

packages:
  device:
    url: https://github.com/DerekSeaman/irk-capture
    ref: main
    file: ESPHome Devices/irk-capture-base.yaml
    refresh: always
```

You can find the **packages:** content here: [irk-capture-device-remote.yaml](https://github.com/DerekSeaman/irk-capture/blob/main/ESPHome%20Devices/irk-capture-device-remote.yaml)

If you're using a Seeed Studio XIAO ESP32 board, add the board-specific hardware
and diagnostics package as a second `packages:` entry alongside the one above:

- **XIAO ESP32-C3**: [repo](https://github.com/DerekSeaman/ESPHome-Seeed-Xiao-ESP32-c3-Config) — [Seeed XIAO ESP32-c3 IRK.yaml](https://github.com/DerekSeaman/ESPHome-Seeed-Xiao-ESP32-c3-Config/blob/main/examples/Seeed%20XIAO%20ESP32-c3%20IRK.yaml)
- **XIAO ESP32-C5**: [repo](https://github.com/DerekSeaman/ESPHome-Seeed-Xiao-ESP32-c5-Config) — [Seeed XIAO ESP32-c5 IRK.yaml](https://github.com/DerekSeaman/ESPHome-Seeed-Xiao-ESP32-c5-Config/blob/main/examples/Seeed%20XIAO%20ESP32-c5%20IRK.yaml)
- **XIAO ESP32-C6**: [repo](https://github.com/DerekSeaman/ESPHome-Seeed-Xiao-ESP32-C6-Config) — [Seeed XIAO ESP32-c6 IRK.yaml](https://github.com/DerekSeaman/ESPHome-Seeed-Xiao-ESP32-C6-Config/blob/main/examples/Seeed%20XIAO%20ESP32-c6%20IRK.yaml)
- **XIAO ESP32-S3**: [repo](https://github.com/DerekSeaman/ESPHome-Seeed-Xiao-ESP32-s3-Config) — [Seeed XIAO ESP32-s3 IRK.yaml](https://github.com/DerekSeaman/ESPHome-Seeed-Xiao-ESP32-s3-Config/blob/main/examples/Seeed%20XIAO%20ESP32-s3%20IRK.yaml)

### Full Example: Seeed XIAO ESP32-C3

Here's a complete device YAML for the Seeed XIAO ESP32-C3, combining the generic device config above with **both** `packages:` entries — the main IRK Capture package and the C3-specific hardware/diagnostics package. It uses the same four secrets as the generic example:

```yaml
# Board: Seeed XIAO ESP32C3 (Seeed Studio)
# Definition: definitions/boards/seeed-xiao-esp32c3/manifest.yaml

esphome:
  name: test-irk
  friendly_name: test IRK

esp32:
  variant: esp32c3
  flash_size: 4MB
  framework:
    type: esp-idf

logger:

api:
  encryption:
    key: !secret api_encryption_key

ota:
  - platform: esphome
    encryption:

wifi:
  ssid: !secret wifi_ssid
  password: !secret wifi_password
  ap:
    ssid: test Fallback Hotspot
    password: !secret ap_password

captive_portal:

packages:
  device:
    url: https://github.com/DerekSeaman/irk-capture
    ref: main
    file: ESPHome Devices/irk-capture-base.yaml
    refresh: always
  c3_hardware:
    url: https://github.com/DerekSeaman/ESPHome-Seeed-Xiao-ESP32-c3-Config
    ref: main
    file: examples/Seeed XIAO ESP32-c3 IRK.yaml
    refresh: always
```

## Usage Instructions

Again, my [blog post](https://www.derekseaman.com/2026/01/how-to-using-my-bluetooth-irk-capture-package.html) covers usage in detail. However, the super short version is as follows:

- In Home Assistant go to Settings > ESPHome -> Your ESP32 IRK Capture Device
- Select the appropriate BLE profile (Heart Sensor for Apple devices and Android watches, Keyboard for Android phones)
- Pair your phone or watch with the advertising ESP32 device name shown in **BLE Device Name** (may need to toggle Bluetooth off/on to see the ESP32 device)
- If the ESP32 doesn't appear, press **Refresh BLE Identity** to give it a new name and MAC address. Your phone may briefly list older names too; pair with the one that matches BLE Device Name
- Watch the Sensors IRK value and it should display the captured IRK
- Paste the captured IRK into the Private BLE Device integration in Home Assistant

## Home Assistant Entities

After flashing and connecting to Home Assistant, the following entities will be available:

| Entity | Type | Description |
| :--- | :--- | :--- |
| **BLE Advertising** | Switch | Keep Bluetooth advertising enabled between connections (starts ON by default) |
| **BLE Device Name** | Text Input | Change the advertised name until the next reboot (defaults: "IRK Capture" for Heart Sensor, "Logitech K380" for Keyboard). Refresh BLE Identity writes a generated name here |
| **BLE Profile** | Select | Choose BLE advertising profile: "Heart Sensor" (Apple devices and Android watches) or "Keyboard" (Android phones). Changing profiles triggers a reboot. |
| **Refresh BLE Identity** | Button | Rotate the advertised address and rename the device to match it (`IRK HR 7F3A` or `IRK KB 7F3A`) until the next reboot, so a device that cached the old name sees a new accessory |
| **Device BLE MAC** | Text Sensor | Bluetooth MAC address of the last paired device |
| **ESP32 BLE MAC** | Text Sensor | Current Bluetooth MAC address being advertised by the ESP32 |
| **IRK** | Text Sensor | Latest completed pairing result: a captured IRK or `Failed: IRK not used` |
| **IRK Check** | Text Sensor | Whether the latest IRK resolves the address its device connected from: `verified`, `unverified` or `mismatch`. See [Checking a captured IRK](#checking-a-captured-irk) |
| **Status** | Text Sensor | Current session state: `idle`, `advertising`, `pairing`, `capturing`, `captured`, `reconnected`, `no_irk`, or `failed` |
| **Restart Device** | Button | Restart the ESP32 - Clears all pairing information and restores the default BLE name |
| **BSSID** | Text Sensor | Wi-Fi access point BSSID (diagnostic) |
| **Internal Temp** | Sensor | ESP32 internal temperature (diagnostic) |
| **IP** | Text Sensor | Device IP address (diagnostic) |
| **MAC** | Text Sensor | ESP32 Wi-Fi MAC address (diagnostic) |
| **SSID** | Text Sensor | Connected Wi-Fi network name (diagnostic) |
| **Uptime** | Sensor | Device uptime (diagnostic) |
| **Wi-Fi Channel** | Sensor | Channel of the connected Wi-Fi access point (diagnostic) |
| **Wi-Fi Disconnects (since boot)** | Sensor | Number of Wi-Fi disconnections since boot (diagnostic) |
| **Wi-Fi Signal** | Sensor | Wi-Fi signal strength in dBm (diagnostic) |

**BLE Advertising switch.** This switch controls whether the ESP32 advertises so devices can find it. It's ON after every boot by default. By default, advertising turns off by itself after 10 different devices have been captured since boot. Turn the switch back on to capture more; devices you already captured reconnecting in the background don't turn it off again. While a device is connected, the ESP32 pauses advertising but the switch stays ON. Advertising normally resumes when the device disconnects, or about five seconds later after repeated reconnects, some failed pairings, or a pairing that gives no IRK.

If advertising fails to start, the ESP32 keeps retrying on its own, quickly at first and then once a minute, for as long as the switch is ON. It doesn't reboot or lose your captures while it does. Turning the switch off stops the retries, and turning it back on tries again right away.

*Advanced:* to have advertising start OFF, add `start_on_boot: false` under `irk_capture:` in your device YAML. Setting a `restore_mode` on the switch itself overrides this.

### Status and building a capture flow on top of it

**Status** reports where a capture attempt is, which is otherwise only inferable by watching several entities change at once:

| State | Meaning |
| :--- | :--- |
| `idle` | No active capture work or advertising; a completed connection may still be closing |
| `advertising` | Advertising, nothing connected |
| `pairing` | A peer is connected, security is not yet complete |
| `capturing` | Encrypted, reading the identity key from the bond store |
| `captured` | A key was just captured (or the device was deliberately re-paired) |
| `reconnected` | A device that was already paired reconnected; its key was read again, but this isn't a new capture. Shown until the connection closes, usually under a second |
| `no_irk` | Pairing completed but the peer sent no identity key - see the IRK sensor |
| `failed` | Pairing failed or timed out, or Bluetooth did not start - see [Status shows failed](#status-shows-failed) |

`captured`, `no_irk` and `failed` stay on screen for a few seconds so you don't miss them. A device you already captured that reconnects in the background won't replace the result you're looking at. The exception is `failed` for Bluetooth that won't start: it stays until Bluetooth starts or the device restarts.

### When the ESP32 restarts

Some restarts happen on their own. A restart clears the session history and all pairings, and the ESP32 comes back with the default name and a new random MAC address.

- **No Home Assistant connection.** The ESP32 does not restart for lack of a Home Assistant connection, so the wizard keeps its session when Home Assistant is not connected.
- **No Wi-Fi connection.** If the ESP32 can't connect to your Wi-Fi network for 10 minutes, it restarts to try again. It holds off while a phone or computer is connected to its fallback access point, so you can keep using the wizard there.
- **Bluetooth never starts.** If the Bluetooth host starts but hasn't synchronised 5 minutes after boot, and nothing has been captured, the ESP32 restarts to try again. It repeats while the problem persists. If Bluetooth fails during setup instead, the ESP32 doesn't restart by itself. See [Status shows failed](#status-shows-failed).
- **Connection that won't close.** If a connected device can't be disconnected after several attempts, the ESP32 restarts. This is rare.

It also restarts when you change the **BLE Profile**, press **Restart Device**, or press **Reboot ESP32** in the wizard.

## Optional: Home Assistant Events and MQTT Publishing

Each capture fires an `esphome.irk_captured` event in Home Assistant. You can use it to trigger automations, such as a notification or publishing new IRKs to MQTT for other systems. The event fires once for each new device, changed key or deliberate re-pair, never for background reconnects. Use the values in the event rather than the sensors: a capture that finishes late still sends its event, but the sensors may already show a newer device. The event includes:

| Field | Description |
| :--- | :--- |
| `irk` | The captured IRK |
| `mac` | The captured device's BLE MAC |
| `verification` | `verified`, `unverified` or `mismatch`. See [Checking a captured IRK](#checking-a-captured-irk) |
| `device_id` | The Home Assistant device ID of the ESP32 that captured it |

The event is built into the base package, so no ESPHome YAML changes are needed. It's only needed if you want to automate on captures.

### Enable the event

Home Assistant ignores events from an ESPHome device until you allow them:

1. Open **Settings → Devices & services → ESPHome**.
2. Select the cog wheel icon (**Configure**) next to your IRK Capture device.
3. Enable **Allow the device to perform Home Assistant actions**, then select **Submit**.

![ESPHome device options with Allow the device to perform Home Assistant actions enabled](docs/actions.jpg)

### Verify the event live

1. Open **Settings → Tools → Events**.
2. Under **Listen to events**, enter `esphome.irk_captured` in **Event to subscribe to** and select **Start listening**.
3. Pair a device with the ESP32. When the IRK is captured, the event appears below the listener.

The `device_id` identifies which ESP32 captured the IRK, which is useful if you have more than one.

![Listening to esphome.irk_captured events in Home Assistant](docs/events.jpg)

### Publish captures to MQTT

This requires Home Assistant's [MQTT integration](https://www.home-assistant.io/integrations/mqtt/) connected to your broker. Create an automation (**Settings → Automations & scenes → Create automation → ⋮ → Edit in YAML**) and paste:

```yaml
alias: Publish captured IRKs to MQTT
triggers:
  - trigger: event
    event_type: esphome.irk_captured
actions:
  - action: mqtt.publish
    data:
      topic: irk_capture/captured
      payload: >-
        {{ {"irk": trigger.event.data.irk, "mac": trigger.event.data.mac,
            "verification": trigger.event.data.verification,
            "device_id": trigger.event.data.device_id} | to_json }}
```

### Verify the MQTT message live

1. Open **Settings → Devices & services → MQTT** and select the cog wheel icon (**Configure**).
2. Under **Listen to a topic**, turn on **Format JSON content**.
3. Enter `irk_capture/#` in **Topic to subscribe to** and select **Start listening**.
4. Pair a device with the ESP32. The message appears with its topic and payload.

![MQTT Listen to a topic showing a captured IRK message](docs/MQTT.jpg)

If the event appears but no MQTT message does, open the automation's **Traces** to confirm it ran and see the payload it sent.

## Home Assistant Notifications

To get a Home Assistant notification each time an IRK is captured, use the `esphome.irk_captured` event. It fires once for each new device, changed key or deliberate re-pair, with the IRK and the device's BLE MAC, and never for background reconnects or restarts. First allow the event, as described in [Enable the event](#enable-the-event). Then go to **Settings → Automations & scenes → Create automation → ⋮ → Edit in YAML**, replace the contents with the automation below, and select **Save**. Use the copy button at the top right of the code block.

```yaml
alias: IRK Captured Notification
triggers:
  - trigger: event
    event_type: esphome.irk_captured
actions:
  - action: persistent_notification.create
    data:
      title: "🔑 IRK Captured!"
      message: |
        IRK: {{ trigger.event.data.irk }}
        Address: {{ trigger.event.data.mac }}
        Check: {{ trigger.event.data.verification }}
        Captured by: {{ device_attr(trigger.event.data.device_id, 'name_by_user') or device_attr(trigger.event.data.device_id, 'name') }}
```

![Home Assistant notification showing a captured IRK, its address and the capturing ESP32](docs/IRK-notification.jpg)

## Optional: The Capture Wizard Package

As an alternative interface, you can add an optional wizard package that uses a web page served by your ESP32 to guide you through capturing an IRK. The `irk-capture-wizard.yaml` package runs alongside the standard ESPHome web interface on a separate port (8080 by default). You can use it directly from your browser without Home Assistant, a dashboard, or an internet connection—even when connected to the ESP32's fallback Wi-Fi access point.

![IRK Capture Tool with Express Capture and Capture Wizard](docs/wizard-1.jpg)

Most people capture straight from the ESPHome device page in Home Assistant and won’t need to use this wizard mode. It is completely optional. It is off unless you add it, as a second `packages:` entry:

```yaml
packages:
  device:
    url: https://github.com/DerekSeaman/irk-capture
    ref: main
    file: ESPHome Devices/irk-capture-base.yaml
    refresh: always
  wizard:
    url: https://github.com/DerekSeaman/irk-capture
    ref: main
    file: ESPHome Devices/irk-capture-wizard.yaml
    refresh: always
```

Add `wizard_username` and `wizard_password` to your ESPHome Builder Secrets registry. The wizard requires both and will not compile without them. A captured IRK permanently resolves a phone's randomized BLE address, so the wizard is never left open on the network. Five wrong passwords in a row lock out that client address for 30 seconds. The device tracks eight addresses separately; when all eight have recent failures or a recent sign-in, new addresses share an overflow limit and a legitimate new client may also be temporarily locked out. Traffic is plain HTTP, like ESPHome's own `web_server`, so keep the device on a network you trust.

The UI offers two workflows:

- **Express Capture** provides quick capture from one screen. Select the target device type,
  enter an optional label, start advertising if needed, then pair with the displayed Bluetooth
  name. Copy the captured IRK from the session history.
- **IRK Wizard** guides you through five steps: select the device type, add an optional label,
  clear any old pairing, pair using the displayed Bluetooth name and device-specific instructions,
  then copy the IRK for Home Assistant's **Private BLE Device** integration.

The package also adds the **Stop Advertising After Capture** entity. When it's ON, advertising turns off after each new capture or deliberate re-pair. It's OFF by default and keeps its setting after a reboot.

**Clear Pairings** clears the session history and reports when stored pairings have actually been removed. The wizard waits for that result before it lets you start pairing. If a device is connected or Bluetooth is busy, follow the displayed retry instructions; clearing the history alone does not mean the pairings were removed. It doesn't reset the capture limit or clear the last IRK from the sensors.

When pairing, look for the Bluetooth name shown in the wizard. It shows the name the ESP32 uses whenever advertising is on. The Keyboard profile starts as **Logitech K380**. Renaming the device uses your chosen name, while **Refresh BLE Identity** generates a name such as `IRK HR 7F3A` (Heart Sensor) or `IRK KB 7F3A` (Keyboard). These changes last until the next reboot.

![IRK Wizard steps 1 through 5](docs/wizard-2.jpg)

## Tested Devices

This ESPHome IRK capture component has been successfully tested with:

- **ESP32 boards:** ESP32-C6

- **Apple OS 26 and 27 family:**
  - iPhone 17 Pro, iPhone 18 Pro
  - Apple Watch Ultra 3, Apple Watch Ultra 4
  - iPad Pro M5

- **Android devices:**
  - Samsung Galaxy S25+
  - Samsung Galaxy Watch7
  - Samsung Galaxy Watch (Wear OS 5)
  - Google Pixel 9
  - Jailbroken Amazon Echo Show 5 with LineageOS 18.1

## Troubleshooting Tips

### "The Provided IRK does not match any BLE devices that Home Assistant can see"

This is most common on some Android devices and happens when you input the captured IRK into the Private BLE Device field. This happens because Home Assistant can’t see the corresponding BLE device that matches the IRK. Some Android devices only broadcast BLE beacons very infrequently. This means Home Assistant may not have recently seen the BLE device, thus it can’t match the IRK. Unfortunately the solution to this is very device and OS specific, and may not be solvable. I suggest Googling your device and see if any settings can be changed to increase the frequency of the BLE advertising.

For Android phones, you can try the following: Settings -> Companion app -> manage sensors -> BLE Transmitter. Set transmit power to high and use low latency mode. This will increase the frequency of the BLE advertising and may allow Home Assistant to see the BLE device.

### ESP32 Device Name Not Appearing in Bluetooth Settings

- **Turn off Bluetooth** on your device
- Ensure the **"BLE Advertising"** switch is ON
- Press **"Refresh BLE Identity"** to give the ESP32 a new name and MAC address. iOS hides an accessory whose name it has already seen, so a new MAC address alone is often not enough
- Turn your device's Bluetooth back on and connect to the name shown in **BLE Device Name**
- If there are several IRK entries, turn Bluetooth off and back on
- If the ESP32 still does not appear, press **"Restart Device"** to reset its BLE stack
- If ESP32 device does not appear on Android, see the section below

### Android Phone can't see ESP32 Device Name

Samsung One UI 7 (Galaxy S25, S24, etc.) aggressively filters BLE devices in Bluetooth settings. To restore visibility:

1. **Enable Developer Options**: Settings → About Phone → Software Information → Tap "Build Number" 7 times
2. **Enable BLE visibility**: Settings → Developer Options → Scroll down and enable **"Show unsupported Bluetooth LE devices in Bluetooth settings"**
3. Return to Bluetooth settings and scan again — the ESP32 device should now appear
4. Tap on the device (the name shown in BLE Device Name, e.g. "Logitech K380" when using Keyboard profile) and tap pair. The IRK should appear in the ESP32 logs and ESPHome device page in Home Assistant

### Android Phone still not visible after Developer Options fix

If the Developer Options fix doesn't work, or you're on a non-Samsung Android device with similar filtering, try using the nRF Connect app:

1. Install **nRF Connect** from the Play Store (by Nordic Semiconductor)
2. Open the app and tap "Scan"
3. Look for the name shown in BLE Device Name (e.g. "Logitech K380" when using Keyboard profile)
4. Tap on it to connect
5. The pairing dialog should appear, allowing the bonding process to complete
6. Look for the captured IRK in the ESP32 logs or the ESPHome device page

### GrapheneOS / Hardened Android — "Incorrect PIN or passkey" Error

GrapheneOS (and some other hardened Android builds) enforces **mandatory authenticated pairing** for HID Keyboard devices. Because a Bluetooth keyboard could theoretically inject keystrokes, GrapheneOS requires a PIN or passkey confirmation before completing the bond. IRK Capture uses "Just Works" pairing (no PIN), so GrapheneOS rejects the Keyboard profile pairing and shows "Incorrect PIN or passkey" on the phone.

**Symptoms:**

- Phone shows "Incorrect PIN or passkey" during pairing
- An IRK may appear in the logs and ESPHome device page, but pasting it into the Private BLE Device integration reports "The provided IRK does not match any BLE devices that Home Assistant can see"
- After rotating the ESP32 MAC address and retrying, the connection fails with `ENC_CHANGE status=1035`

The captured IRK is invalid for use in Home Assistant because GrapheneOS considers the bond incomplete and may immediately rotate to a new RPA key state, or the IRK is from a pairing that was aborted before HA's passive scanner could see the device advertising with it.

**Solution: Switch to the Heart Sensor profile.**

GrapheneOS does not enforce MITM-authenticated pairing for heart rate sensors, so Just Works pairing succeeds cleanly and the captured IRK will work correctly.

1. On the ESPHome device page in Home Assistant, change **BLE Profile** to **"Heart Sensor"**
2. Wait ~30 seconds for the ESP32 to reboot and begin advertising
3. On your GrapheneOS phone, open Bluetooth settings and pair to the heart rate sensor device
4. The IRK will be captured and published — use it in the Private BLE Device integration as normal

### Android Watches

Many Android watches aggressively filter BLE devices, and by default neither the keyboard or heart sensor will be shown as a pairable device. However, the app [Gear Tracker II](https://play.google.com/store/apps/details?id=com.limegreenv.geartracker) (no affiliation) overcomes this aggressive BLE filtering and should allow you pair your watch to the ESP32 and extract the IRK.

Watches that require "reverse" pairing (i.e. the watch advertises as a device that needs to be paired with) will NOT work with this package. This package requires your watch pair TO the ESP32, not the other way around.

### Status Shows Failed

`failed` means one of two things. Check the device log to see which.

- **A pairing failed or timed out.** The log shows `ENC_CHANGE failed`, `IRK not found`, or `Encryption timeout` / `Pairing timeout` when the device connected but never finished pairing. See [IRK Not Captured After Pairing](#irk-not-captured-after-pairing). If the device simply disconnects before pairing finishes, that isn't reported as `failed`: Status goes back to `advertising` so you can try again, or to `idle` if advertising is off.
- **Bluetooth didn't start.** The log shows one of two things:
  - `Bluetooth host has not synchronised`, after 30 seconds. Status stays `failed` until Bluetooth starts. The ESP32 restarts by itself after 5 minutes if nothing has been captured. If the restarts continue, check the Bluetooth configuration in your build, and do a clean build.
  - An error during setup, such as `nimble_port_init failed` or `nvs_flash_init failed`. Status shows `failed` straight away and the component stops, so the ESP32 doesn't restart by itself. Fix the error the log names, usually the Bluetooth configuration in your build, then do a clean build and restart the ESP32.

### Checking a captured IRK

After each capture, the ESP32 checks the IRK against the address the device connected from. Phones and watches that use BLE privacy connect from a resolvable private address, which is generated from their IRK. If the captured IRK generates that address, the key is proven correct. The result appears in the log as an `IRK check:` line, in the **IRK Check** sensor, in the wizard's result step and history, and as the `verification` field of the `esphome.irk_captured` event:

- **`verified`**: The IRK generates the address the device connected from, so it is the right key.
- **`unverified`**: The key could not be checked against the connection address. Usually the device connected from a public, static, or non-resolvable private address, none of which an IRK generates; rarely, the check itself could not run. This is normal for devices that do not use a resolvable private address and does not mean the key is wrong.
- **`mismatch`**: The device connected from a private address this IRK does not generate. This should not happen. Forget the ESP32 in the device's Bluetooth settings and capture it again.

### IRK Not Captured After Pairing

Some devices, including some Garmin watches, use a fixed BLE address and do not provide an IRK. When a completed pairing stores a bond without an IRK, the Home Assistant IRK sensor shows **`Failed: IRK not used`**, and **Device BLE MAC** identifies that peer. This replaces the previous sensor value so it reflects the latest completed attempt; prior values remain in Home Assistant's recorded history. A later successful capture replaces the failure with the 32-character IRK, including when a previously captured device reconnects.

Missing bond records, incomplete pairing, and invalid key bytes are not reported as "IRK not used." A public identity address alone does not establish whether a device uses BLE privacy.

The log also says which kind of address the device connected from. A device on a fixed public or static address can be tracked by its MAC instead. A device on a private address changes its MAC over time, so the MAC cannot stand in for the missing IRK.

- After pairing, **forget/unpair the BLE device** from your device's Bluetooth settings
- Turn Bluetooth OFF on your device
- Press **Refresh BLE Identity**, which changes both the name and the address in one step
- Turn Bluetooth ON on your device
- Try pairing to the ESP32 again
- If that still fails, power cycle your phone/watch/tablet, power cycle your ESP32, press Refresh BLE Identity again, and try pairing again

### Upgrading to a New Version

If your device YAML still has the API key starting with `UkVQTEFD` or the hotspot password `CHANGE_ME_AP_PASSWORD` from an earlier README example, replace each one you still use, because anyone can read them. A key or password that is already private can stay. A new API key needs one install over USB; the [v1.8.2 release notes](RELEASE_NOTES_v1.8.2.md#upgrading) have the steps.

When upgrading IRK Capture to a new version, always perform a clean build to ensure all component changes are fully compiled:

1. In ESPHome Device Builder, open your IRK Capture device
2. Click the three-dot menu (⋮) in the lower right and select **"Clean Build Files"**
3. After the clean completes, click **"Install"** to rebuild and flash

Skipping the clean step can result in stale cached object files being linked against the new component source, which may cause unexpected behavior even if the flash appears to succeed.

### ESPHome Log Sample

Below is a sample log showing a successful IRK capture:

```text
[16:45:38.641][S][sensor]: 'Wi-Fi Signal' >> -31 dBm
[16:45:39.359][S][sensor]: 'Wi-Fi Disconnects (since boot)' >> 0
[16:45:40.280][I][irk_capture:144][nimble_host]: Connection established successfully
[16:45:40.280][I][irk_capture:822][nimble_host]: Conn start: handle=0 enc_ready=0 was_adv=1
[16:45:40.280][I][irk_capture:824][nimble_host]: Connected; handle=0, initiating security
[16:45:40.280][I][irk_capture:026][nimble_host]: sec: enc=0 bonded=0 auth=0 key_size=0
[16:45:40.280][I][irk_capture:102][nimble_host]: peer ota=4A:1B:2C:3D:4E:5F type=1
[16:45:40.280][I][irk_capture:104][nimble_host]: peer id =4A:1B:2C:3D:4E:5F type=1
[16:45:40.280][D][irk_capture:018][nimble_host]: conn params: interval=39 (48.75 ms) latency=0 supervision_timeout=500 (5000 ms)
[16:45:40.280][D][irk_capture:111][nimble_host]: role=slave our_ota=C0:FF:EE:12:34:56
[16:45:40.288][I][irk_capture:063][nimble_host]: SM config: bonding=1 mitm=0 sc=1 io_cap=3 (NoInputNoOutput) our_key_dist=0x03 (ENC|ID) their_key_dist=0x03 (ENC|ID)
[16:45:40.288][D][irk_capture:866][nimble_host]: Security procedure already in progress; skipping retry
[16:45:40.382][S][text_sensor]: 'Status' >> 'pairing'
[16:45:43.352][D][irk_capture:692][nimble_host]: Pairing procedure ended: handle=0 (no SMP error; result follows in ENC_CHANGE)
[16:45:43.352][D][irk_capture:680][nimble_host]: Peer identity address received: handle=0
[16:45:43.352][I][irk_capture:404][nimble_host]: ENC_CHANGE status=0 (0x00) 3071 ms after connect
[16:45:43.352][I][irk_capture:424][nimble_host]: Encryption established; attempting immediate IRK capture
[16:45:43.352][I][irk_capture:026][nimble_host]: sec after pairing: enc=1 bonded=1 auth=0 key_size=16
[16:45:43.352][D][irk_capture:239][nimble_host]: New IRK added to cache (total: 2/32)
[16:45:43.352][I][irk_capture:042][nimble_host]:
[16:45:43.352][I][irk_capture:045][nimble_host]: *** IRK CAPTURED *** (ENC_CHANGE)
[16:45:43.352][I][irk_capture:390][nimble_host]: Identity Address: A1:B2:C3:D4:E5:F6 (type=0)
[16:45:43.352][I][irk_capture:391][nimble_host]: IRK: a1b2c3d4e5f6a7b8c9d0e1f2a3b4c5d6
[16:45:43.352][I][irk_capture:255][nimble_host]: IRK check: verified (it resolves the address the device connected from)
[16:45:43.352][I][irk_capture:393][nimble_host]: Capture events this session: 2
[16:45:43.356][I][irk_capture:394][nimble_host]: Unique devices this session: 2
[16:45:43.356][I][irk_capture:042][nimble_host]:
[16:45:43.357][D][irk_capture:345][nimble_host]: Disconnect after ENC capture requested
[16:45:43.462][S][text_sensor]: 'IRK' >> 'a1b2c3d4e5f6a7b8c9d0e1f2a3b4c5d6'
[16:45:43.462][S][text_sensor]: 'Device BLE MAC' >> 'A1:B2:C3:D4:E5:F6'
[16:45:43.463][S][text_sensor]: 'IRK Check' >> 'verified'
[16:45:43.463][S][text_sensor]: 'Status' >> 'captured'
[16:45:43.463][I][irk_capture:294][nimble_host]: Disconnect reason=534 (0x216): terminated by local host after 3214 ms connected (encrypted=1)
[16:45:43.550][D][irk_capture:880][nimble_host]: Connection closed; state reset and pending operations advanced
[16:45:43.550][I][irk_capture:881][nimble_host]: Disconnected
[16:45:43.550][I][irk_capture:368][nimble_host]: Continuous mode: restarting advertising for next device
[16:45:43.550][I][irk_capture:234][nimble_host]: Advertising with profile: Heart Sensor
[16:45:43.550][D][irk_capture:360][nimble_host]: Staged effective MAC: C0:FF:EE:12:34:56
[16:45:43.595][S][text_sensor]: 'ESP32 BLE MAC' >> 'C0:FF:EE:12:34:56'
[16:45:47.451][S][text_sensor]: 'Status' >> 'advertising'
[16:46:08.585][S][sensor]: 'Wi-Fi Signal' >> -31 dBm
[16:46:09.361][S][sensor]: 'Wi-Fi Disconnects (since boot)' >> 0
```

## Development Status

To test the latest development build, point both the package **and** the component at the `dev` branch. In your device YAML, change the IRK capture package `ref` to `dev`, and add a `substitutions:` block setting `irk_component_ref` to `dev`:

![Development configuration: package ref and irk_component_ref set to dev](docs/dev-config.jpg)

```yaml
packages:
  device:
    url: https://github.com/DerekSeaman/irk-capture
    ref: dev
    file: ESPHome Devices/irk-capture-base.yaml
    refresh: always

substitutions:
  irk_component_ref: dev
```

Both settings are required. The package pulls the component from `main` by default, so changing only the package `ref` runs the development package against the released component and fails validation with errors such as `[status] is an invalid option for [text_sensor.irk_capture]`.

Board packages (such as the Seeed Studio XIAO packages) can stay on `main`. To return to the released version, set the package `ref` back to `main` and remove the `substitutions:` block.

## Credits

Based on [ESPresense](https://github.com/ESPresense/ESPresense) enrollment functionality.

Original package: [github://KyleTeal/irk-capture/irk-capture-package.yaml@main](https://github.com/KyleTeal/irk-capture)

## License

MIT License - See LICENSE file for details

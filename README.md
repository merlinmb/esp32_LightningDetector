# ESP32 Lightning Detector

ESP32 firmware for an AS3935 lightning sensor (MikroElektronika **Thunder Click** board, SPI). It detects lightning strikes up to about 40 km away, estimates their distance and energy, and publishes events and statistics to an MQTT broker. A small web page shows status, and you can change sensor settings and update firmware from the browser.

![Thunder Click](ThunderClick.jpg)

## Features

- Interrupt-driven AS3935 detection: lightning, disturbers and noise events
- Calibrates the antenna tuning capacitor at boot. The noise floor rises automatically when noise interrupts fire.
- Groups strikes into storms: the count resets after a period with no lightning (`ResetInterval`, 20 minutes by default)
- MQTT publishing of strike distance, energy and strike count, plus periodic device stats
- Reads battery voltage from an 18650 cell on GPIO34 using the [Pangodream 18650CL](https://github.com/pangodream/18650CL) library
- Web UI on port 80 for status, sensor settings and firmware upload
- ArduinoOTA, mDNS (hostname = `MQTT_CLIENTNAME`), NTP time for event timestamps
- Sensor settings saved to SPIFFS in `/config.ini`

## Hardware

- ESP32 dev board (`esp32dev`)
- AS3935 lightning sensor on SPI. The datasheet and the Thunder Click schematic are in this repo.
- Optional 18650 battery with a voltage divider to GPIO34

| AS3935 | ESP32 |
|--------|-------|
| SCK | GPIO18 |
| MISO | GPIO19 |
| MOSI | GPIO23 |
| CS | GPIO5 |
| IRQ | GPIO17 |

> `LED_BUILTIN` is also defined as GPIO5 in `main.cpp`, the same pin as CS. If the status LED behaves strangely, check this first.

## Build

PlatformIO, Arduino framework.

1. Copy `include/connectionDetails.master.h` to `include/connectionDetails.h` and fill in your Wi-Fi SSID and password, MQTT broker address, client name and OTA password. `connectionDetails.h` is git-ignored.
2. The build also expects the private helper library folder `../libraries/merlinIncludes`, next to this project. It is referenced in `platformio.ini`.
3. Set `upload_port` and `monitor_port` in `platformio.ini` (they default to `COM7`).
4. Run `pio run -t upload`, then `pio device monitor` (115200 baud).

`extra_script.py` compiles `include/AS3935SPI.cpp`, which PlatformIO doesn't compile on its own. It also adds the Arduino-ESP32 3.x `Network` library to the include path.

## MQTT

Messages are published under `stat/<MQTT_CLIENTNAME>/…`:

| Topic | Payload |
|-------|---------|
| `LastlightningStrike` | Distance of the last strike (km) |
| `LastlightningEnergy` | Energy value of the last strike |
| `NoStrikesthisstorm` | Strike count in the current storm |
| `LightningJSON` | `{"value1": distance, "value2": energy, "value3": count}` |
| `init` | JSON with IP, MAC, client name, Wi-Fi quality and battery voltage (sent at boot and every 5 minutes) |
| `NoiseCount`, `DisturberCount`, `LastEvent`, `LastEventTime`, `RunningTotal`, `RunningCount`, plus the current settings | Device stats, sent at boot |

To cut down on traffic, a strike is only published if it is the first of the storm, if it changes the average distance, or if it is every 25th strike.

On connect the device also publishes `tele/<client>/alive` and `tele/<client>/ip`.

Commands go to `cmnd/<client>/Power`:
- `2`: reboot
- `3`: publish a test `LightningJSON` message

## Web endpoints

| Path | Action |
|------|--------|
| `/` | Status page |
| `/set?Key=Value&…` | Change settings: `NoiseFloor`, `MinimumLightnings`, `SpikeRejection`, `WatchdogThreshold`, `Indoors`, `EnableDisturbers`, `ResetInterval` (ms) |
| `/defaults` | Format SPIFFS and restore default settings |
| `/resetLightningSettings` | Re-save the current settings and write them back to the AS3935 |
| `/reset` | Reboot |
| `/serverIndex`, `/update` | Firmware upload |

Defaults are noise floor 3, spike rejection 1, watchdog 1, minimum lightnings 0, outdoor mode, disturbers masked, and a 20-minute reset interval.

## License

See [LICENSE](LICENSE).

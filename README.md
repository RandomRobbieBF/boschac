# Bosch AC IR Controller

An ESP32-based IR blaster for the **Bosch Climate 3000i** split AC unit. Provides a mobile-friendly web UI, a local JSON API, and optional DHT22 auto-thermostat control. Integrates with Home Assistant as an IR fallback when the native Bosch HomeCom cloud entity is unavailable.

---

## Hardware

| Part | Detail |
|---|---|
| Microcontroller | ESP32 DevKit (38-pin, e.g. DOIT DevKit V1) |
| IR LED | Adafruit 940 nm infrared LED (or equivalent) on **GPIO 5** |
| Temperature / humidity | DHT22 on **GPIO 18** |

### Wiring

```
ESP32 GPIO 5  ──┤ IR LED anode  (cathode → 100 Ω → GND)
ESP32 GPIO 18 ──┤ DHT22 data    (10 kΩ pull-up to 3.3 V)
ESP32 3.3 V   ──┤ DHT22 VCC
ESP32 GND     ──┤ DHT22 GND
```

---

## Software dependencies

Install these via the Arduino Library Manager before compiling:

| Library | Purpose |
|---|---|
| `IRremoteESP8266` | IR send/receive (Bosch144 protocol) |
| `DHT sensor library` (Adafruit) | DHT22 temperature & humidity |
| `Adafruit Unified Sensor` | Required by the DHT library |

Board package: **esp32 by Espressif** (Arduino IDE → Boards Manager). Select **DOIT ESP32 DevKit V1**.

---

## Configuration

### WiFi

Open `boschac/boschac.ino` and replace the placeholder credentials near the top of the file:

```cpp
const char* SSID     = "YOUR_WIFI_SSID";
const char* PASSWORD = "YOUR_WIFI_PASSWORD";
```

### Auto-thermostat thresholds

Defaults are set in the same file and persist to NVS flash after the first save via the web UI:

```cpp
float TEMP_ON_C  = 33.0f;   // fire IR ON  when temp reaches this
float TEMP_OFF_C = 25.0f;   // fire IR OFF when temp drops to this
```

You can also change them live from the web UI without reflashing.

---

## Flashing

### Arduino IDE

1. Open `boschac/boschac.ino`
2. Set board to **DOIT ESP32 DevKit V1**, port to your device
3. Upload

### arduino-cli

```bash
arduino-cli compile --fqbn esp32:esp32:esp32doit-devkit-v1 --output-dir /tmp/boschac_build boschac/
esptool --chip esp32 --port /dev/cu.usbserial-XXXX --baud 460800 write-flash 0x0 /tmp/boschac_build/boschac.ino.merged.bin
```

---

## Web UI

Once running, navigate to the device's IP address in a browser. The page auto-refreshes every 10 seconds.

The UI is a **Progressive Web App** — tap *Add to Home Screen* on iOS/Android for a native-app feel.

![UI layout: temperature hero card, Turn ON / Turn OFF buttons, Auto Thermostat section with toggle and threshold inputs](docs/ui-screenshot.png)

**Features:**
- Current temperature and humidity from DHT22
- AC ON / OFF status pill with animated pulse when running
- Manual power buttons (fire IR immediately)
- Auto thermostat toggle + adjustable thresholds
- Thresholds saved to NVS flash (survive reboots)

---

## API

Full OpenAPI 3.0 spec is in [`api.yaml`](api.yaml). Open [`swagger.html`](swagger.html) in a browser for interactive docs — it will prompt for the device IP on first load.

### Quick reference

| Method | Path | Description |
|---|---|---|
| `GET` | `/api/status` | Full status JSON (temp, humidity, AC state, last command, thresholds) |
| `POST` | `/api/power/on` | Fire IR ON |
| `POST` | `/api/power/off` | Fire IR OFF |
| `GET` | `/api/config?on_at=33&off_at=25` | Update & save thresholds |
| `GET` | `/auto/on` | Enable auto thermostat |
| `GET` | `/auto/off` | Disable auto thermostat |

#### `/api/status` response

```json
{
  "last_command": "off",
  "ac": "off",
  "auto": true,
  "temp": 26.8,
  "humidity": 52.3,
  "on_at": 33.0,
  "off_at": 25.0,
  "ip": "192.168.1.230"
}
```

---

## Home Assistant integration

The device is designed to act as an IR fallback when the native Bosch HomeCom integration is offline. Add the following to your HA `configuration.yaml`:

```yaml
sensor:
  - platform: rest
    resource: http://<ESP32_IP>/api/status
    name: ir_last_command
    value_template: "{{ value_json.last_command }}"
    scan_interval: 30

rest_command:
  bosch_ir_backup_on:
    url: "http://<ESP32_IP>/api/power/on"
    method: POST
  bosch_ir_backup_off:
    url: "http://<ESP32_IP>/api/power/off"
    method: POST
```

Then in an automation, call `rest_command.bosch_ir_backup_on` / `rest_command.bosch_ir_backup_off` as the fallback action when the primary Bosch climate entity is unavailable.

---

## Serial monitor

Connect at **115200 baud**. Temperature is logged every 10 seconds regardless of auto mode:

```
IP: 192.168.1.230
Thresholds: ON>=33.0 OFF<=25.0
Ready
[temp] 26.8 C  52%  ac=off  auto=on
[temp] 26.8 C  52%  ac=off  auto=on
[auto] ON at 33.1C
[auto] OFF at 24.9C
```

---

## IR protocol

The Bosch Climate 3000i uses the **Bosch144** protocol (144-bit / 18-byte frames, 38 kHz carrier) as implemented in [IRremoteESP8266](https://github.com/crankyoldgit/IRremoteESP8266). The ON command uses a fixed native state byte sequence captured from the original remote; the OFF command uses the library's `kBosch144Off` constant. Raw timing arrays are also included as a fallback.

---

## License

MIT

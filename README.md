# Smart Environmental Logger 🌡️💨

My project for **OBE/IBM 5043 Advanced Embedded Systems** (UTP, Sep 2026).

It's a small indoor air monitor built on a **Seeed XIAO ESP32-C3**. It reads
temperature, humidity and air quality, shows them on an OLED, and sends them to
**ESP RainMaker** so I can check them from my phone anywhere. If the room gets
too hot or the air goes bad, the buzzer goes off and my phone gets a push
notification. There's also a "fan" I can switch from the app or by just asking
Google Home.

📄 **Web report:** https://sashakhoo.github.io/smart-env-logger/
🎥 **Demo video:** https://youtu.be/fyWwZgqYHM4  
🧪 **Wokwi simulation:** https://wokwi.com/projects/483497767479797761

---

## What it does

| Feature | How |
|---|---|
| Live readings in the RainMaker app | Temperature, humidity, air index (0–500) |
| Remote control | Fan on/off, alarm on/off, adjustable alarm limits (sliders) |
| Push notifications | e.g. *"Warning! High Temperature Detected: 40.0°C"* |
| Voice control | "Alexa, turn on the fan" · "Hey Google, what's the temperature?" |
| OTA updates | Upload a new `.bin` in the RainMaker dashboard, the board updates itself |
| Dashboard | Espressif Insights – logs, crashes, heap, Wi-Fi signal |
| Auto recovery | Comes back online by itself after a power cut or router reboot |
| Re-handshake button | Short press = reconnect Wi-Fi, hold 5 s = set up a new Wi-Fi |

## Hardware

| Part | XIAO pin | GPIO |
|---|---|---|
| DHT22 data (10k pull-up to 3V3) | D10 | 10 |
| MQ-135 AO (through 10k/20k divider) | D2 | 4 |
| OLED SDA / SCL | D4 / D5 | 6 / 7 |
| Fan LED (or relay) + 330Ω | D1 | 3 |
| Alarm LED (red) + 330Ω | D3 | 5 |
| Active buzzer (via 2N2222) | D6 | 21 |
| Wi-Fi re-handshake button | D7 | 20 |
| Local fan toggle | BOOT button | 9 |

MQ-135 VCC goes to **5V** (the heater needs it), which is why AO needs the
divider – 5 V × 20k/30k ≈ 3.3 V max into the ADC.

Wiring diagram and block diagram are in [`docs/images/`](docs/images/).

## How the firmware is organised

```
main/
├── main.c           start-up: NVS, RTOS objects, Wi-Fi, RainMaker, Insights
├── app_config.h     all limits, timings, priorities and shared types
├── sensors.c        Task 1 – DHT22 + MQ-135 every 2 s
├── cloud.c          Task 2 cloud · Task 3 push alerts · Task 4 voice/app · Task 5 OTA
├── connectivity.c   Wi-Fi recovery task + button handling
└── ui.c             OLED display task, buzzer, LEDs
components/
├── board/           pin map + GPIO helpers
├── dht22/           my bit-banged DHT22 driver
└── oled/            small SSD1306 text driver
```

### FreeRTOS tasks

| Task | Prio | Waits on | Job |
|---|---|---|---|
| `wifi_recovery` | 6 | event group | reconnect with back-off, re-handshake, re-provision |
| `buttons` | 6 | task notification (ISR) | short/long press detection |
| `control` (Task 4) | 5 | `g_ctrl_q` | fan / alarm / limits from app, voice or BOOT |
| `sensor` (Task 1) | 4 | `vTaskDelayUntil` 2 s | read sensors, detect threshold crossings |
| `notify` (Task 3) | 4 | `g_alert_q` | buzzer + LED + push alert (1 per minute max) |
| `cloud` (Task 2) | 3 | `g_sample_q` + `EVT_CLOUD_UP` | report readings to RainMaker |
| `ota` (Task 5) | 3 | `g_ota_q` | OTA status on OLED |
| `display` | 2 | notification / 1 s | redraw OLED |

No task uses a blocking delay to wait for something – they all block on a
queue, a notification or an event group. The only timed wait is the 2 s sensor
period (the DHT22 can't go faster).

## Folder layout

This folder **is** the ESP-IDF project – open this folder itself in VS Code.

| Item | What it is |
|---|---|
| `main/` | Firmware source, `main/main.c` is the entry point |
| `components/` | Board pin map, DHT22 and OLED drivers |
| `prebuilt_binaries/` | Already-compiled firmware – flash it without building |
| `wokwi_simulation/` | `sketch.ino` + `diagram.json` (breadboard layout) for wokwi.com |
| `.vscode/settings.json` | Sets the ESP-IDF extension target to ESP32-C3 |

Tested: compiles with **ESP-IDF v5.3.2 and v6.0.2** for **esp32c3** with no errors.

## Build and flash in VS Code (ESP-IDF extension)

1. **File → Open Folder…** → choose **this folder** (the one with `CMakeLists.txt`).
2. Status bar: set the target to **esp32c3** (already set by `.vscode/settings.json` and `sdkconfig.defaults`).
3. Click **Build**, then **Flash** (UART), then **Monitor**.

The first build needs internet: the RainMaker components are downloaded automatically.
If an old `build` folder or `sdkconfig` from another ESP-IDF version exists, delete both and build again.

Terminal instead:

```bash
idf.py set-target esp32c3
idf.py build
idf.py -p PORT flash monitor
```

## Flash the prebuilt firmware (no build needed)

```bash
pip install esptool
cd prebuilt_binaries
esptool.py --chip esp32c3 -p PORT -b 460800 write_flash 0x0 smart_env_logger_merged.bin
```

PORT on a Mac looks like `/dev/cu.usbmodem1101` (`ls /dev/cu.usb*`), on Windows like `COM5`.
If the board isn't detected: hold **BOOT**, tap **RESET**, release **BOOT**.
For RainMaker OTA, upload `smart_env_logger.bin` (not the merged one) in the RainMaker dashboard.

## Wokwi simulation

wokwi.com → New Project → **ESP32-C3** → paste `wokwi_simulation/sketch.ino` and `diagram.json` → ▶ Start.
Type `status`, `fan on`, `ota` … in the serial monitor.

## Things that tripped me up

- **MQ-135 readings drift a lot for the first minute** – the heater needs to
  warm up. The firmware ignores air alerts for 60 s after boot.
- **GPIO2/8/9 are strapping pins** on the C3, so I kept sensors off them.
  The BOOT button (GPIO9) is fine to use as an input *after* boot.
- **Push notification spam** – the first version sent an alert every 2 s while
  it was hot. Now it only alerts when the limit is *crossed*, with hysteresis
  and a 1-minute cooldown.
- **Calibration** – the air index is a simple linear map (see `sensors.c`), not
  real ppm. Tweak `MQ_MV_CLEAN` for your own sensor and push it with OTA.

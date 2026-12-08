# AVERA V2 Firmware (`xiao_esp32c3`)

Production firmware for the **Seeed Studio XIAO ESP32-C3** wearable with **MAX30102** (optical PPG), **ADXL345** (3-axis accelerometer), **TMP117** (sensor/skin-contact temperature), and optional **MAX17048** battery fuel gauge.

## Hardware Configuration
- **I2C Bus:** `SDA = GPIO3 (D1)`, `SCL = GPIO7 (D5)` at `100 kHz` (`25 ms` timeout, automatic 9-clock bus recovery)
- **I2C Addresses:** `MAX30102 = 0x57`, `ADXL345 = 0x53`, `TMP117 = 0x48`, `MAX17048 = 0x36` (optional)

## Building & Flashing

### Option A: PlatformIO (CLI or VS Code)
```bash
cd Avera-Firmware/firmware/xiao_esp32c3
pio run -t upload
pio device monitor -b 115200
```

### Option B: Arduino IDE / `arduino-cli`
Open `firmware/xiao_esp32c3/xiao_esp32c3.ino` with board **XIAO_ESP32C3** (`USB CDC On Boot: Enabled`, `Partition Scheme: Minimal SPIFFS (1.9MB APP with OTA/128KB SPIFFS)`) and upload, or run:
```bash
arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32C3:CDCOnBoot=default,PartitionScheme=min_spiffs Avera-Firmware/firmware/xiao_esp32c3
arduino-cli upload --fqbn esp32:esp32:XIAO_ESP32C3:CDCOnBoot=default,PartitionScheme=min_spiffs -p COM10 Avera-Firmware/firmware/xiao_esp32c3
```

## Serial Debugging Commands (`115200` baud)
Send newline-terminated text or JSON commands:
- `help` — list CLI commands
- `hello` — emit Protocol v2 hello packet
- `status` — inspect sensor health (`max30102`, `adxl345`, `tmp117`, `max17048`), step count, BLE/Wi-Fi state
- `scan` — run live I2C bus scan on `SDA=3, SCL=7`
- `raw on` / `raw off` — toggle 10 Hz batched PPG + IMU waveform NDJSON lines
- `steps reset` — reset step counter
- `reinit` — re-probe and re-initialize I2C sensors
- `{"cmd":"set_wifi","enabled":true,"ssid":"YOUR_SSID","pass":"YOUR_PASS"}` — configure optional Wi-Fi in NVS
- `wifi off` — turn Wi-Fi radio off to conserve power

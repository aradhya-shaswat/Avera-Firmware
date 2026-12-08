# AVERA-Firmware

Embedded firmware for **AVERA V2**, a wearable physiological monitoring platform built on the **Seeed Studio XIAO ESP32-C3**.

## Repository Structure

```text
Avera-Firmware/
├── README.md
├── docs/
│   ├── communication.md        # Firmware architecture & transport overview
│   └── hardware.md             # Pinout, I2C map, power, and physical limitations
├── protocol/
│   ├── device-protocol-v2.md   # Authoritative Protocol v2.0 (BLE, Serial, Wi-Fi)
│   └── serial-v1.md            # Legacy Protocol v1 (AVERA-UNO-DEV DHT11)
└── firmware/
    ├── uno_env_dev/
    │   └── uno_env_dev.ino     # Original sensor bring-up validation sketch
    └── xiao_esp32c3/
        ├── platformio.ini      # PlatformIO build configuration
        ├── xiao_esp32c3.ino    # Arduino IDE / arduino-cli bridge sketch
        ├── README.md           # Flashing & serial CLI quick reference
        └── src/
            ├── main.cpp
            ├── app/            # Non-blocking acquisition & command orchestrator
            ├── config/         # pins.h (SDA=3, SCL=7) & firmware_config.h
            ├── protocol/       # Packed BLE GATT structs & UUID constants
            ├── sensors/        # i2c_bus, max30102, adxl345, tmp117 drivers
            ├── processing/     # heart_rate, spo2, activity DSP pipelines
            ├── connectivity/   # ble_service, wifi_service, serial_protocol
            ├── power/          # Watchdog, optional MAX17048, deep sleep
            ├── storage/        # NVS config/Wi-Fi persistence (Preferences)
            └── device/         # Shared DeviceSnapshot & diagnostic state
```

## Hardware Configuration
- **Microcontroller:** Seeed Studio XIAO ESP32-C3
- **I2C Bus:** `SDA = GPIO3`, `SCL = GPIO7` (`100 kHz`, `25 ms` timeout, automatic 9-clock bus recovery)
- **Connected Breakout Sensors:**
  - `MAX30102` (`0x57`): Red (660 nm) + IR (880 nm) optical PPG
  - `ADXL345` (`0x53`): 3-axis accelerometer (`±4g`, configurable 25/50/100 Hz)
  - `TMP117` (`0x48`): Sensor / skin-contact temperature (not core body temperature)
- **Optional Fuel Gauge:** `MAX17048` (`0x36`, probed dynamically; battery remains `null` if absent)

## Flashing & Debugging

See [`firmware/xiao_esp32c3/README.md`](firmware/xiao_esp32c3/README.md) for PlatformIO and `arduino-cli` commands, and [`protocol/device-protocol-v2.md`](protocol/device-protocol-v2.md) for the full BLE GATT, USB Serial NDJSON, and Wi-Fi REST/SSE specification shared with `Avera-Console`.

# AVERA V2 Firmware Architecture & Communication Guide

## 1. Repository Overview

`Avera-Firmware` contains the microcontroller firmware for the AVERA wearable ecosystem:

- `firmware/uno_env_dev/uno_env_dev.ino` — Preserved original hardware bring-up validation sketch (MAX30102 + ADXL345 + TMP117 raw CSV test).
- `firmware/xiao_esp32c3/` — Modular AVERA V2 production firmware targeting the **Seeed XIAO ESP32-C3** (compiles with both **PlatformIO** and **Arduino IDE / `arduino-cli`**).
- `protocol/device-protocol-v2.md` — Authoritative Protocol v2.0 contract shared with `Avera-Console`.
- `protocol/serial-v1.md` — Legacy Protocol v1 specification for the Arduino Uno DHT11 development rig.
- `docs/hardware.md` — Hardware pinout, sensor addresses, power notes, and physical limitations.

## 2. Firmware Module Layout (`firmware/xiao_esp32c3/`)

```text
firmware/xiao_esp32c3/
├── platformio.ini             # PlatformIO config for seeed_xiao_esp32c3
├── xiao_esp32c3.ino           # Arduino IDE / arduino-cli sketch entry bridge
├── README.md                  # Flashing, debugging, and CLI instructions
└── src/
    ├── main.cpp               # PlatformIO entry point
    ├── app/
    │   ├── firmware_app.h     # Main non-blocking scheduler & lifecycle
    │   └── firmware_app.cpp
    ├── config/
    │   ├── pins.h             # SDA=3, SCL=7, I2C addresses
    │   └── firmware_config.h  # Versions, defaults, tunable thresholds, NVS struct
    ├── protocol/
    │   └── device_protocol.h  # Binary BLE packet structures & UUID constants
    ├── sensors/
    │   ├── i2c_bus.h/.cpp     # Bus init, timeouts, probing, 9-clock recovery
    │   ├── max30102.h/.cpp    # FIFO burst reader, ring buffer, finger/contact detection
    │   ├── adxl345.h/.cpp     # Non-blocking 3-axis accel + ODR config + error recovery
    │   └── tmp117.h/.cpp      # Non-blocking sensor/skin-contact temp + EMA smoothing
    ├── processing/
    │   ├── heart_rate.h/.cpp  # DC removal, bandpass, adaptive peak/PPI & quality score
    │   ├── spo2.h/.cpp        # Red/IR AC/DC ratio-of-ratios SpO2 estimation & gating
    │   └── activity.h/.cpp    # Gravity tracking, variance intensity, step counter
    ├── connectivity/
    │   ├── ble_service.h/.cpp     # GATT Server (DIS, HRS, BAS*, AVERA Custom v2)
    │   ├── wifi_service.h/.cpp    # Optional NVS-configured Wi-Fi + HTTP/SSE/OTA server
    │   └── serial_protocol.h/.cpp # USB CDC NDJSON v2 + interactive debug commands
    ├── power/
    │   └── power_manager.h/.cpp   # Optional MAX17048, TWDT watchdog, deep sleep
    ├── storage/
    │   └── nvs_config.h/.cpp      # ESP32 Preferences persistence (settings + Wi-Fi creds)
    └── device/
        └── device_status.h/.cpp   # Shared DeviceSnapshot, diagnostics, error tracking
```

## 3. How Firmware & Avera-Console Synchronize

See [`protocol/device-protocol-v2.md`](../protocol/device-protocol-v2.md) for byte-level layouts and JSON schemas.

- **Primary Wireless (BLE):** `Avera-Console` connects via Web Bluetooth (`WebBluetoothAdapter`) to service `a4e70001-f25b-4b10-8b9a-7a56113b0001`, subscribes to batched binary `rawPpg`, `accelerometer`, `heartRate`, `pulseIntervals`, `spO2`, `skinTemperature`, and JSON `deviceStatus` / `deviceConfig`.
- **Wired USB Serial:** `Avera-Console` connects via Web Serial (`WebSerialAdapter`) at `115200` baud and parses `v: 2` NDJSON `hello`, `telemetry`, `waveform`, `sensor_error`, and `config_ack` packets (while retaining full `v: 1` compatibility for `AVERA-UNO-DEV`).
- **Optional Wi-Fi (LAN Fallback & Diagnostics):** For browsers without Web Bluetooth (Firefox, Safari, iOS) or wireless diagnostics, enabling Wi-Fi exposes `/api/v2/stream` (SSE), `/api/v2/telemetry`, `/api/v2/status`, and `/api/v2/config`, consumed by `WifiAdapter` in `Avera-Console`.

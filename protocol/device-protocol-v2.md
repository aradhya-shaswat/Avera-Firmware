# AVERA Device Protocol v2.0

**Protocol Version:** `2.0` (`v: 2`)  
**Status:** Active (AVERA V2 — XIAO ESP32-C3 + Breakout/Custom Hardware)  
**Legacy Compatibility:** Protocol `1` (`v: 1`) remains supported in `Avera-Console` for the `AVERA-UNO-DEV` Arduino Uno + DHT11 serial rig (`protocol/serial-v1.md`).

---

## 1. Purpose & Design Principles

This document defines the authoritative communication contract between **Avera-Firmware** (`XIAO ESP32-C3`) and **Avera-Console** across three transports:

1. **Bluetooth Low Energy (BLE GATT)** — Primary wireless wearable interface for Web Bluetooth browsers (Chrome/Edge). Uses compact little-endian binary telemetry packets for high-frequency streams (`rawPpg`, `accelerometer`) and JSON characteristics for configuration and diagnostics.
2. **USB CDC Serial (115200 baud, NDJSON)** — Deterministic wired telemetry, diagnostics, and command interface for development, validation, and browsers/hosts without Web Bluetooth.
3. **Wi-Fi HTTP + SSE (Optional, Disabled by Default)** — On-demand LAN telemetry, diagnostics, configuration, and OTA updates when enabled and provisioned by the user via BLE or Serial. Credentials are never hardcoded.

### Core Semantic Guarantees
- **No Fabricated Readings:** Unconnected or failed sensors emit `valid: false` / `null` (or omit invalid metric updates). Raw optical ADC counts (`red`, `ir`) are never reported as BPM or SpO₂.
- **TMP117 Temperature Semantics:** TMP117 measures **sensor / skin-contact temperature** (the temperature of the sensor IC in thermal contact with the enclosure/skin). It is **not** core body temperature and must always be tagged as skin-contact sensor temperature (`skin_contact_sensor`), subject to ambient coupling and placement effects.
- **Battery Honesty:** `battery_percent` is `null` (unavailable) unless a battery monitor (e.g., MAX17048 at `0x36`) is physically detected on the I2C bus.
- **Signal Quality & Validity:** Heart rate and SpO₂ always carry explicit `valid`, `quality` (`invalid | poor | fair | good | excellent`), and `confidence` (`0.0–1.0`) metadata.

---

## 2. Device Identification

- **Device ID Format:** `AVERA-V2-XXXX` (derived from the last 4 uppercase hex characters of the ESP32-C3 eFuse MAC address, e.g., `AVERA-V2-1AD8`).
- **BLE Advertised Name:** `AVERA-V2-XXXX` (matches `AVERA` name prefix filter).
- **Hardware Target:** `XIAO-ESP32C3` (Seeed Studio XIAO ESP32-C3).
- **Protocol Version:** `"2.0"` (`v: 2`).

---

## 3. BLE GATT Specification

### 3.1 Standard Adopted Services
| Service | UUID | Characteristics | Notes |
|---|---|---|---|
| Device Information | `0x180A` | `0x2A29` Manufacturer (`"AVERA"`), `0x2A24` Model (`"AVERA-V2"`), `0x2A25` Serial (`AVERA-V2-XXXX`), `0x2A26` Firmware Rev, `0x2A27` Hardware Rev (`"XIAO-ESP32C3"`) | Read |
| Heart Rate | `0x180D` | `0x2A37` Heart Rate Measurement (`[0x00, bpm_uint8]`) | Notifies only when `heart_rate.valid == true` |
| Battery Service | `0x180F` | `0x2A19` Battery Level (`uint8 0..100`) | Registered only when battery fuel gauge (`MAX17048`) is detected |

### 3.2 AVERA Custom Telemetry & Control Service
**Service UUID:** `a4e70001-f25b-4b10-8b9a-7a56113b0001`  
Recommended negotiated ATT MTU: `247` bytes (minimum `185` bytes for JSON config/status packets).

| Name | UUID | Props | Format & Little-Endian Byte Layout |
|---|---|---|---|
| `rawPpg` | `a4e70002-f25b-4b10-8b9a-7a56113b0001` | Notify | `[ver:u8 (=2), seq:u8, count:u8]` + `count * [red:u32, ir:u32]` (`3 + 8*N` bytes, typically `N=5..10`) |
| `accelerometer` | `a4e70003-f25b-4b10-8b9a-7a56113b0001` | Notify | `[ver:u8 (=2), seq:u8, count:u8]` + `count * [x_mg:i16, y_mg:i16, z_mg:i16]` (`3 + 6*N` bytes, `1000 mg = 1 g`) |
| `skinTemperature` | `a4e70004-f25b-4b10-8b9a-7a56113b0001` | Read, Notify | `[temp_c:f32 (4B), valid:u8 (1B), flags:u8 (1B)]` (`flags`: bit0=skin-range plausible, bits1..3=quality 0..4) |
| `heartRate` | `a4e70005-f25b-4b10-8b9a-7a56113b0001` | Read, Notify | `[bpm:u8, conf_pct:u8 (0..100), quality:u8 (0..4), flags:u8 (b0=valid,b1=finger,b2=motion), ppi_ms:u16]` (6 bytes) |
| `pulseIntervals` | `a4e70006-f25b-4b10-8b9a-7a56113b0001` | Notify | `[interval_ms:u16, artifact_flag:u8]` (3 bytes, emitted per valid beat) |
| `spO2` | `a4e70007-f25b-4b10-8b9a-7a56113b0001` | Read, Notify | `[spo2_pct:u8, conf_pct:u8, quality:u8 (0..4), flags:u8 (b0=valid,b1=estimate,b2=finger), ratio_x1000:u16]` (6 bytes) |
| `protocolVersion` | `a4e70008-f25b-4b10-8b9a-7a56113b0001` | Read | UTF-8 JSON: `{"protocol_version":"2.0","firmware_version":"0.2.0","hardware":"XIAO-ESP32C3","device_id":"AVERA-V2-XXXX"}` |
| `batteryVoltage` | `a4e70009-f25b-4b10-8b9a-7a56113b0001` | Read, Notify | `[available:u8 (0\|1), percent:u8 (0..100 or 255), mv:u16, charging:u8]` (5 bytes) |
| `deviceConfig` | `a4e7000a-f25b-4b10-8b9a-7a56113b0001` | Read, Write, Notify | UTF-8 JSON config/command request & response (<= 240 bytes) |
| `deviceStatus` | `a4e7000b-f25b-4b10-8b9a-7a56113b0001` | Read, Notify | UTF-8 JSON compact diagnostics, step count, activity, Wi-Fi state (<= 240 bytes) |

#### Quality Enum Mapping
`0` = `invalid`, `1` = `poor`, `2` = `fair`, `3` = `good`, `4` = `excellent`.

---

## 4. USB Serial Protocol (`v: 2`, 115200 8-N-1 NDJSON)

Each message is a single UTF-8 JSON object terminated by `\n`.

### 4.1 `hello` Packet (Sent on boot and on `{"cmd":"hello"}`)
```json
{
  "protocol_version": "2.0",
  "v": 2,
  "type": "hello",
  "device": "AVERA-V2-1AD8",
  "firmware": "0.2.0",
  "hardware": "XIAO-ESP32C3",
  "uptime_ms": 1520
}
```

### 4.2 `telemetry` Packet (Periodic 1 Hz summary + sensor diagnostics)
```json
{
  "protocol_version": "2.0",
  "v": 2,
  "type": "telemetry",
  "device": {
    "id": "AVERA-V2-1AD8",
    "firmware_version": "0.2.0",
    "hardware": "XIAO-ESP32C3",
    "battery_percent": null,
    "connection": "serial"
  },
  "seq": 12,
  "uptime_ms": 24000,
  "sensors": {
    "heart_rate": { "value": 72, "valid": true, "quality": "good", "confidence": 0.88, "ppi_ms": 833 },
    "spo2": { "value": 98, "valid": true, "quality": "good", "confidence": 0.85, "is_estimate": true },
    "temperature": { "value": 33.4, "unit": "celsius", "valid": true, "placement": "skin_contact_sensor" },
    "accelerometer": {
      "x": 0.12, "y": -0.04, "z": 9.78, "unit": "m/s2",
      "x_g": 0.012, "y_g": -0.004, "z_g": 0.997,
      "steps": 42, "activity": "sedentary", "moving": false
    },
    "ppg": { "red": 64210, "ir": 84120, "finger_detected": true, "signal_quality": "good" }
  },
  "diagnostics": {
    "max30102": "ok",
    "adxl345": "ok",
    "tmp117": "ok",
    "max17048": "missing",
    "i2c_errors": 0
  },
  "timestamp_ms": 24000
}
```
When a metric cannot be reliably calculated (e.g., no finger contact, poor SNR, or disconnected sensor), `value` is `null` and `valid` is `false`.

### 4.3 `waveform` Packet (Batched high-rate raw samples @ 10 Hz when enabled)
```json
{
  "v": 2,
  "type": "waveform",
  "device": "AVERA-V2-1AD8",
  "uptime_ms": 24100,
  "ppg_hz": 50,
  "imu_hz": 50,
  "ppg": [[64210, 84120], [64245, 84160]],
  "imu": [[12, -4, 997], [15, -3, 995]]
}
```
(`imu` entries are integer millig `[x_mg, y_mg, z_mg]`.)

### 4.4 `sensor_error` Packet
```json
{
  "v": 2,
  "type": "sensor_error",
  "device": "AVERA-V2-1AD8",
  "sensor": "MAX30102",
  "code": "I2C_READ_FAILED",
  "uptime_ms": 51200
}
```

---

## 5. Configuration & Control Commands (BLE `deviceConfig`, Serial RX, Wi-Fi `POST /api/v2/config`)

JSON commands accepted across all three transports:
- `{"cmd":"get_config"}` — Returns current configuration (`ppg_hz`, `accel_hz`, `temp_ms`, `led_amp`, `raw_ppg`, `raw_imu`, `wifi_enabled`, `wifi_ssid`, `wifi_connected`).
- `{"cmd":"set_config","ppg_hz":50,"accel_hz":50,"temp_ms":1000,"led_amp":31,"raw_ppg":true,"raw_imu":true}` — Updates sampling/streaming settings and persists them to NVS (`Preferences`).
- `{"cmd":"set_wifi","enabled":true,"ssid":"MyNetwork","pass":"MyPassword"}` — Saves Wi-Fi credentials to NVS (never hardcoded) and connects or disconnects immediately.
- `{"cmd":"wifi_disconnect"}` — Disables Wi-Fi radio to save power.
- `{"cmd":"get_status"}` — Emits an immediate `status` JSON snapshot.
- `{"cmd":"reset_steps"}` — Resets step counter to `0`.
- `{"cmd":"reinit_sensors"}` — Probes and re-initializes I2C sensors cleanly.
- `{"cmd":"deep_sleep","sec":60}` — Gracefully shuts down sensors and radios, entering ESP32-C3 deep sleep for `sec` seconds (0 = until reset/wake pin).

---

## 6. Wi-Fi HTTP + SSE API (Optional, Disabled by Default)

When Wi-Fi is enabled by user configuration, the device hosts an HTTP server on port `80` (and mDNS `<device_id_lowercase>.local`) with CORS enabled for `Avera-Console`:
- `GET /api/v2/status` — Device info, protocol version, sensor health, Wi-Fi RSSI, uptime.
- `GET /api/v2/telemetry` — Latest JSON `telemetry` object (Section 4.2).
- `GET /api/v2/stream` — `text/event-stream` (SSE) emitting `telemetry` and `waveform` JSON events in real time.
- `GET /api/v2/config` — Returns non-secret device configuration (`wifi_ssid` returned, `wifi_pass` never exposed!).
- `POST /api/v2/config` — Applies JSON control/configuration commands (Section 5).
- `POST /api/v2/ota` — Multipart firmware binary update (`Update.h`) when OTA updates are explicitly performed.

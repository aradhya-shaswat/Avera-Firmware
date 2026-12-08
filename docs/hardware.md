# AVERA V2 Hardware Documentation

## 1. Target Microcontroller
- **Board:** Seeed Studio XIAO ESP32-C3
- **SoC:** ESP32-C3FN4 (32-bit RISC-V single-core @ 160 MHz, 4 MB Flash, 400 KB SRAM)
- **Radios:** Bluetooth 5.0 LE + 2.4 GHz Wi-Fi 802.11 b/g/n (shared RF front-end)
- **USB Interface:** Native USB CDC Serial / JTAG (`GPIO18`, `GPIO19`) at `115200` baud

## 2. Connected I2C Bus & Pinout

The breakout prototype and firmware use a single shared I2C bus on the XIAO ESP32-C3:

| Function | Firmware Macro | ESP32-C3 GPIO | XIAO Silkscreen |
|---|---|---|---|
| I2C SDA | `SDA_PIN` | `GPIO3` | `D1` |
| I2C SCL | `SCL_PIN` | `GPIO7` | `D5` |

- Default I2C bus clock: `100 kHz` (`I2C_BUS_FREQ_HZ = 100000`, configurable in `firmware_config.h` for short breakout wiring vs `400 kHz` custom PCB).
- I2C transaction timeout: `25 ms` (`Wire.setTimeOut(25)`) to guarantee non-blocking behavior and watchdog compliance if a breakout wire disconnects.
- Bus recovery: 9-clock SCL recovery routine runs on initialization or repeated bus lockups.

## 3. Sensor Inventory & I2C Addresses

| Sensor | Function | I2C Address | Status in Prototype | Notes / Limitations |
|---|---|---|---|---|
| **MAX30102** | Dual-wavelength PPG (Red 660 nm, IR 880 nm) for heart rate & SpO₂ | `0x57` | Connected (Breakout) | Requires steady finger/skin contact; sensitive to motion artifacts. SpO₂ without pulse-oximeter calibration rig is an **estimate**. |
| **ADXL345** | 3-axis MEMS accelerometer (±4g, 25/50/100 Hz) | `0x53` | Connected (Breakout) | Reports both `m/s²` and `g`. Used for motion intensity, step counting, and PPG motion-artifact flagging. |
| **TMP117** | High-accuracy digital temperature sensor (±0.1 °C) | `0x48` | Connected (Breakout) | Measures **sensor / skin-contact temperature**, **NOT core body temperature**. |
| **MAX17048** | LiPo fuel gauge (SOC % & voltage) | `0x36` | Optional (Custom PCB V2) | Not present on the 3-sensor breakout prototype. Firmware probes `0x36`; when absent, `battery_percent` stays `null` (never fabricated). |

## 4. Power & Thermal Considerations
- **Breakout Prototype Power:** Powered via XIAO USB-C (5 V -> 3.3 V onboard LDO) or 3.7 V LiPo connected to XIAO battery pads.
- **BLE vs Wi-Fi Power:** BLE is always active for peripheral discovery/streaming (`~15–30 mA` active average). Wi-Fi draws significantly more current (`~80–160 mA+` peaks) and generates heat near the PCB/TMP117; therefore **Wi-Fi is OFF by default** and only enabled when configured by the user.
- **Deep Sleep:** `power_manager` puts MAX30102 into hardware shutdown, ADXL345 into standby, TMP117 into shutdown mode, and stops radios before calling `esp_deep_sleep_start()`.

## 5. Known Hardware Limitations
1. **No Battery Gauge on Breakout Build:** Without MAX17048 or a resistor divider ADC circuit on the battery rail, battery SoC cannot be measured directly over USB/LDO.
2. **TMP117 Self-Heating & Ambient Coupling:** Breakout PCB thermal mass and ESP32-C3 RF activity warm the board slightly when in contact with air; skin-contact readings must be interpreted relative to a personal baseline rather than as core clinical temperature.
3. **Motion Sensitivity on Optical PPG:** MAX30102 on a wrist/upper-arm or loose finger breakout suffers large baseline shifts during motion; ADXL345 variance gates invalid/poor-quality HR and SpO₂ epochs.
4. **SpO₂ Uncalibrated Ratio Curve:** Uses standard Maxim/empirical Red/IR AC/DC ratio-of-ratios (`R`), which has not been clinically calibrated against arterial blood gas (ABG) / CO-oximetry for this specific enclosure optical geometry.

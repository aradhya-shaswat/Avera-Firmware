#pragma once

#include <stdint.h>
#include <stddef.h>

// =============================================================================
// AVERA V2 Firmware Configuration & Constants
// =============================================================================

#ifndef AVERA_FW_VERSION
#define AVERA_FW_VERSION "0.2.0"
#endif

#define AVERA_PROTOCOL_VERSION "2.0"
#define AVERA_PROTOCOL_NUM     2
#define AVERA_HW_NAME          "XIAO-ESP32C3"
#define AVERA_MANUFACTURER     "AVERA"
#define AVERA_MODEL_NAME       "AVERA-V2"
#define AVERA_BLE_PREFIX       "AVERA-V2-"

// Serial baud rate (USB CDC)
#define AVERA_SERIAL_BAUD      115200UL

// I2C bus configuration
#define I2C_BUS_FREQ_HZ        100000UL
#define I2C_TIMEOUT_MS         25
#define I2C_MAX_CONSEC_ERRORS  10
#define SENSOR_RECOVER_MS      3000UL

// Watchdog timeout (seconds)
#define AVERA_WDT_TIMEOUT_SEC  10

// MAX30102 defaults & finger/contact detection thresholds
#define PPG_DEFAULT_RATE_HZ    50
#define PPG_DEFAULT_LED_AMP    0x1F
#define PPG_SAMPLE_AVG         4
#define PPG_PULSE_WIDTH_US     411
#define PPG_ADC_RANGE          4096
#define PPG_SATURATION_COUNT   258000UL
#define PPG_FINGER_IR_ENTER    12000UL
#define PPG_FINGER_IR_EXIT     8000UL
#define PPG_FINGER_RED_MIN     3000UL
#define PPG_CONTACT_HOLD_MS    400UL

// ADXL345 defaults
#define ACCEL_DEFAULT_RATE_HZ  50

// TMP117 defaults
#define TEMP_DEFAULT_INTERVAL_MS 1000UL
#define TEMP_EMA_ALPHA           0.25f
#define TEMP_HW_MIN_C            -40.0f
#define TEMP_HW_MAX_C            85.0f
#define TEMP_SKIN_MIN_C          20.0f
#define TEMP_SKIN_MAX_C          42.0f

// Telemetry & BLE dispatch intervals
#define SERIAL_TELEMETRY_MS    1000UL
#define SERIAL_WAVEFORM_MS     100UL
#define BLE_VITALS_NOTIFY_MS   1000UL
#define BLE_STATUS_NOTIFY_MS   2000UL
#define BLE_PPG_BATCH_SIZE     5
#define BLE_IMU_BATCH_SIZE     5

// NVS persistence namespace
#define AVERA_NVS_NAMESPACE    "avera_v2"

// Wi-Fi limits (never hardcoded; disabled by default)
#define WIFI_SSID_MAX_LEN      33
#define WIFI_PASS_MAX_LEN      65
#define WIFI_CONNECT_TIMEOUT_MS 15000UL

struct AveraRuntimeConfig {
  uint16_t ppgRateHz;       // 25, 50, or 100
  uint16_t accelRateHz;     // 25, 50, or 100
  uint32_t tempIntervalMs;  // 500..60000
  uint8_t  ppgLedAmp;       // 0x05..0xFF
  bool     streamRawPpg;    // BLE raw PPG notify
  bool     streamRawImu;    // BLE raw IMU notify
  bool     serialRawStream; // Serial waveform NDJSON packets
  bool     wifiEnabled;     // Optional Wi-Fi (false by default)
  char     wifiSsid[WIFI_SSID_MAX_LEN];
  char     wifiPass[WIFI_PASS_MAX_LEN];
};

inline void averaConfigSetDefaults(AveraRuntimeConfig& cfg) {
  cfg.ppgRateHz       = PPG_DEFAULT_RATE_HZ;
  cfg.accelRateHz     = ACCEL_DEFAULT_RATE_HZ;
  cfg.tempIntervalMs  = TEMP_DEFAULT_INTERVAL_MS;
  cfg.ppgLedAmp       = PPG_DEFAULT_LED_AMP;
  cfg.streamRawPpg    = true;
  cfg.streamRawImu    = true;
  cfg.serialRawStream = true;
  cfg.wifiEnabled     = false;
  cfg.wifiSsid[0]     = '\0';
  cfg.wifiPass[0]     = '\0';
}

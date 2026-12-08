#pragma once

#include <stdint.h>

// =============================================================================
// AVERA Device Protocol v2.0 Constants & Packed BLE Packet Definitions
// Authoritative spec: Avera-Firmware/protocol/device-protocol-v2.md
// =============================================================================

// BLE Standard Service UUIDs (16-bit)
#define BLE_UUID_DIS_SERVICE       "180A"
#define BLE_UUID_HRS_SERVICE       "180D"
#define BLE_UUID_BAS_SERVICE       "180F"

#define BLE_UUID_DIS_MANUFACTURER  "2A29"
#define BLE_UUID_DIS_MODEL         "2A24"
#define BLE_UUID_DIS_SERIAL        "2A25"
#define BLE_UUID_DIS_FW_REV        "2A26"
#define BLE_UUID_DIS_HW_REV        "2A27"
#define BLE_UUID_HRS_MEASUREMENT   "2A37"
#define BLE_UUID_BAS_LEVEL         "2A19"

// AVERA Custom GATT Service & Characteristic UUIDs
#define AVERA_BLE_SERVICE_UUID     "a4e70001-f25b-4b10-8b9a-7a56113b0001"
#define AVERA_BLE_CHAR_RAW_PPG     "a4e70002-f25b-4b10-8b9a-7a56113b0001"
#define AVERA_BLE_CHAR_ACCEL       "a4e70003-f25b-4b10-8b9a-7a56113b0001"
#define AVERA_BLE_CHAR_SKIN_TEMP   "a4e70004-f25b-4b10-8b9a-7a56113b0001"
#define AVERA_BLE_CHAR_HEART_RATE  "a4e70005-f25b-4b10-8b9a-7a56113b0001"
#define AVERA_BLE_CHAR_PPI         "a4e70006-f25b-4b10-8b9a-7a56113b0001"
#define AVERA_BLE_CHAR_SPO2        "a4e70007-f25b-4b10-8b9a-7a56113b0001"
#define AVERA_BLE_CHAR_PROTO_VER   "a4e70008-f25b-4b10-8b9a-7a56113b0001"
#define AVERA_BLE_CHAR_BATTERY     "a4e70009-f25b-4b10-8b9a-7a56113b0001"
#define AVERA_BLE_CHAR_CONFIG      "a4e7000a-f25b-4b10-8b9a-7a56113b0001"
#define AVERA_BLE_CHAR_STATUS      "a4e7000b-f25b-4b10-8b9a-7a56113b0001"

enum SignalQualityCode : uint8_t {
  QUALITY_INVALID   = 0,
  QUALITY_POOR      = 1,
  QUALITY_FAIR      = 2,
  QUALITY_GOOD      = 3,
  QUALITY_EXCELLENT = 4
};

inline const char* signalQualityToStr(SignalQualityCode q) {
  switch (q) {
    case QUALITY_EXCELLENT: return "excellent";
    case QUALITY_GOOD:      return "good";
    case QUALITY_FAIR:      return "fair";
    case QUALITY_POOR:      return "poor";
    default:                return "invalid";
  }
}

#pragma pack(push, 1)

struct BlePpgSampleTuple {
  uint32_t red;
  uint32_t ir;
};

struct BlePpgBatchPacket {
  uint8_t version; // 2
  uint8_t seq;
  uint8_t count;
  BlePpgSampleTuple samples[10];
};

struct BleImuSampleTuple {
  int16_t x_mg;
  int16_t y_mg;
  int16_t z_mg;
};

struct BleImuBatchPacket {
  uint8_t version; // 2
  uint8_t seq;
  uint8_t count;
  BleImuSampleTuple samples[10];
};

struct BleSkinTempPacket {
  float   celsius;
  uint8_t valid;   // 0 or 1
  uint8_t flags;   // bit0 = skin_range_plausible, bits1..3 = quality
};

struct BleHeartRatePacket {
  uint8_t  bpm;         // 0 when invalid
  uint8_t  confPct;     // 0..100
  uint8_t  quality;     // SignalQualityCode (0..4)
  uint8_t  flags;       // bit0=valid, bit1=finger_detected, bit2=motion_artifact
  uint16_t latestPpiMs; // 0 when unavailable
};

struct BlePpiPacket {
  uint16_t intervalMs;
  uint8_t  artifactFlag; // 0 or 1
};

struct BleSpO2Packet {
  uint8_t  spo2Pct;     // 0 when invalid, else 70..100
  uint8_t  confPct;     // 0..100
  uint8_t  quality;     // SignalQualityCode (0..4)
  uint8_t  flags;       // bit0=valid, bit1=is_estimate(1), bit2=finger_detected
  uint16_t ratioX1000;  // R * 1000
};

struct BleBatteryPacket {
  uint8_t  available;   // 0 or 1
  uint8_t  percent;     // 0..100, or 0xFF if unavailable
  uint16_t millivolts;  // 0 if unavailable
  uint8_t  charging;    // 0 or 1
};

#pragma pack(pop)

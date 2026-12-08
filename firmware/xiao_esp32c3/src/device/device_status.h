#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "../config/firmware_config.h"
#include "../protocol/device_protocol.h"

enum class SensorHealthState : uint8_t {
  MISSING = 0,
  OK,
  ERROR,
  RECOVERING
};

inline const char* sensorHealthToStr(SensorHealthState s) {
  switch (s) {
    case SensorHealthState::OK:         return "ok";
    case SensorHealthState::ERROR:      return "error";
    case SensorHealthState::RECOVERING: return "recovering";
    default:                            return "missing";
  }
}

enum class ActivityLevel : uint8_t {
  SEDENTARY = 0,
  LIGHT,
  MODERATE,
  VIGOROUS
};

inline const char* activityLevelToStr(ActivityLevel a) {
  switch (a) {
    case ActivityLevel::LIGHT:    return "light";
    case ActivityLevel::MODERATE: return "moderate";
    case ActivityLevel::VIGOROUS: return "vigorous";
    default:                      return "sedentary";
  }
}

struct DeviceSnapshot {
  char deviceId[24];
  uint32_t uptimeMs;
  uint32_t telemetrySeq;

  // Sensor health diagnostics
  SensorHealthState max30102Health;
  SensorHealthState adxl345Health;
  SensorHealthState tmp117Health;
  SensorHealthState max17048Health;
  uint32_t i2cErrors;

  // Optical / Heart Rate / SpO2
  uint32_t lastRedRaw;
  uint32_t lastIrRaw;
  bool     fingerDetected;

  uint8_t           hrBpm;
  bool              hrValid;
  uint8_t           hrConfidencePct;
  SignalQualityCode hrQuality;
  uint16_t          latestPpiMs;

  uint8_t           spo2Pct;
  bool              spo2Valid;
  uint8_t           spo2ConfidencePct;
  SignalQualityCode spo2Quality;
  uint16_t          spo2RatioX1000;

  // Accelerometer / Activity
  float         accelXG;
  float         accelYG;
  float         accelZG;
  uint32_t      stepCount;
  ActivityLevel activityLevel;
  bool          isMoving;
  bool          motionArtifact;

  // TMP117 Sensor / Skin-Contact Temperature (NOT core body temp)
  float   temperatureC;
  bool    temperatureValid;
  bool    temperatureSkinPlausible;

  // Battery (unavailable unless MAX17048 present)
  bool     batteryAvailable;
  uint8_t  batteryPercent;
  uint16_t batteryMv;
  bool     batteryCharging;

  // Connectivity state
  bool bleConnected;
  bool wifiEnabled;
  bool wifiConnected;
  int8_t wifiRssi;
  char wifiIp[20];
};

class DeviceStatusManager {
public:
  void init();
  DeviceSnapshot& snapshot() { return _snap; }
  const DeviceSnapshot& snapshot() const { return _snap; }

  const char* deviceId() const { return _snap.deviceId; }
  void updateUptime(uint32_t nowMs) { _snap.uptimeMs = nowMs; }
  uint32_t nextSeq() { return ++_snap.telemetrySeq; }

private:
  DeviceSnapshot _snap{};
};

extern DeviceStatusManager deviceStatus;

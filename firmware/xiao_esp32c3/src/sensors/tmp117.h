#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "../config/pins.h"
#include "../config/firmware_config.h"
#include "../device/device_status.h"

// TMP117 Sensor / Skin-Contact Temperature Driver
// IMPORTANT: TMP117 measures sensor / skin-contact temperature, NOT core body temperature.
class Tmp117Sensor {
public:
  bool init(uint32_t intervalMs = TEMP_DEFAULT_INTERVAL_MS);
  void configure(uint32_t intervalMs);
  void poll(uint32_t nowMs);
  void shutdown();

  SensorHealthState health() const { return _health; }
  bool isReady() const { return _health == SensorHealthState::OK; }
  bool hasValidReading() const { return _valid; }
  bool isSkinContactPlausible() const { return _skinPlausible; }
  float temperatureC() const { return _smoothedC; }
  float rawTemperatureC() const { return _rawC; }
  bool consumeUpdatedFlag();
  bool consumeFaultFlag(const char*& codeOut);

private:
  bool verifyAndSetup(uint32_t intervalMs);

  SensorHealthState _health = SensorHealthState::MISSING;
  uint32_t _intervalMs = TEMP_DEFAULT_INTERVAL_MS;

  float _rawC = 0.0f;
  float _smoothedC = 0.0f;
  bool  _hasBaseline = false;
  bool  _valid = false;
  bool  _skinPlausible = false;
  bool  _updatedFlag = false;

  uint32_t _lastPollMs = 0;
  uint32_t _lastRecoveryAttemptMs = 0;
  uint8_t  _consecutiveFailures = 0;
  bool     _pendingFault = false;
  const char* _pendingFaultCode = nullptr;
};

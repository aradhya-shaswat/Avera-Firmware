#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "../config/pins.h"
#include "../config/firmware_config.h"
#include "../device/device_status.h"

struct ImuSamplePoint {
  float    xG;
  float    yG;
  float    zG;
  int16_t  xMg;
  int16_t  yMg;
  int16_t  zMg;
  uint32_t timestampMs;
};

class Adxl345Sensor {
public:
  bool init(uint16_t rateHz = ACCEL_DEFAULT_RATE_HZ);
  void configure(uint16_t rateHz);
  void poll(uint32_t nowMs);
  void shutdown();

  bool popSample(ImuSamplePoint& out);
  uint8_t available() const { return _count; }

  SensorHealthState health() const { return _health; }
  bool isReady() const { return _health == SensorHealthState::OK; }
  bool consumeFaultFlag(const char*& codeOut);

private:
  bool verifyAndSetup(uint16_t rateHz);
  void pushSample(const ImuSamplePoint& s);

  static constexpr uint8_t RING_CAPACITY = 32;

  SensorHealthState _health = SensorHealthState::MISSING;
  uint16_t _rateHz = ACCEL_DEFAULT_RATE_HZ;
  uint32_t _intervalMs = 20;

  ImuSamplePoint _ring[RING_CAPACITY]{};
  uint8_t _head = 0;
  uint8_t _tail = 0;
  uint8_t _count = 0;

  uint32_t _lastPollMs = 0;
  uint32_t _lastRecoveryAttemptMs = 0;
  uint8_t  _consecutiveFailures = 0;
  bool     _pendingFault = false;
  const char* _pendingFaultCode = nullptr;
};

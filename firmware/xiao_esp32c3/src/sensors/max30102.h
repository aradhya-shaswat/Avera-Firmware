#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <MAX30105.h>
#include "../config/pins.h"
#include "../config/firmware_config.h"
#include "../device/device_status.h"

struct PpgRawSample {
  uint32_t red;
  uint32_t ir;
  uint32_t timestampMs;
};

class Max30102Sensor {
public:
  bool init(uint16_t effectiveRateHz = PPG_DEFAULT_RATE_HZ, uint8_t ledAmplitude = PPG_DEFAULT_LED_AMP);
  void configure(uint16_t effectiveRateHz, uint8_t ledAmplitude);
  void poll(uint32_t nowMs);
  void shutdown();

  bool popSample(PpgRawSample& out);
  uint8_t available() const { return _count; }

  SensorHealthState health() const { return _health; }
  bool isReady() const { return _health == SensorHealthState::OK; }
  bool fingerDetected() const { return _fingerDetected; }
  uint32_t lastRed() const { return _lastRed; }
  uint32_t lastIr() const { return _lastIr; }
  uint32_t overflowCount() const { return _overflowCount; }
  bool consumeFaultFlag(const char*& codeOut);

private:
  bool verifyAndSetup(uint16_t effectiveRateHz, uint8_t ledAmplitude);
  void pushSample(uint32_t red, uint32_t ir, uint32_t ts);
  void updateFingerContact(uint32_t red, uint32_t ir, uint32_t nowMs);

  static constexpr uint8_t RING_CAPACITY = 64;

  MAX30105 _driver;
  SensorHealthState _health = SensorHealthState::MISSING;
  uint16_t _rateHz = PPG_DEFAULT_RATE_HZ;
  uint8_t  _ledAmp = PPG_DEFAULT_LED_AMP;

  PpgRawSample _ring[RING_CAPACITY]{};
  uint8_t _head = 0;
  uint8_t _tail = 0;
  uint8_t _count = 0;

  uint32_t _lastRed = 0;
  uint32_t _lastIr = 0;
  uint32_t _overflowCount = 0;

  bool     _fingerDetected = false;
  uint32_t _contactCandidateSinceMs = 0;
  bool     _contactCandidateState = false;

  uint8_t  _consecutiveReadFailures = 0;
  uint32_t _lastPollMs = 0;
  uint32_t _lastRecoveryAttemptMs = 0;
  bool     _pendingFault = false;
  const char* _pendingFaultCode = nullptr;
};

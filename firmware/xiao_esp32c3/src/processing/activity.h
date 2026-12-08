#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "../device/device_status.h"

struct ActivityResult {
  uint32_t      stepCount;
  ActivityLevel level;
  bool          isMoving;
  bool          motionArtifact;
  float         magnitudeVariance;
  uint16_t      cadenceSpm;
};

class ActivityProcessor {
public:
  void reset();
  void resetSteps();
  ActivityResult update(float xG, float yG, float zG, uint32_t timestampMs, uint16_t sampleRateHz);
  ActivityResult current() const { return _last; }

private:
  static constexpr uint8_t VAR_WINDOW_MAX = 100; // 2 s @ 50 Hz
  static constexpr uint8_t SMOOTH_WIN     = 4;

  float    _magBuf[VAR_WINDOW_MAX]{};
  uint8_t  _magIdx = 0;
  uint8_t  _magCount = 0;

  float    _gravityEma = 1.0f;
  bool     _gravityPrimed = false;

  float    _dynBuf[SMOOTH_WIN]{};
  uint8_t  _dynIdx = 0;
  uint8_t  _dynCount = 0;
  float    _prev2Dyn = 0.0f;
  float    _prev1Dyn = 0.0f;
  uint32_t _prev1Ts = 0;
  bool     _armedBelow = true;

  uint32_t _lastStepCandidateMs = 0;
  uint8_t  _cadenceBurst = 0;
  uint32_t _stepCount = 0;
  uint16_t _cadenceSpm = 0;

  ActivityResult _last{};
};

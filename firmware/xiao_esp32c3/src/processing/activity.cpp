#include "activity.h"
#include <math.h>
#include <string.h>

static constexpr float    STEP_PEAK_THRESHOLD_G  = 0.11f;
static constexpr float    STEP_RESET_THRESHOLD_G = 0.02f;
static constexpr uint32_t STEP_REFRACTORY_MS     = 360UL;
static constexpr uint32_t STEP_BURST_MAX_GAP_MS  = 1800UL;

void ActivityProcessor::reset() {
  memset(_magBuf, 0, sizeof(_magBuf));
  _magIdx = 0;
  _magCount = 0;
  _gravityEma = 1.0f;
  _gravityPrimed = false;
  memset(_dynBuf, 0, sizeof(_dynBuf));
  _dynIdx = 0;
  _dynCount = 0;
  _prev2Dyn = 0.0f;
  _prev1Dyn = 0.0f;
  _prev1Ts = 0;
  _armedBelow = true;
  _lastStepCandidateMs = 0;
  _cadenceBurst = 0;
  _stepCount = 0;
  _cadenceSpm = 0;
  _last = ActivityResult{};
}

void ActivityProcessor::resetSteps() {
  _stepCount = 0;
  _cadenceSpm = 0;
  _cadenceBurst = 0;
  _last.stepCount = 0;
  _last.cadenceSpm = 0;
}

ActivityResult ActivityProcessor::update(
  float xG,
  float yG,
  float zG,
  uint32_t timestampMs,
  uint16_t sampleRateHz
) {
  float mag = sqrtf((xG * xG) + (yG * yG) + (zG * zG));
  uint16_t rate = (sampleRateHz == 0) ? 50 : sampleRateHz;
  float dt = 1.0f / static_cast<float>(rate);

  if (!_gravityPrimed) {
    _gravityEma = mag;
    _gravityPrimed = true;
  } else {
    float alphaG = expf(-dt / 1.0f);
    _gravityEma = alphaG * _gravityEma + (1.0f - alphaG) * mag;
  }

  float dyn = mag - _gravityEma;

  // Rolling magnitude variance (window up to 2 s, capped at VAR_WINDOW_MAX)
  uint8_t winTarget = (rate * 2 > VAR_WINDOW_MAX) ? VAR_WINDOW_MAX : static_cast<uint8_t>(rate * 2);
  if (winTarget < 10) winTarget = 10;

  _magBuf[_magIdx] = mag;
  _magIdx = (_magIdx + 1) % winTarget;
  if (_magCount < winTarget) _magCount++;

  float sum = 0.0f;
  for (uint8_t i = 0; i < _magCount; i++) sum += _magBuf[i];
  float mean = sum / static_cast<float>(_magCount);

  float varSum = 0.0f;
  for (uint8_t i = 0; i < _magCount; i++) {
    float d = _magBuf[i] - mean;
    varSum += d * d;
  }
  float variance = varSum / static_cast<float>(_magCount);

  // Align thresholds with Avera-Console activity classification
  ActivityLevel level = ActivityLevel::SEDENTARY;
  if (variance >= 0.30f)      level = ActivityLevel::VIGOROUS;
  else if (variance >= 0.05f) level = ActivityLevel::MODERATE;
  else if (variance >= 0.005f) level = ActivityLevel::LIGHT;

  bool isMoving = (variance >= 0.008f);
  bool motionArtifact = (variance >= 0.025f);

  // Smooth dynamic component for step peak detection
  _dynBuf[_dynIdx] = dyn;
  _dynIdx = (_dynIdx + 1) % SMOOTH_WIN;
  if (_dynCount < SMOOTH_WIN) _dynCount++;

  float dynSum = 0.0f;
  for (uint8_t i = 0; i < _dynCount; i++) dynSum += _dynBuf[i];
  float dynSmooth = dynSum / static_cast<float>(_dynCount);

  if (dynSmooth < STEP_RESET_THRESHOLD_G) {
    _armedBelow = true;
  }

  if (_armedBelow && _prev1Dyn > _prev2Dyn && _prev1Dyn >= dynSmooth && _prev1Dyn > STEP_PEAK_THRESHOLD_G) {
    if (_lastStepCandidateMs == 0 || (timestampMs - _lastStepCandidateMs) >= STEP_REFRACTORY_MS) {
      uint32_t gap = (_lastStepCandidateMs == 0) ? 0 : (timestampMs - _lastStepCandidateMs);
      _lastStepCandidateMs = _prev1Ts;
      _armedBelow = false;

      if (gap > 0 && gap <= STEP_BURST_MAX_GAP_MS) {
        if (_cadenceBurst < 255) _cadenceBurst++;
        if (_cadenceBurst == 2) {
          // Commit the initial 2 steps once rhythmic gait is confirmed
          _stepCount += 2;
        } else if (_cadenceBurst > 2) {
          _stepCount += 1;
        }
        _cadenceSpm = static_cast<uint16_t>(lroundf(60000.0f / static_cast<float>(gap)));
      } else {
        _cadenceBurst = 1;
      }
    }
  }

  if (_lastStepCandidateMs != 0 && (timestampMs - _lastStepCandidateMs) > 3000UL) {
    _cadenceSpm = 0;
  }

  _prev2Dyn = _prev1Dyn;
  _prev1Dyn = dynSmooth;
  _prev1Ts = timestampMs;

  _last.stepCount = _stepCount;
  _last.level = level;
  _last.isMoving = isMoving;
  _last.motionArtifact = motionArtifact;
  _last.magnitudeVariance = variance;
  _last.cadenceSpm = _cadenceSpm;
  return _last;
}

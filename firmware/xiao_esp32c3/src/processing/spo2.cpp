#include "spo2.h"
#include "../config/firmware_config.h"
#include <math.h>
#include <string.h>

void SpO2Processor::reset() {
  memset(_redBuf, 0, sizeof(_redBuf));
  memset(_irBuf, 0, sizeof(_irBuf));
  _head = 0;
  _count = 0;
  _samplesSinceEval = 0;
  _lastResult = SpO2Result{};
  _lastResult.quality = QUALITY_INVALID;
  _smoothedSpo2 = 0.0f;
  _hasSmoothed = false;
}

SpO2Result SpO2Processor::evaluateWindow(uint16_t winLen, bool motionArtifact) {
  SpO2Result out{};
  out.quality = QUALITY_INVALID;

  if (_count < winLen || winLen < 30) {
    return out;
  }

  // Gather chronological indices from circular buffer
  uint16_t startIdx = (_head + BUF_CAPACITY - winLen) % BUF_CAPACITY;

  double sumRed = 0.0;
  double sumIr  = 0.0;
  for (uint16_t i = 0; i < winLen; i++) {
    uint16_t idx = (startIdx + i) % BUF_CAPACITY;
    sumRed += static_cast<double>(_redBuf[idx]);
    sumIr  += static_cast<double>(_irBuf[idx]);
  }
  double dcRed = sumRed / static_cast<double>(winLen);
  double dcIr  = sumIr  / static_cast<double>(winLen);

  if (dcRed < 3000.0 || dcIr < 8000.0) {
    return out;
  }

  // Endpoint linear detrending removes slow drift before computing AC RMS & correlation
  uint16_t lastIdx = (startIdx + winLen - 1) % BUF_CAPACITY;
  double slopeRed = (static_cast<double>(_redBuf[lastIdx]) - static_cast<double>(_redBuf[startIdx])) /
                    static_cast<double>(winLen - 1);
  double slopeIr  = (static_cast<double>(_irBuf[lastIdx])  - static_cast<double>(_irBuf[startIdx])) /
                    static_cast<double>(winLen - 1);

  double red0 = static_cast<double>(_redBuf[startIdx]);
  double ir0  = static_cast<double>(_irBuf[startIdx]);

  // First pass: mean of detrended values
  double detRedMean = 0.0;
  double detIrMean  = 0.0;
  for (uint16_t i = 0; i < winLen; i++) {
    uint16_t idx = (startIdx + i) % BUF_CAPACITY;
    detRedMean += (static_cast<double>(_redBuf[idx]) - (red0 + slopeRed * i));
    detIrMean  += (static_cast<double>(_irBuf[idx])  - (ir0  + slopeIr  * i));
  }
  detRedMean /= static_cast<double>(winLen);
  detIrMean  /= static_cast<double>(winLen);

  // Second pass: AC RMS & Pearson correlation between Red & IR AC waveforms
  double varRed = 0.0;
  double varIr  = 0.0;
  double cov    = 0.0;
  for (uint16_t i = 0; i < winLen; i++) {
    uint16_t idx = (startIdx + i) % BUF_CAPACITY;
    double ar = (static_cast<double>(_redBuf[idx]) - (red0 + slopeRed * i)) - detRedMean;
    double ai = (static_cast<double>(_irBuf[idx])  - (ir0  + slopeIr  * i)) - detIrMean;
    varRed += ar * ar;
    varIr  += ai * ai;
    cov    += ar * ai;
  }

  double acRmsRed = sqrt(varRed / static_cast<double>(winLen));
  double acRmsIr  = sqrt(varIr  / static_cast<double>(winLen));

  if (acRmsIr < 8.0 || acRmsRed < 3.0) {
    out.quality = QUALITY_POOR;
    out.confidencePct = 15;
    return out;
  }

  double denom = sqrt(varRed * varIr);
  double corr = (denom > 1e-6) ? (cov / denom) : 0.0;

  // Reject uncorrelated noise (true arterial pulses modulate Red & IR in phase)
  if (corr < 0.55) {
    out.quality = QUALITY_POOR;
    out.confidencePct = static_cast<uint8_t>(corr > 0 ? lround(corr * 40.0) : 10);
    return out;
  }

  double R = (acRmsRed / dcRed) / (acRmsIr / dcIr);
  if (R < 0.35 || R > 2.20) {
    out.quality = QUALITY_INVALID;
    return out;
  }

  // Maxim MAXREFDES117 empirical quadratic approximation (uncalibrated estimate)
  double estSpo2 = -45.060 * R * R + 30.354 * R + 94.845;
  if (estSpo2 > 100.0) estSpo2 = 100.0;
  if (estSpo2 < 70.0)  estSpo2 = 70.0;

  if (!_hasSmoothed) {
    _smoothedSpo2 = static_cast<float>(estSpo2);
    _hasSmoothed = true;
  } else {
    _smoothedSpo2 = 0.35f * static_cast<float>(estSpo2) + 0.65f * _smoothedSpo2;
  }

  int conf = static_cast<int>(lround(corr * 90.0));
  if (motionArtifact) conf -= 30;
  if (conf < 0) conf = 0;
  if (conf > 98) conf = 98;

  SignalQualityCode q = QUALITY_FAIR;
  if (conf >= 80)      q = QUALITY_EXCELLENT;
  else if (conf >= 65) q = QUALITY_GOOD;
  else if (conf >= 45) q = QUALITY_FAIR;
  else                 q = QUALITY_POOR;

  out.percent = static_cast<uint8_t>(lroundf(_smoothedSpo2));
  out.valid = (q != QUALITY_POOR && !motionArtifact);
  out.confidencePct = static_cast<uint8_t>(conf);
  out.quality = q;
  out.ratioX1000 = static_cast<uint16_t>(lround(R * 1000.0));
  return out;
}

SpO2Result SpO2Processor::update(
  uint32_t redRaw,
  uint32_t irRaw,
  bool fingerDetected,
  bool hrValid,
  bool motionArtifact,
  uint16_t sampleRateHz
) {
  bool saturated = (irRaw >= PPG_SATURATION_COUNT || redRaw >= PPG_SATURATION_COUNT);
  if (!fingerDetected || saturated || irRaw < PPG_FINGER_IR_EXIT) {
    reset();
    return _lastResult;
  }

  _redBuf[_head] = redRaw;
  _irBuf[_head]  = irRaw;
  _head = (_head + 1) % BUF_CAPACITY;
  if (_count < BUF_CAPACITY) _count++;

  uint16_t rate = (sampleRateHz == 0) ? 50 : sampleRateHz;
  uint16_t evalStep = rate / 2; // Evaluate every 0.5 s
  if (evalStep < 10) evalStep = 10;

  _samplesSinceEval++;
  if (_samplesSinceEval >= evalStep) {
    _samplesSinceEval = 0;
    if (!hrValid || motionArtifact) {
      _lastResult.valid = false;
      _lastResult.percent = 0;
      _lastResult.quality = motionArtifact ? QUALITY_POOR : _lastResult.quality;
      _lastResult.confidencePct = motionArtifact ? 25 : 20;
    } else {
      uint16_t winLen = rate * 2; // 2.0 s rolling window
      if (winLen > BUF_CAPACITY) winLen = BUF_CAPACITY;
      _lastResult = evaluateWindow(winLen, motionArtifact);
    }
  }

  return _lastResult;
}

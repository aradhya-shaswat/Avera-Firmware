#include "heart_rate.h"
#include "../config/firmware_config.h"
#include <math.h>
#include <string.h>

static constexpr uint32_t REFRACTORY_MS     = 300UL;
static constexpr uint32_t MIN_PPI_MS        = 300UL;  // 200 bpm max
static constexpr uint32_t MAX_PPI_MS        = 1800UL; // 33 bpm min
static constexpr uint32_t BEAT_TIMEOUT_MS   = 3500UL;
static constexpr float    MIN_AC_PEAK_COUNT = 22.0f;

void HeartRateProcessor::reset() {
  _filterPrimed = false;
  _warmupSamples = 0;
  _dcEma = 0.0f;
  memset(_lpBuf, 0, sizeof(_lpBuf));
  _lpIdx = 0;
  _lpCount = 0;
  resetBeatState();
}

void HeartRateProcessor::resetBeatState() {
  _prev2 = 0.0f;
  _prev1 = 0.0f;
  _prev1Ts = 0;
  _sampleCount = 0;
  _peakEnvelope = 0.0f;
  _acMaxWindow = 0.0f;
  _acMinWindow = 0.0f;
  _windowResetMs = 0;
  _lastPeakMs = 0;
  memset(_ppiHistory, 0, sizeof(_ppiHistory));
  _ppiCount = 0;
  _ppiHead = 0;
  _currentBpm = 0;
  _hrValid = false;
}

uint16_t HeartRateProcessor::computeMedianPpi() const {
  if (_ppiCount == 0) return 0;
  uint16_t sorted[PPI_HIST_LEN];
  for (uint8_t i = 0; i < _ppiCount; i++) {
    sorted[i] = _ppiHistory[i];
  }
  for (uint8_t i = 1; i < _ppiCount; i++) {
    uint16_t key = sorted[i];
    int8_t j = static_cast<int8_t>(i) - 1;
    while (j >= 0 && sorted[j] > key) {
      sorted[j + 1] = sorted[j];
      j--;
    }
    sorted[j + 1] = key;
  }
  return sorted[_ppiCount / 2];
}

float HeartRateProcessor::computePpiCv(uint16_t medianPpi) const {
  if (_ppiCount < 2 || medianPpi == 0) return 0.0f;
  float sumSq = 0.0f;
  for (uint8_t i = 0; i < _ppiCount; i++) {
    float diff = static_cast<float>(_ppiHistory[i]) - static_cast<float>(medianPpi);
    sumSq += diff * diff;
  }
  float sd = sqrtf(sumSq / static_cast<float>(_ppiCount));
  return sd / static_cast<float>(medianPpi);
}

HeartRateResult HeartRateProcessor::update(
  uint32_t redRaw,
  uint32_t irRaw,
  uint32_t timestampMs,
  bool fingerDetected,
  bool motionArtifact,
  uint16_t sampleRateHz
) {
  HeartRateResult res{};
  res.quality = QUALITY_INVALID;

  bool saturated = (irRaw >= PPG_SATURATION_COUNT || redRaw >= PPG_SATURATION_COUNT);
  if (!fingerDetected || irRaw < PPG_FINGER_IR_EXIT || saturated) {
    reset();
    return res;
  }

  float irF = static_cast<float>(irRaw);
  uint16_t effectiveHz = (sampleRateHz == 0) ? 50 : sampleRateHz;
  float dt = 1.0f / static_cast<float>(effectiveHz);

  // Stage 1: Slow DC baseline removal (~1.2 s time constant)
  if (!_filterPrimed) {
    _dcEma = irF;
    _filterPrimed = true;
    _warmupSamples = effectiveHz / 2; // 0.5 s transient settle
    _windowResetMs = timestampMs;
  } else {
    float alphaDc = expf(-dt / 1.2f);
    _dcEma = alphaDc * _dcEma + (1.0f - alphaDc) * irF;
  }

  float ac = irF - _dcEma;

  // Stage 2: Low-pass moving average (~0.12 s window -> ~4 Hz cutoff)
  uint8_t lpWin = static_cast<uint8_t>(lroundf(static_cast<float>(effectiveHz) * 0.12f));
  if (lpWin < 2) lpWin = 2;
  if (lpWin > LP_MAX_WIN) lpWin = LP_MAX_WIN;

  _lpBuf[_lpIdx] = ac;
  _lpIdx = (_lpIdx + 1) % lpWin;
  if (_lpCount < lpWin) _lpCount++;

  float lpSum = 0.0f;
  for (uint8_t i = 0; i < _lpCount; i++) {
    lpSum += _lpBuf[i];
  }
  float filtered = lpSum / static_cast<float>(_lpCount);

  if (_warmupSamples > 0) {
    _warmupSamples--;
    _prev2 = _prev1;
    _prev1 = filtered;
    _prev1Ts = timestampMs;
    return res;
  }

  // Track rolling AC peak-to-peak amplitude over 1.5 s epochs
  if (timestampMs - _windowResetMs > 1500UL) {
    _acMaxWindow = filtered;
    _acMinWindow = filtered;
    _windowResetMs = timestampMs;
  } else {
    if (filtered > _acMaxWindow) _acMaxWindow = filtered;
    if (filtered < _acMinWindow) _acMinWindow = filtered;
  }

  if (_sampleCount < 255) _sampleCount++;

  // Stage 3: Adaptive local-peak detection with 300 ms refractory period
  if (_sampleCount >= 3) {
    float threshold = fmaxf(MIN_AC_PEAK_COUNT, 0.40f * _peakEnvelope);
    if (_prev1 > _prev2 && _prev1 >= filtered && _prev1 > threshold) {
      if (_lastPeakMs == 0 || (timestampMs - _lastPeakMs) >= REFRACTORY_MS) {
        if (_lastPeakMs != 0) {
          uint32_t ppi = _prev1Ts - _lastPeakMs;
          if (ppi >= MIN_PPI_MS && ppi <= MAX_PPI_MS) {
            uint16_t prevMedian = computeMedianPpi();
            bool outlier = (_ppiCount >= 3 && prevMedian > 0 &&
                            fabsf(static_cast<float>(ppi) - static_cast<float>(prevMedian)) >
                              0.35f * static_cast<float>(prevMedian));
            bool artifact = motionArtifact ||
                            (_ppiCount >= 3 && prevMedian > 0 &&
                             fabsf(static_cast<float>(ppi) - static_cast<float>(prevMedian)) >
                               0.25f * static_cast<float>(prevMedian));

            if (!outlier) {
              _ppiHistory[_ppiHead] = static_cast<uint16_t>(ppi);
              _ppiHead = (_ppiHead + 1) % PPI_HIST_LEN;
              if (_ppiCount < PPI_HIST_LEN) _ppiCount++;
            }

            res.newBeatDetected = true;
            res.newBeatPpiMs = static_cast<uint16_t>(ppi);
            res.newBeatArtifact = artifact;
          }
        }
        _lastPeakMs = _prev1Ts;
        _peakEnvelope = (_peakEnvelope <= 1.0f) ? _prev1 : (0.70f * _peakEnvelope + 0.30f * _prev1);
      }
    } else {
      // Gently decay envelope if no beat detected
      _peakEnvelope *= 0.997f;
    }
  }

  _prev2 = _prev1;
  _prev1 = filtered;
  _prev1Ts = timestampMs;

  // Stage 4: Timeout & quality assessment
  if (_lastPeakMs == 0 || (timestampMs - _lastPeakMs) > BEAT_TIMEOUT_MS || _ppiCount < 3) {
    _hrValid = false;
    _currentBpm = 0;
    res.quality = fingerDetected ? QUALITY_POOR : QUALITY_INVALID;
    res.confidencePct = fingerDetected ? 15 : 0;
    return res;
  }

  uint16_t medianPpi = computeMedianPpi();
  if (medianPpi < MIN_PPI_MS || medianPpi > MAX_PPI_MS) {
    _hrValid = false;
    _currentBpm = 0;
    return res;
  }

  float acPp = _acMaxWindow - _acMinWindow;
  float piPct = (_dcEma > 1.0f) ? (acPp / _dcEma) * 100.0f : 0.0f;
  float cv = computePpiCv(medianPpi);

  int score = 100;
  if (motionArtifact) score -= 35;
  if (piPct < 0.15f) score -= 30;
  else if (piPct < 0.40f) score -= 12;
  if (cv > 0.22f) score -= 30;
  else if (cv > 0.12f) score -= 12;
  if (score < 0) score = 0;
  if (score > 100) score = 100;

  SignalQualityCode q = QUALITY_INVALID;
  if (score >= 80)      q = QUALITY_EXCELLENT;
  else if (score >= 60) q = QUALITY_GOOD;
  else if (score >= 40) q = QUALITY_FAIR;
  else if (score >= 20) q = QUALITY_POOR;
  else                  q = QUALITY_INVALID;

  uint16_t calcBpm = static_cast<uint16_t>(lroundf(60000.0f / static_cast<float>(medianPpi)));
  if (calcBpm < 30 || calcBpm > 220 || q == QUALITY_INVALID) {
    _hrValid = false;
    _currentBpm = 0;
    res.quality = QUALITY_INVALID;
    res.confidencePct = static_cast<uint8_t>(score);
    return res;
  }

  _currentBpm = static_cast<uint8_t>(calcBpm);
  _hrValid = true;

  res.bpm = _currentBpm;
  res.valid = true;
  res.confidencePct = static_cast<uint8_t>(score);
  res.quality = q;
  res.latestPpiMs = medianPpi;
  return res;
}

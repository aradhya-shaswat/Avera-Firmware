#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "../protocol/device_protocol.h"

struct HeartRateResult {
  uint8_t           bpm;
  bool              valid;
  uint8_t           confidencePct;
  SignalQualityCode quality;
  uint16_t          latestPpiMs;
  bool              newBeatDetected;
  uint16_t          newBeatPpiMs;
  bool              newBeatArtifact;
};

class HeartRateProcessor {
public:
  void reset();
  HeartRateResult update(
    uint32_t redRaw,
    uint32_t irRaw,
    uint32_t timestampMs,
    bool fingerDetected,
    bool motionArtifact,
    uint16_t sampleRateHz
  );

private:
  static constexpr uint8_t LP_MAX_WIN   = 12;
  static constexpr uint8_t PPI_HIST_LEN = 8;

  void resetBeatState();
  uint16_t computeMedianPpi() const;
  float computePpiCv(uint16_t medianPpi) const;

  bool     _filterPrimed = false;
  uint16_t _warmupSamples = 0;
  float    _dcEma = 0.0f;
  float    _lpBuf[LP_MAX_WIN]{};
  uint8_t  _lpIdx = 0;
  uint8_t  _lpCount = 0;

  float    _prev2 = 0.0f;
  float    _prev1 = 0.0f;
  uint32_t _prev1Ts = 0;
  uint8_t  _sampleCount = 0;

  float    _peakEnvelope = 0.0f;
  float    _acMaxWindow = 0.0f;
  float    _acMinWindow = 0.0f;
  uint32_t _windowResetMs = 0;

  uint32_t _lastPeakMs = 0;
  uint16_t _ppiHistory[PPI_HIST_LEN]{};
  uint8_t  _ppiCount = 0;
  uint8_t  _ppiHead = 0;

  uint8_t  _currentBpm = 0;
  bool     _hrValid = false;
};

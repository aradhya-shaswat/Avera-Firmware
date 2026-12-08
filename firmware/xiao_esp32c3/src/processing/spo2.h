#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "../protocol/device_protocol.h"

struct SpO2Result {
  uint8_t           percent;
  bool              valid;
  uint8_t           confidencePct;
  SignalQualityCode quality;
  uint16_t          ratioX1000;
};

class SpO2Processor {
public:
  void reset();
  SpO2Result update(
    uint32_t redRaw,
    uint32_t irRaw,
    bool fingerDetected,
    bool hrValid,
    bool motionArtifact,
    uint16_t sampleRateHz
  );

private:
  SpO2Result evaluateWindow(uint16_t winLen, bool motionArtifact);

  static constexpr uint16_t BUF_CAPACITY = 150; // ~3.0 s @ 50 Hz

  uint32_t _redBuf[BUF_CAPACITY]{};
  uint32_t _irBuf[BUF_CAPACITY]{};
  uint16_t _head = 0;
  uint16_t _count = 0;
  uint16_t _samplesSinceEval = 0;

  SpO2Result _lastResult{};
  float      _smoothedSpo2 = 0.0f;
  bool       _hasSmoothed = false;
};

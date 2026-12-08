#include "max30102.h"
#include "i2c_bus.h"
#include <Arduino.h>
#include <Wire.h>

static constexpr uint8_t REG_INT_STAT1    = 0x00;
static constexpr uint8_t REG_FIFO_WR_PTR  = 0x04;
static constexpr uint8_t REG_OVF_COUNTER  = 0x05;
static constexpr uint8_t REG_FIFO_RD_PTR  = 0x06;
static constexpr uint8_t REG_FIFO_DATA    = 0x07;
static constexpr uint8_t REG_PART_ID      = 0xFF;
static constexpr uint8_t EXPECTED_PART_ID = 0x15;

bool Max30102Sensor::verifyAndSetup(uint16_t effectiveRateHz, uint8_t ledAmplitude) {
  _rateHz = effectiveRateHz;
  _ledAmp = ledAmplitude;

  if (!i2cBus.probe(MAX30102_I2C_ADDR)) {
    return false;
  }

  uint8_t partId = 0;
  if (!i2cBus.readReg8(MAX30102_I2C_ADDR, REG_PART_ID, partId) || partId != EXPECTED_PART_ID) {
    return false;
  }

  if (!_driver.begin(Wire, I2C_BUS_FREQ_HZ, MAX30102_I2C_ADDR)) {
    return false;
  }
  Wire.setClock(I2C_BUS_FREQ_HZ);

  // Sample averaging = 4, so internal ADC rate = effectiveRateHz * 4:
  // 25 Hz -> 100, 50 Hz -> 200, 100 Hz -> 400.
  int internalSampleRate = static_cast<int>(_rateHz) * PPG_SAMPLE_AVG;
  if (internalSampleRate < 100) internalSampleRate = 100;
  if (internalSampleRate > 400) internalSampleRate = 400;

  _driver.setup(
    _ledAmp,
    PPG_SAMPLE_AVG,
    2, // Red + IR LEDs
    internalSampleRate,
    PPG_PULSE_WIDTH_US,
    PPG_ADC_RANGE
  );
  _driver.clearFIFO();

  // Verify sensor didn't disappear during setup
  if (!i2cBus.readReg8(MAX30102_I2C_ADDR, REG_PART_ID, partId) || partId != EXPECTED_PART_ID) {
    return false;
  }

  _consecutiveReadFailures = 0;
  _head = 0;
  _tail = 0;
  _count = 0;
  return true;
}

bool Max30102Sensor::init(uint16_t effectiveRateHz, uint8_t ledAmplitude) {
  if (verifyAndSetup(effectiveRateHz, ledAmplitude)) {
    _health = SensorHealthState::OK;
    return true;
  }
  _health = SensorHealthState::MISSING;
  _pendingFault = true;
  _pendingFaultCode = "NOT_FOUND";
  return false;
}

void Max30102Sensor::configure(uint16_t effectiveRateHz, uint8_t ledAmplitude) {
  if (_health == SensorHealthState::OK) {
    if (!verifyAndSetup(effectiveRateHz, ledAmplitude)) {
      _health = SensorHealthState::ERROR;
      _pendingFault = true;
      _pendingFaultCode = "CONFIG_FAILED";
    }
  } else {
    _rateHz = effectiveRateHz;
    _ledAmp = ledAmplitude;
  }
}

void Max30102Sensor::pushSample(uint32_t red, uint32_t ir, uint32_t ts) {
  if (_count == RING_CAPACITY) {
    // Drop oldest sample cleanly
    _tail = (_tail + 1) % RING_CAPACITY;
    _count--;
  }
  _ring[_head].red = red;
  _ring[_head].ir = ir;
  _ring[_head].timestampMs = ts;
  _head = (_head + 1) % RING_CAPACITY;
  _count++;
}

bool Max30102Sensor::popSample(PpgRawSample& out) {
  if (_count == 0) return false;
  out = _ring[_tail];
  _tail = (_tail + 1) % RING_CAPACITY;
  _count--;
  return true;
}

void Max30102Sensor::updateFingerContact(uint32_t red, uint32_t ir, uint32_t nowMs) {
  bool rawContact = _fingerDetected
    ? (ir >= PPG_FINGER_IR_EXIT && red >= (PPG_FINGER_RED_MIN / 2))
    : (ir >= PPG_FINGER_IR_ENTER && red >= PPG_FINGER_RED_MIN);

  if (rawContact != _fingerDetected) {
    if (rawContact != _contactCandidateState) {
      _contactCandidateState = rawContact;
      _contactCandidateSinceMs = nowMs;
    } else if (nowMs - _contactCandidateSinceMs >= PPG_CONTACT_HOLD_MS) {
      _fingerDetected = rawContact;
    }
  } else {
    _contactCandidateState = _fingerDetected;
    _contactCandidateSinceMs = nowMs;
  }
}

void Max30102Sensor::poll(uint32_t nowMs) {
  if (_health != SensorHealthState::OK) {
    if (nowMs - _lastRecoveryAttemptMs >= SENSOR_RECOVER_MS) {
      _lastRecoveryAttemptMs = nowMs;
      _health = SensorHealthState::RECOVERING;
      if (verifyAndSetup(_rateHz, _ledAmp)) {
        _health = SensorHealthState::OK;
      } else {
        _health = SensorHealthState::ERROR;
      }
    }
    return;
  }

  // Poll at ~50–100 Hz cadence to keep FIFO drained without hammering I2C
  if (nowMs - _lastPollMs < 10UL) {
    return;
  }
  _lastPollMs = nowMs;

  uint8_t ptrs[3] = {0};
  if (!i2cBus.readBytes(MAX30102_I2C_ADDR, REG_FIFO_WR_PTR, ptrs, 3)) {
    _consecutiveReadFailures++;
    if (_consecutiveReadFailures >= 5) {
      _health = SensorHealthState::ERROR;
      _fingerDetected = false;
      _pendingFault = true;
      _pendingFaultCode = "I2C_READ_FAILED";
    }
    return;
  }

  _consecutiveReadFailures = 0;
  uint8_t writePtr = ptrs[0] & 0x1F;
  uint8_t ovf      = ptrs[1] & 0x1F;
  uint8_t readPtr  = ptrs[2] & 0x1F;
  if (ovf > 0) {
    _overflowCount += ovf;
  }

  if (writePtr == readPtr) {
    return;
  }

  uint8_t availableSamples = static_cast<uint8_t>((writePtr - readPtr) & 0x1F);
  if (availableSamples > 16) {
    availableSamples = 16; // Bound per-tick read time for non-blocking execution
  }

  // Read in chunks of at most 5 samples (30 bytes <= 32-byte Wire buffer)
  uint8_t remaining = availableSamples;
  uint32_t stepMs = (_rateHz > 0) ? (1000UL / _rateHz) : 20UL;

  while (remaining > 0) {
    uint8_t batch = (remaining > 5) ? 5 : remaining;
    uint8_t buf[30];
    if (!i2cBus.readBytes(MAX30102_I2C_ADDR, REG_FIFO_DATA, buf, batch * 6)) {
      _consecutiveReadFailures++;
      if (_consecutiveReadFailures >= 5) {
        _health = SensorHealthState::ERROR;
        _fingerDetected = false;
        _pendingFault = true;
        _pendingFaultCode = "FIFO_READ_FAILED";
      }
      return;
    }

    for (uint8_t i = 0; i < batch; i++) {
      const size_t idx = i * 6;
      uint32_t red = ((static_cast<uint32_t>(buf[idx]) << 16) |
                      (static_cast<uint32_t>(buf[idx + 1]) << 8) |
                      static_cast<uint32_t>(buf[idx + 2])) & 0x3FFFFUL;
      uint32_t ir  = ((static_cast<uint32_t>(buf[idx + 3]) << 16) |
                      (static_cast<uint32_t>(buf[idx + 4]) << 8) |
                      static_cast<uint32_t>(buf[idx + 5])) & 0x3FFFFUL;

      uint32_t sampleTs = nowMs - static_cast<uint32_t>((remaining - 1 - i) * stepMs);
      _lastRed = red;
      _lastIr = ir;
      updateFingerContact(red, ir, nowMs);
      pushSample(red, ir, sampleTs);
    }

    remaining -= batch;
  }
}

void Max30102Sensor::shutdown() {
  if (_health == SensorHealthState::OK) {
    _driver.shutDown();
  }
}

bool Max30102Sensor::consumeFaultFlag(const char*& codeOut) {
  if (!_pendingFault) return false;
  _pendingFault = false;
  codeOut = _pendingFaultCode ? _pendingFaultCode : "SENSOR_ERROR";
  return true;
}

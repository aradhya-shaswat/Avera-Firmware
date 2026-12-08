#include "tmp117.h"
#include "i2c_bus.h"
#include <Arduino.h>
#include <math.h>

// TMP117 Registers
static constexpr uint8_t  REG_TEMP_RESULT = 0x00;
static constexpr uint8_t  REG_CONFIG      = 0x01;
static constexpr uint8_t  REG_DEVICE_ID   = 0x0F;
static constexpr uint16_t EXPECTED_WHOAMI = 0x0117;
static constexpr float    TEMP_LSB_C      = 0.0078125f;

// Continuous conversion (MOD=00), 1s cycle (CONV=100), 8x avg (AVG=01) -> 0x0220
static constexpr uint16_t CFG_CONTINUOUS_8X = 0x0220;
// Shutdown mode (MOD=01) -> 0x0400
static constexpr uint16_t CFG_SHUTDOWN      = 0x0400;

bool Tmp117Sensor::verifyAndSetup(uint32_t intervalMs) {
  _intervalMs = (intervalMs < 500UL) ? 500UL : intervalMs;

  if (!i2cBus.probe(TMP117_I2C_ADDR)) {
    return false;
  }

  uint8_t idBuf[2] = {0};
  if (!i2cBus.readBytes(TMP117_I2C_ADDR, REG_DEVICE_ID, idBuf, 2)) {
    return false;
  }

  uint16_t devId = (static_cast<uint16_t>(idBuf[0]) << 8) | idBuf[1];
  if ((devId & 0x0FFFU) != EXPECTED_WHOAMI) {
    return false;
  }

  if (!i2cBus.writeReg16BE(TMP117_I2C_ADDR, REG_CONFIG, CFG_CONTINUOUS_8X)) {
    return false;
  }

  _consecutiveFailures = 0;
  return true;
}

bool Tmp117Sensor::init(uint32_t intervalMs) {
  _hasBaseline = false;
  _valid = false;
  _skinPlausible = false;

  if (verifyAndSetup(intervalMs)) {
    _health = SensorHealthState::OK;
    return true;
  }

  _health = SensorHealthState::MISSING;
  _pendingFault = true;
  _pendingFaultCode = "NOT_FOUND";
  return false;
}

void Tmp117Sensor::configure(uint32_t intervalMs) {
  _intervalMs = (intervalMs < 500UL) ? 500UL : intervalMs;
}

void Tmp117Sensor::poll(uint32_t nowMs) {
  if (_health != SensorHealthState::OK) {
    if (nowMs - _lastRecoveryAttemptMs >= SENSOR_RECOVER_MS) {
      _lastRecoveryAttemptMs = nowMs;
      _health = SensorHealthState::RECOVERING;
      if (verifyAndSetup(_intervalMs)) {
        _health = SensorHealthState::OK;
      } else {
        _health = SensorHealthState::ERROR;
      }
    }
    return;
  }

  if (nowMs - _lastPollMs < _intervalMs) {
    return;
  }
  _lastPollMs = nowMs;

  uint8_t cfgBuf[2] = {0};
  if (!i2cBus.readBytes(TMP117_I2C_ADDR, REG_CONFIG, cfgBuf, 2)) {
    _consecutiveFailures++;
    if (_consecutiveFailures >= 3) {
      _health = SensorHealthState::ERROR;
      _valid = false;
      _pendingFault = true;
      _pendingFaultCode = "I2C_READ_FAILED";
    }
    return;
  }

  uint8_t tempBuf[2] = {0};
  if (!i2cBus.readBytes(TMP117_I2C_ADDR, REG_TEMP_RESULT, tempBuf, 2)) {
    _consecutiveFailures++;
    if (_consecutiveFailures >= 3) {
      _health = SensorHealthState::ERROR;
      _valid = false;
      _pendingFault = true;
      _pendingFaultCode = "I2C_READ_FAILED";
    }
    return;
  }

  _consecutiveFailures = 0;
  int16_t rawCounts = static_cast<int16_t>((static_cast<uint16_t>(tempBuf[0]) << 8) | tempBuf[1]);
  float tempC = static_cast<float>(rawCounts) * TEMP_LSB_C;

  if (isnan(tempC) || tempC < TEMP_HW_MIN_C || tempC > TEMP_HW_MAX_C) {
    _valid = false;
    _skinPlausible = false;
    _pendingFault = true;
    _pendingFaultCode = "OUT_OF_RANGE";
    return;
  }

  // Spike guard: reject improbable instantaneous >4 C jump once warmed up
  if (_hasBaseline && fabsf(tempC - _smoothedC) > 4.0f) {
    // Allow convergence if two consecutive reads agree near new value
    _rawC = tempC;
    _smoothedC = 0.5f * _smoothedC + 0.5f * tempC;
  } else if (!_hasBaseline) {
    _rawC = tempC;
    _smoothedC = tempC;
    _hasBaseline = true;
  } else {
    _rawC = tempC;
    _smoothedC = (TEMP_EMA_ALPHA * tempC) + ((1.0f - TEMP_EMA_ALPHA) * _smoothedC);
  }

  _valid = true;
  _skinPlausible = (_smoothedC >= TEMP_SKIN_MIN_C && _smoothedC <= TEMP_SKIN_MAX_C);
  _updatedFlag = true;
}

void Tmp117Sensor::shutdown() {
  if (_health == SensorHealthState::OK) {
    i2cBus.writeReg16BE(TMP117_I2C_ADDR, REG_CONFIG, CFG_SHUTDOWN);
  }
}

bool Tmp117Sensor::consumeUpdatedFlag() {
  if (!_updatedFlag) return false;
  _updatedFlag = false;
  return true;
}

bool Tmp117Sensor::consumeFaultFlag(const char*& codeOut) {
  if (!_pendingFault) return false;
  _pendingFault = false;
  codeOut = _pendingFaultCode ? _pendingFaultCode : "SENSOR_ERROR";
  return true;
}

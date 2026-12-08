#include "adxl345.h"
#include "i2c_bus.h"
#include <Arduino.h>
#include <math.h>

// ADXL345 Registers
static constexpr uint8_t REG_DEVID       = 0x00;
static constexpr uint8_t REG_BW_RATE     = 0x2C;
static constexpr uint8_t REG_POWER_CTL   = 0x2D;
static constexpr uint8_t REG_DATA_FORMAT = 0x31;
static constexpr uint8_t REG_DATAX0      = 0x32;
static constexpr uint8_t EXPECTED_DEVID  = 0xE5;
static constexpr float   LSB_TO_G        = 0.004f; // Full-res +/-4g (~3.9-4.0 mg/LSB)

static uint8_t bwRateCodeForHz(uint16_t hz) {
  if (hz <= 30) return 0x08; // 25 Hz
  if (hz <= 75) return 0x09; // 50 Hz
  return 0x0A;               // 100 Hz
}

bool Adxl345Sensor::verifyAndSetup(uint16_t rateHz) {
  _rateHz = rateHz;
  _intervalMs = (_rateHz > 0) ? (1000UL / _rateHz) : 20UL;

  if (!i2cBus.probe(ADXL345_I2C_ADDR)) {
    return false;
  }

  uint8_t devId = 0;
  if (!i2cBus.readReg8(ADXL345_I2C_ADDR, REG_DEVID, devId) || devId != EXPECTED_DEVID) {
    return false;
  }

  // Full-resolution mode (bit 3 = 1) + +/-4g range (bits 1:0 = 0b01) -> 0x09
  if (!i2cBus.writeReg8(ADXL345_I2C_ADDR, REG_DATA_FORMAT, 0x09)) return false;
  if (!i2cBus.writeReg8(ADXL345_I2C_ADDR, REG_BW_RATE, bwRateCodeForHz(_rateHz))) return false;
  // Measure mode (bit 3 = 1)
  if (!i2cBus.writeReg8(ADXL345_I2C_ADDR, REG_POWER_CTL, 0x08)) return false;

  _consecutiveFailures = 0;
  return true;
}

bool Adxl345Sensor::init(uint16_t rateHz) {
  if (verifyAndSetup(rateHz)) {
    _health = SensorHealthState::OK;
    return true;
  }
  _health = SensorHealthState::MISSING;
  _pendingFault = true;
  _pendingFaultCode = "NOT_FOUND";
  return false;
}

void Adxl345Sensor::configure(uint16_t rateHz) {
  if (_health == SensorHealthState::OK) {
    if (!verifyAndSetup(rateHz)) {
      _health = SensorHealthState::ERROR;
      _pendingFault = true;
      _pendingFaultCode = "CONFIG_FAILED";
    }
  } else {
    _rateHz = rateHz;
    _intervalMs = (_rateHz > 0) ? (1000UL / _rateHz) : 20UL;
  }
}

void Adxl345Sensor::pushSample(const ImuSamplePoint& s) {
  if (_count == RING_CAPACITY) {
    _tail = (_tail + 1) % RING_CAPACITY;
    _count--;
  }
  _ring[_head] = s;
  _head = (_head + 1) % RING_CAPACITY;
  _count++;
}

bool Adxl345Sensor::popSample(ImuSamplePoint& out) {
  if (_count == 0) return false;
  out = _ring[_tail];
  _tail = (_tail + 1) % RING_CAPACITY;
  _count--;
  return true;
}

void Adxl345Sensor::poll(uint32_t nowMs) {
  if (_health != SensorHealthState::OK) {
    if (nowMs - _lastRecoveryAttemptMs >= SENSOR_RECOVER_MS) {
      _lastRecoveryAttemptMs = nowMs;
      _health = SensorHealthState::RECOVERING;
      if (verifyAndSetup(_rateHz)) {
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

  uint8_t raw[6] = {0};
  if (!i2cBus.readBytes(ADXL345_I2C_ADDR, REG_DATAX0, raw, 6)) {
    _consecutiveFailures++;
    if (_consecutiveFailures >= 5) {
      _health = SensorHealthState::ERROR;
      _pendingFault = true;
      _pendingFaultCode = "I2C_READ_FAILED";
    }
    return;
  }

  _consecutiveFailures = 0;

  int16_t rx = static_cast<int16_t>((static_cast<uint16_t>(raw[1]) << 8) | raw[0]);
  int16_t ry = static_cast<int16_t>((static_cast<uint16_t>(raw[3]) << 8) | raw[2]);
  int16_t rz = static_cast<int16_t>((static_cast<uint16_t>(raw[5]) << 8) | raw[4]);

  ImuSamplePoint pt{};
  pt.xG = static_cast<float>(rx) * LSB_TO_G;
  pt.yG = static_cast<float>(ry) * LSB_TO_G;
  pt.zG = static_cast<float>(rz) * LSB_TO_G;

  // Clamp to int16_t millig range (+/-16g -> +/-16000 mg fits safely in int16_t)
  pt.xMg = static_cast<int16_t>(lroundf(pt.xG * 1000.0f));
  pt.yMg = static_cast<int16_t>(lroundf(pt.yG * 1000.0f));
  pt.zMg = static_cast<int16_t>(lroundf(pt.zG * 1000.0f));
  pt.timestampMs = nowMs;

  pushSample(pt);
}

void Adxl345Sensor::shutdown() {
  if (_health == SensorHealthState::OK) {
    i2cBus.writeReg8(ADXL345_I2C_ADDR, REG_POWER_CTL, 0x00); // Standby mode
  }
}

bool Adxl345Sensor::consumeFaultFlag(const char*& codeOut) {
  if (!_pendingFault) return false;
  _pendingFault = false;
  codeOut = _pendingFaultCode ? _pendingFaultCode : "SENSOR_ERROR";
  return true;
}

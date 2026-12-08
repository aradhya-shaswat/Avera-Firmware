#include "i2c_bus.h"
#include <Arduino.h>

I2cBusManager i2cBus;

void I2cBusManager::clearBusLines() {
  // Release any slave holding SDA low by clocking SCL up to 9 times.
  pinMode(_sdaPin, INPUT_PULLUP);
  pinMode(_sclPin, INPUT_PULLUP);
  delayMicroseconds(5);

  if (digitalRead(_sdaPin) == LOW) {
    pinMode(_sclPin, OUTPUT);
    for (int i = 0; i < 9; i++) {
      digitalWrite(_sclPin, LOW);
      delayMicroseconds(5);
      digitalWrite(_sclPin, HIGH);
      delayMicroseconds(5);
      if (digitalRead(_sdaPin) == HIGH) {
        break;
      }
    }
    // Generate STOP condition
    pinMode(_sdaPin, OUTPUT);
    digitalWrite(_sdaPin, LOW);
    delayMicroseconds(5);
    pinMode(_sclPin, HIGH);
    delayMicroseconds(5);
    digitalWrite(_sdaPin, HIGH);
    delayMicroseconds(5);
    pinMode(_sdaPin, INPUT_PULLUP);
    pinMode(_sclPin, INPUT_PULLUP);
  }
}

bool I2cBusManager::init(uint8_t sdaPin, uint8_t sclPin, uint32_t freqHz) {
  _sdaPin = sdaPin;
  _sclPin = sclPin;
  _freqHz = freqHz;

  clearBusLines();
  bool ok = Wire.begin(_sdaPin, _sclPin, _freqHz);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  _initialized = ok;
  return ok;
}

bool I2cBusManager::probe(uint8_t addr) {
  if (!_initialized) return false;
  Wire.beginTransmission(addr);
  uint8_t err = Wire.endTransmission(true);
  if (err == 0) {
    recordSuccess();
    return true;
  }
  return false;
}

uint8_t I2cBusManager::scanBus(uint8_t* foundAddrs, uint8_t maxAddrs) {
  if (!_initialized || !foundAddrs || maxAddrs == 0) return 0;
  uint8_t count = 0;
  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission(true) == 0) {
      if (count < maxAddrs) {
        foundAddrs[count++] = addr;
      }
    }
  }
  return count;
}

bool I2cBusManager::writeReg8(uint8_t addr, uint8_t reg, uint8_t value) {
  if (!_initialized) return false;
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  if (Wire.endTransmission(true) != 0) {
    recordError();
    return false;
  }
  recordSuccess();
  return true;
}

bool I2cBusManager::writeReg16BE(uint8_t addr, uint8_t reg, uint16_t value) {
  if (!_initialized) return false;
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(static_cast<uint8_t>((value >> 8) & 0xFF));
  Wire.write(static_cast<uint8_t>(value & 0xFF));
  if (Wire.endTransmission(true) != 0) {
    recordError();
    return false;
  }
  recordSuccess();
  return true;
}

bool I2cBusManager::readReg8(uint8_t addr, uint8_t reg, uint8_t& out) {
  return readBytes(addr, reg, &out, 1);
}

bool I2cBusManager::readBytes(uint8_t addr, uint8_t reg, uint8_t* buf, size_t len) {
  if (!_initialized || !buf || len == 0) return false;

  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    recordError();
    return false;
  }

  size_t got = Wire.requestFrom(static_cast<uint16_t>(addr), static_cast<uint8_t>(len), true);
  if (got != len) {
    while (Wire.available()) {
      (void)Wire.read();
    }
    recordError();
    return false;
  }

  for (size_t i = 0; i < len; i++) {
    int c = Wire.read();
    if (c < 0) {
      recordError();
      return false;
    }
    buf[i] = static_cast<uint8_t>(c);
  }

  recordSuccess();
  return true;
}

void I2cBusManager::recordSuccess() {
  _consecutiveErrors = 0;
}

void I2cBusManager::recordError() {
  _totalErrors++;
  _consecutiveErrors++;
}

bool I2cBusManager::recoverBusIfNeeded(uint32_t nowMs) {
  if (_consecutiveErrors < I2C_MAX_CONSEC_ERRORS) {
    return false;
  }
  if (nowMs - _lastRecoveryMs < 2000UL) {
    return false;
  }
  _lastRecoveryMs = nowMs;
  forceRecoverBus();
  return true;
}

void I2cBusManager::forceRecoverBus() {
  Wire.end();
  clearBusLines();
  Wire.begin(_sdaPin, _sclPin, _freqHz);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  _consecutiveErrors = 0;
}

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <Wire.h>
#include "../config/pins.h"
#include "../config/firmware_config.h"

class I2cBusManager {
public:
  bool init(uint8_t sdaPin = SDA_PIN, uint8_t sclPin = SCL_PIN, uint32_t freqHz = I2C_BUS_FREQ_HZ);
  bool probe(uint8_t addr);
  uint8_t scanBus(uint8_t* foundAddrs, uint8_t maxAddrs);

  bool writeReg8(uint8_t addr, uint8_t reg, uint8_t value);
  bool writeReg16BE(uint8_t addr, uint8_t reg, uint16_t value);
  bool readReg8(uint8_t addr, uint8_t reg, uint8_t& out);
  bool readBytes(uint8_t addr, uint8_t reg, uint8_t* buf, size_t len);

  void recordSuccess();
  void recordError();
  bool recoverBusIfNeeded(uint32_t nowMs);
  void forceRecoverBus();

  uint32_t totalErrors() const { return _totalErrors; }
  uint32_t consecutiveErrors() const { return _consecutiveErrors; }

private:
  void clearBusLines();

  uint8_t  _sdaPin = SDA_PIN;
  uint8_t  _sclPin = SCL_PIN;
  uint32_t _freqHz = I2C_BUS_FREQ_HZ;
  bool     _initialized = false;
  uint32_t _totalErrors = 0;
  uint32_t _consecutiveErrors = 0;
  uint32_t _lastRecoveryMs = 0;
};

extern I2cBusManager i2cBus;

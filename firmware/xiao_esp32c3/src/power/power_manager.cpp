#include "power_manager.h"
#include "../config/pins.h"
#include "../config/firmware_config.h"
#include "../sensors/i2c_bus.h"
#include <Arduino.h>
#include <esp_task_wdt.h>
#include <esp_sleep.h>

PowerManager powerManager;

// MAX17048 Registers
static constexpr uint8_t REG_MAX17048_VCELL   = 0x02;
static constexpr uint8_t REG_MAX17048_SOC     = 0x04;
static constexpr uint8_t REG_MAX17048_VERSION = 0x08;

void PowerManager::initWatchdog() {
  esp_task_wdt_config_t twdtConfig = {
    .timeout_ms = AVERA_WDT_TIMEOUT_SEC * 1000U,
    .idle_core_mask = 0,
    .trigger_panic = true
  };

  if (esp_task_wdt_reconfigure(&twdtConfig) != ESP_OK) {
    (void)esp_task_wdt_init(&twdtConfig);
  }
  (void)esp_task_wdt_add(NULL);
}

void PowerManager::feedWatchdog() {
  (void)esp_task_wdt_reset();
}

bool PowerManager::probeBatteryGauge() {
  _battery = BatteryTelemetry{};
  _battery.percent = 0xFF;
  _battery.health = SensorHealthState::MISSING;

  if (!i2cBus.probe(MAX17048_I2C_ADDR)) {
    return false;
  }

  uint8_t verBuf[2] = {0};
  if (!i2cBus.readBytes(MAX17048_I2C_ADDR, REG_MAX17048_VERSION, verBuf, 2)) {
    return false;
  }

  _battery.available = true;
  _battery.health = SensorHealthState::OK;
  pollBattery(millis());
  return true;
}

void PowerManager::pollBattery(uint32_t nowMs) {
  if (!_battery.available) return;
  if (_lastBatteryPollMs != 0 && (nowMs - _lastBatteryPollMs) < 10000UL) {
    return;
  }
  _lastBatteryPollMs = nowMs;

  uint8_t vcellBuf[2] = {0};
  uint8_t socBuf[2]   = {0};
  if (!i2cBus.readBytes(MAX17048_I2C_ADDR, REG_MAX17048_VCELL, vcellBuf, 2) ||
      !i2cBus.readBytes(MAX17048_I2C_ADDR, REG_MAX17048_SOC, socBuf, 2)) {
    _battery.health = SensorHealthState::ERROR;
    return;
  }

  uint16_t rawVcell = (static_cast<uint16_t>(vcellBuf[0]) << 8) | vcellBuf[1];
  uint32_t mv = (static_cast<uint32_t>(rawVcell) * 78125UL) / 1000000UL;
  uint8_t pct = socBuf[0];
  if (pct > 100) pct = 100;

  _battery.millivolts = static_cast<uint16_t>(mv);
  _battery.percent = pct;
  _battery.health = SensorHealthState::OK;
}

void PowerManager::enterDeepSleep(uint32_t wakeSeconds) {
  (void)esp_task_wdt_delete(NULL);
  if (wakeSeconds > 0) {
    esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(wakeSeconds) * 1000000ULL);
  }
  delay(50);
  esp_deep_sleep_start();
}

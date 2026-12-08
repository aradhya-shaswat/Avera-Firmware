#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "../device/device_status.h"

struct BatteryTelemetry {
  bool              available;
  uint8_t           percent;
  uint16_t          millivolts;
  bool              charging;
  SensorHealthState health;
};

class PowerManager {
public:
  void initWatchdog();
  void feedWatchdog();

  bool probeBatteryGauge();
  void pollBattery(uint32_t nowMs);
  const BatteryTelemetry& battery() const { return _battery; }

  void enterDeepSleep(uint32_t wakeSeconds);

private:
  BatteryTelemetry _battery{};
  uint32_t _lastBatteryPollMs = 0;
};

extern PowerManager powerManager;

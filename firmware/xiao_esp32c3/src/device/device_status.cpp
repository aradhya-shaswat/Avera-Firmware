#include "device_status.h"
#include <Arduino.h>
#include <esp_mac.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

DeviceStatusManager deviceStatus;

void DeviceStatusManager::init() {
  memset(&_snap, 0, sizeof(_snap));

  uint8_t mac[6] = {0};
  esp_read_mac(mac, ESP_MAC_BT);
  snprintf(_snap.deviceId, sizeof(_snap.deviceId), "%s%02X%02X", AVERA_BLE_PREFIX, mac[4], mac[5]);

  _snap.max30102Health = SensorHealthState::MISSING;
  _snap.adxl345Health  = SensorHealthState::MISSING;
  _snap.tmp117Health   = SensorHealthState::MISSING;
  _snap.max17048Health = SensorHealthState::MISSING;

  _snap.hrQuality      = QUALITY_INVALID;
  _snap.spo2Quality    = QUALITY_INVALID;
  _snap.activityLevel  = ActivityLevel::SEDENTARY;
  _snap.temperatureC   = NAN;
  _snap.batteryPercent = 0xFF;
  _snap.wifiIp[0]      = '\0';
}

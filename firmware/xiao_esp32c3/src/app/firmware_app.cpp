#include "firmware_app.h"
#include "../config/pins.h"
#include "../config/firmware_config.h"
#include "../protocol/device_protocol.h"
#include "../device/device_status.h"
#include "../storage/nvs_config.h"
#include "../sensors/i2c_bus.h"
#include "../sensors/max30102.h"
#include "../sensors/adxl345.h"
#include "../sensors/tmp117.h"
#include "../processing/heart_rate.h"
#include "../processing/spo2.h"
#include "../processing/activity.h"
#include "../power/power_manager.h"
#include "../connectivity/command_handler.h"
#include "../connectivity/ble_service.h"
#include "../connectivity/wifi_service.h"
#include "../connectivity/serial_protocol.h"

#include <Arduino.h>
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static constexpr float GRAVITY_MPS2 = 9.80665f;

// -----------------------------------------------------------------------------
// Minimal, zero-heap JSON field extractors for flat config/command payloads
// -----------------------------------------------------------------------------
static const char* findJsonKey(const char* json, const char* key) {
  if (!json || !key) return nullptr;
  char pat[40];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char* p = strstr(json, pat);
  if (!p) return nullptr;
  p += strlen(pat);
  while (*p && (*p == ' ' || *p == '\t' || *p == ':')) {
    p++;
  }
  return p;
}

static bool jsonGetString(const char* json, const char* key, char* out, size_t cap) {
  const char* p = findJsonKey(json, key);
  if (!p || *p != '"') return false;
  p++;
  size_t idx = 0;
  while (*p && *p != '"' && idx + 1 < cap) {
    if (*p == '\\' && *(p + 1) != '\0') {
      p++;
    }
    out[idx++] = *p++;
  }
  out[idx] = '\0';
  return (*p == '"');
}

static bool jsonGetInt(const char* json, const char* key, long& out) {
  const char* p = findJsonKey(json, key);
  if (!p || (*p != '-' && !isdigit(static_cast<unsigned char>(*p)))) return false;
  char* endPtr = nullptr;
  long val = strtol(p, &endPtr, 10);
  if (endPtr == p) return false;
  out = val;
  return true;
}

static bool jsonGetBool(const char* json, const char* key, bool& out) {
  const char* p = findJsonKey(json, key);
  if (!p) return false;
  if (strncmp(p, "true", 4) == 0) {
    out = true;
    return true;
  }
  if (strncmp(p, "false", 5) == 0) {
    out = false;
    return true;
  }
  return false;
}

class AveraApplication : public FirmwareCommandSink {
public:
  void setup() {
    deviceStatus.init();
    nvsConfig.load(_cfg);

    serialProtocol.init(this);
    i2cBus.init(SDA_PIN, SCL_PIN, I2C_BUS_FREQ_HZ);

    initSensors();

    powerManager.initWatchdog();

    bleService.init(deviceStatus.deviceId(), powerManager.battery().available, this);
    wifiService.init(this);
    wifiService.applyConfig(_cfg, deviceStatus.deviceId());

    syncSnapshotMetadata(millis());
    serialProtocol.sendHello(deviceStatus.snapshot());
  }

  void loop() {
    uint32_t nowMs = millis();
    powerManager.feedWatchdog();

    // 1. Poll I2C sensors independently (non-blocking)
    _max30102.poll(nowMs);
    _adxl345.poll(nowMs);
    _tmp117.poll(nowMs);
    powerManager.pollBattery(nowMs);

    // Trigger non-blocking I2C bus recovery if consecutive failures accumulate
    i2cBus.recoverBusIfNeeded(nowMs);

    // 2. Drain ADXL345 samples -> activity & step processing -> transport queues
    ImuSamplePoint imuSample{};
    while (_adxl345.popSample(imuSample)) {
      ActivityResult act = _activity.update(
        imuSample.xG, imuSample.yG, imuSample.zG, imuSample.timestampMs, _cfg.accelRateHz
      );
      DeviceSnapshot& s = deviceStatus.snapshot();
      s.accelXG = imuSample.xG;
      s.accelYG = imuSample.yG;
      s.accelZG = imuSample.zG;
      s.stepCount = act.stepCount;
      s.activityLevel = act.level;
      s.isMoving = act.isMoving;
      s.motionArtifact = act.motionArtifact;

      bleService.queueImuSample(imuSample.xMg, imuSample.yMg, imuSample.zMg, _cfg.streamRawImu);
      if (_cfg.serialRawStream) {
        serialProtocol.queueImuSample(imuSample.xMg, imuSample.yMg, imuSample.zMg);
      }
    }

    // 3. Drain MAX30102 FIFO samples -> HR & SpO2 processing -> transport queues
    PpgRawSample ppgSample{};
    while (_max30102.popSample(ppgSample)) {
      bool finger = _max30102.fingerDetected();
      bool motionArt = deviceStatus.snapshot().motionArtifact;

      HeartRateResult hr = _heartRate.update(
        ppgSample.red, ppgSample.ir, ppgSample.timestampMs,
        finger, motionArt, _cfg.ppgRateHz
      );
      SpO2Result spo2 = _spo2.update(
        ppgSample.red, ppgSample.ir, finger, hr.valid, motionArt, _cfg.ppgRateHz
      );

      DeviceSnapshot& s = deviceStatus.snapshot();
      s.lastRedRaw = ppgSample.red;
      s.lastIrRaw  = ppgSample.ir;
      s.fingerDetected = finger;

      s.hrBpm = hr.bpm;
      s.hrValid = hr.valid;
      s.hrConfidencePct = hr.confidencePct;
      s.hrQuality = hr.quality;
      s.latestPpiMs = hr.latestPpiMs;

      s.spo2Pct = spo2.percent;
      s.spo2Valid = spo2.valid;
      s.spo2ConfidencePct = spo2.confidencePct;
      s.spo2Quality = spo2.quality;
      s.spo2RatioX1000 = spo2.ratioX1000;

      if (hr.newBeatDetected) {
        bleService.notifyPulseInterval(hr.newBeatPpiMs, hr.newBeatArtifact);
      }
      bleService.queuePpgSample(ppgSample.red, ppgSample.ir, _cfg.streamRawPpg);
      if (_cfg.serialRawStream) {
        serialProtocol.queuePpgSample(ppgSample.red, ppgSample.ir);
      }
    }

    // Clear HR/SpO2 immediately if finger removed or sensor offline
    if (!_max30102.isReady() || !_max30102.fingerDetected()) {
      DeviceSnapshot& s = deviceStatus.snapshot();
      if (!_max30102.isReady()) {
        s.fingerDetected = false;
      }
      if (!s.fingerDetected) {
        _heartRate.reset();
        _spo2.reset();
        s.hrValid = false;
        s.hrBpm = 0;
        s.hrConfidencePct = 0;
        s.hrQuality = QUALITY_INVALID;
        s.spo2Valid = false;
        s.spo2Pct = 0;
        s.spo2ConfidencePct = 0;
        s.spo2Quality = QUALITY_INVALID;
      }
    }

    // 4. Sync TMP117 temperature & fault reports
    if (_tmp117.consumeUpdatedFlag()) {
      DeviceSnapshot& s = deviceStatus.snapshot();
      s.temperatureC = _tmp117.temperatureC();
      s.temperatureValid = _tmp117.hasValidReading();
      s.temperatureSkinPlausible = _tmp117.isSkinContactPlausible();
    } else if (!_tmp117.isReady()) {
      DeviceSnapshot& s = deviceStatus.snapshot();
      s.temperatureValid = false;
      s.temperatureSkinPlausible = false;
      s.temperatureC = NAN;
    }

    emitPendingSensorFaults(nowMs);
    syncSnapshotMetadata(nowMs);

    // 5. Service connectivity transports (non-blocking)
    const DeviceSnapshot& snap = deviceStatus.snapshot();
    bleService.poll(nowMs, snap);
    wifiService.poll(nowMs);
    serialProtocol.poll(nowMs, snap, _cfg.serialRawStream);

    if (_pendingDeepSleep) {
      executeDeepSleep();
    }

    delay(1);
  }

  bool handleJsonCommand(const char* jsonCmd, char* responseOut, size_t responseCap) override {
    if (!jsonCmd || !responseOut || responseCap == 0) return false;

    char cmd[32] = {0};
    if (!jsonGetString(jsonCmd, "cmd", cmd, sizeof(cmd))) {
      snprintf(responseOut, responseCap, "{\"v\":2,\"type\":\"config_ack\",\"ok\":false,\"error\":\"missing_cmd\"}");
      return false;
    }

    if (strcmp(cmd, "get_config") == 0) {
      formatConfigJson(responseOut, responseCap);
      return true;
    }

    if (strcmp(cmd, "get_status") == 0) {
      formatStatusJson(responseOut, responseCap, false);
      return true;
    }

    if (strcmp(cmd, "hello") == 0) {
      serialProtocol.sendHello(deviceStatus.snapshot());
      snprintf(responseOut, responseCap, "{\"v\":2,\"type\":\"config_ack\",\"cmd\":\"hello\",\"ok\":true}");
      return true;
    }

    if (strcmp(cmd, "reset_steps") == 0) {
      _activity.resetSteps();
      deviceStatus.snapshot().stepCount = 0;
      snprintf(responseOut, responseCap, "{\"v\":2,\"type\":\"config_ack\",\"cmd\":\"reset_steps\",\"ok\":true,\"steps\":0}");
      return true;
    }

    if (strcmp(cmd, "reinit_sensors") == 0) {
      initSensors();
      snprintf(
        responseOut, responseCap,
        "{\"v\":2,\"type\":\"config_ack\",\"cmd\":\"reinit_sensors\",\"ok\":true,\"max30102\":\"%s\",\"adxl345\":\"%s\",\"tmp117\":\"%s\"}",
        sensorHealthToStr(_max30102.health()),
        sensorHealthToStr(_adxl345.health()),
        sensorHealthToStr(_tmp117.health())
      );
      return true;
    }

    if (strcmp(cmd, "set_config") == 0) {
      long v = 0;
      bool b = false;
      bool sensorChanged = false;

      if (jsonGetInt(jsonCmd, "ppg_hz", v)) {
        uint16_t rate = (v <= 30) ? 25 : (v <= 75 ? 50 : 100);
        if (rate != _cfg.ppgRateHz) {
          _cfg.ppgRateHz = rate;
          sensorChanged = true;
        }
      }
      if (jsonGetInt(jsonCmd, "accel_hz", v)) {
        uint16_t rate = (v <= 30) ? 25 : (v <= 75 ? 50 : 100);
        if (rate != _cfg.accelRateHz) {
          _cfg.accelRateHz = rate;
          _adxl345.configure(_cfg.accelRateHz);
        }
      }
      if (jsonGetInt(jsonCmd, "temp_ms", v)) {
        if (v < 500) v = 500;
        if (v > 60000) v = 60000;
        _cfg.tempIntervalMs = static_cast<uint32_t>(v);
        _tmp117.configure(_cfg.tempIntervalMs);
      }
      if (jsonGetInt(jsonCmd, "led_amp", v)) {
        if (v < 5) v = 5;
        if (v > 255) v = 255;
        if (static_cast<uint8_t>(v) != _cfg.ppgLedAmp) {
          _cfg.ppgLedAmp = static_cast<uint8_t>(v);
          sensorChanged = true;
        }
      }
      if (jsonGetBool(jsonCmd, "raw_ppg", b))    _cfg.streamRawPpg = b;
      if (jsonGetBool(jsonCmd, "raw_imu", b))    _cfg.streamRawImu = b;
      if (jsonGetBool(jsonCmd, "serial_raw", b)) _cfg.serialRawStream = b;

      if (sensorChanged) {
        _max30102.configure(_cfg.ppgRateHz, _cfg.ppgLedAmp);
        _heartRate.reset();
        _spo2.reset();
      }
      nvsConfig.save(_cfg);
      formatConfigJson(responseOut, responseCap);
      return true;
    }

    if (strcmp(cmd, "set_wifi") == 0) {
      bool en = _cfg.wifiEnabled;
      (void)jsonGetBool(jsonCmd, "enabled", en);
      char ssid[WIFI_SSID_MAX_LEN] = {0};
      char pass[WIFI_PASS_MAX_LEN] = {0};
      if (jsonGetString(jsonCmd, "ssid", ssid, sizeof(ssid))) {
        strncpy(_cfg.wifiSsid, ssid, sizeof(_cfg.wifiSsid) - 1);
        _cfg.wifiSsid[sizeof(_cfg.wifiSsid) - 1] = '\0';
      }
      if (jsonGetString(jsonCmd, "pass", pass, sizeof(pass))) {
        strncpy(_cfg.wifiPass, pass, sizeof(_cfg.wifiPass) - 1);
        _cfg.wifiPass[sizeof(_cfg.wifiPass) - 1] = '\0';
      }
      _cfg.wifiEnabled = en;
      nvsConfig.saveWifi(_cfg.wifiEnabled, _cfg.wifiSsid, _cfg.wifiPass);
      wifiService.applyConfig(_cfg, deviceStatus.deviceId());
      formatConfigJson(responseOut, responseCap);
      return true;
    }

    if (strcmp(cmd, "wifi_disconnect") == 0) {
      _cfg.wifiEnabled = false;
      nvsConfig.saveWifi(false, nullptr, nullptr);
      wifiService.disconnect();
      snprintf(responseOut, responseCap, "{\"v\":2,\"type\":\"config_ack\",\"cmd\":\"wifi_disconnect\",\"ok\":true,\"wifi_enabled\":false}");
      return true;
    }

    if (strcmp(cmd, "deep_sleep") == 0) {
      long sec = 0;
      (void)jsonGetInt(jsonCmd, "sec", sec);
      if (sec < 0) sec = 0;
      _deepSleepSeconds = static_cast<uint32_t>(sec);
      _pendingDeepSleep = true;
      snprintf(responseOut, responseCap, "{\"v\":2,\"type\":\"config_ack\",\"cmd\":\"deep_sleep\",\"ok\":true,\"sec\":%lu}", static_cast<unsigned long>(_deepSleepSeconds));
      return true;
    }

    snprintf(responseOut, responseCap, "{\"v\":2,\"type\":\"config_ack\",\"ok\":false,\"error\":\"unknown_cmd\"}");
    return false;
  }

  size_t formatTelemetryJson(char* out, size_t cap, const char* connectionName) const override {
    if (!out || cap == 0) return 0;
    const DeviceSnapshot& s = deviceStatus.snapshot();
    uint32_t seq = deviceStatus.nextSeq();

    char batStr[12];
    if (s.batteryAvailable) snprintf(batStr, sizeof(batStr), "%u", s.batteryPercent);
    else snprintf(batStr, sizeof(batStr), "null");

    char hrStr[12];
    if (s.hrValid) snprintf(hrStr, sizeof(hrStr), "%u", s.hrBpm);
    else snprintf(hrStr, sizeof(hrStr), "null");

    char spo2Str[12];
    if (s.spo2Valid) snprintf(spo2Str, sizeof(spo2Str), "%u", s.spo2Pct);
    else snprintf(spo2Str, sizeof(spo2Str), "null");

    char tempStr[16];
    if (s.temperatureValid && !isnan(s.temperatureC)) snprintf(tempStr, sizeof(tempStr), "%.2f", s.temperatureC);
    else snprintf(tempStr, sizeof(tempStr), "null");

    char axMps[16], ayMps[16], azMps[16], axG[16], ayG[16], azG[16];
    if (s.adxl345Health == SensorHealthState::OK) {
      snprintf(axMps, sizeof(axMps), "%.3f", s.accelXG * GRAVITY_MPS2);
      snprintf(ayMps, sizeof(ayMps), "%.3f", s.accelYG * GRAVITY_MPS2);
      snprintf(azMps, sizeof(azMps), "%.3f", s.accelZG * GRAVITY_MPS2);
      snprintf(axG, sizeof(axG), "%.3f", s.accelXG);
      snprintf(ayG, sizeof(ayG), "%.3f", s.accelYG);
      snprintf(azG, sizeof(azG), "%.3f", s.accelZG);
    } else {
      snprintf(axMps, sizeof(axMps), "null");
      snprintf(ayMps, sizeof(ayMps), "null");
      snprintf(azMps, sizeof(azMps), "null");
      snprintf(axG, sizeof(axG), "null");
      snprintf(ayG, sizeof(ayG), "null");
      snprintf(azG, sizeof(azG), "null");
    }

    int n = snprintf(
      out, cap,
      "{\"protocol_version\":\"%s\",\"v\":%d,\"type\":\"telemetry\","
      "\"device\":{\"id\":\"%s\",\"firmware_version\":\"%s\",\"hardware\":\"%s\",\"battery_percent\":%s,\"connection\":\"%s\"},"
      "\"seq\":%lu,\"uptime_ms\":%lu,"
      "\"sensors\":{"
        "\"heart_rate\":{\"value\":%s,\"valid\":%s,\"quality\":\"%s\",\"confidence\":%.2f,\"ppi_ms\":%u},"
        "\"spo2\":{\"value\":%s,\"valid\":%s,\"quality\":\"%s\",\"confidence\":%.2f,\"is_estimate\":true},"
        "\"temperature\":{\"value\":%s,\"unit\":\"celsius\",\"valid\":%s,\"placement\":\"skin_contact_sensor\"},"
        "\"accelerometer\":{\"x\":%s,\"y\":%s,\"z\":%s,\"unit\":\"m/s2\",\"x_g\":%s,\"y_g\":%s,\"z_g\":%s,\"steps\":%lu,\"activity\":\"%s\",\"moving\":%s},"
        "\"ppg\":{\"red\":%lu,\"ir\":%lu,\"finger_detected\":%s,\"signal_quality\":\"%s\"}"
      "},"
      "\"diagnostics\":{\"max30102\":\"%s\",\"adxl345\":\"%s\",\"tmp117\":\"%s\",\"max17048\":\"%s\",\"i2c_errors\":%lu},"
      "\"timestamp_ms\":%lu}",
      AVERA_PROTOCOL_VERSION, AVERA_PROTOCOL_NUM,
      s.deviceId, AVERA_FW_VERSION, AVERA_HW_NAME, batStr, connectionName ? connectionName : "serial",
      static_cast<unsigned long>(seq), static_cast<unsigned long>(s.uptimeMs),
      hrStr, s.hrValid ? "true" : "false", signalQualityToStr(s.hrQuality),
      static_cast<double>(s.hrConfidencePct) / 100.0, static_cast<unsigned>(s.latestPpiMs),
      spo2Str, s.spo2Valid ? "true" : "false", signalQualityToStr(s.spo2Quality),
      static_cast<double>(s.spo2ConfidencePct) / 100.0,
      tempStr, s.temperatureValid ? "true" : "false",
      axMps, ayMps, azMps, axG, ayG, azG,
      static_cast<unsigned long>(s.stepCount), activityLevelToStr(s.activityLevel), s.isMoving ? "true" : "false",
      static_cast<unsigned long>(s.lastRedRaw), static_cast<unsigned long>(s.lastIrRaw),
      s.fingerDetected ? "true" : "false", signalQualityToStr(s.hrQuality),
      sensorHealthToStr(s.max30102Health), sensorHealthToStr(s.adxl345Health),
      sensorHealthToStr(s.tmp117Health), sensorHealthToStr(s.max17048Health),
      static_cast<unsigned long>(s.i2cErrors),
      static_cast<unsigned long>(s.uptimeMs)
    );

    return (n > 0 && static_cast<size_t>(n) < cap) ? static_cast<size_t>(n) : 0;
  }

  size_t formatStatusJson(char* out, size_t cap, bool compact) const override {
    if (!out || cap == 0) return 0;
    const DeviceSnapshot& s = deviceStatus.snapshot();

    char batStr[12];
    if (s.batteryAvailable) snprintf(batStr, sizeof(batStr), "%u", s.batteryPercent);
    else snprintf(batStr, sizeof(batStr), "null");

    int n = 0;
    if (compact) {
      // Compact <= 235 byte JSON for BLE GATT status notification
      n = snprintf(
        out, cap,
        "{\"v\":2,\"id\":\"%s\",\"fw\":\"%s\",\"up\":%lu,\"bat\":%s,"
        "\"max\":\"%s\",\"adx\":\"%s\",\"tmp\":\"%s\",\"fg\":\"%s\","
        "\"i2c\":%lu,\"fng\":%s,\"stp\":%lu,\"act\":\"%s\",\"wifi\":%s,\"ip\":\"%s\"}",
        s.deviceId, AVERA_FW_VERSION, static_cast<unsigned long>(s.uptimeMs), batStr,
        sensorHealthToStr(s.max30102Health), sensorHealthToStr(s.adxl345Health),
        sensorHealthToStr(s.tmp117Health), sensorHealthToStr(s.max17048Health),
        static_cast<unsigned long>(s.i2cErrors), s.fingerDetected ? "true" : "false",
        static_cast<unsigned long>(s.stepCount), activityLevelToStr(s.activityLevel),
        s.wifiConnected ? "true" : "false", s.wifiIp
      );
    } else {
      n = snprintf(
        out, cap,
        "{\"protocol_version\":\"%s\",\"v\":%d,\"type\":\"status\",\"device_id\":\"%s\","
        "\"firmware_version\":\"%s\",\"hardware\":\"%s\",\"uptime_ms\":%lu,\"battery_percent\":%s,"
        "\"sensors\":{\"max30102\":\"%s\",\"adxl345\":\"%s\",\"tmp117\":\"%s\",\"max17048\":\"%s\"},"
        "\"i2c_errors\":%lu,\"finger_detected\":%s,\"steps\":%lu,\"activity\":\"%s\","
        "\"ble_connected\":%s,\"wifi\":{\"enabled\":%s,\"connected\":%s,\"ip\":\"%s\",\"rssi\":%d}}",
        AVERA_PROTOCOL_VERSION, AVERA_PROTOCOL_NUM, s.deviceId,
        AVERA_FW_VERSION, AVERA_HW_NAME, static_cast<unsigned long>(s.uptimeMs), batStr,
        sensorHealthToStr(s.max30102Health), sensorHealthToStr(s.adxl345Health),
        sensorHealthToStr(s.tmp117Health), sensorHealthToStr(s.max17048Health),
        static_cast<unsigned long>(s.i2cErrors), s.fingerDetected ? "true" : "false",
        static_cast<unsigned long>(s.stepCount), activityLevelToStr(s.activityLevel),
        s.bleConnected ? "true" : "false",
        s.wifiEnabled ? "true" : "false", s.wifiConnected ? "true" : "false",
        s.wifiIp, static_cast<int>(s.wifiRssi)
      );
    }

    return (n > 0 && static_cast<size_t>(n) < cap) ? static_cast<size_t>(n) : 0;
  }

  size_t formatConfigJson(char* out, size_t cap) const override {
    if (!out || cap == 0) return 0;
    int n = snprintf(
      out, cap,
      "{\"v\":2,\"type\":\"config\",\"ppg_hz\":%u,\"accel_hz\":%u,\"temp_ms\":%lu,"
      "\"led_amp\":%u,\"raw_ppg\":%s,\"raw_imu\":%s,\"serial_raw\":%s,"
      "\"wifi_enabled\":%s,\"wifi_ssid\":\"%s\",\"wifi_pass_set\":%s}",
      _cfg.ppgRateHz, _cfg.accelRateHz, static_cast<unsigned long>(_cfg.tempIntervalMs),
      _cfg.ppgLedAmp,
      _cfg.streamRawPpg ? "true" : "false",
      _cfg.streamRawImu ? "true" : "false",
      _cfg.serialRawStream ? "true" : "false",
      _cfg.wifiEnabled ? "true" : "false",
      _cfg.wifiSsid,
      (_cfg.wifiPass[0] != '\0') ? "true" : "false"
    );
    return (n > 0 && static_cast<size_t>(n) < cap) ? static_cast<size_t>(n) : 0;
  }

  void formatI2cScanJson(char* out, size_t cap) const override {
    uint8_t addrs[16] = {0};
    uint8_t cnt = i2cBus.scanBus(addrs, 16);
    int pos = snprintf(out, cap, "{\"v\":2,\"type\":\"i2c_scan\",\"sda\":%d,\"scl\":%d,\"devices\":[", SDA_PIN, SCL_PIN);
    for (uint8_t i = 0; i < cnt && pos > 0 && static_cast<size_t>(pos) < cap - 12; i++) {
      pos += snprintf(out + pos, cap - static_cast<size_t>(pos), "%s\"0x%02X\"", (i == 0 ? "" : ","), addrs[i]);
    }
    snprintf(out + pos, cap - static_cast<size_t>(pos), "]}");
  }

private:
  void initSensors() {
    _max30102.init(_cfg.ppgRateHz, _cfg.ppgLedAmp);
    _adxl345.init(_cfg.accelRateHz);
    _tmp117.init(_cfg.tempIntervalMs);
    powerManager.probeBatteryGauge();
  }

  void syncSnapshotMetadata(uint32_t nowMs) {
    deviceStatus.updateUptime(nowMs);
    DeviceSnapshot& s = deviceStatus.snapshot();
    s.max30102Health = _max30102.health();
    s.adxl345Health  = _adxl345.health();
    s.tmp117Health   = _tmp117.health();
    s.i2cErrors      = i2cBus.totalErrors();

    const BatteryTelemetry& bat = powerManager.battery();
    s.max17048Health   = bat.health;
    s.batteryAvailable = bat.available;
    s.batteryPercent   = bat.percent;
    s.batteryMv        = bat.millivolts;
    s.batteryCharging  = bat.charging;

    s.bleConnected  = bleService.isConnected();
    s.wifiEnabled   = wifiService.isEnabled();
    s.wifiConnected = wifiService.isConnected();
    s.wifiRssi      = wifiService.rssi();
    strncpy(s.wifiIp, wifiService.ipAddress(), sizeof(s.wifiIp) - 1);
    s.wifiIp[sizeof(s.wifiIp) - 1] = '\0';
  }

  void emitPendingSensorFaults(uint32_t nowMs) {
    const char* code = nullptr;
    if (_max30102.consumeFaultFlag(code)) {
      serialProtocol.sendSensorError(deviceStatus.deviceId(), "MAX30102", code, nowMs);
    }
    if (_adxl345.consumeFaultFlag(code)) {
      serialProtocol.sendSensorError(deviceStatus.deviceId(), "ADXL345", code, nowMs);
    }
    if (_tmp117.consumeFaultFlag(code)) {
      serialProtocol.sendSensorError(deviceStatus.deviceId(), "TMP117", code, nowMs);
    }
  }

  void executeDeepSleep() {
    _pendingDeepSleep = false;
    _max30102.shutdown();
    _adxl345.shutdown();
    _tmp117.shutdown();
    wifiService.disconnect();
    bleService.shutdown();
    powerManager.enterDeepSleep(_deepSleepSeconds);
  }

  AveraRuntimeConfig _cfg{};
  Max30102Sensor     _max30102;
  Adxl345Sensor      _adxl345;
  Tmp117Sensor       _tmp117;
  HeartRateProcessor _heartRate;
  SpO2Processor      _spo2;
  ActivityProcessor  _activity;

  bool     _pendingDeepSleep = false;
  uint32_t _deepSleepSeconds = 0;
};

static AveraApplication s_app;

void averaAppSetup() {
  s_app.setup();
}

void averaAppLoop() {
  s_app.loop();
}

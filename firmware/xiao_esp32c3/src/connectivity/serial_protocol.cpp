#include "serial_protocol.h"
#include <Arduino.h>
#include <string.h>
#include <stdio.h>

SerialProtocolManager serialProtocol;

void SerialProtocolManager::init(FirmwareCommandSink* cmdSink) {
  _cmdSink = cmdSink;
  Serial.setTxBufferSize(2048);
  Serial.begin(AVERA_SERIAL_BAUD);
  // Bounded brief settle for USB CDC without stalling boot
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0 < 400UL)) {
    delay(10);
  }
}

bool SerialProtocolManager::canWriteNonBlocking(size_t minSpace) const {
  return Serial && (Serial.availableForWrite() >= static_cast<int>(minSpace));
}

void SerialProtocolManager::sendHello(const DeviceSnapshot& snap) {
  if (!canWriteNonBlocking(128)) return;
  char buf[192];
  snprintf(
    buf, sizeof(buf),
    "{\"protocol_version\":\"%s\",\"v\":%d,\"type\":\"hello\",\"device\":\"%s\",\"firmware\":\"%s\",\"hardware\":\"%s\",\"uptime_ms\":%lu}",
    AVERA_PROTOCOL_VERSION,
    AVERA_PROTOCOL_NUM,
    snap.deviceId,
    AVERA_FW_VERSION,
    AVERA_HW_NAME,
    static_cast<unsigned long>(snap.uptimeMs)
  );
  Serial.println(buf);
}

void SerialProtocolManager::sendSensorError(
  const char* deviceId,
  const char* sensor,
  const char* code,
  uint32_t uptimeMs
) {
  if (!canWriteNonBlocking(128)) return;
  char buf[192];
  snprintf(
    buf, sizeof(buf),
    "{\"v\":%d,\"type\":\"sensor_error\",\"device\":\"%s\",\"sensor\":\"%s\",\"code\":\"%s\",\"uptime_ms\":%lu}",
    AVERA_PROTOCOL_NUM,
    deviceId ? deviceId : "AVERA-V2",
    sensor ? sensor : "UNKNOWN",
    code ? code : "ERROR",
    static_cast<unsigned long>(uptimeMs)
  );
  Serial.println(buf);
}

void SerialProtocolManager::queuePpgSample(uint32_t red, uint32_t ir) {
  if (_ppgCount >= WF_PPG_CAP) {
    // Shift left by 1 to preserve newest samples
    memmove(_ppgRed, _ppgRed + 1, (WF_PPG_CAP - 1) * sizeof(uint32_t));
    memmove(_ppgIr,  _ppgIr + 1,  (WF_PPG_CAP - 1) * sizeof(uint32_t));
    _ppgCount = WF_PPG_CAP - 1;
  }
  _ppgRed[_ppgCount] = red;
  _ppgIr[_ppgCount]  = ir;
  _ppgCount++;
}

void SerialProtocolManager::queueImuSample(int16_t xMg, int16_t yMg, int16_t zMg) {
  if (_imuCount >= WF_IMU_CAP) {
    memmove(_imuX, _imuX + 1, (WF_IMU_CAP - 1) * sizeof(int16_t));
    memmove(_imuY, _imuY + 1, (WF_IMU_CAP - 1) * sizeof(int16_t));
    memmove(_imuZ, _imuZ + 1, (WF_IMU_CAP - 1) * sizeof(int16_t));
    _imuCount = WF_IMU_CAP - 1;
  }
  _imuX[_imuCount] = xMg;
  _imuY[_imuCount] = yMg;
  _imuZ[_imuCount] = zMg;
  _imuCount++;
}

void SerialProtocolManager::flushWaveform(const DeviceSnapshot& snap) {
  if (_ppgCount == 0 && _imuCount == 0) return;
  if (!canWriteNonBlocking(128)) {
    _ppgCount = 0;
    _imuCount = 0;
    return;
  }

  char buf[768];
  int pos = snprintf(
    buf, sizeof(buf),
    "{\"v\":%d,\"type\":\"waveform\",\"device\":\"%s\",\"uptime_ms\":%lu,\"ppg\":[",
    AVERA_PROTOCOL_NUM,
    snap.deviceId,
    static_cast<unsigned long>(snap.uptimeMs)
  );

  for (uint8_t i = 0; i < _ppgCount && pos > 0 && static_cast<size_t>(pos) < sizeof(buf) - 48; i++) {
    pos += snprintf(
      buf + pos, sizeof(buf) - static_cast<size_t>(pos),
      "%s[%lu,%lu]",
      (i == 0) ? "" : ",",
      static_cast<unsigned long>(_ppgRed[i]),
      static_cast<unsigned long>(_ppgIr[i])
    );
  }

  pos += snprintf(buf + pos, sizeof(buf) - static_cast<size_t>(pos), "],\"imu\":[");

  for (uint8_t i = 0; i < _imuCount && pos > 0 && static_cast<size_t>(pos) < sizeof(buf) - 32; i++) {
    pos += snprintf(
      buf + pos, sizeof(buf) - static_cast<size_t>(pos),
      "%s[%d,%d,%d]",
      (i == 0) ? "" : ",",
      static_cast<int>(_imuX[i]),
      static_cast<int>(_imuY[i]),
      static_cast<int>(_imuZ[i])
    );
  }

  snprintf(buf + pos, sizeof(buf) - static_cast<size_t>(pos), "]}");
  Serial.println(buf);

  _ppgCount = 0;
  _imuCount = 0;
}

void SerialProtocolManager::handleLine(const char* line) {
  if (!line || line[0] == '\0') return;

  // JSON command directly
  if (line[0] == '{') {
    if (_cmdSink) {
      char resp[512];
      _cmdSink->handleJsonCommand(line, resp, sizeof(resp));
      if (canWriteNonBlocking(64)) Serial.println(resp);
    }
    return;
  }

  // Human-friendly debug CLI commands
  if (strcmp(line, "help") == 0) {
    if (canWriteNonBlocking(128)) {
      Serial.println("{\"v\":2,\"type\":\"help\",\"commands\":[\"hello\",\"status\",\"config\",\"scan\",\"raw on\",\"raw off\",\"steps reset\",\"reinit\",\"wifi off\"]}");
    }
  } else if (strcmp(line, "hello") == 0) {
    sendHello(deviceStatus.snapshot());
  } else if (strcmp(line, "status") == 0 && _cmdSink) {
    char buf[512];
    size_t len = _cmdSink->formatStatusJson(buf, sizeof(buf), false);
    if (len > 0 && canWriteNonBlocking(128)) Serial.println(buf);
  } else if (strcmp(line, "config") == 0 && _cmdSink) {
    char buf[384];
    size_t len = _cmdSink->formatConfigJson(buf, sizeof(buf));
    if (len > 0 && canWriteNonBlocking(128)) Serial.println(buf);
  } else if (strcmp(line, "scan") == 0 && _cmdSink) {
    char buf[256];
    _cmdSink->formatI2cScanJson(buf, sizeof(buf));
    if (canWriteNonBlocking(64)) Serial.println(buf);
  } else if (strcmp(line, "raw on") == 0 && _cmdSink) {
    char resp[384];
    _cmdSink->handleJsonCommand("{\"cmd\":\"set_config\",\"serial_raw\":true}", resp, sizeof(resp));
    if (canWriteNonBlocking(64)) Serial.println(resp);
  } else if (strcmp(line, "raw off") == 0 && _cmdSink) {
    char resp[384];
    _cmdSink->handleJsonCommand("{\"cmd\":\"set_config\",\"serial_raw\":false}", resp, sizeof(resp));
    if (canWriteNonBlocking(64)) Serial.println(resp);
  } else if (strcmp(line, "steps reset") == 0 && _cmdSink) {
    char resp[256];
    _cmdSink->handleJsonCommand("{\"cmd\":\"reset_steps\"}", resp, sizeof(resp));
    if (canWriteNonBlocking(64)) Serial.println(resp);
  } else if (strcmp(line, "reinit") == 0 && _cmdSink) {
    char resp[384];
    _cmdSink->handleJsonCommand("{\"cmd\":\"reinit_sensors\"}", resp, sizeof(resp));
    if (canWriteNonBlocking(64)) Serial.println(resp);
  } else if (strcmp(line, "wifi off") == 0 && _cmdSink) {
    char resp[256];
    _cmdSink->handleJsonCommand("{\"cmd\":\"wifi_disconnect\"}", resp, sizeof(resp));
    if (canWriteNonBlocking(64)) Serial.println(resp);
  }
}

void SerialProtocolManager::pollRxCommands() {
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c < 0) break;

    if (c == '\n' || c == '\r') {
      if (_rxLen > 0) {
        _rxBuf[_rxLen] = '\0';
        handleLine(_rxBuf);
        _rxLen = 0;
      }
    } else if (_rxLen < RX_LINE_MAX - 1) {
      _rxBuf[_rxLen++] = static_cast<char>(c);
    } else {
      // Discard oversized line cleanly
      _rxLen = 0;
    }
  }
}

void SerialProtocolManager::poll(uint32_t nowMs, const DeviceSnapshot& snap, bool streamRawWaveform) {
  pollRxCommands();

  if (streamRawWaveform && (nowMs - _lastWaveformMs >= SERIAL_WAVEFORM_MS)) {
    _lastWaveformMs = nowMs;
    flushWaveform(snap);
  } else if (!streamRawWaveform) {
    _ppgCount = 0;
    _imuCount = 0;
  }

  if (nowMs - _lastTelemetryMs >= SERIAL_TELEMETRY_MS) {
    _lastTelemetryMs = nowMs;
    if (canWriteNonBlocking(128) && _cmdSink) {
      char buf[1024];
      size_t len = _cmdSink->formatTelemetryJson(buf, sizeof(buf), "serial");
      if (len > 0) {
        Serial.println(buf);
      }
    }
  }
}

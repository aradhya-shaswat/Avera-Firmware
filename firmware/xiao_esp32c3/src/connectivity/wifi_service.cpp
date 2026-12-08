#include "wifi_service.h"
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Update.h>
#include <ctype.h>
#include <string.h>
#include <stdio.h>

WifiServiceManager wifiService;

static WebServer  s_httpServer(80);
static WiFiClient s_sseClient;
static bool       s_sseActive = false;

void WifiServiceManager::init(FirmwareCommandSink* cmdSink) {
  _cmdSink = cmdSink;
  WiFi.mode(WIFI_OFF);
  _enabled = false;
  _connected = false;
  _connecting = false;
  _serverRunning = false;
  _ip[0] = '\0';
}

void WifiServiceManager::sendCorsHeaders() {
  s_httpServer.sendHeader("Access-Control-Allow-Origin", "*");
  s_httpServer.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  s_httpServer.sendHeader("Access-Control-Allow-Headers", "Content-Type");
}

void WifiServiceManager::startHttpServer() {
  if (_serverRunning) return;

  s_httpServer.on("/api/v2/status", HTTP_OPTIONS, [this]() {
    sendCorsHeaders();
    s_httpServer.send(204);
  });

  s_httpServer.on("/api/v2/status", HTTP_GET, [this]() {
    sendCorsHeaders();
    char buf[512];
    if (_cmdSink) {
      _cmdSink->formatStatusJson(buf, sizeof(buf), false);
    } else {
      snprintf(buf, sizeof(buf), "{\"error\":\"no_sink\"}");
    }
    s_httpServer.send(200, "application/json", buf);
  });

  s_httpServer.on("/api/v2/telemetry", HTTP_OPTIONS, [this]() {
    sendCorsHeaders();
    s_httpServer.send(204);
  });

  s_httpServer.on("/api/v2/telemetry", HTTP_GET, [this]() {
    sendCorsHeaders();
    char buf[1024];
    if (_cmdSink) {
      _cmdSink->formatTelemetryJson(buf, sizeof(buf), "wifi");
    } else {
      snprintf(buf, sizeof(buf), "{\"error\":\"no_sink\"}");
    }
    s_httpServer.send(200, "application/json", buf);
  });

  s_httpServer.on("/api/v2/config", HTTP_OPTIONS, [this]() {
    sendCorsHeaders();
    s_httpServer.send(204);
  });

  s_httpServer.on("/api/v2/config", HTTP_GET, [this]() {
    sendCorsHeaders();
    char buf[384];
    if (_cmdSink) {
      _cmdSink->formatConfigJson(buf, sizeof(buf));
    } else {
      snprintf(buf, sizeof(buf), "{\"error\":\"no_sink\"}");
    }
    s_httpServer.send(200, "application/json", buf);
  });

  s_httpServer.on("/api/v2/config", HTTP_POST, [this]() {
    sendCorsHeaders();
    if (!s_httpServer.hasArg("plain")) {
      s_httpServer.send(400, "application/json", "{\"ok\":false,\"error\":\"missing_body\"}");
      return;
    }
    String body = s_httpServer.arg("plain");
    char resp[512];
    bool ok = _cmdSink && _cmdSink->handleJsonCommand(body.c_str(), resp, sizeof(resp));
    s_httpServer.send(ok ? 200 : 400, "application/json", resp);
  });

  s_httpServer.on("/api/v2/stream", HTTP_GET, []() {
    if (s_sseActive && s_sseClient) {
      s_sseClient.stop();
    }
    s_sseClient = s_httpServer.client();
    s_sseClient.print(
      "HTTP/1.1 200 OK\r\n"
      "Content-Type: text/event-stream\r\n"
      "Cache-Control: no-cache\r\n"
      "Connection: keep-alive\r\n"
      "Access-Control-Allow-Origin: *\r\n\r\n"
    );
    s_sseClient.print(": avera-v2 sse connected\n\n");
    s_sseActive = true;
  });

  s_httpServer.on(
    "/api/v2/ota",
    HTTP_POST,
    [this]() {
      sendCorsHeaders();
      bool ok = !Update.hasError();
      s_httpServer.send(ok ? 200 : 500, "application/json",
                        ok ? "{\"ok\":true,\"rebooting\":true}" : "{\"ok\":false,\"error\":\"ota_failed\"}");
      if (ok) {
        delay(200);
        ESP.restart();
      }
    },
    []() {
      HTTPUpload& upload = s_httpServer.upload();
      if (upload.status == UPLOAD_FILE_START) {
        Update.begin(UPDATE_SIZE_UNKNOWN);
      } else if (upload.status == UPLOAD_FILE_WRITE) {
        if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
          Update.abort();
        }
      } else if (upload.status == UPLOAD_FILE_END) {
        Update.end(true);
      }
    }
  );

  s_httpServer.begin();
  _serverRunning = true;

  // Start mDNS responder (<device_id_lowercase>.local)
  char host[28];
  size_t i = 0;
  for (; i < sizeof(host) - 1 && _deviceId[i] != '\0'; i++) {
    host[i] = static_cast<char>(tolower(static_cast<unsigned char>(_deviceId[i])));
  }
  host[i] = '\0';
  if (host[0] != '\0') {
    MDNS.begin(host);
    MDNS.addService("http", "tcp", 80);
  }
}

void WifiServiceManager::stopHttpServer() {
  if (s_sseActive) {
    if (s_sseClient) s_sseClient.stop();
    s_sseActive = false;
  }
  if (_serverRunning) {
    MDNS.end();
    s_httpServer.stop();
    _serverRunning = false;
  }
}

void WifiServiceManager::beginConnectAttempt(uint32_t nowMs) {
  if (_ssid[0] == '\0') return;
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(true); // Modem sleep to reduce ESP32-C3 Wi-Fi current draw
  WiFi.begin(_ssid, _pass);
  _connecting = true;
  _connected = false;
  _connectStartMs = nowMs;
}

void WifiServiceManager::applyConfig(const AveraRuntimeConfig& cfg, const char* deviceId) {
  if (deviceId) {
    strncpy(_deviceId, deviceId, sizeof(_deviceId) - 1);
    _deviceId[sizeof(_deviceId) - 1] = '\0';
  }

  if (!cfg.wifiEnabled || cfg.wifiSsid[0] == '\0') {
    disconnect();
    return;
  }

  bool credsChanged = (strcmp(_ssid, cfg.wifiSsid) != 0) || (strcmp(_pass, cfg.wifiPass) != 0);
  strncpy(_ssid, cfg.wifiSsid, sizeof(_ssid) - 1);
  _ssid[sizeof(_ssid) - 1] = '\0';
  strncpy(_pass, cfg.wifiPass, sizeof(_pass) - 1);
  _pass[sizeof(_pass) - 1] = '\0';

  _enabled = true;
  if (!_connected && !_connecting) {
    beginConnectAttempt(millis());
  } else if (credsChanged) {
    WiFi.disconnect(false);
    beginConnectAttempt(millis());
  }
}

void WifiServiceManager::disconnect() {
  stopHttpServer();
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  _enabled = false;
  _connected = false;
  _connecting = false;
  _ip[0] = '\0';
  _rssi = 0;
}

void WifiServiceManager::poll(uint32_t nowMs) {
  if (!_enabled) return;

  wl_status_t st = WiFi.status();
  if (st == WL_CONNECTED) {
    if (!_connected) {
      _connected = true;
      _connecting = false;
      IPAddress ip = WiFi.localIP();
      snprintf(_ip, sizeof(_ip), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
      startHttpServer();
    }
    _rssi = static_cast<int8_t>(WiFi.RSSI());
    s_httpServer.handleClient();
    pushSseTelemetry(nowMs);
    return;
  }

  // Disconnected or failed
  if (_connected) {
    _connected = false;
    _ip[0] = '\0';
    _rssi = 0;
    stopHttpServer();
    _nextRetryMs = nowMs + 10000UL;
  }

  if (_connecting) {
    if (nowMs - _connectStartMs >= WIFI_CONNECT_TIMEOUT_MS) {
      _connecting = false;
      WiFi.disconnect(false);
      _nextRetryMs = nowMs + 30000UL; // Back off 30 s to avoid burning power
    }
  } else if (nowMs >= _nextRetryMs) {
    beginConnectAttempt(nowMs);
  }
}

void WifiServiceManager::pushSseTelemetry(uint32_t nowMs) {
  if (!s_sseActive) return;
  if (!s_sseClient || !s_sseClient.connected()) {
    s_sseActive = false;
    return;
  }
  if (nowMs - _lastSsePushMs < 1000UL) return;
  _lastSsePushMs = nowMs;

  if (_cmdSink) {
    char buf[1024];
    size_t len = _cmdSink->formatTelemetryJson(buf, sizeof(buf), "wifi");
    if (len > 0) {
      s_sseClient.print("event: telemetry\ndata: ");
      s_sseClient.print(buf);
      s_sseClient.print("\n\n");
    }
  }
}

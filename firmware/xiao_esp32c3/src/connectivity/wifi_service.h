#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "../config/firmware_config.h"
#include "../device/device_status.h"
#include "command_handler.h"

class WifiServiceManager {
public:
  void init(FirmwareCommandSink* cmdSink);
  void applyConfig(const AveraRuntimeConfig& cfg, const char* deviceId);
  void disconnect();
  void poll(uint32_t nowMs);
  void pushSseTelemetry(uint32_t nowMs);

  bool isEnabled() const { return _enabled; }
  bool isConnected() const { return _connected; }
  int8_t rssi() const { return _rssi; }
  const char* ipAddress() const { return _ip; }

private:
  void beginConnectAttempt(uint32_t nowMs);
  void startHttpServer();
  void stopHttpServer();
  void sendCorsHeaders();

  FirmwareCommandSink* _cmdSink = nullptr;
  bool     _enabled = false;
  bool     _connected = false;
  bool     _connecting = false;
  bool     _serverRunning = false;
  char     _deviceId[24]{};
  char     _ssid[WIFI_SSID_MAX_LEN]{};
  char     _pass[WIFI_PASS_MAX_LEN]{};
  char     _ip[20]{};
  int8_t   _rssi = 0;

  uint32_t _connectStartMs = 0;
  uint32_t _nextRetryMs = 0;
  uint32_t _lastSsePushMs = 0;
};

extern WifiServiceManager wifiService;

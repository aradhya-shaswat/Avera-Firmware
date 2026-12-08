#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "../config/firmware_config.h"
#include "../protocol/device_protocol.h"
#include "../device/device_status.h"
#include "command_handler.h"

class BleServiceManager {
public:
  void init(const char* deviceName, bool hasBatteryGauge, FirmwareCommandSink* cmdSink);
  void shutdown();
  void poll(uint32_t nowMs, const DeviceSnapshot& snap);

  bool isConnected() const { return _connected; }
  void queuePpgSample(uint32_t red, uint32_t ir, bool streamRaw);
  void queueImuSample(int16_t xMg, int16_t yMg, int16_t zMg, bool streamRaw);
  void notifyPulseInterval(uint16_t intervalMs, bool artifact);
  void notifyConfigResponse(const char* json);

private:
  friend class AveraServerCallbacks;
  friend class AveraConfigCharCallbacks;

  void onClientConnect();
  void onClientDisconnect();
  void flushPpgBatch();
  void flushImuBatch();
  void notifyVitals(const DeviceSnapshot& snap);
  void notifyStatus(const DeviceSnapshot& snap);

  FirmwareCommandSink* _cmdSink = nullptr;
  bool     _initialized = false;
  bool     _connected = false;
  bool     _pendingAdvRestart = false;
  uint32_t _advRestartAtMs = 0;
  bool     _hasBatteryGauge = false;

  BlePpgBatchPacket _ppgBatch{};
  uint8_t           _ppgSeq = 0;

  BleImuBatchPacket _imuBatch{};
  uint8_t           _imuSeq = 0;

  uint32_t _lastVitalsNotifyMs = 0;
  uint32_t _lastStatusNotifyMs = 0;

  // Pending write command processed safely in main loop context
  static constexpr size_t CMD_BUF_SIZE = 240;
  volatile bool _hasPendingCmd = false;
  char _pendingCmdBuf[CMD_BUF_SIZE]{};
};

extern BleServiceManager bleService;

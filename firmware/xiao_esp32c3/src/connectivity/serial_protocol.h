#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "../config/firmware_config.h"
#include "../device/device_status.h"
#include "command_handler.h"

class SerialProtocolManager {
public:
  void init(FirmwareCommandSink* cmdSink);
  void sendHello(const DeviceSnapshot& snap);
  void sendSensorError(const char* deviceId, const char* sensor, const char* code, uint32_t uptimeMs);
  void queuePpgSample(uint32_t red, uint32_t ir);
  void queueImuSample(int16_t xMg, int16_t yMg, int16_t zMg);
  void poll(uint32_t nowMs, const DeviceSnapshot& snap, bool streamRawWaveform);

private:
  void pollRxCommands();
  void handleLine(const char* line);
  void flushWaveform(const DeviceSnapshot& snap);
  bool canWriteNonBlocking(size_t minSpace) const;

  static constexpr size_t RX_LINE_MAX    = 256;
  static constexpr uint8_t WF_PPG_CAP    = 10;
  static constexpr uint8_t WF_IMU_CAP    = 10;

  FirmwareCommandSink* _cmdSink = nullptr;
  char     _rxBuf[RX_LINE_MAX]{};
  size_t   _rxLen = 0;

  uint32_t _ppgRed[WF_PPG_CAP]{};
  uint32_t _ppgIr[WF_PPG_CAP]{};
  uint8_t  _ppgCount = 0;

  int16_t  _imuX[WF_IMU_CAP]{};
  int16_t  _imuY[WF_IMU_CAP]{};
  int16_t  _imuZ[WF_IMU_CAP]{};
  uint8_t  _imuCount = 0;

  uint32_t _lastTelemetryMs = 0;
  uint32_t _lastWaveformMs = 0;
};

extern SerialProtocolManager serialProtocol;

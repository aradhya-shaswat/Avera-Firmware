#pragma once

#include <stddef.h>

// Unified command/telemetry formatting interface shared across BLE, Serial, and Wi-Fi.
class FirmwareCommandSink {
public:
  virtual ~FirmwareCommandSink() = default;
  virtual bool handleJsonCommand(const char* jsonCmd, char* responseOut, size_t responseCap) = 0;
  virtual size_t formatTelemetryJson(char* out, size_t cap, const char* connectionName) const = 0;
  virtual size_t formatStatusJson(char* out, size_t cap, bool compact) const = 0;
  virtual size_t formatConfigJson(char* out, size_t cap) const = 0;
  virtual void formatI2cScanJson(char* out, size_t cap) const = 0;
};

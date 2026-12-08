#pragma once

#include "../config/firmware_config.h"

class NvsConfigStore {
public:
  void load(AveraRuntimeConfig& cfg);
  bool save(const AveraRuntimeConfig& cfg);
  bool saveWifi(bool enabled, const char* ssid, const char* pass);
  void resetToDefaults(AveraRuntimeConfig& cfg);
};

extern NvsConfigStore nvsConfig;

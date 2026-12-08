#include "nvs_config.h"
#include <Preferences.h>
#include <string.h>

NvsConfigStore nvsConfig;

static uint16_t clampSampleRate(uint16_t hz) {
  if (hz <= 30) return 25;
  if (hz <= 75) return 50;
  return 100;
}

void NvsConfigStore::load(AveraRuntimeConfig& cfg) {
  averaConfigSetDefaults(cfg);

  Preferences prefs;
  if (!prefs.begin(AVERA_NVS_NAMESPACE, true)) {
    return;
  }

  cfg.ppgRateHz       = clampSampleRate(prefs.getUShort("ppg_hz", PPG_DEFAULT_RATE_HZ));
  cfg.accelRateHz     = clampSampleRate(prefs.getUShort("acc_hz", ACCEL_DEFAULT_RATE_HZ));
  cfg.tempIntervalMs  = prefs.getULong("tmp_ms", TEMP_DEFAULT_INTERVAL_MS);
  if (cfg.tempIntervalMs < 500UL) cfg.tempIntervalMs = 500UL;
  if (cfg.tempIntervalMs > 60000UL) cfg.tempIntervalMs = 60000UL;

  cfg.ppgLedAmp       = prefs.getUChar("led_amp", PPG_DEFAULT_LED_AMP);
  cfg.streamRawPpg    = prefs.getBool("raw_ppg", true);
  cfg.streamRawImu    = prefs.getBool("raw_imu", true);
  cfg.serialRawStream = prefs.getBool("ser_raw", false);
  cfg.wifiEnabled     = prefs.getBool("wifi_en", false);

  String ssid = prefs.getString("wifi_ssid", "");
  String pass = prefs.getString("wifi_pass", "");
  strncpy(cfg.wifiSsid, ssid.c_str(), sizeof(cfg.wifiSsid) - 1);
  cfg.wifiSsid[sizeof(cfg.wifiSsid) - 1] = '\0';
  strncpy(cfg.wifiPass, pass.c_str(), sizeof(cfg.wifiPass) - 1);
  cfg.wifiPass[sizeof(cfg.wifiPass) - 1] = '\0';

  prefs.end();
}

bool NvsConfigStore::save(const AveraRuntimeConfig& cfg) {
  Preferences prefs;
  if (!prefs.begin(AVERA_NVS_NAMESPACE, false)) {
    return false;
  }

  prefs.putUShort("ppg_hz", cfg.ppgRateHz);
  prefs.putUShort("acc_hz", cfg.accelRateHz);
  prefs.putULong("tmp_ms", cfg.tempIntervalMs);
  prefs.putUChar("led_amp", cfg.ppgLedAmp);
  prefs.putBool("raw_ppg", cfg.streamRawPpg);
  prefs.putBool("raw_imu", cfg.streamRawImu);
  prefs.putBool("ser_raw", cfg.serialRawStream);
  prefs.putBool("wifi_en", cfg.wifiEnabled);
  prefs.putString("wifi_ssid", cfg.wifiSsid);
  prefs.putString("wifi_pass", cfg.wifiPass);

  prefs.end();
  return true;
}

bool NvsConfigStore::saveWifi(bool enabled, const char* ssid, const char* pass) {
  Preferences prefs;
  if (!prefs.begin(AVERA_NVS_NAMESPACE, false)) {
    return false;
  }

  prefs.putBool("wifi_en", enabled);
  if (ssid != nullptr) prefs.putString("wifi_ssid", ssid);
  if (pass != nullptr) prefs.putString("wifi_pass", pass);

  prefs.end();
  return true;
}

void NvsConfigStore::resetToDefaults(AveraRuntimeConfig& cfg) {
  Preferences prefs;
  if (prefs.begin(AVERA_NVS_NAMESPACE, false)) {
    prefs.clear();
    prefs.end();
  }
  averaConfigSetDefaults(cfg);
}

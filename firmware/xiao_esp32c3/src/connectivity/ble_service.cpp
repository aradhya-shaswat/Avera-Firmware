#include "ble_service.h"
#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#if !defined(CONFIG_NIMBLE_ENABLED)
#include <BLE2902.h>
#endif
#include <string.h>
#include <stdio.h>
#include <math.h>

static inline void attachNotifyDescriptor(BLECharacteristic* chr) {
#if !defined(CONFIG_NIMBLE_ENABLED)
  if (chr) {
    chr->addDescriptor(new BLE2902());
  }
#else
  (void)chr;
#endif
}

BleServiceManager bleService;

static BLEServer*         s_server       = nullptr;
static BLECharacteristic* s_chrRawPpg    = nullptr;
static BLECharacteristic* s_chrAccel     = nullptr;
static BLECharacteristic* s_chrTemp      = nullptr;
static BLECharacteristic* s_chrHr        = nullptr;
static BLECharacteristic* s_chrPpi       = nullptr;
static BLECharacteristic* s_chrSpo2      = nullptr;
static BLECharacteristic* s_chrProtoVer  = nullptr;
static BLECharacteristic* s_chrBattery   = nullptr;
static BLECharacteristic* s_chrConfig    = nullptr;
static BLECharacteristic* s_chrStatus    = nullptr;
static BLECharacteristic* s_chrStdHr     = nullptr;
static BLECharacteristic* s_chrStdBat    = nullptr;

class AveraServerCallbacks : public BLEServerCallbacks {
public:
  void onConnect(BLEServer* pServer) override {
    (void)pServer;
    bleService.onClientConnect();
  }
  void onDisconnect(BLEServer* pServer) override {
    (void)pServer;
    bleService.onClientDisconnect();
  }
};

class AveraConfigCharCallbacks : public BLECharacteristicCallbacks {
public:
  void onWrite(BLECharacteristic* pCharacteristic) override {
    String val = pCharacteristic->getValue();
    if (val.length() == 0) return;

    size_t copyLen = val.length();
    if (copyLen >= BleServiceManager::CMD_BUF_SIZE) {
      copyLen = BleServiceManager::CMD_BUF_SIZE - 1;
    }
    memcpy(bleService._pendingCmdBuf, val.c_str(), copyLen);
    bleService._pendingCmdBuf[copyLen] = '\0';
    bleService._hasPendingCmd = true;
  }
};

static AveraServerCallbacks     s_serverCbs;
static AveraConfigCharCallbacks s_configCbs;

void BleServiceManager::onClientConnect() {
  _connected = true;
  _pendingAdvRestart = false;
  _ppgBatch.count = 0;
  _imuBatch.count = 0;
}

void BleServiceManager::onClientDisconnect() {
  _connected = false;
  _pendingAdvRestart = true;
  _advRestartAtMs = millis() + 200UL;
}

void BleServiceManager::init(const char* deviceName, bool hasBatteryGauge, FirmwareCommandSink* cmdSink) {
  _cmdSink = cmdSink;
  _hasBatteryGauge = hasBatteryGauge;

  BLEDevice::init(deviceName);
  BLEDevice::setMTU(247);

  s_server = BLEDevice::createServer();
  s_server->setCallbacks(&s_serverCbs);

  // 1. Standard Device Information Service (0x180A)
  BLEService* disService = s_server->createService(BLEUUID(static_cast<uint16_t>(0x180A)), 16);
  BLECharacteristic* chMfg   = disService->createCharacteristic(BLEUUID(static_cast<uint16_t>(0x2A29)), BLECharacteristic::PROPERTY_READ);
  BLECharacteristic* chModel = disService->createCharacteristic(BLEUUID(static_cast<uint16_t>(0x2A24)), BLECharacteristic::PROPERTY_READ);
  BLECharacteristic* chSer   = disService->createCharacteristic(BLEUUID(static_cast<uint16_t>(0x2A25)), BLECharacteristic::PROPERTY_READ);
  BLECharacteristic* chFw    = disService->createCharacteristic(BLEUUID(static_cast<uint16_t>(0x2A26)), BLECharacteristic::PROPERTY_READ);
  BLECharacteristic* chHw    = disService->createCharacteristic(BLEUUID(static_cast<uint16_t>(0x2A27)), BLECharacteristic::PROPERTY_READ);
  chMfg->setValue(AVERA_MANUFACTURER);
  chModel->setValue(AVERA_MODEL_NAME);
  chSer->setValue(deviceName);
  chFw->setValue(AVERA_FW_VERSION);
  chHw->setValue(AVERA_HW_NAME);
  disService->start();

  // 2. Standard Heart Rate Service (0x180D)
  BLEService* hrsService = s_server->createService(BLEUUID(static_cast<uint16_t>(0x180D)), 8);
  s_chrStdHr = hrsService->createCharacteristic(
    BLEUUID(static_cast<uint16_t>(0x2A37)),
    BLECharacteristic::PROPERTY_NOTIFY
  );
  attachNotifyDescriptor(s_chrStdHr);
  hrsService->start();

  // 3. Standard Battery Service (0x180F) - only if real fuel gauge hardware exists
  if (_hasBatteryGauge) {
    BLEService* basService = s_server->createService(BLEUUID(static_cast<uint16_t>(0x180F)), 8);
    s_chrStdBat = basService->createCharacteristic(
      BLEUUID(static_cast<uint16_t>(0x2A19)),
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
    );
    attachNotifyDescriptor(s_chrStdBat);
    uint8_t initPct = 0;
    s_chrStdBat->setValue(&initPct, 1);
    basService->start();
  }

  // 4. AVERA Custom Telemetry & Control Service (reserve 42 handles for 10 chars + CCCDs)
  BLEService* averaService = s_server->createService(BLEUUID(AVERA_BLE_SERVICE_UUID), 42);

  s_chrRawPpg = averaService->createCharacteristic(AVERA_BLE_CHAR_RAW_PPG, BLECharacteristic::PROPERTY_NOTIFY);
  attachNotifyDescriptor(s_chrRawPpg);

  s_chrAccel = averaService->createCharacteristic(AVERA_BLE_CHAR_ACCEL, BLECharacteristic::PROPERTY_NOTIFY);
  attachNotifyDescriptor(s_chrAccel);

  s_chrTemp = averaService->createCharacteristic(
    AVERA_BLE_CHAR_SKIN_TEMP,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  attachNotifyDescriptor(s_chrTemp);

  s_chrHr = averaService->createCharacteristic(
    AVERA_BLE_CHAR_HEART_RATE,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  attachNotifyDescriptor(s_chrHr);

  s_chrPpi = averaService->createCharacteristic(AVERA_BLE_CHAR_PPI, BLECharacteristic::PROPERTY_NOTIFY);
  attachNotifyDescriptor(s_chrPpi);

  s_chrSpo2 = averaService->createCharacteristic(
    AVERA_BLE_CHAR_SPO2,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  attachNotifyDescriptor(s_chrSpo2);

  s_chrProtoVer = averaService->createCharacteristic(AVERA_BLE_CHAR_PROTO_VER, BLECharacteristic::PROPERTY_READ);
  char protoBuf[160];
  snprintf(
    protoBuf, sizeof(protoBuf),
    "{\"protocol_version\":\"%s\",\"firmware_version\":\"%s\",\"hardware\":\"%s\",\"device_id\":\"%s\"}",
    AVERA_PROTOCOL_VERSION, AVERA_FW_VERSION, AVERA_HW_NAME, deviceName
  );
  s_chrProtoVer->setValue(protoBuf);

  s_chrBattery = averaService->createCharacteristic(
    AVERA_BLE_CHAR_BATTERY,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  attachNotifyDescriptor(s_chrBattery);
  BleBatteryPacket batInit{0, 0xFF, 0, 0};
  s_chrBattery->setValue(reinterpret_cast<uint8_t*>(&batInit), sizeof(batInit));

  s_chrConfig = averaService->createCharacteristic(
    AVERA_BLE_CHAR_CONFIG,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE |
      BLECharacteristic::PROPERTY_WRITE_NR | BLECharacteristic::PROPERTY_NOTIFY
  );
  attachNotifyDescriptor(s_chrConfig);
  s_chrConfig->setCallbacks(&s_configCbs);
  if (_cmdSink) {
    char cfgBuf[240];
    size_t len = _cmdSink->formatConfigJson(cfgBuf, sizeof(cfgBuf));
    if (len > 0) s_chrConfig->setValue(cfgBuf);
  }

  s_chrStatus = averaService->createCharacteristic(
    AVERA_BLE_CHAR_STATUS,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  attachNotifyDescriptor(s_chrStatus);

  averaService->start();

  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(AVERA_BLE_SERVICE_UUID);
  adv->addServiceUUID(BLEUUID(static_cast<uint16_t>(0x180D)));
  adv->setScanResponse(true);
  adv->setMinPreferred(0x06);
  BLEDevice::startAdvertising();

  _initialized = true;
}

void BleServiceManager::shutdown() {
  if (!_initialized) return;
  BLEDevice::stopAdvertising();
  BLEDevice::deinit(false);
  _initialized = false;
  _connected = false;
}

void BleServiceManager::queuePpgSample(uint32_t red, uint32_t ir, bool streamRaw) {
  if (!_initialized || !_connected || !streamRaw || !s_chrRawPpg) return;

  if (_ppgBatch.count == 0) {
    _ppgBatch.version = AVERA_PROTOCOL_NUM;
    _ppgBatch.seq = _ppgSeq++;
  }
  _ppgBatch.samples[_ppgBatch.count].red = red;
  _ppgBatch.samples[_ppgBatch.count].ir  = ir;
  _ppgBatch.count++;

  if (_ppgBatch.count >= BLE_PPG_BATCH_SIZE) {
    flushPpgBatch();
  }
}

void BleServiceManager::flushPpgBatch() {
  if (_ppgBatch.count == 0 || !_connected || !s_chrRawPpg) return;
  size_t payloadLen = 3 + (static_cast<size_t>(_ppgBatch.count) * sizeof(BlePpgSampleTuple));
  s_chrRawPpg->setValue(reinterpret_cast<uint8_t*>(&_ppgBatch), payloadLen);
  s_chrRawPpg->notify();
  _ppgBatch.count = 0;
}

void BleServiceManager::queueImuSample(int16_t xMg, int16_t yMg, int16_t zMg, bool streamRaw) {
  if (!_initialized || !_connected || !streamRaw || !s_chrAccel) return;

  if (_imuBatch.count == 0) {
    _imuBatch.version = AVERA_PROTOCOL_NUM;
    _imuBatch.seq = _imuSeq++;
  }
  _imuBatch.samples[_imuBatch.count].x_mg = xMg;
  _imuBatch.samples[_imuBatch.count].y_mg = yMg;
  _imuBatch.samples[_imuBatch.count].z_mg = zMg;
  _imuBatch.count++;

  if (_imuBatch.count >= BLE_IMU_BATCH_SIZE) {
    flushImuBatch();
  }
}

void BleServiceManager::flushImuBatch() {
  if (_imuBatch.count == 0 || !_connected || !s_chrAccel) return;
  size_t payloadLen = 3 + (static_cast<size_t>(_imuBatch.count) * sizeof(BleImuSampleTuple));
  s_chrAccel->setValue(reinterpret_cast<uint8_t*>(&_imuBatch), payloadLen);
  s_chrAccel->notify();
  _imuBatch.count = 0;
}

void BleServiceManager::notifyPulseInterval(uint16_t intervalMs, bool artifact) {
  if (!_initialized || !_connected || !s_chrPpi) return;
  BlePpiPacket pkt{intervalMs, static_cast<uint8_t>(artifact ? 1 : 0)};
  s_chrPpi->setValue(reinterpret_cast<uint8_t*>(&pkt), sizeof(pkt));
  s_chrPpi->notify();
}

void BleServiceManager::notifyConfigResponse(const char* json) {
  if (!_initialized || !s_chrConfig || !json) return;
  s_chrConfig->setValue(json);
  if (_connected) {
    s_chrConfig->notify();
  }
}

void BleServiceManager::notifyVitals(const DeviceSnapshot& snap) {
  if (!_initialized || !_connected) return;

  // Heart rate characteristic (always carries validity + quality flags)
  if (s_chrHr) {
    BleHeartRatePacket hrPkt{};
    hrPkt.bpm = snap.hrValid ? snap.hrBpm : 0;
    hrPkt.confPct = snap.hrConfidencePct;
    hrPkt.quality = static_cast<uint8_t>(snap.hrQuality);
    hrPkt.flags = (snap.hrValid ? 0x01 : 0) |
                  (snap.fingerDetected ? 0x02 : 0) |
                  (snap.motionArtifact ? 0x04 : 0);
    hrPkt.latestPpiMs = snap.latestPpiMs;
    s_chrHr->setValue(reinterpret_cast<uint8_t*>(&hrPkt), sizeof(hrPkt));
    s_chrHr->notify();
  }

  // Standard 0x2A37 Heart Rate Measurement (only when valid)
  if (s_chrStdHr && snap.hrValid && snap.hrBpm > 0) {
    uint8_t hrs[2] = {0x00, snap.hrBpm};
    s_chrStdHr->setValue(hrs, 2);
    s_chrStdHr->notify();
  }

  // SpO2 characteristic (always carries validity + is_estimate flags)
  if (s_chrSpo2) {
    BleSpO2Packet spo2Pkt{};
    spo2Pkt.spo2Pct = snap.spo2Valid ? snap.spo2Pct : 0;
    spo2Pkt.confPct = snap.spo2ConfidencePct;
    spo2Pkt.quality = static_cast<uint8_t>(snap.spo2Quality);
    spo2Pkt.flags = (snap.spo2Valid ? 0x01 : 0) |
                    0x02 | // always an uncalibrated estimate
                    (snap.fingerDetected ? 0x04 : 0);
    spo2Pkt.ratioX1000 = snap.spo2RatioX1000;
    s_chrSpo2->setValue(reinterpret_cast<uint8_t*>(&spo2Pkt), sizeof(spo2Pkt));
    s_chrSpo2->notify();
  }

  // TMP117 Sensor / Skin-Contact Temperature
  if (s_chrTemp) {
    BleSkinTempPacket tmpPkt{};
    tmpPkt.celsius = snap.temperatureValid ? snap.temperatureC : NAN;
    tmpPkt.valid = snap.temperatureValid ? 1 : 0;
    uint8_t q = snap.temperatureValid ? (snap.temperatureSkinPlausible ? QUALITY_GOOD : QUALITY_FAIR) : QUALITY_INVALID;
    tmpPkt.flags = (snap.temperatureSkinPlausible ? 0x01 : 0x00) | ((q & 0x07) << 1);
    s_chrTemp->setValue(reinterpret_cast<uint8_t*>(&tmpPkt), sizeof(tmpPkt));
    s_chrTemp->notify();
  }

  // Battery telemetry (reports available=0 when no fuel gauge exists)
  if (s_chrBattery) {
    BleBatteryPacket batPkt{};
    batPkt.available = snap.batteryAvailable ? 1 : 0;
    batPkt.percent = snap.batteryAvailable ? snap.batteryPercent : 0xFF;
    batPkt.millivolts = snap.batteryAvailable ? snap.batteryMv : 0;
    batPkt.charging = snap.batteryCharging ? 1 : 0;
    s_chrBattery->setValue(reinterpret_cast<uint8_t*>(&batPkt), sizeof(batPkt));
    s_chrBattery->notify();
  }

  if (_hasBatteryGauge && s_chrStdBat && snap.batteryAvailable) {
    uint8_t pct = snap.batteryPercent;
    s_chrStdBat->setValue(&pct, 1);
    s_chrStdBat->notify();
  }
}

void BleServiceManager::notifyStatus(const DeviceSnapshot& snap) {
  (void)snap;
  if (!_initialized || !s_chrStatus || !_cmdSink) return;
  char statusBuf[256];
  size_t len = _cmdSink->formatStatusJson(statusBuf, sizeof(statusBuf), true);
  if (len > 0) {
    s_chrStatus->setValue(statusBuf);
    if (_connected) {
      s_chrStatus->notify();
    }
  }
}

void BleServiceManager::poll(uint32_t nowMs, const DeviceSnapshot& snap) {
  if (!_initialized) return;

  if (_pendingAdvRestart && nowMs >= _advRestartAtMs) {
    _pendingAdvRestart = false;
    BLEDevice::startAdvertising();
  }

  if (_hasPendingCmd) {
    char cmdCopy[CMD_BUF_SIZE];
    memcpy(cmdCopy, _pendingCmdBuf, CMD_BUF_SIZE);
    _hasPendingCmd = false;

    if (_cmdSink) {
      char resp[240];
      if (_cmdSink->handleJsonCommand(cmdCopy, resp, sizeof(resp))) {
        notifyConfigResponse(resp);
      }
    }
  }

  if (!_connected) return;

  if (nowMs - _lastVitalsNotifyMs >= BLE_VITALS_NOTIFY_MS) {
    _lastVitalsNotifyMs = nowMs;
    notifyVitals(snap);
  }

  if (nowMs - _lastStatusNotifyMs >= BLE_STATUS_NOTIFY_MS) {
    _lastStatusNotifyMs = nowMs;
    notifyStatus(snap);
  }
}

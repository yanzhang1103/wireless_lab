// ESP32-C3 BLE CLIENT — UUID only, robust debug, notify + periodic read fallback
#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEClient.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>

#define SERVICE_UUID        "e2dcd684-1331-4ce0-95f0-1867775f7c69"
#define CHARACTERISTIC_UUID "fb944f86-7227-4a53-9174-40bf46adf7db"

static const uint32_t SERIAL_BAUD = 9600;

static BLEScan* pScan = nullptr;
static BLEClient* pClient = nullptr;
static BLEAdvertisedDevice* target = nullptr;
static BLERemoteCharacteristic* pRemoteChar = nullptr;

static bool connected = false;
static bool hasTarget = false;

static uint32_t lastHeartbeatMs = 0;
static uint32_t lastReadMs = 0;

static float currentDistance = 0.0f;
static float maxDistance = 0.0f;
static float minDistance = 999.0f;
static uint32_t dataCount = 0;

static void printBytes(const uint8_t* p, size_t n) {
  for (size_t i = 0; i < n; i++) {
    Serial.printf("%02X ", p[i]);
  }
  Serial.println();
}

static void notifyCallback(
  BLERemoteCharacteristic* /*ch*/,
  uint8_t* pData,
  size_t length,
  bool /*isNotify*/) {

  Serial.println("========== NOTIFY ==========");
  Serial.print("len="); Serial.println((int)length);
  Serial.print("raw="); printBytes(pData, length);

  if (length == 4) {
    memcpy(&currentDistance, pData, 4);
    dataCount++;

    if (dataCount == 1) {
      maxDistance = currentDistance;
      minDistance = currentDistance;
    } else {
      if (currentDistance > maxDistance) maxDistance = currentDistance;
      if (currentDistance < minDistance) minDistance = currentDistance;
    }

    Serial.print("Data #"); Serial.println(dataCount);
    Serial.print("Current: "); Serial.print(currentDistance, 2); Serial.println(" cm");
    Serial.print("Max:     "); Serial.print(maxDistance, 2);     Serial.println(" cm");
    Serial.print("Min:     "); Serial.print(minDistance, 2);     Serial.println(" cm");
  } else {
    Serial.println("NOTE: notify payload is not 4 bytes float.");
  }

  Serial.println("============================");
  Serial.println();
}

class MyClientCallbacks : public BLEClientCallbacks {
  void onConnect(BLEClient* /*client*/) override {
    Serial.println("[CB] onConnect()");
  }
  void onDisconnect(BLEClient* /*client*/) override {
    Serial.println("[CB] onDisconnect()");
    connected = false;
    pRemoteChar = nullptr;
    hasTarget = false;
    if (target) { delete target; target = nullptr; }
  }
};

class MyScanCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice adv) override {
    // 不刷屏：只打印少量信息（你想看全量可取消注释）
    // Serial.print("Found: "); Serial.println(adv.toString().c_str());

    // 关键：不要用 haveServiceUUID() 当门槛，直接用 isAdvertisingService 判定
    if (!hasTarget && adv.isAdvertisingService(BLEUUID(SERVICE_UUID))) {
      Serial.println(">>> FOUND target advertising SERVICE_UUID <<<");
      Serial.print("Target: ");
      Serial.println(adv.toString().c_str());

      BLEDevice::getScan()->stop();

      if (target) { delete target; target = nullptr; }
      target = new BLEAdvertisedDevice(adv);
      hasTarget = true;
    }
  }
};

static bool connectSubscribe() {
  if (!target) return false;

  Serial.print("[connect] addr=");
  Serial.println(target->getAddress().toString().c_str());

  if (pClient) {
    if (pClient->isConnected()) pClient->disconnect();
    delete pClient;
    pClient = nullptr;
  }

  pClient = BLEDevice::createClient();
  pClient->setClientCallbacks(new MyClientCallbacks());

  Serial.println("[connect] connecting...");
  if (!pClient->connect(target)) {
    Serial.println("[connect] FAILED");
    return false;
  }
  Serial.println("[connect] OK");

  BLERemoteService* svc = pClient->getService(BLEUUID(SERVICE_UUID));
  if (!svc) {
    Serial.println("[connect] service NOT found");
    return false;
  }
  Serial.println("[connect] service found");

  pRemoteChar = svc->getCharacteristic(BLEUUID(CHARACTERISTIC_UUID));
  if (!pRemoteChar) {
    Serial.println("[connect] characteristic NOT found");
    return false;
  }
  Serial.println("[connect] characteristic found");

  // Subscribe notify
  if (pRemoteChar->canNotify()) {
    Serial.println("[notify] register callback");
    pRemoteChar->registerForNotify(notifyCallback);

    // Enable CCCD
    Serial.println("[notify] enable CCCD 0x2902");
    BLERemoteDescriptor* d2902 = pRemoteChar->getDescriptor(BLEUUID((uint16_t)0x2902));
    if (!d2902) {
      Serial.println("[notify] WARNING: 0x2902 not found (notify may fail)");
    } else {
      uint8_t on[2] = {0x01, 0x00};
      d2902->writeValue(on, 2, true);
      Serial.println("[notify] CCCD written (01 00)");
    }
  } else {
    Serial.println("[notify] WARNING: canNotify()==false");
  }

  connected = true;
  Serial.println("=== CONNECTED. waiting notify / read fallback ===");
  return true;
}

static void scanWindow(uint32_t seconds) {
  if (!pScan) return;
  Serial.print("[scan] scanning "); Serial.print(seconds); Serial.println("s...");
  pScan->start(seconds, false);   // 阻塞式扫描窗口
  pScan->clearResults();
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(1200);

  Serial.println();
  Serial.println("========================================");
  Serial.println("ESP32C3 BLE CLIENT (UUID-only, robust)");
  Serial.print("BAUD="); Serial.println(SERIAL_BAUD);
  Serial.println("If you see NO heartbeat, you are NOT monitoring the client board/port.");
  Serial.println("========================================");
  Serial.println();

  BLEDevice::init("DistanceClient");
  BLEDevice::setPower(ESP_PWR_LVL_P9);

  pScan = BLEDevice::getScan();
  pScan->setAdvertisedDeviceCallbacks(new MyScanCallbacks(), true);
  pScan->setActiveScan(true);
  pScan->setInterval(1349);
  pScan->setWindow(449);

  lastHeartbeatMs = millis();
  lastReadMs = millis();
}

void loop() {
  // 1) Heartbeat — 你必须每秒看到它
  delay(2000);
  Serial.println("1");
  if (millis() - lastHeartbeatMs >= 1000) {
    lastHeartbeatMs = millis();
    Serial.print("[HB] connected="); Serial.print(connected ? 1 : 0);
    Serial.print(" hasTarget="); Serial.print(hasTarget ? 1 : 0);
    Serial.print(" clientLink="); Serial.println(pClient && pClient->isConnected() ? "YES" : "NO");
  }

  // 2) 如果断线了，清状态重新扫
  if (connected && (!pClient || !pClient->isConnected())) {
    Serial.println("[state] link lost -> reset");
    connected = false;
    pRemoteChar = nullptr;
    hasTarget = false;
    if (target) { delete target; target = nullptr; }
  }

  // 3) 未连接：用短窗口扫描 + 发现就连
  if (!connected) {
    if (!hasTarget) {
      scanWindow(3);
    }
    if (hasTarget) {
      Serial.println("[state] target found -> connect");
      if (!connectSubscribe()) {
        Serial.println("[state] connect failed -> retry scan");
        connected = false;
        pRemoteChar = nullptr;
        hasTarget = false;
        if (target) { delete target; target = nullptr; }
      }
    }
    delay(50);
    return;
  }

  // 4) 已连接：每秒 read 一次 characteristic（兜底，证明 server 侧 setValue 生效）
  if (pRemoteChar && (millis() - lastReadMs >= 1000)) {
    lastReadMs = millis();

    if (pRemoteChar->canRead()) {
      std::string v = pRemoteChar->readValue();
      Serial.print("[read] len="); Serial.println((int)v.length());
      if (v.length() > 0) {
        Serial.print("[read] raw="); printBytes((const uint8_t*)v.data(), v.length());
      }
      if (v.length() == 4) {
        float f = 0.0f;
        memcpy(&f, v.data(), 4);
        Serial.print("[read] float="); Serial.print(f, 2); Serial.println(" cm");
      }
    } else {
      Serial.println("[read] canRead()==false");
    }
  }

  delay(50);
}

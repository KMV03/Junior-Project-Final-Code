#include <Arduino.h>
#include <string.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_arduino_version.h>

// =========================
// ESP32-C3-DevKitC-02
// IMD-2000 + ESP-NOW sender
// =========================

// ----- Radar wiring -----
static const int RADAR_RX_PIN = 4;   // ESP32 RX  <- IMD-2000 TX
static const int RADAR_TX_PIN = 5;   // ESP32 TX  -> IMD-2000 RX

// ----- Onboard RGB LED -----
static const int RGB_PIN = 8;        // ESP32-C3-DevKitC-02 RGB LED

// ----- ESP-NOW -----
static const uint8_t ESPNOW_CHANNEL = 1;

// Final receiver MAC
uint8_t receiverMac[6] = { 0xA4, 0xF0, 0x0F, 0x61, 0xCE, 0x8C };

// ----- Lab-friendly alert thresholds -----
static const float ALERT_DISTANCE_MAX_M = 0.80f;
static const float ALERT_SPEED_MIN_MPS  = 0.40f;
static const float VALID_MIN_DISTANCE_M = 0.05f;
static const uint8_t ALERT_HITS_REQUIRED = 2;

static const uint32_t SEND_MIN_INTERVAL_MS = 100;

// ----- IMD-2000 commands -----
static const size_t MAX_FRAME = 512;
static const uint8_t CMD_GET_PRODUCT[]  = {0x68, 0x05, 0x05, 0x68, 0x64, 0x01, 0xD6, 0x01, 0x04, 0x40, 0x16};
static const uint8_t CMD_START_ACQ[]    = {0x68, 0x05, 0x05, 0x68, 0x64, 0x01, 0xD1, 0x00, 0x00, 0x36, 0x16};
static const uint8_t CMD_READ_TARGETS[] = {0x68, 0x03, 0x03, 0x68, 0x64, 0x01, 0xDA, 0x3F, 0x16};

struct RadarTarget {
  float range_m;
  float velocity_mps;
  float signal_dB;
  float eta_s;
};

struct RadarTargetList {
  uint16_t count;
  uint16_t listId;
  uint16_t blockage;
  uint16_t reserved;
  RadarTarget target[20];
};

struct AlertPacket {
  uint32_t seq;
  uint32_t senderMillis;
  bool alert;
  float closestDistance_m;
  float closestSpeed_mps;
};

bool radarStarted = false;
bool bootDelayDone = false;
uint32_t bootStartMs = 0;
uint32_t lastInitAttemptMs = 0;
uint32_t lastPollMs = 0;
uint32_t lastSendAttemptMs = 0;
uint8_t alertHitCount = 0;
uint32_t packetSeq = 0;
int targetFailCount = 0;

volatile bool g_sendBusy = false;
volatile bool g_lastSendOk = true;

char logBuf[200];

#define LOGF(fmt, ...) do { \
  snprintf(logBuf, sizeof(logBuf), fmt, ##__VA_ARGS__); \
  Serial.println(logBuf); \
} while(0)

void setLED(uint8_t r, uint8_t g, uint8_t b) {
  neopixelWrite(RGB_PIN, r, g, b);
}

String getStaMacString() {
  uint8_t mac[6];
  esp_err_t ret = esp_wifi_get_mac(WIFI_IF_STA, mac);

  if (ret != ESP_OK) {
    return String("Failed to read MAC");
  }

  char macStr[18];
  snprintf(macStr, sizeof(macStr),
           "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  return String(macStr);
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  g_sendBusy = false;
  g_lastSendOk = (status == ESP_NOW_SEND_SUCCESS);
}
#else
void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  g_sendBusy = false;
  g_lastSendOk = (status == ESP_NOW_SEND_SUCCESS);
}
#endif

bool setupEspNow() {
  WiFi.mode(WIFI_STA);
  WiFi.STA.begin();
  WiFi.setSleep(false);
  delay(100);

  esp_err_t chErr = esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (chErr != ESP_OK) {
    Serial.print("Failed to set Wi-Fi channel, err=");
    Serial.println((int)chErr);
    return false;
  }

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return false;
  }

  esp_now_register_send_cb(onDataSent);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, receiverMac, 6);
  peerInfo.channel = ESPNOW_CHANNEL;
  peerInfo.ifidx = WIFI_IF_STA;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Failed to add receiver peer");
    return false;
  }

  Serial.println();
  Serial.println("Sender setup");
  Serial.print("Sender MAC: ");
  Serial.println(getStaMacString());
  Serial.print("Channel: ");
  Serial.println(ESPNOW_CHANNEL);

  return true;
}

bool sendAlertPacket(bool alert, float distance_m, float speed_mps) {
  if (g_sendBusy) return false;
  if ((millis() - lastSendAttemptMs) < SEND_MIN_INTERVAL_MS) return false;

  AlertPacket pkt;
  pkt.seq = packetSeq++;
  pkt.senderMillis = millis();
  pkt.alert = alert;
  pkt.closestDistance_m = distance_m;
  pkt.closestSpeed_mps = speed_mps;

  g_sendBusy = true;
  lastSendAttemptMs = millis();

  esp_err_t err = esp_now_send(receiverMac, (const uint8_t *)&pkt, sizeof(pkt));
  if (err != ESP_OK) {
    g_sendBusy = false;
    return false;
  }

  return true;
}

uint16_t be16(const uint8_t *p) {
  return ((uint16_t)p[0] << 8) | (uint16_t)p[1];
}

float beFloat(const uint8_t *p) {
  uint32_t raw = ((uint32_t)p[0] << 24) |
                 ((uint32_t)p[1] << 16) |
                 ((uint32_t)p[2] << 8)  |
                 ((uint32_t)p[3]);
  float f;
  memcpy(&f, &raw, sizeof(f));
  return f;
}

void printHexFrame(const uint8_t *data, size_t len) {
  for (size_t i = 0; i < len; i++) {
    if (data[i] < 0x10) Serial.print('0');
    Serial.print(data[i], HEX);
    Serial.print(' ');
  }
  Serial.println();
}

void clearRadarRx() {
  while (Serial1.available()) {
    Serial1.read();
  }
}

bool readExact(uint8_t *dst, size_t needed, uint32_t interByteTimeoutMs) {
  size_t got = 0;
  uint32_t lastByteTime = millis();

  while (got < needed) {
    while (Serial1.available() && got < needed) {
      int b = Serial1.read();
      if (b >= 0) {
        dst[got++] = (uint8_t)b;
        lastByteTime = millis();
      }
    }

    if (got >= needed) return true;

    if ((millis() - lastByteTime) > interByteTimeoutMs) {
      return false;
    }

    delay(1);
  }

  return true;
}

bool checksumOK(const uint8_t *frame, size_t len) {
  if (len < 3) return false;

  uint8_t sum = 0;

  if (frame[0] == 0x68) {
    if (len < 6 || frame[3] != 0x68) return false;
    for (size_t i = 4; i < (len - 2); i++) {
      sum += frame[i];
    }
  } else if (frame[0] == 0xA2) {
    for (size_t i = 1; i < (len - 2); i++) {
      sum += frame[i];
    }
  } else {
    return false;
  }

  return (sum == frame[len - 2]) && (frame[len - 1] == 0x16);
}

bool readFrame(uint8_t *frame, size_t &len, uint32_t overallTimeoutMs) {
  len = 0;
  uint32_t startTime = millis();

  while (!Serial1.available()) {
    if ((millis() - startTime) > overallTimeoutMs) {
      return false;
    }
    delay(1);
  }

  int first = Serial1.read();
  if (first < 0) return false;
  frame[len++] = (uint8_t)first;

  if (frame[0] == 0x68) {
    if (!readExact(&frame[len], 3, 25)) return false;
    len += 3;

    uint8_t le  = frame[1];
    uint8_t ler = frame[2];
    uint8_t sd2 = frame[3];

    if ((le != ler) || (sd2 != 0x68)) return false;

    size_t totalLen = (size_t)le + 6;
    if (totalLen > MAX_FRAME) return false;

    if (!readExact(&frame[len], totalLen - len, overallTimeoutMs)) return false;
    len = totalLen;
    return true;
  }

  if (frame[0] == 0xA2) {
    uint32_t lastByteTime = millis();

    while (len < MAX_FRAME) {
      while (Serial1.available()) {
        int b = Serial1.read();
        if (b >= 0) {
          frame[len++] = (uint8_t)b;
          lastByteTime = millis();

          if (len >= 2 && frame[len - 1] == 0x16) {
            return true;
          }
        }
      }

      if ((millis() - lastByteTime) > 25) return false;
      if ((millis() - startTime) > overallTimeoutMs) return false;
      delay(1);
    }

    return false;
  }

  return false;
}

bool sendRadarCommand(const uint8_t *cmd, size_t cmdLen, uint8_t *resp, size_t &respLen, uint32_t timeoutMs) {
  clearRadarRx();
  Serial1.write(cmd, cmdLen);
  Serial1.flush();
  return readFrame(resp, respLen, timeoutMs);
}

bool isFailureFrame(const uint8_t *frame, size_t len) {
  return (len >= 9 && frame[0] == 0x68 && frame[6] == 0xFD);
}

bool getProductInfo(uint16_t &productInfo) {
  uint8_t frame[MAX_FRAME];
  size_t len = 0;

  if (!sendRadarCommand(CMD_GET_PRODUCT, sizeof(CMD_GET_PRODUCT), frame, len, 250)) {
    LOGF("No reply to product-info command.");
    return false;
  }

  if (!checksumOK(frame, len)) {
    LOGF("Bad checksum on product-info reply.");
    printHexFrame(frame, len);
    return false;
  }

  if (isFailureFrame(frame, len)) {
    LOGF("Radar returned FAILURE to product-info command.");
    printHexFrame(frame, len);
    return false;
  }

  if (!(len >= 11 && frame[0] == 0x68 && frame[6] == 0xD6)) {
    LOGF("Unexpected product-info frame:");
    printHexFrame(frame, len);
    return false;
  }

  productInfo = be16(&frame[7]);
  return true;
}

bool startAcquisition() {
  uint8_t frame[MAX_FRAME];
  size_t len = 0;

  if (!sendRadarCommand(CMD_START_ACQ, sizeof(CMD_START_ACQ), frame, len, 250)) {
    LOGF("No reply to start-acquisition command.");
    return false;
  }

  if (!checksumOK(frame, len)) {
    LOGF("Bad checksum on start-acquisition reply.");
    printHexFrame(frame, len);
    return false;
  }

  if (isFailureFrame(frame, len)) {
    LOGF("Radar returned FAILURE to start-acquisition command.");
    printHexFrame(frame, len);
    return false;
  }

  if (!(len >= 9 && frame[0] == 0x68 && frame[6] == 0xD1)) {
    LOGF("Unexpected start-acquisition reply:");
    printHexFrame(frame, len);
    return false;
  }

  return true;
}

bool decodeTargetList(const uint8_t *frame, size_t len, RadarTargetList &out) {
  if (len < 14) return false;
  if (!(frame[0] == 0xA2 && frame[3] == 0xDA)) return false;

  memset(&out, 0, sizeof(out));

  out.count    = be16(&frame[4]);
  out.listId   = be16(&frame[6]);
  out.blockage = be16(&frame[8]);
  out.reserved = be16(&frame[10]);

  if (out.count > 20) return false;

  size_t minExpected = 14 + ((size_t)out.count * 16);
  if (len < minExpected) return false;

  const uint8_t *p = &frame[12];

  for (uint16_t i = 0; i < out.count; i++) {
    out.target[i].range_m      = beFloat(p); p += 4;
    out.target[i].velocity_mps = beFloat(p); p += 4;
    out.target[i].signal_dB    = beFloat(p); p += 4;
    out.target[i].eta_s        = beFloat(p); p += 4;
  }

  return true;
}

bool requestTargetList(RadarTargetList &out) {
  uint8_t frame[MAX_FRAME];
  size_t len = 0;

  if (!sendRadarCommand(CMD_READ_TARGETS, sizeof(CMD_READ_TARGETS), frame, len, 250)) {
    return false;
  }

  if (!checksumOK(frame, len)) {
    LOGF("Bad checksum on target-list frame.");
    return false;
  }

  if (isFailureFrame(frame, len)) {
    LOGF("Radar returned FAILURE to target-list request.");
    return false;
  }

  if (!decodeTargetList(frame, len, out)) {
    LOGF("Could not decode target-list frame.");
    return false;
  }

  return true;
}

int findClosestTargetIndex(const RadarTargetList &list) {
  if (list.count == 0) return -1;

  int bestIndex = -1;
  float bestRange = 1e9f;

  for (uint16_t i = 0; i < list.count; i++) {
    float r = list.target[i].range_m;
    if (r <= VALID_MIN_DISTANCE_M) continue;

    if (r < bestRange) {
      bestRange = r;
      bestIndex = (int)i;
    }
  }

  if (bestIndex < 0 && list.count > 0) bestIndex = 0;
  return bestIndex;
}

void setup() {
  bootStartMs = millis();

  Serial.begin(115200);
  delay(300);

  setLED(16, 0, 16);   // purple boot

  LOGF("");
  LOGF("ESP32-C3 IMD-2000 ESP-NOW sender");
  LOGF("Monitor at 115200");
  LOGF("Radar UART: RX=%d TX=%d", RADAR_RX_PIN, RADAR_TX_PIN);

  if (!setupEspNow()) {
    while (true) {
      setLED(16, 0, 0);
      delay(200);
      setLED(0, 0, 0);
      delay(200);
    }
  }

  Serial1.setRxBufferSize(1024);
  Serial1.begin(256000, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
  Serial1.setTimeout(25);

  LOGF("Waiting 7 seconds for radar boot...");
}

void loop() {
  if (!bootDelayDone) {
    if (millis() - bootStartMs >= 7000) {
      bootDelayDone = true;
      LOGF("Radar boot delay done. Starting init...");
    } else {
      setLED(0, 0, 12); // blue init
    }
    return;
  }

  if (!radarStarted) {
    if (millis() - lastInitAttemptMs >= 1500) {
      lastInitAttemptMs = millis();

      uint16_t productInfo = 0;
      LOGF("Trying product-info read...");

      if (!getProductInfo(productInfo)) {
        setLED(12, 0, 0);
        return;
      }

      LOGF("Product info reply: %u", productInfo);

      LOGF("Trying StartAcquisition...");
      if (!startAcquisition()) {
        setLED(12, 0, 0);
        return;
      }

      LOGF("Acquisition started.");
      delay(200);

      radarStarted = true;
      targetFailCount = 0;
      alertHitCount = 0;
      setLED(0, 12, 0);
    }
    return;
  }

  if (millis() - lastPollMs < 110) return;
  lastPollMs = millis();

  RadarTargetList list;
  bool ok = requestTargetList(list);

  bool alert = false;
  float closestDistance = -1.0f;
  float closestSpeed = 0.0f;

  if (!ok) {
    targetFailCount++;
    setLED(12, 0, 0);

    sendAlertPacket(false, -1.0f, 0.0f);

    if (targetFailCount >= 3) {
      LOGF("Too many target-list failures. Re-entering init state.");
      radarStarted = false;
      targetFailCount = 0;
      alertHitCount = 0;
    }
    return;
  }

  targetFailCount = 0;

  if (list.count > 0) {
    int idx = findClosestTargetIndex(list);
    if (idx >= 0) {
      closestDistance = list.target[idx].range_m;
      closestSpeed = list.target[idx].velocity_mps;

      bool hit =
        (closestDistance > VALID_MIN_DISTANCE_M) &&
        (closestDistance < ALERT_DISTANCE_MAX_M) &&
        (fabsf(closestSpeed) >= ALERT_SPEED_MIN_MPS);

      if (hit) {
        if (alertHitCount < 255) alertHitCount++;
      } else {
        alertHitCount = 0;
      }

      alert = (alertHitCount >= ALERT_HITS_REQUIRED);

      Serial.print("Closest Target | Distance: ");
      Serial.print(closestDistance, 2);
      Serial.print(" m | Speed: ");
      Serial.print(closestSpeed, 2);
      Serial.print(" m/s | ALERT: ");
      Serial.println(alert ? "YES" : "NO");
    } else {
      alertHitCount = 0;
      Serial.println("No valid target.");
    }
  } else {
    alertHitCount = 0;
    Serial.println("No targets detected.");
  }

  if (alert) {
    setLED(16, 8, 0);   // amber alert
  } else {
    setLED(0, 12, 0);   // green healthy
  }

  if (!sendAlertPacket(alert, closestDistance, closestSpeed)) {
    if (!g_sendBusy && !g_lastSendOk) {
      Serial.println("ESP-NOW send callback reported failure.");
    }
  }
}

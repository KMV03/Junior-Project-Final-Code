#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_arduino_version.h>
#include <Adafruit_NeoPixel.h>

// ==========================================
// ESP32 DevKit V1 Type-C receiver
// ESP-NOW alert receiver
// External NeoPixel version
// ==========================================

// -------------------------
// NeoPixel settings
// -------------------------
#define PIXEL_PIN   4
#define PIXEL_COUNT 2

// Keep NEO_RGB because that is what worked in your example.
// If colors are wrong, change NEO_RGB to NEO_GRB.
Adafruit_NeoPixel pixels(PIXEL_COUNT, PIXEL_PIN, NEO_RGB + NEO_KHZ800);

// -------------------------
// ESP-NOW settings
// -------------------------
static const uint8_t ESPNOW_CHANNEL = 1;
static const uint32_t LINK_TIMEOUT_MS = 700;   // if packets stop, go back green

// Must match sender exactly
struct AlertPacket {
  uint32_t seq;
  uint32_t senderMillis;
  bool alert;
  float closestDistance_m;
  float closestSpeed_mps;
};

volatile bool g_newPacket = false;
volatile uint32_t g_lastPacketMs = 0;
AlertPacket g_lastPacket;

portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

// -------------------------
// NeoPixel helpers
// -------------------------
void showAll(uint8_t r, uint8_t g, uint8_t b) {
  for (int i = 0; i < PIXEL_COUNT; i++) {
    pixels.setPixelColor(i, pixels.Color(r, g, b));
  }
  pixels.show();
}

void setIdleColor() {
  // constant GREEN
  showAll(0, 255, 0);
}

void setAlertColor() {
  // RED on alert
  showAll(255, 0, 0);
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
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != (int)sizeof(AlertPacket)) return;

  portENTER_CRITICAL(&g_mux);
  memcpy((void *)&g_lastPacket, data, sizeof(AlertPacket));
  g_lastPacketMs = millis();
  g_newPacket = true;
  portEXIT_CRITICAL(&g_mux);
}
#else
void onDataRecv(const uint8_t *mac, const uint8_t *data, int len) {
  if (len != (int)sizeof(AlertPacket)) return;

  portENTER_CRITICAL(&g_mux);
  memcpy((void *)&g_lastPacket, data, sizeof(AlertPacket));
  g_lastPacketMs = millis();
  g_newPacket = true;
  portEXIT_CRITICAL(&g_mux);
}
#endif

bool setupEspNowReceiver() {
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

  esp_now_register_recv_cb(onDataRecv);
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(300);

  pixels.begin();
  pixels.setBrightness(50);
  pixels.clear();
  pixels.show();

  // default state = GREEN
  setIdleColor();

  WiFi.mode(WIFI_STA);
  WiFi.STA.begin();
  delay(100);

  Serial.println();
  Serial.println("ESP32 DevKit V1 ESP-NOW receiver");
  Serial.print("Receiver MAC: ");
  Serial.println(getStaMacString());
  Serial.print("Receiver channel: ");
  Serial.println(ESPNOW_CHANNEL);

  if (!setupEspNowReceiver()) {
    Serial.println("Receiver setup failed.");
    while (true) {
      setAlertColor();
      delay(150);
      pixels.clear();
      pixels.show();
      delay(150);
    }
  }

  Serial.println("Receiver ready.");
}

void loop() {
  AlertPacket pktLocal;
  uint32_t pktMsLocal = 0;
  bool hadNewPacket = false;

  portENTER_CRITICAL(&g_mux);
  pktLocal = g_lastPacket;
  pktMsLocal = g_lastPacketMs;
  hadNewPacket = g_newPacket;
  g_newPacket = false;
  portEXIT_CRITICAL(&g_mux);

  if (hadNewPacket) {
    Serial.print("RX seq=");
    Serial.print(pktLocal.seq);
    Serial.print(" alert=");
    Serial.print(pktLocal.alert ? "1" : "0");
    Serial.print(" distance=");
    Serial.print(pktLocal.closestDistance_m, 2);
    Serial.print(" m speed=");
    Serial.print(pktLocal.closestSpeed_mps, 2);
    Serial.println(" m/s");
  }

  bool linkAlive = (millis() - pktMsLocal) <= LINK_TIMEOUT_MS;
  bool alertActive = linkAlive && pktLocal.alert;

  if (alertActive) {
    setAlertColor();
  } else {
    setIdleColor();
  }

  delay(20);
}
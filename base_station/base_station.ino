// =========================================================================
// BASE STATION GATEWAY POSKO (ESP32 Classic / DevKit V1)
// Menerima paket telemetri off-grid dari Handheld ESP32-S3 via ESP-NOW
// lalu meneruskannya via USB Serial (115200 baud) ke Web Command Center.
// =========================================================================

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_arduino_version.h>
#include <esp_task_wdt.h>
#include <math.h>

const uint8_t ESPNOW_CHANNEL = 1;
const int LED_PIN = 2;  // Built-in LED pada kebanyakan ESP32 DevKit
const int BOOT_BTN = 0; // Tombol BOOT di board ESP32 untuk simulasi kirim alert Flood

// Set 'true' hanya jika Handheld ESP32-S3 juga mengaktifkan WIFI_PROTOCOL_LR
#define USE_ESPNOW_LR false

// Konfigurasi antrean, heartbeat, dan watchdog posko
const size_t RX_QUEUE_LEN = 16;
const unsigned long HEARTBEAT_INTERVAL_MS = 10000;
const uint32_t WDT_TIMEOUT_SEC = 10;

// Koordinat statis Stasiun KRL Cakung untuk simulasi tombol BOOT
const double STATIC_LAT = -6.21914;
const double STATIC_LNG = 106.95242;
uint32_t simSeq = 100;
bool lastBtnState = HIGH;
unsigned long btnPressStartMs = 0;

// Timer non-blocking
unsigned long ledOffAtMs = 0;
unsigned long lastHeartbeatMs = 0;

// Struktur paket WAJIB identik dengan Handheld (kamera_and_GPS.ino)
typedef struct __attribute__((packed)) {
  char nodeId[12];
  uint32_t seq;
  double lat;
  double lng;
  uint8_t sat;
  uint8_t danger;      // 0 = AMAN, 1 = BAHAYA
  char label[24];      // "Earthquake", "Flood", atau "AMAN"
  float confidence;    // 0.0 .. 1.0
} TelemetryPacket;

// Pembungkus internal khusus Base Station (tidak mengubah format wire TelemetryPacket)
typedef struct {
  TelemetryPacket pkt;
  int rssi;
  uint8_t mac[6];
} RxEnvelope;

QueueHandle_t rxQueue = nullptr;

// Statistik kesehatan gateway
volatile uint32_t rxOkCount = 0;
volatile uint32_t rxDropCount = 0;
volatile uint32_t rxBadLenCount = 0;
uint32_t lastReportedBadLen = 0;

// -------------------------------------------------------------------------
// Sanitasi string fixed-length dari packed struct agar aman untuk JSON.parse()
// Menggunakan batas srcMaxLen agar aman meski pengirim tidak menyertakan '\0'
// -------------------------------------------------------------------------
void sanitizeFixedString(const char *src, size_t srcMaxLen, char *dst, size_t dstSize) {
  if (dstSize == 0) return;
  size_t j = 0;
  for (size_t i = 0; i < srcMaxLen && src[i] != '\0' && j < dstSize - 1; ++i) {
    unsigned char c = (unsigned char)src[i];
    if (c >= 32 && c <= 126 && c != '"' && c != '\\') {
      dst[j++] = (char)c;
    }
  }
  dst[j] = '\0';
}

// -------------------------------------------------------------------------
// Callback ESP-NOW (berjalan di Wi-Fi task -> hanya validasi panjang & enqueue)
// -------------------------------------------------------------------------
void handleReceivedData(const uint8_t *mac, const uint8_t *incomingData, int len, int rssi) {
  if (!mac || !incomingData || rxQueue == nullptr) {
    return;
  }
  if (len != (int)sizeof(TelemetryPacket)) {
    rxBadLenCount++;
    return;
  }

  RxEnvelope env;
  memcpy(&env.pkt, incomingData, sizeof(TelemetryPacket));
  env.rssi = rssi;
  memcpy(env.mac, mac, 6);

  if (xQueueSend(rxQueue, &env, 0) == pdTRUE) {
    rxOkCount++;
  } else {
    rxDropCount++;
  }
}

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
  if (!info || !info->src_addr) return;
  int rssi = (info->rx_ctrl) ? info->rx_ctrl->rssi : -50;
  handleReceivedData(info->src_addr, incomingData, len, rssi);
}
#else
void onDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len) {
  handleReceivedData(mac, incomingData, len, -50);
}
#endif

// -------------------------------------------------------------------------
// Output Serial ke Web Command Center
// -------------------------------------------------------------------------
void emitBaseReady() {
  Serial.print("BASE_READY:{\"mac\":\"");
  Serial.print(WiFi.macAddress());
  Serial.printf("\",\"channel\":%d,\"pkt_size\":%u,\"lr\":%s}\n",
                ESPNOW_CHANNEL,
                (unsigned)sizeof(TelemetryPacket),
                USE_ESPNOW_LR ? "true" : "false");
}

void emitHeartbeat() {
  Serial.printf(
    "HEARTBEAT:{\"uptime_ms\":%lu,\"rx_ok\":%lu,\"rx_drop\":%lu,\"bad_len\":%lu,\"heap\":%lu}\n",
    millis(),
    (unsigned long)rxOkCount,
    (unsigned long)rxDropCount,
    (unsigned long)rxBadLenCount,
    (unsigned long)ESP.getFreeHeap()
  );
}

void emitTelemetryJson(const TelemetryPacket &pkt, const char *macStr, int rssi) {
  // Ekstrak field numerik dari packed struct via memcpy (bebas unaligned access)
  uint32_t seqVal = 0;
  double latVal = 0.0;
  double lngVal = 0.0;
  float confVal = 0.0f;
  memcpy(&seqVal, &pkt.seq, sizeof(seqVal));
  memcpy(&latVal, &pkt.lat, sizeof(latVal));
  memcpy(&lngVal, &pkt.lng, sizeof(lngVal));
  memcpy(&confVal, &pkt.confidence, sizeof(confVal));

  // Normalisasi nilai agar JSON di Web Command Center tidak pernah menerima NaN/Inf
  double safeLat  = isfinite(latVal) ? latVal : 0.0;
  double safeLng  = isfinite(lngVal) ? lngVal : 0.0;
  float  safeConf = isfinite(confVal) ? confVal : 0.0f;
  uint8_t safeDanger = (pkt.danger != 0) ? 1 : 0;

  // Buffer +1 byte agar seluruh isi nodeId[12] dan label[24] tetap muat plus '\0'
  char safeNode[sizeof(pkt.nodeId) + 1];
  char safeLabel[sizeof(pkt.label) + 1];
  sanitizeFixedString(pkt.nodeId, sizeof(pkt.nodeId), safeNode, sizeof(safeNode));
  sanitizeFixedString(pkt.label, sizeof(pkt.label), safeLabel, sizeof(safeLabel));

  // LED indikator non-blocking
  digitalWrite(LED_PIN, HIGH);
  ledOffAtMs = millis() + (safeDanger ? 250UL : 60UL);

  char rawPayload[160];
  snprintf(rawPayload, sizeof(rawPayload),
           "%s|SEQ:%04lu|LAT:%.5f|LON:%.5f|HZD:%u|LBL:%s|CONF:%.2f",
           safeNode, (unsigned long)seqVal, safeLat, safeLng,
           safeDanger, safeLabel, safeConf);

  Serial.printf(
    "TELEMETRY:{\"node\":\"%s\",\"mac\":\"%s\",\"seq\":%lu,\"lat\":%.5f,\"lng\":%.5f,"
    "\"sat\":%u,\"danger\":%u,\"label\":\"%s\",\"conf\":%.3f,\"rssi\":%d,\"raw\":\"%s\"}\n",
    safeNode, macStr, (unsigned long)seqVal,
    safeLat, safeLng, pkt.sat, safeDanger, safeLabel, safeConf, rssi, rawPayload
  );
}

void triggerSimulatedPacket(const char *label, bool isDanger, float conf) {
  TelemetryPacket pkt = {};
  strncpy(pkt.nodeId, "N53-01", sizeof(pkt.nodeId) - 1);
  pkt.seq = ++simSeq;
  pkt.lat = STATIC_LAT;
  pkt.lng = STATIC_LNG;
  pkt.sat = 8;
  pkt.danger = isDanger ? 1 : 0;
  strncpy(pkt.label, label, sizeof(pkt.label) - 1);
  pkt.confidence = conf;
  emitTelemetryJson(pkt, "SIM:BOOT:BTN:00:53", -42);
}

// -------------------------------------------------------------------------
// Watchdog Timer (kompatibel ESP-Arduino Core 2.x & 3.x)
// -------------------------------------------------------------------------
void initWatchdog() {
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  esp_task_wdt_config_t wdtConfig = {
    .timeout_ms = WDT_TIMEOUT_SEC * 1000,
    .idle_core_mask = 0,
    .trigger_panic = true
  };
  if (esp_task_wdt_init(&wdtConfig) == ESP_ERR_INVALID_STATE) {
    esp_task_wdt_reconfigure(&wdtConfig);
  }
  esp_task_wdt_add(NULL);
#else
  esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
  esp_task_wdt_add(NULL);
#endif
}

void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  pinMode(BOOT_BTN, INPUT_PULLUP);

  rxQueue = xQueueCreate(RX_QUEUE_LEN, sizeof(RxEnvelope));
  if (rxQueue == nullptr) {
    Serial.println("ERR: Gagal membuat FreeRTOS Queue!");
    while (true) {
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
      delay(100);
    }
  }

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  WiFi.setSleep(false);

#if USE_ESPNOW_LR
  esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_LR);
#endif

  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ERR: Gagal inisialisasi ESP-NOW Base Station!");
    while (true) {
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
      delay(200);
    }
  }

  esp_now_register_recv_cb(onDataRecv);

  initWatchdog();
  lastHeartbeatMs = millis();

  emitBaseReady();
}

void loop() {
  esp_task_wdt_reset();
  unsigned long now = millis();

  // 1. Proses semua paket asli dari Handheld ESP32-S3 via antrean FreeRTOS
  RxEnvelope env;
  while (xQueueReceive(rxQueue, &env, 0) == pdTRUE) {
    char macStr[18];
    snprintf(macStr, sizeof(macStr), "%02X:%02X:%02X:%02X:%02X:%02X",
             env.mac[0], env.mac[1], env.mac[2],
             env.mac[3], env.mac[4], env.mac[5]);
    emitTelemetryJson(env.pkt, macStr, env.rssi);
  }

  // 2. Laporkan jika ada paket masuk yang ukurannya tidak cocok dengan TelemetryPacket
  uint32_t currentBadLen = rxBadLenCount;
  if (currentBadLen != lastReportedBadLen) {
    lastReportedBadLen = currentBadLen;
    Serial.printf("WARN:{\"msg\":\"packet_len_mismatch\",\"expected\":%u,\"count\":%lu}\n",
                  (unsigned)sizeof(TelemetryPacket), (unsigned long)currentBadLen);
  }

  // 3. Matikan LED indikator secara non-blocking
  if (ledOffAtMs != 0 && (long)(now - ledOffAtMs) >= 0) {
    digitalWrite(LED_PIN, LOW);
    ledOffAtMs = 0;
  }

  // 4. Kirim Heartbeat berkala ke Web Command Center
  if (now - lastHeartbeatMs >= HEARTBEAT_INTERVAL_MS) {
    lastHeartbeatMs = now;
    emitHeartbeat();
  }

  // 5. Simulasi langsung dari tombol BOOT (GPIO 0) di ESP32 Base Station:
  //    - Tekan singkat -> kirim laporan BAHAYA Flood (GPS Stasiun KRL Cakung)
  //    - Tahan >= 1 detik -> kirim status AMAN
  bool btnState = digitalRead(BOOT_BTN);
  if (lastBtnState == HIGH && btnState == LOW) {
    btnPressStartMs = now;
  } else if (lastBtnState == LOW && btnState == HIGH) {
    unsigned long heldMs = now - btnPressStartMs;
    if (heldMs >= 1000) {
      triggerSimulatedPacket("AMAN", false, 0.0f);
    } else if (heldMs >= 40) {
      triggerSimulatedPacket("Flood", true, 0.86f);
    }
  }
  lastBtnState = btnState;

  // 6. Perintah Serial ('f'=Flood, 'e'=Earthquake, 'a'=Aman, 'i'/'?'=Base Info, 'h'=Help)
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 'f' || c == 'F') {
      triggerSimulatedPacket("Flood", true, 0.86f);
    } else if (c == 'e' || c == 'E') {
      triggerSimulatedPacket("Earthquake", true, 0.91f);
    } else if (c == 'a' || c == 'A') {
      triggerSimulatedPacket("AMAN", false, 0.0f);
    } else if (c == 'i' || c == 'I' || c == '?') {
      emitBaseReady();
    } else if (c == 'h' || c == 'H') {
      Serial.println("HELP: [f]=Sim Flood, [e]=Sim Earthquake, [a]=Sim Aman, [i/?]=Base Info");
    }
  }

  delay(5);
}
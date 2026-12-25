#include <NATURAL_DISASTERS_inferencing.h> 
#include "esp_camera.h"
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <TinyGPSPlus.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>

// --- Pin LCD ILI9341 ---
#define TFT_CS   14
#define TFT_RST  21
#define TFT_DC   47
#define TFT_MOSI 41
#define TFT_SCK  42

// --- Pin GPS NEO-6M (Serial2) ---
#define GPS_RX_PIN 1  // Masuk ke TX GPS
#define GPS_TX_PIN 2  // Masuk ke RX GPS

// --- Pin Kamera ESP32-S3-CAM (OV2640) ---
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  15
#define SIOD_GPIO_NUM  4
#define SIOC_GPIO_NUM  5
#define Y9_GPIO_NUM    16
#define Y8_GPIO_NUM    17
#define Y7_GPIO_NUM    18
#define Y6_GPIO_NUM    12
#define Y5_GPIO_NUM    10
#define Y4_GPIO_NUM    8
#define Y3_GPIO_NUM    9
#define Y2_GPIO_NUM    11
#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM  7
#define PCLK_GPIO_NUM  13

// --- Pengaturan Deteksi ---
const float CONFIDENCE_THRESHOLD = 0.50f; // Minimum keyakinan 50%
const int CONFIRM_FRAMES = 2;             // Butuh 2 frame berturut-turut untuk status BAHAYA

// --- Koordinat GPS Statis (Stasiun KRL Cakung) ---
const bool USE_STATIC_GPS = true;         // Ubah ke false jika ingin pakai GPS asli saja
const double STATIC_LAT = -6.21914;
const double STATIC_LNG = 106.95242;
const int STATIC_SAT    = 8;

// --- Pengaturan Simulasi Link Off-Grid (ESP-NOW ke Base Station) ---
const uint8_t ESPNOW_CHANNEL = 1;
const unsigned long DANGER_TX_INTERVAL_MS    = 2000; // Kirim ulang laporan bahaya tiap 2 detik
const unsigned long HEARTBEAT_TX_INTERVAL_MS = 5000; // Kirim status AMAN/posisi tiap 5 detik
const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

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

bool espNowReady = false;
uint32_t txSeq = 0;
unsigned long lastDangerTxMs = 0;
unsigned long lastHeartbeatTxMs = 0;
bool wasInDanger = false;
unsigned long lastTxBlinkMs = 0;

void initEspNow() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  WiFi.setSleep(false);
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);

  if (esp_now_init() != ESP_OK) {
    Serial.println("WARN: ESP-NOW gagal init (lanjut mode lokal)");
    return;
  }

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, BROADCAST_MAC, 6);
  peerInfo.channel = ESPNOW_CHANNEL;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("WARN: Gagal tambah broadcast peer ESP-NOW");
    return;
  }

  espNowReady = true;
  Serial.println("ESP-NOW TX Siap (Channel 1, Broadcast -> Base Station)");
}

bool sendTelemetryToBase(bool danger, const char *label, float conf, double lat, double lng, uint8_t sat) {
  TelemetryPacket pkt = {};
  strncpy(pkt.nodeId, "N53-01", sizeof(pkt.nodeId) - 1);
  pkt.seq = ++txSeq;
  pkt.lat = lat;
  pkt.lng = lng;
  pkt.sat = sat;
  pkt.danger = danger ? 1 : 0;
  strncpy(pkt.label, label, sizeof(pkt.label) - 1);
  pkt.confidence = conf;

  // 1. Selalu kirim JSON TELEMETRY ke USB Serial agar bisa langsung tampil di Web Posko (tanpa ESP32 kedua)
  char rawPayload[128];
  snprintf(rawPayload, sizeof(rawPayload),
           "%s|SEQ:%04lu|LAT:%.5f|LON:%.5f|HZD:%d|LBL:%s|CONF:%.2f",
           pkt.nodeId, (unsigned long)pkt.seq, pkt.lat, pkt.lng,
           pkt.danger, pkt.label, pkt.confidence);

  Serial.printf(
    "TELEMETRY:{\"node\":\"%s\",\"mac\":\"ESP32-S3-DIRECT\",\"seq\":%lu,\"lat\":%.5f,\"lng\":%.5f,"
    "\"sat\":%u,\"danger\":%u,\"label\":\"%s\",\"conf\":%.3f,\"rssi\":-38,\"raw\":\"%s\"}\n",
    pkt.nodeId, (unsigned long)pkt.seq,
    pkt.lat, pkt.lng, pkt.sat, pkt.danger, pkt.label, pkt.confidence, rawPayload
  );

  lastTxBlinkMs = millis();

  // 2. Sekaligus broadcast via ESP-NOW jika Base Station nirkabel aktif
  if (!espNowReady) return true;
  esp_err_t res = esp_now_send(BROADCAST_MAC, (const uint8_t *)&pkt, sizeof(pkt));
  if (res != ESP_OK) {
    Serial.printf("WARN: ESP-NOW send gagal (0x%x)\n", res);
  }
  return true;
}

Adafruit_ILI9341 tft = Adafruit_ILI9341(&SPI, TFT_DC, TFT_CS, TFT_RST);
TinyGPSPlus gps;

// Pointer sementara untuk mengambil piksel kamera oleh Edge Impulse
uint16_t *current_rgb565_buf = nullptr;
int consecutiveDetections = 0;

// Helper untuk membaca buffer Serial2 GPS agar tidak overflow
void feedGPS() {
  while (Serial2.available() > 0) {
    gps.encode(Serial2.read());
  }
}

// Callback Edge Impulse: konversi RGB565 (320x240) -> crop tengah 240x240 -> resize ke ukuran model
int ei_camera_get_data(size_t offset, size_t length, float *out_ptr) {
  for (size_t i = 0; i < length; i++) {
    size_t pixel_idx = offset + i;
    size_t out_x = pixel_idx % EI_CLASSIFIER_INPUT_WIDTH;
    size_t out_y = pixel_idx / EI_CLASSIFIER_INPUT_WIDTH;

    // Ambil area tengah 240x240 (x: 40..280, y: 0..240) sesuai "Fit shortest axis"
    size_t src_x = 40 + (out_x * 240) / EI_CLASSIFIER_INPUT_WIDTH;
    size_t src_y = (out_y * 240) / EI_CLASSIFIER_INPUT_HEIGHT;

    uint16_t pixel = current_rgb565_buf[src_y * 320 + src_x];

    // Ekstrak RGB565 ke RGB888
    uint8_t r = ((pixel >> 11) & 0x1F) << 3;
    uint8_t g = ((pixel >> 5)  & 0x3F) << 2;
    uint8_t b = (pixel & 0x1F) << 3;

    out_ptr[i] = (float)((r << 16) + (g << 8) + b);
  }
  return 0;
}

void setup() {
  Serial.begin(115200);

  // 1. Inisialisasi GPS di Serial2 dengan RX buffer lebih besar
  Serial2.setRxBufferSize(1024);
  Serial2.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

  // 2. Inisialisasi SPI & LCD
  SPI.begin(TFT_SCK, -1, TFT_MOSI, TFT_CS);
  tft.begin(24000000);
  tft.setRotation(1); // Landscape 320x240
  tft.fillScreen(ILI9341_BLACK);
  tft.setCursor(15, 100);
  tft.setTextColor(ILI9341_YELLOW);
  tft.setTextSize(2);
  tft.println("Init Kamera, GPS & AI...");

  // 3. Konfigurasi Kamera OV2640 (zero-initialized agar tidak ada nilai sampah)
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_RGB565;
  config.frame_size   = FRAMESIZE_QVGA; // 320x240
  config.fb_location  = CAMERA_FB_IN_PSRAM;
  config.fb_count     = 2;
  config.grab_mode    = CAMERA_GRAB_LATEST;

  esp_err_t camErr = esp_camera_init(&config);
  if (camErr != ESP_OK) {
    Serial.printf("Kamera Gagal Init! Error: 0x%x\n", camErr);
    tft.fillScreen(ILI9341_RED);
    tft.setCursor(10, 90);
    tft.setTextColor(ILI9341_WHITE);
    tft.println("Kamera Gagal Init!");
    tft.setCursor(10, 120);
    tft.printf("Err: 0x%x", camErr);
    while (true);
  }
  // 4. Inisialisasi ESP-NOW (Simulasi transmisi off-grid ke Base Station)
  initEspNow();
  Serial.println("Kamera, LCD, GPS, Edge AI & ESP-NOW Siap!");
}

void loop() {
  // 1. Baca data GPS
  feedGPS();

  // 2. Ambil frame kamera
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) return;

  uint16_t *buf = (uint16_t *)fb->buf;
  size_t len = fb->len / 2;
  for (size_t i = 0; i < len; i++) {
    buf[i] = (buf[i] << 8) | (buf[i] >> 8);
  }

  // 3. Jalankan Inferensi Edge AI (FOMO) SEBELUM gambar ke LCD agar kotak tidak kedip
  current_rgb565_buf = buf;
  ei::signal_t signal;
  signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
  signal.get_data = &ei_camera_get_data;

  ei_impulse_result_t result = { 0 };
  EI_IMPULSE_ERROR err = run_classifier(&signal, &result, false);
  current_rgb565_buf = nullptr;

  feedGPS(); // Kuras buffer GPS setelah inferensi

  // 4. Tampilkan kamera ke LCD (tinggi 215px) lalu langsung kembalikan frame buffer
  tft.drawRGBBitmap(0, 0, buf, fb->width, 215);
  esp_camera_fb_return(fb);

  feedGPS(); // Kuras buffer GPS setelah render LCD

  // 5. Gambar hasil deteksi AI di atas tampilan kamera
  bool frameDetected = false;
  bool aiError = (err != EI_IMPULSE_OK);
  char bestLabel[24] = "AMAN";
  float bestConf = 0.0f;

  if (aiError) {
    Serial.printf("ERR: run_classifier gagal (kode %d)\n", err);
  } else {
    #if EI_CLASSIFIER_OBJECT_DETECTION == 1
    for (uint32_t i = 0; i < result.bounding_boxes_count; i++) {
      ei_impulse_result_bounding_box_t bb = result.bounding_boxes[i];
      if (bb.value < CONFIDENCE_THRESHOLD) continue;

      frameDetected = true;
      if (bb.value > bestConf) {
        bestConf = bb.value;
        strncpy(bestLabel, bb.label, sizeof(bestLabel) - 1);
        bestLabel[sizeof(bestLabel) - 1] = '\0';
      }

      // Petakan koordinat kotak dari ukuran model ke layar LCD (area 240x240 di tengah)
      int x = 40 + (bb.x * 240) / EI_CLASSIFIER_INPUT_WIDTH;
      int y = (bb.y * 240) / EI_CLASSIFIER_INPUT_HEIGHT;
      int w = (bb.width * 240) / EI_CLASSIFIER_INPUT_WIDTH;
      int h = (bb.height * 240) / EI_CLASSIFIER_INPUT_HEIGHT;

      // Batasi kotak agar tidak menimpa bar GPS (y < 215)
      if (y >= 215) continue;
      if (y + h > 215) h = 215 - y;

      // Pilih warna kotak: Merah untuk Earthquake, Cyan untuk Flood
      uint16_t boxColor = (strcmp(bb.label, "Earthquake") == 0) ? ILI9341_RED : ILI9341_CYAN;

      tft.drawRect(x, y, w, h, boxColor);
      if (w > 2 && h > 2) {
        tft.drawRect(x + 1, y + 1, w - 2, h - 2, boxColor); // Tebalkan garis kotak
      }

      // Tulis label + persentase (clamp agar tidak terpotong di tepi kanan atau banner atas)
      int labelX = min(x, 210);
      int labelY = max(16, y - 12);
      tft.fillRect(labelX, labelY, 110, 12, boxColor);
      tft.setCursor(labelX + 2, labelY + 2);
      tft.setTextColor(ILI9341_BLACK);
      tft.setTextSize(1);
      tft.printf("%s %.0f%%", bb.label, bb.value * 100.0f);

      if (gps.location.isValid() || USE_STATIC_GPS) {
        double dispLat = gps.location.isValid() ? gps.location.lat() : STATIC_LAT;
        double dispLng = gps.location.isValid() ? gps.location.lng() : STATIC_LNG;
        Serial.printf("TERDETEKSI: %s (%.0f%%) [x:%d, y:%d] | GPS: %.5f, %.5f\n",
                      bb.label, bb.value * 100.0f, x, y,
                      dispLat, dispLng);
      } else {
        Serial.printf("TERDETEKSI: %s (%.0f%%) [x:%d, y:%d] | GPS: Belum Lock\n",
                      bb.label, bb.value * 100.0f, x, y);
      }
    }
    #endif
  }

  // Konfirmasi 2 frame berturut-turut untuk mengurangi false positive
  if (frameDetected) {
    consecutiveDetections++;
  } else {
    consecutiveDetections = 0;
  }
  bool confirmedDanger = (consecutiveDetections >= CONFIRM_FRAMES);

  // Tentukan koordinat aktif (GPS asli jika lock, atau statis Stasiun KRL Cakung)
  bool hasGps = (gps.location.isValid() || USE_STATIC_GPS);
  double dispLat = gps.location.isValid() ? gps.location.lat() : STATIC_LAT;
  double dispLng = gps.location.isValid() ? gps.location.lng() : STATIC_LNG;
  int dispSat    = gps.location.isValid() ? (int)gps.satellites.value() : STATIC_SAT;

  // Kirim laporan ke Base Station via ESP-NOW
  unsigned long nowMs = millis();
  if (confirmedDanger && !aiError) {
    if (!wasInDanger || (nowMs - lastDangerTxMs >= DANGER_TX_INTERVAL_MS)) {
      sendTelemetryToBase(true, bestLabel, bestConf,
                          hasGps ? dispLat : 0.0, hasGps ? dispLng : 0.0,
                          hasGps ? (uint8_t)dispSat : 0);
      lastDangerTxMs = nowMs;
      lastHeartbeatTxMs = nowMs;
    }
    wasInDanger = true;
  } else {
    if (wasInDanger || (nowMs - lastHeartbeatTxMs >= HEARTBEAT_TX_INTERVAL_MS)) {
      sendTelemetryToBase(false, "AMAN", 0.0f,
                          hasGps ? dispLat : 0.0, hasGps ? dispLng : 0.0,
                          hasGps ? (uint8_t)dispSat : 0);
      lastHeartbeatTxMs = nowMs;
    }
    wasInDanger = false;
  }

  // Banner status kecil di pojok kiri atas
  uint16_t bannerColor = aiError ? ILI9341_ORANGE : (confirmedDanger ? ILI9341_RED : ILI9341_DARKGREEN);
  tft.fillRect(0, 0, 155, 16, bannerColor);
  tft.setCursor(4, 4);
  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(1);
  if (aiError) {
    tft.print("AI: ERROR!");
  } else if (confirmedDanger) {
    tft.print("STATUS: BAHAYA! [TX]");
  } else if (espNowReady) {
    tft.print("AI: AMAN [LINK OK]");
  } else {
    tft.print("AI: AMAN (OFFLINE)");
  }

  // Indikator kilat TX di pojok kanan atas selama 1 detik setelah kirim paket
  if (espNowReady && (nowMs - lastTxBlinkMs < 1000)) {
    tft.fillRect(265, 0, 55, 16, confirmedDanger ? ILI9341_RED : ILI9341_BLUE);
    tft.setCursor(270, 4);
    tft.setTextColor(ILI9341_WHITE);
    tft.setTextSize(1);
    tft.print("TX >>");
  }

  // 6. Gambar bar status GPS di bagian bawah layar (y = 215 sampai 240)
  tft.fillRect(0, 215, 320, 25, ILI9341_BLACK);
  tft.setCursor(5, 222);
  tft.setTextSize(1);

  if (hasGps) {
    tft.setTextColor(ILI9341_GREEN);
    tft.printf("LAT:%.5f LNG:%.5f SAT:%d", dispLat, dispLng, dispSat);
  } else {
    tft.setTextColor(ILI9341_YELLOW);
    tft.printf("GPS: Mencari Sinyal... (Data:%lu)", gps.charsProcessed());
  }
}
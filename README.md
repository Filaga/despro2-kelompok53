# Sistem Respons Bencana Otonom — Handheld Tactical Terminal & Base Station Posko

**Kelompok 53 — Desain Proyek 2 (Departemen Teknik Elektro, Fakultas Teknik Universitas Indonesia)**

Anggota Tim:
- Muhammad Avicenna Raffaiz Adiharsa (2206062844)
- Alfonsus Tanara Gultom (2306267126)
- Farhan Ramadhani Zakiyyandi (2306220412)
- Filaga Tifira Muthi (2306208445)

Dosen Pembimbing: **Prof. Dr. Anak Agung Putri Ratna**

---

## Ringkasan Sistem
Purwarupa **Handheld Tactical Terminal** berbasis **ESP32-S3-CAM (OV2640)** dengan pemrosesan visi tepi (*Edge AI* on-device menggunakan model **Edge Impulse FOMO** untuk deteksi bencana **Banjir / Flood** dan **Gempa Bumi / Earthquake**), layar **LCD TFT 2,4" SPI ILI9341**, serta modul **GPS u-blox**.

Saat kamera mendeteksi bahaya selama 2 frame berturut-turut (*confidence* ≥ 50%), perangkat menampilkan banner **`STATUS: BAHAYA!`** beserta koordinat GPS di layar LCD dan mengirimkan paket telemetri teks ringan secara *off-grid* melalui protokol **ESP-NOW (Channel 1)** (simulasi substitusi sementara modul LoRa SX1262 AS923) ke **ESP32 Base Station Gateway**, yang diteruskan via USB Serial (`115200 baud`) ke aplikasi web lokal **Posko Komando** (Python + SQLite + peta GIS Leaflet).

---

## Struktur Repositori
```text
despro2-kelompok53/
├── kamera_and_GPS/
│   └── kamera_and_GPS.ino          # Firmware Handheld ESP32-S3-CAM (OV2640 + LCD ILI9341 + GPS + Edge AI FOMO + ESP-NOW TX)
├── ei-natural-disasters-arduino-1.0.4-impulse-_1.zip  # Library Edge Impulse FOMO (Flood & Earthquake)
├── base_station/
│   └── base_station.ino            # Firmware Base Station Gateway ESP32 (ESP-NOW RX + FreeRTOS Queue + Watchdog -> Serial JSON)
└── base_station_web/
    ├── server.py                   # Server lokal Python (Win32 Serial Bridge + SQLite + SSE + CSV Export, zero pip dependencies)
    ├── index.html                  # Dashboard Web Posko Komando (Banner Alarm + Peta GIS Leaflet + Log Telemetri)
    └── start_posko.bat             # Launcher satu-klik Posko Komando (http://localhost:8080)
```

---

## Cara Menjalankan

### 1. Firmware Handheld (`kamera_and_GPS/kamera_and_GPS.ino`)
1. Install board package **`esp32` by Espressif Systems** versi **`3.2.0`** di Arduino IDE.
2. Import library Edge Impulse via **Sketch → Include Library → Add .ZIP Library...** → pilih `ei-natural-disasters-arduino-1.0.4-impulse-_1.zip`.
3. Install library: `Adafruit GFX Library`, `Adafruit ILI9341`, dan `TinyGPSPlus`.
4. Setting **Tools**:
   - **Board:** `ESP32S3 Dev Module`
   - **PSRAM:** `OPI PSRAM`
   - **Partition Scheme:** `Huge APP (3MB No OTA/1MB SPIFFS)`
   - **USB CDC On Boot:** `Enabled`
5. Upload ke ESP32-S3-CAM.

### 2. Firmware Base Station (`base_station/base_station.ino`)
1. Buka `base_station/base_station.ino` di Arduino IDE.
2. Pilih **Board:** `ESP32 Dev Module` dan COM port ESP32 Base Station, lalu klik **Upload**.
3. Tutup Serial Monitor Arduino IDE setelah selesai upload.

### 3. Web Posko Komando (`base_station_web/`)
1. Pastikan ESP32 Base Station terhubung ke laptop via USB.
2. Jalankan `base_station_web/start_posko.bat` (atau `python base_station_web/server.py`) — tidak memerlukan `pip install`.
3. Buka **`http://localhost:8080`**, pilih COM port Base Station, lalu klik **Connect**.

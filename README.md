# NADIA — Digital Twin & Simulasi Perangkat IoT (ESP32-S3)

[![PlatformIO](https://img.shields.io/badge/PlatformIO-ESP32--S3-orange?logo=platformio)](https://platformio.org/)
[![Simulator](https://img.shields.io/badge/Simulator-Wokwi-blue)](https://wokwi.com/)
[![Protocol](https://img.shields.io/badge/MQTT-EMQX%20Broker-green)](https://www.emqx.io/)

**NADIA (Nadi Deteksi Dini Preeklamsia)** adalah purwarupa piranti cerdas medis skrining dini risiko preeklamsia non-invasif berbasis *Thermally-Compensated Dual-PPG* dan *Two-Stage Edge AI* untuk layanan kesehatan primer (Posyandu, Pustu, dan Puskesmas).

Repository ini berisi *firmware* sistem benam (`src/main.cpp`) dan skema rangkaian virtual Wokwi (`diagram.json`) yang mengimplementasikan arsitektur **Digital Twin / Hardware-in-the-Loop (HIL)** untuk pengujian end-to-end.

---

## 🏗️ Arsitektur Digital Twin (Wokwi ↔ Backend AI ↔ Web Dashboard)

Karena keterbatasan ketersediaan sensor optik/suhu medis fisik di simulator Wokwi, proyek ini memetakan komponen fisik ke komponen virtual ekuivalen sambil mempertahankan logika *firmware*, state machine, dan kontrak data JSON secara *real-time*:

```text
[WOKWI ESP32-S3]                         [MQTT BROKER (EMQX)]                [BACKEND AI (FastAPI)]
- 2x Potentiometer (T_prox, T_dist)  --> nadia/kel11/device/telemetry  -->  1. Signal Quality Gate (S_SQI)
- 3x Push Buttons (Start/Mode/Off)                                          2. DSP & APG Extraction
- Embedded PPG Array (100 Hz)        <-- nadia/kel11/device/result     <--  3. Thermal Compensation
- OLED Mini (Status & Triage)        <-- nadia/kel11/device/command         4. Two-Stage AI + Safety Override
```

---

## 🔌 Pemetaan Komponen & Pinout (`board-esp32-s3-devkitc-1`)

| Komponen Virtual Wokwi | Part ID Wokwi | Fungsi Simulasi | Pin ESP32-S3 | Keterangan |
| :--- | :--- | :--- | :--- | :--- |
| **Mikrokontroler** | `board-esp32-s3-devkitc-1` | Unit Pemroses Utama | — | Terhubung via Wi-Fi `Wokwi-GUEST` |
| **Potensiometer 1** | `wokwi-potentiometer` | Suhu Proksimal ($T_{proksimal}$) | `GPIO1` (ADC1_CH0) | Rentang simulasi $30,0^\circ\text{C} \text{ – } 38,0^\circ\text{C}$ |
| **Potensiometer 2** | `wokwi-potentiometer` | Suhu Distal ($T_{distal}$) | `GPIO2` (ADC1_CH1) | Rentang simulasi $26,0^\circ\text{C} \text{ – } 38,0^\circ\text{C}$ |
| **Tombol 1 (`BTN1: START`)** | `wokwi-pushbutton` | Mulai Perekaman & Kirim Data | `GPIO4` | Active-Low (`INPUT_PULLUP`), Hijau |
| **Tombol 2 (`BTN2: MODE`)** | `wokwi-pushbutton` | Ganti Skenario Sinyal PPG | `GPIO5` | Active-Low (`INPUT_PULLUP`), Biru |
| **Tombol 3 (`BTN3: OFFLINE`)** | `wokwi-pushbutton` | Toggle Mode Offline (SD Queue) | `GPIO6` | Active-Low (`INPUT_PULLUP`), Kuning |
| **Layar OLED 128x64** | `board-ssd1306` | Layar Status & Hasil Triase | `GPIO8` (SDA), `GPIO9` (SCL) | Antarmuka I2C (Alamat `0x3C`) |

---

## 🧪 Fitur & 4 Skenario Gelombang PPG Tertanam

*Firmware* membangkitkan 210 sampel gelombang Dual-PPG (jendela 2,1 detik pada laju cuplik 100 Hz) menggunakan model multi-Gaussian ($P_1$, *dicrotic notch*, $P_2$) untuk menguji algoritma pemrosesan sinyal (DSP) di Backend:

1. **`NORMAL`**: Gelombang PPG fisiologis sehat dengan jeda *Pulse Transit Time* (PTT) normal (~170 ms) dan *Perfusion Index* (PI) stabil.
2. **`COLD_BIAS`**: Amplitudo AC distal mengecil (simulasi vasokonstriksi dingin) dengan kontur arteri tetap elastis. Dipadukan dengan penurunan Potensiometer 2 ($\Delta T > 2,5^\circ\text{C}$) untuk menguji kompensasi termal (anti *false-positive*).
3. **`MOTION_ARTIFACT`**: Gelombang PPG dicampur *baseline wander* ekstrem, lonjakan asimetris, dan *noise* frekuensi tinggi untuk menguji gerbang *fail-safe* kualitas sinyal ($S_{SQI}$).
4. **`SUBCLINICAL_STIFFNESS`**: *Dicrotic notch* mendatar, puncak pantulan $P_2$ meninggi mendekati $P_1$, dan PTT lebih cepat (~85 ms) untuk merepresentasikan kekakuan arteri dini.

### Mode Offline-First (*Store-and-Forward*)
Menekan **`BTN3 (OFFLINE)`** menyimulasikan kondisi Posyandu di wilayah 3T tanpa koneksi internet. Data skrining disimpan ke dalam antrean memori lokal (maksimal 5 data) dan akan otomatis dikirim (*flush queue*) ke broker MQTT begitu **`BTN3`** ditekan kembali untuk berpindah ke mode **`ONLINE`**.

---

## 📡 Konfigurasi & Topik MQTT

* **Broker:** `broker.emqx.io`
* **Port:** `1883` (TCP untuk ESP32-S3) / `8084` (`wss://broker.emqx.io:8084/mqtt` untuk Web Dashboard)
* **Device ID:** `NADIA-SIM-01`

| Arah Komunikasi | Topik MQTT | Keterangan |
| :--- | :--- | :--- |
| **ESP32 $\rightarrow$ Backend** | `nadia/kel11/device/telemetry` | Mengirim JSON suhu proksimal/distal dan 210 sampel `ppg_proximal` & `ppg_distal`. |
| **Backend $\rightarrow$ ESP32** | `nadia/kel11/device/result` | Mengirim hasil validasi $S_{SQI}$, estimasi TD/HR, status *Safety Override*, dan level triase ke OLED. |
| **Web $\rightarrow$ ESP32** | `nadia/kel11/device/command` | Memicu perekaman jarak jauh (`"START"` atau `{"command": "START"}`). |

---

## 🚀 Cara Menjalankan Simulasi (VS Code + PlatformIO + Wokwi)

### Prasyarat
* [Visual Studio Code](https://code.visualstudio.com/)
* Ekstensi **PlatformIO IDE**
* Ekstensi **Wokwi Simulator**

### Langkah Eksekusi
1. **Clone repository ini:**
   ```bash
   git clone https://github.com/azhven/nadia-iot.git
   cd nadia-iot
   ```
2. **Buka proyek di VS Code** dan tunggu PlatformIO mengunduh seluruh *library* yang tercantum di `platformio.ini` (`PubSubClient`, `ArduinoJson`, `Adafruit GFX Library`, `Adafruit SSD1306`).
3. **Compile firmware:** Klik ikon **Build (`✓`)** pada bilah bawah PlatformIO hingga file `firmware.bin` dan `firmware.elf` berhasil dibuat.
4. **Jalankan simulasi Wokwi:** Buka file `diagram.json`, lalu klik tombol **Play (Start Simulation)** di pojok kanan atas tab editor.
5. **Interaksi Simulator:**
   * Putar **Potensiometer 1 & 2** untuk mengatur suhu $T_p$ dan $T_d$.
   * Tekan **`BTN2: MODE`** (biru) untuk memilih skenario PPG.
   * Tekan **`BTN1: START`** (hijau) untuk memulai perekaman dan mengirim data ke Backend AI.
   * Tekan **`BTN3: OFFLINE`** (kuning) untuk menguji antrean penyimpanan lokal *Store-and-Forward*.

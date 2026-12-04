#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <time.h>
#include <vector>
#include <math.h>

// ============================================================================
// 1. KONFIGURASI PINOUT (SESUAI PRD 02 - BOARD ESP32-S3-DEVKITC-1)
// ============================================================================
constexpr uint8_t PIN_POT_PROX    = 1;  // ADC1_CH0 -> T_proksimal (30.0 - 38.0 C)
constexpr uint8_t PIN_POT_DIST    = 2;  // ADC1_CH1 -> T_distal    (26.0 - 38.0 C)
constexpr uint8_t PIN_BTN_START   = 4;  // Active-Low (INPUT_PULLUP)
constexpr uint8_t PIN_BTN_MODE    = 5;  // Active-Low (INPUT_PULLUP)
constexpr uint8_t PIN_BTN_OFFLINE = 6;  // Active-Low (INPUT_PULLUP)
constexpr uint8_t PIN_I2C_SDA     = 8;  // OLED SDA
constexpr uint8_t PIN_I2C_SCL     = 9;  // OLED SCL

constexpr int SCREEN_WIDTH  = 128;
constexpr int SCREEN_HEIGHT = 64;
constexpr uint8_t OLED_ADDR = 0x3C;

// ============================================================================
// 2. KONFIGURASI JARINGAN, NTP & MQTT (PREFIX TIM: nadia/kel11/)
// ============================================================================
const char* WIFI_SSID     = "Wokwi-GUEST";
const char* WIFI_PASS     = "";
const uint8_t WIFI_CHAN   = 6;

const char* MQTT_BROKER   = "broker.emqx.io";
const uint16_t MQTT_PORT  = 1883;
const char* DEVICE_ID     = "NADIA-SIM-01";

const char* TOPIC_TELEMETRY = "nadia/kel11/device/telemetry";
const char* TOPIC_RESULT    = "nadia/kel11/device/result";
const char* TOPIC_COMMAND   = "nadia/kel11/device/command";

// ============================================================================
// 3. PARAMETER AKUISISI & STATE MACHINE
// ============================================================================
constexpr int SAMPLE_RATE_HZ   = 100;
constexpr int NUM_SAMPLES      = 210;    // Jendela 2.1 detik @ 100 Hz
constexpr size_t MAX_OFFLINE_Q = 5;      // Maksimal 5 antrean Store-and-Forward
constexpr unsigned long RECORD_DURATION_MS   = 2100;
constexpr unsigned long RESULT_TIMEOUT_MS    = 10000;

enum ScenarioMode {
  MODE_NORMAL = 0,
  MODE_COLD_BIAS = 1,
  MODE_MOTION_ARTIFACT = 2,
  MODE_SUBCLINICAL_STIFFNESS = 3,
  MODE_COUNT = 4
};

const char* SCENARIO_NAMES[MODE_COUNT] = {
  "NORMAL",
  "COLD_BIAS",
  "MOTION_ARTIFACT",
  "SUBCLINICAL_STIFFNESS"
};

const char* SCENARIO_SHORT_LABELS[MODE_COUNT] = {
  "NORMAL",
  "COLD_BIAS",
  "MOTION_ART",
  "STIFFNESS"
};

enum DeviceState {
  STATE_IDLE,
  STATE_RECORDING,
  STATE_TRANSMITTING,
  STATE_SAVED_OFFLINE,
  STATE_SHOW_RESULT
};

// ============================================================================
// 4. OBJEK GLOBAL & VARIABEL STATUS
// ============================================================================
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);

DeviceState currentState   = STATE_IDLE;
ScenarioMode currentMode   = MODE_NORMAL;
bool isOfflineMode         = false;
bool remoteStartRequested  = false;

float tempProximalC        = 36.5f;
float tempDistalC          = 35.8f;

unsigned long stateStartTimeMs = 0;
unsigned long lastSensorReadMs = 0;
unsigned long lastMqttRetryMs  = 0;

std::vector<String> offlineQueue;

// Buffer sinyal PPG 210 sampel
float ppgProximal[NUM_SAMPLES];
float ppgDistal[NUM_SAMPLES];

// Struktur hasil triase dari Backend
struct TriageResult {
  bool signalValid        = false;
  float sSqiScore         = 0.0f;
  String triageLevel      = "UNKNOWN";
  int sbpEst              = 0;
  int dbpEst              = 0;
  int hrBpm               = 0;
  bool safetyOverride     = false;
  bool coldCompDetected   = false;
} lastResult;

// Struktur Debounce Tombol
struct DebouncedButton {
  uint8_t pin;
  bool lastStableState;
  bool lastReading;
  unsigned long lastDebounceTime;
};

DebouncedButton btnStart   = {PIN_BTN_START,   HIGH, HIGH, 0};
DebouncedButton btnMode    = {PIN_BTN_MODE,    HIGH, HIGH, 0};
DebouncedButton btnOffline = {PIN_BTN_OFFLINE, HIGH, HIGH, 0};

// ============================================================================
// 5. FUNGSI UTILITAS WAKTU, SENSOR & GENERATOR PPG FISIOLOGIS
// ============================================================================
uint64_t getUnixTimestamp() {
  time_t now = time(nullptr);
  if (now > 1700000000) {
    return static_cast<uint64_t>(now);
  }
  // Fallback jika NTP belum selesai sinkronisasi
  return 1764734220ULL + (millis() / 1000ULL);
}

float roundToDecimals(float val, int decimals) {
  float factor = powf(10.0f, decimals);
  return roundf(val * factor) / factor;
}

float readFilteredTemperature(uint8_t pin, float minC, float maxC) {
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) {
    sum += analogRead(pin);
  }
  float avgAdc = sum / 8.0f;
  float temp = minC + (avgAdc / 4095.0f) * (maxC - minC);
  return roundToDecimals(temp, 1);
}

float gaussianPulse(float tau, float amp, float mu, float sigma) {
  float diff = (tau - mu) / sigma;
  return amp * expf(-0.5f * diff * diff);
}

// Menghasilkan gelombang PPG fisiologis 1 siklus berdasarkan model multi-Gaussian
float evaluatePpgBeat(float tau, float a1, float mu1, float s1,
                      float aNotch, float muNotch, float sNotch,
                      float a2, float mu2, float s2) {
  float p1    = gaussianPulse(tau, a1, mu1, s1);
  float notch = gaussianPulse(tau, aNotch, muNotch, sNotch);
  float p2    = gaussianPulse(tau, a2, mu2, s2);
  return p1 - notch + p2;
}

void generatePpgWaveforms(ScenarioMode mode) {
  const float dcBaseline = 1.000f;

  for (int i = 0; i < NUM_SAMPLES; i++) {
    float t = static_cast<float>(i) / static_cast<float>(SAMPLE_RATE_HZ);
    float valProx = dcBaseline;
    float valDist = dcBaseline;

    if (mode == MODE_NORMAL) {
      // HR = 75 BPM (T = 0.80 s), PTT delay = 170 ms (17 sampel)
      const float period = 0.80f;
      const float pttDelay = 0.17f;

      float tauProx = fmodf(t, period) / period;
      float tDist   = t - pttDelay;
      if (tDist < 0.0f) tDist += period;
      float tauDist = fmodf(tDist, period) / period;

      valProx += evaluatePpgBeat(tauProx, 0.042f, 0.18f, 0.055f,
                                          0.008f, 0.34f, 0.032f,
                                          0.018f, 0.46f, 0.085f);
      valDist += evaluatePpgBeat(tauDist, 0.032f, 0.18f, 0.058f,
                                          0.006f, 0.35f, 0.035f,
                                          0.014f, 0.47f, 0.090f);
    }
    else if (mode == MODE_COLD_BIAS) {
      // HR = 76 BPM (T = 0.79 s), PTT normal (180 ms), kontur elastis,
      // namun amplitudo AC distal mengecil drastis (PI < 0.8% akibat vasokonstriksi dingin)
      const float period = 0.79f;
      const float pttDelay = 0.18f;

      float tauProx = fmodf(t, period) / period;
      float tDist   = t - pttDelay;
      if (tDist < 0.0f) tDist += period;
      float tauDist = fmodf(tDist, period) / period;

      valProx += evaluatePpgBeat(tauProx, 0.041f, 0.18f, 0.055f,
                                          0.008f, 0.34f, 0.032f,
                                          0.017f, 0.46f, 0.085f);
      // Skala AC distal 0.28x untuk menyimulasikan penurunan Perfusion Index
      valDist += evaluatePpgBeat(tauDist, 0.009f, 0.18f, 0.058f,
                                          0.0017f, 0.35f, 0.035f,
                                          0.004f, 0.47f, 0.090f);
    }
    else if (mode == MODE_SUBCLINICAL_STIFFNESS) {
      // HR = 84 BPM (T = 0.714 s), PTT lebih cepat (85 ms / ~8-9 sampel),
      // dicrotic notch mendatar, puncak pantulan diastolik P2 tinggi mendekati P1
      const float period = 0.714f;
      const float pttDelay = 0.085f;

      float tauProx = fmodf(t, period) / period;
      float tDist   = t - pttDelay;
      if (tDist < 0.0f) tDist += period;
      float tauDist = fmodf(tDist, period) / period;

      valProx += evaluatePpgBeat(tauProx, 0.044f, 0.17f, 0.060f,
                                          0.002f, 0.29f, 0.030f,
                                          0.033f, 0.38f, 0.095f);
      valDist += evaluatePpgBeat(tauDist, 0.036f, 0.17f, 0.062f,
                                          0.0015f, 0.29f, 0.030f,
                                          0.028f, 0.38f, 0.098f);
    }
    else {
      // MODE_MOTION_ARTIFACT:
      // Baseline wander ekstrem + lonjakan negatif tajam + noise frekuensi tinggi
      // agar Skewness (S_SQI) jatuh di luar ambang batas sehat
      float baselineWander = 0.22f * sinf(2.0f * PI * 0.48f * t);
      float hfNoiseProx    = 0.065f * sinf(2.0f * PI * 19.0f * t) + 0.045f * cosf(2.0f * PI * 31.0f * t);
      float hfNoiseDist    = 0.075f * cosf(2.0f * PI * 23.0f * t) + 0.050f * sinf(2.0f * PI * 37.0f * t);

      // Lonjakan artefak asimetris (merusak distribusi skewness)
      float spike = 0.0f;
      if ((i >= 35 && i <= 44) || (i >= 115 && i <= 126) || (i >= 175 && i <= 185)) {
        spike = -0.34f;
      }

      valProx = dcBaseline + baselineWander + hfNoiseProx + spike;
      valDist = dcBaseline - (0.8f * baselineWander) + hfNoiseDist + (1.15f * spike);
    }

    ppgProximal[i] = roundToDecimals(valProx, 3);
    ppgDistal[i]   = roundToDecimals(valDist, 3);
  }
}

// ============================================================================
// 6. TAMPILAN OLED 128x64 (SESUAI SPESIFIKASI UI PRD 02)
// ============================================================================
void renderIdleScreen() {
  float deltaT = roundToDecimals(tempProximalC - tempDistalC, 1);

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  // Baris 1: Status Online/Offline + jumlah antrean jika ada
  display.setCursor(0, 0);
  if (isOfflineMode) {
    display.printf("NADIA [OFFLINE] Q:%u", (unsigned int)offlineQueue.size());
  } else {
    display.print("NADIA [ONLINE]");
    if (!mqttClient.connected()) {
      display.print(" !");
    }
  }

  // Baris 2: Mode Skenario PPG
  display.setCursor(0, 16);
  display.printf("MODE: %s", SCENARIO_SHORT_LABELS[currentMode]);

  // Baris 3: Pembacaan Suhu Proksimal & Distal
  display.setCursor(0, 32);
  display.printf("Tp:%.1fC  Td:%.1fC", tempProximalC, tempDistalC);

  // Baris 4: Gradien Termal & Prompt Tombol 1
  display.setCursor(0, 48);
  display.printf("dT:%.1fC [BTN1:MULAI]", deltaT);

  display.display();
}

void renderRecordingScreen(int progressPercent, int sampleCount) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 0);
  display.println("MEREKAM SINYAL PPG...");

  display.setCursor(0, 14);
  display.printf("Mode: %s", SCENARIO_SHORT_LABELS[currentMode]);

  display.setCursor(0, 28);
  display.printf("Sampel: %d / %d", sampleCount, NUM_SAMPLES);

  // Progress bar (x=0, y=44, width=128, height=12)
  display.drawRect(0, 44, 128, 12, SSD1306_WHITE);
  int fillWidth = map(progressPercent, 0, 100, 0, 124);
  display.fillRect(2, 46, fillWidth, 8, SSD1306_WHITE);

  display.display();
}

void renderTransmittingScreen(unsigned long elapsedMs) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 4);
  display.println("MENGANALISIS AI...");

  display.setCursor(0, 22);
  display.printf("Mode: %s", SCENARIO_SHORT_LABELS[currentMode]);

  display.setCursor(0, 38);
  display.printf("Menunggu Backend (%lus)", elapsedMs / 1000UL);

  display.display();
}

void renderSavedOfflineScreen(bool queueFull) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 0);
  display.println(queueFull ? "SD PENUH (MAX 5)!" : "TERSIMPAN DI SD");

  display.setCursor(0, 18);
  display.printf("Antrean: %u / %u", (unsigned int)offlineQueue.size(), (unsigned int)MAX_OFFLINE_Q);

  display.setCursor(0, 36);
  display.println("Mode Offline (3T)");

  display.setCursor(0, 52);
  display.println("[BTN3: SYNC ONLINE]");

  display.display();
}

void renderSyncingScreen(size_t currentIdx, size_t totalItems) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 8);
  display.println("SINKRONISASI SD...");

  display.setCursor(0, 28);
  display.printf("Mengirim data %u / %u", (unsigned int)currentIdx, (unsigned int)totalItems);

  display.setCursor(0, 46);
  display.println("Ke Server Puskesmas");

  display.display();
}

void renderResultScreen() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  if (!lastResult.signalValid) {
    display.setCursor(0, 0);
    display.println("SINYAL BURUK!");

    display.setCursor(0, 16);
    display.println("ULANGI UKUR (S_SQI)");

    display.setCursor(0, 32);
    display.printf("Skor SQI: %.2f", lastResult.sSqiScore);

    display.setCursor(0, 50);
    display.println("[BTN1: UKUR ULANG]");
  } else {
    // Baris 1: HASIL: <triage_level>
    display.setCursor(0, 0);
    display.printf("HASIL: %s", lastResult.triageLevel.c_str());

    // Baris 2: TD: <sbp>/<dbp> HR:<hr>
    display.setCursor(0, 16);
    display.printf("TD:%d/%d HR:%d", lastResult.sbpEst, lastResult.dbpEst, lastResult.hrBpm);

    // Baris 3: Status Override / Cold Compensation
    display.setCursor(0, 32);
    if (lastResult.safetyOverride) {
      display.println("Override: YA (REDFLAG)");
    } else if (lastResult.coldCompDetected) {
      display.println("ColdComp: YA");
    } else {
      display.println("Override: TDK");
    }

    // Baris 4: Aksi berikutnya
    display.setCursor(0, 50);
    display.println("[BTN1: UKUR ULANG]");
  }

  display.display();
}

void showTransientBanner(const char* line1, const char* line2, unsigned long holdMs) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 16);
  display.println(line1);
  display.setCursor(0, 36);
  display.println(line2);
  display.display();
  delay(holdMs);
}

// ============================================================================
// 7. SERIALISASI PAYLOAD JSON & KOMUNIKASI MQTT
// ============================================================================
String buildTelemetryPayload() {
  JsonDocument doc;

  doc["device_id"]        = DEVICE_ID;
  doc["timestamp"]        = getUnixTimestamp();
  doc["scenario_mode"]    = SCENARIO_NAMES[currentMode];
  doc["sampling_rate_hz"] = SAMPLE_RATE_HZ;
  doc["temp_proximal_c"]  = tempProximalC;
  doc["temp_distal_c"]    = tempDistalC;

  JsonArray arrProx = doc["ppg_proximal"].to<JsonArray>();
  JsonArray arrDist = doc["ppg_distal"].to<JsonArray>();

  for (int i = 0; i < NUM_SAMPLES; i++) {
    arrProx.add(ppgProximal[i]);
    arrDist.add(ppgDistal[i]);
  }

  String output;
  serializeJson(doc, output);
  return output;
}

bool publishTelemetryString(const String& payload) {
  if (!mqttClient.connected()) {
    return false;
  }
  bool ok = mqttClient.publish(TOPIC_TELEMETRY, payload.c_str());
  Serial.printf("[MQTT] Publish ke %s (%u bytes): %s\n",
                TOPIC_TELEMETRY, (unsigned int)payload.length(), ok ? "BERHASIL" : "GAGAL");
  return ok;
}

void flushOfflineQueue() {
  if (offlineQueue.empty()) return;

  size_t total = offlineQueue.size();
  Serial.printf("[OFFLINE SYNC] Memulai pengiriman %u data dari antrean SD...\n", (unsigned int)total);

  for (size_t i = 0; i < total; i++) {
    renderSyncingScreen(i + 1, total);

    // Pastikan koneksi MQTT aktif sebelum mengirim
    if (!mqttClient.connected()) {
      String clientId = String(DEVICE_ID) + "-" + String((uint32_t)ESP.getEfuseMac(), HEX);
      mqttClient.connect(clientId.c_str());
    }

    publishTelemetryString(offlineQueue[i]);
    mqttClient.loop();
    delay(450); // Jeda aman agar Backend memproses setiap entri secara berurutan
  }

  offlineQueue.clear();
  showTransientBanner("SINKRONISASI SELESAI", "Semua data terkirim!", 1500);
}

void handleResultMessage(const char* payload, unsigned int length) {
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, payload, length);
  if (err) {
    Serial.printf("[MQTT] Gagal parsing JSON result: %s\n", err.c_str());
    return;
  }

  lastResult.signalValid      = doc["signal_valid"] | false;
  lastResult.sSqiScore        = doc["s_sqi_score"] | 0.0f;
  lastResult.triageLevel      = doc["triage_level"] | "UNKNOWN";
  lastResult.sbpEst           = doc["biomarkers"]["sbp_est"] | 0;
  lastResult.dbpEst           = doc["biomarkers"]["dbp_est"] | 0;
  lastResult.hrBpm            = doc["biomarkers"]["hr_bpm"] | 0;
  lastResult.safetyOverride   = doc["safety_override_triggered"] | false;
  lastResult.coldCompDetected = doc["thermal_compensation"]["cold_vasoconstriction_detected"] | false;

  Serial.printf("[RESULT] valid=%d | level=%s | TD=%d/%d | HR=%d | override=%d | coldComp=%d\n",
                lastResult.signalValid,
                lastResult.triageLevel.c_str(),
                lastResult.sbpEst,
                lastResult.dbpEst,
                lastResult.hrBpm,
                lastResult.safetyOverride,
                lastResult.coldCompDetected);

  currentState = STATE_SHOW_RESULT;
  renderResultScreen();
}

void handleCommandMessage(const char* payload, unsigned int length) {
  String msg;
  msg.reserve(length + 1);
  for (unsigned int i = 0; i < length; i++) {
    msg += payload[i];
  }
  msg.trim();
  Serial.printf("[CMD] Diterima perintah remote: %s\n", msg.c_str());

  // Mendukung format plain text "START" maupun JSON {"command": "START"}
  if (msg.equalsIgnoreCase("START")) {
    remoteStartRequested = true;
    return;
  }

  JsonDocument doc;
  if (deserializeJson(doc, msg) == DeserializationError::Ok) {
    const char* cmd = doc["command"] | "";
    if (strcasecmp(cmd, "START") == 0) {
      remoteStartRequested = true;
    } else if (strcasecmp(cmd, "SET_MODE") == 0) {
      const char* modeStr = doc["mode"] | "";
      for (int m = 0; m < MODE_COUNT; m++) {
        if (strcasecmp(modeStr, SCENARIO_NAMES[m]) == 0) {
          currentMode = static_cast<ScenarioMode>(m);
          if (currentState == STATE_IDLE) renderIdleScreen();
          break;
        }
      }
    }
  }
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  if (strcmp(topic, TOPIC_RESULT) == 0) {
    handleResultMessage(reinterpret_cast<const char*>(payload), length);
  } else if (strcmp(topic, TOPIC_COMMAND) == 0) {
    handleCommandMessage(reinterpret_cast<const char*>(payload), length);
  }
}

void ensureConnections() {
  if (WiFi.status() != WL_CONNECTED) {
    return;
  }

  if (!mqttClient.connected() && (millis() - lastMqttRetryMs > 3000)) {
    lastMqttRetryMs = millis();
    String clientId = String(DEVICE_ID) + "-" + String((uint32_t)ESP.getEfuseMac(), HEX);
    Serial.printf("[MQTT] Menghubungkan ke %s sebagai %s...\n", MQTT_BROKER, clientId.c_str());

    if (mqttClient.connect(clientId.c_str())) {
      Serial.println("[MQTT] Terhubung!");
      mqttClient.subscribe(TOPIC_RESULT);
      mqttClient.subscribe(TOPIC_COMMAND);
      if (currentState == STATE_IDLE) {
        renderIdleScreen();
      }
    } else {
      Serial.printf("[MQTT] Gagal konek, rc=%d\n", mqttClient.state());
    }
  }
}

// ============================================================================
// 8. PEMBACAAN TOMBOL FISIK (DEBOUNCED FALLING EDGE)
// ============================================================================
bool isButtonPressed(DebouncedButton& btn) {
  bool reading = digitalRead(btn.pin);
  if (reading != btn.lastReading) {
    btn.lastDebounceTime = millis();
  }
  btn.lastReading = reading;

  if ((millis() - btn.lastDebounceTime) > 45) {
    if (reading != btn.lastStableState) {
      btn.lastStableState = reading;
      if (btn.lastStableState == LOW) {
        return true; // Active-Low ditekan
      }
    }
  }
  return false;
}

void startMeasurement() {
  // Baca suhu terakhir sebelum mengunci perekaman
  tempProximalC = readFilteredTemperature(PIN_POT_PROX, 30.0f, 38.0f);
  tempDistalC   = readFilteredTemperature(PIN_POT_DIST, 26.0f, 38.0f);

  currentState = STATE_RECORDING;
  stateStartTimeMs = millis();
  Serial.printf("[STATE] RECORDING | Mode=%s | Tp=%.1f | Td=%.1f\n",
                SCENARIO_NAMES[currentMode], tempProximalC, tempDistalC);
}

// ============================================================================
// 9. SETUP & MAIN LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== NADIA ESP32-S3 Digital Twin Booting ===");

  // Konfigurasi GPIO Tombol & ADC
  pinMode(PIN_BTN_START,   INPUT_PULLUP);
  pinMode(PIN_BTN_MODE,    INPUT_PULLUP);
  pinMode(PIN_BTN_OFFLINE, INPUT_PULLUP);
  analogReadResolution(12);

  // Inisialisasi I2C & OLED SSD1306
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("[ERROR] OLED SSD1306 tidak terdeteksi!");
    while (true) { delay(1000); }
  }

  showTransientBanner("NADIA v1.0 (KEL 11)", "Menghubungkan WiFi...", 500);

  // Koneksi Wi-Fi Wokwi-GUEST
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS, WIFI_CHAN);
  while (WiFi.status() != WL_CONNECTED) {
    delay(250);
    Serial.print(".");
  }
  Serial.printf("\n[WIFI] Terhubung! IP: %s\n", WiFi.localIP().toString().c_str());

  // Sinkronisasi Waktu NTP (UTC Unix Epoch)
  showTransientBanner("WIFI TERHUBUNG", "Sinkronisasi NTP...", 300);
  configTime(0, 0, "pool.ntp.org", "time.nist.gov");
  unsigned long ntpWaitStart = millis();
  while (time(nullptr) < 1700000000 && (millis() - ntpWaitStart < 4000)) {
    delay(200);
  }
  Serial.printf("[NTP] Unix Timestamp: %llu\n", getUnixTimestamp());

  // Konfigurasi MQTT Broker (Wajib buffer >= 8192 bytes)
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setBufferSize(8192);
  mqttClient.setCallback(mqttCallback);
  ensureConnections();

  // Pembacaan awal suhu & tampilkan layar IDLE
  tempProximalC = readFilteredTemperature(PIN_POT_PROX, 30.0f, 38.0f);
  tempDistalC   = readFilteredTemperature(PIN_POT_DIST, 26.0f, 38.0f);
  currentState  = STATE_IDLE;
  renderIdleScreen();
}

void loop() {
  ensureConnections();
  if (mqttClient.connected()) {
    mqttClient.loop();
  }

  bool startClicked   = isButtonPressed(btnStart) || remoteStartRequested;
  bool modeClicked    = isButtonPressed(btnMode);
  bool offlineClicked = isButtonPressed(btnOffline);
  remoteStartRequested = false;

  // Toggle Mode Offline (BTN3) dapat ditekan saat IDLE maupun SHOW_RESULT
  if (offlineClicked && (currentState == STATE_IDLE || currentState == STATE_SHOW_RESULT)) {
    isOfflineMode = !isOfflineMode;
    Serial.printf("[MODE] Status Jaringan diubah ke: %s\n", isOfflineMode ? "OFFLINE" : "ONLINE");

    if (!isOfflineMode && !offlineQueue.empty()) {
      flushOfflineQueue();
    }
    currentState = STATE_IDLE;
    renderIdleScreen();
    return;
  }

  switch (currentState) {
    case STATE_IDLE: {
      // Ganti profil skenario PPG (BTN2)
      if (modeClicked) {
        currentMode = static_cast<ScenarioMode>((currentMode + 1) % MODE_COUNT);
        Serial.printf("[SCENARIO] Mode diubah ke: %s\n", SCENARIO_NAMES[currentMode]);
        renderIdleScreen();
      }

      // Mulai pengukuran (BTN1 atau perintah remote START)
      if (startClicked) {
        startMeasurement();
        break;
      }

      // Perbarui pembacaan potensiometer suhu setiap 200 ms
      if (millis() - lastSensorReadMs >= 200) {
        lastSensorReadMs = millis();
        float newProx = readFilteredTemperature(PIN_POT_PROX, 30.0f, 38.0f);
        float newDist = readFilteredTemperature(PIN_POT_DIST, 26.0f, 38.0f);
        if (newProx != tempProximalC || newDist != tempDistalC) {
          tempProximalC = newProx;
          tempDistalC   = newDist;
          renderIdleScreen();
        }
      }
      break;
    }

    case STATE_RECORDING: {
      unsigned long elapsed = millis() - stateStartTimeMs;
      if (elapsed < RECORD_DURATION_MS) {
        int pct     = map(elapsed, 0, RECORD_DURATION_MS, 0, 100);
        int samples = map(elapsed, 0, RECORD_DURATION_MS, 0, NUM_SAMPLES);
        renderRecordingScreen(pct, samples);
        delay(50);
      } else {
        renderRecordingScreen(100, NUM_SAMPLES);
        generatePpgWaveforms(currentMode);
        String payload = buildTelemetryPayload();

        if (isOfflineMode) {
          bool queueFull = (offlineQueue.size() >= MAX_OFFLINE_Q);
          if (!queueFull) {
            offlineQueue.push_back(payload);
            Serial.printf("[OFFLINE] Payload disimpan ke antrean (%u/%u)\n",
                          (unsigned int)offlineQueue.size(), (unsigned int)MAX_OFFLINE_Q);
          } else {
            Serial.println("[OFFLINE] Antrean SD penuh (5/5)!");
          }
          currentState = STATE_SAVED_OFFLINE;
          stateStartTimeMs = millis();
          renderSavedOfflineScreen(queueFull);
        } else {
          currentState = STATE_TRANSMITTING;
          stateStartTimeMs = millis();
          renderTransmittingScreen(0);
          if (!publishTelemetryString(payload)) {
            showTransientBanner("GAGAL KIRIM MQTT!", "Periksa Koneksi Broker", 2000);
            currentState = STATE_IDLE;
            renderIdleScreen();
          }
        }
      }
      break;
    }

    case STATE_TRANSMITTING: {
      unsigned long elapsed = millis() - stateStartTimeMs;
      if (elapsed >= RESULT_TIMEOUT_MS) {
        Serial.println("[TIMEOUT] Tidak ada balasan dari Backend dalam 10 detik.");
        showTransientBanner("TIMEOUT BACKEND!", "Server AI tidak respon", 2000);
        currentState = STATE_IDLE;
        renderIdleScreen();
      } else {
        static unsigned long lastUiTick = 0;
        if (millis() - lastUiTick >= 500) {
          lastUiTick = millis();
          renderTransmittingScreen(elapsed);
        }
      }
      break;
    }

    case STATE_SAVED_OFFLINE: {
      // Tampilkan konfirmasi tersimpan selama 2.5 detik lalu kembali ke IDLE
      if (millis() - stateStartTimeMs >= 2500) {
        currentState = STATE_IDLE;
        renderIdleScreen();
      }
      break;
    }

    case STATE_SHOW_RESULT: {
      if (startClicked) {
        // Langsung ukur ulang dengan setting saat ini
        startMeasurement();
      } else if (modeClicked) {
        // Kembali ke layar utama IDLE untuk mengubah potensiometer / mode
        currentState = STATE_IDLE;
        renderIdleScreen();
      }
      break;
    }
  }
}
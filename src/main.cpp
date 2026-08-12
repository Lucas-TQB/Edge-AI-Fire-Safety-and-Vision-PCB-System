#include <Arduino.h>
//PSRAM
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <stdarg.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
// Caméra et Vision IA
#include <D_tection_feu_inferencing.h>
#include <edge-impulse-sdk/dsp/image/image.hpp>
#include <esp_camera.h>

// Caméra Thermique
#include "calibration.h"
#include <Adafruit_MLX90640.h>

// WIFI
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>

// Alarme en cas de feu
#include <HTTPClient.h>

// Setup Caméra Vision OV2640
#define CAMERA_MODEL_XIAO_ESP32S3 // Has PSRAM

#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  10
#define SIOD_GPIO_NUM  40
#define SIOC_GPIO_NUM  39

#define Y9_GPIO_NUM    48
#define Y8_GPIO_NUM    11
#define Y7_GPIO_NUM    12
#define Y6_GPIO_NUM    14
#define Y5_GPIO_NUM    16
#define Y4_GPIO_NUM    18
#define Y3_GPIO_NUM    17
#define Y2_GPIO_NUM    15
#define VSYNC_GPIO_NUM 38
#define HREF_GPIO_NUM  47
#define PCLK_GPIO_NUM  13

static const uint16_t CAMERA_FRAME_WIDTH = 320;
static const uint16_t CAMERA_FRAME_HEIGHT = 240;

bool flame_detected = false;
bool flame_detections[6] = {false, false, false, false, false, false};
int flame_count = 0;
int frame_count = 0;
uint16_t lastFlameBoxCount = 0;
float lastFlameBestScore = 0.0f;
int lastFlameBestX = -1;
int lastFlameBestY = -1;
int lastFlameMinX = -1;
int lastFlameMaxX = -1;
int lastFlameMinY = -1;
int lastFlameMaxY = -1;
bool fireAlertActive = false;
bool fireAlertLogPending = false;
unsigned long fireAlertStartTime = 0;
const unsigned long FIRE_ALERT_DURATION = 300000; // 5 minutes

bool memoryLowWarning = false;
unsigned long lastMemoryCheck = 0;
const unsigned long MEMORY_CHECK_INTERVAL = 30000; // 30 secondes

int wifiReconnectAttempts = 0;
const int MAX_WIFI_RECONNECT_ATTEMPTS = 5;
unsigned long wifiReconnectDelay = 10000; // 10 secondes

#define SCORE_THRESHOLD  0.35f

// caméra visible
camera_config_t config;

uint8_t* capture_buf;
uint8_t* snapshot_buf;
SemaphoreHandle_t cameraMutex = nullptr;

// Setup Caméra Thermique PIM366
#define SCL_PIN D5
#define SDA_PIN D4
float temp_threshold = 90.0;

// Alarme en cas de feu
const int alertInterval = 5000; // 5 seconds
const long maxAlertDuration = 1200000; // 20 minutes in milliseconds
unsigned long lastAlertTime = 0;
unsigned long fireStartTime = 0;
bool alertActive = false;
const char* apiToken = "YOURAPITOKEN"; 
const char* groupKey = "YOURGROUPKEY";


// LEDs
#define RED_LED D6
#define BLUE_LED D7
#define GREEN_LED D8

// Mos
#define RELAY_OPTO D0
static const uint8_t RELAY_ALARM_ACTIVE_LEVEL = HIGH;
static const uint8_t RELAY_ALARM_INACTIVE_LEVEL = LOW;
static const bool FORCE_RELAY_OPTO_HIGH_FOR_DEBUG = false;

// ===========================
// Enter your WiFi credentials
// ===========================
const char *ssid = "YOURWIFI";
const char *password = "YOURWIFIPASSWORD";
const char *otaHostname = "YOUROTAHOSTNAME";
const char *otaPassword = "YOUROTAPASSWORD";

// Static IP Configuration
IPAddress local_IP(192, 168, 1, 100); // Set your desired static IP
IPAddress gateway(192, 168, 1, 1);    // Set your network gateway
IPAddress subnet(255, 255, 255, 0);   // Set your network subnet

const uint16_t otaPort = 3232;
const uint16_t logPort = 2013;        // Set your desired port here
static const bool NETCAT_VERBOSE_LOGS = false;
const unsigned long wifiConnectTimeoutMs = 15000;
const unsigned long wifiReconnectIntervalMs = 10000;
const unsigned long otaGracePeriodMs = 15000;
bool otaInProgress = false;
bool otaConfigured = false;
bool wifiWasConnected = false;
unsigned long lastWiFiReconnectAttempt = 0;
unsigned int lastOtaProgressPercent = 0;
RTC_DATA_ATTR uint32_t bootCount = 0;
esp_reset_reason_t bootResetReason = ESP_RST_UNKNOWN;
unsigned long lastStatusLog = 0;
const unsigned long STATUS_LOG_INTERVAL = 1000;
uint32_t cameraCaptureFailures = 0;
uint32_t httpRootRequests = 0;
uint32_t httpCameraRequests = 0;
bool lowMemoryActive = false;
unsigned long lowMemorySince = 0;
const unsigned long LOW_MEMORY_RESTART_DELAY_MS = 15000;

// --- Netcat Log Server Class ---
class NetcatLogServer : public Print {
public:
    NetcatLogServer(uint16_t port) : _server(port) {}

    void begin() {
        _server.begin();
    }

    void handle() {
        if (_server.hasClient()) {
            // If a client is already connected, stop it to accept the new one.
            if (_client && _client.connected()) {
                _client.stop();
            }
            _client = _server.accept();
            if (_client) {
                if (NETCAT_VERBOSE_LOGS) {
                    _client.println("--- ESP32 Flame Counter Connected ---");
                }
            }
        }
    }

    virtual size_t write(uint8_t c) override {
        if (_client && _client.connected()) {
            return _client.write(c);
        }
        return 0;
    }

    virtual size_t write(const uint8_t *buffer, size_t size) override {
        if (_client && _client.connected()) {
            return _client.write(buffer, size);
        }
        return 0;
    }
    using Print::write;

    bool connected() {
        return _client && _client.connected();
    }

private:
    WiFiServer _server;
    WiFiClient _client;
};

NetcatLogServer ncLog(logPort);
// -------------------------------

// put function declarations here:
bool connectToWiFi();
void setupOTA();
void serviceBackgroundTasks();
void ensureWiFiConnection();
const char *otaErrorToString(ota_error_t error);
void fireDetected();
void detect_flame(ei_impulse_result_t result);
int get_camera_data(size_t offset, size_t length, float *out_ptr);
void triggerEmergencyShriek();
String captureCameraImage();
String generateHTML();
String base64_encode(const uint8_t *data, size_t length);
void setupWebServer();
void logMessage(const char *fmt, ...);
void logMemorySnapshot(const char *tag);
void logPeriodicStatus();
void sendFireAlertLog();
void flushPendingFireAlertLog();
const char *resetReasonToString(esp_reset_reason_t reason);
void updateFireAlertTimeout();
void setAlarmRelay(bool active, const char *reason);

// web serveur
AsyncWebServer server(80);
String cameraHTML = "";
String thermalHTML = "";
unsigned long lastImageCapture = 0;
const unsigned long IMAGE_CAPTURE_INTERVAL = 1000; // 1 seconde
String currentImage = "";

void logMessage(const char *fmt, ...) {
  if (!NETCAT_VERBOSE_LOGS) {
    return;
  }

  char buffer[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buffer, sizeof(buffer), fmt, args);
  va_end(args);

  ncLog.println(buffer);
}

void logMemorySnapshot(const char *tag) {
  logMessage(
    "[%s] heap=%u internal=%u psram=%u largest_internal=%u largest_psram=%u image_len=%u",
    tag,
    (unsigned int)ESP.getFreeHeap(),
    (unsigned int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
    (unsigned int)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
    (unsigned int)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
    (unsigned int)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM),
    (unsigned int)currentImage.length()
  );
}

void sendFireAlertLog() {
  ncLog.println("!! FEU DETECTE !!");
  ncLog.println("alerte_feu");
  ncLog.println("!! ARRET D'URGENCE DECLENCHE !!");
}

void flushPendingFireAlertLog() {
  if (!fireAlertLogPending || !ncLog.connected()) {
    return;
  }

  sendFireAlertLog();
  fireAlertLogPending = false;
}

void setAlarmRelay(bool active, const char *reason) {
  const bool forcedActive = FORCE_RELAY_OPTO_HIGH_FOR_DEBUG || active;
  const uint8_t requestedLevel = forcedActive ? RELAY_ALARM_ACTIVE_LEVEL : RELAY_ALARM_INACTIVE_LEVEL;
  pinMode(RELAY_OPTO, OUTPUT);
  digitalWrite(RELAY_OPTO, requestedLevel);

  logMessage(
    "relay %s reason=%s forced=%d pin_gpio=%u requested_level=%s readback=%d",
    forcedActive ? "ON" : "OFF",
    reason,
    FORCE_RELAY_OPTO_HIGH_FOR_DEBUG ? 1 : 0,
    (unsigned int)RELAY_OPTO,
    requestedLevel == HIGH ? "HIGH" : "LOW",
    digitalRead(RELAY_OPTO)
  );
}

const char *resetReasonToString(esp_reset_reason_t reason) {
  switch (reason) {
    case ESP_RST_POWERON: return "poweron";
    case ESP_RST_EXT: return "external";
    case ESP_RST_SW: return "software";
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_INT_WDT: return "int_wdt";
    case ESP_RST_TASK_WDT: return "task_wdt";
    case ESP_RST_WDT: return "other_wdt";
    case ESP_RST_DEEPSLEEP: return "deepsleep";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_SDIO: return "sdio";
    default: return "unknown";
  }
}

void logPeriodicStatus() {
  if (!NETCAT_VERBOSE_LOGS) {
    return;
  }

  if (millis() - lastStatusLog < STATUS_LOG_INTERVAL) {
    return;
  }

  lastStatusLog = millis();
  ncLog.printf(
    "flames=%u detected=%d window=%d/6 best=%.2f x=%d y=%d range_x=%d..%d range_y=%d..%d\n",
    (unsigned int)lastFlameBoxCount,
    flame_detected ? 1 : 0,
    flame_count,
    lastFlameBestScore,
    lastFlameBestX,
    lastFlameBestY,
    lastFlameMinX,
    lastFlameMaxX,
    lastFlameMinY,
    lastFlameMaxY
  );
}

// Fonction pour capturer et convertir une image
String captureCameraImage() {
  // Si une image récente existe, la réutiliser
  if (millis() - lastImageCapture < IMAGE_CAPTURE_INTERVAL && !currentImage.isEmpty()) {
    logMessage(
      "captureCameraImage: using cache age=%lu ms size=%u",
      (unsigned long)(millis() - lastImageCapture),
      (unsigned int)currentImage.length()
    );
    return currentImage;
  }

  if (cameraMutex == nullptr) {
    logMessage("captureCameraImage: camera mutex not initialized");
    return currentImage;
  }

  if (xSemaphoreTake(cameraMutex, pdMS_TO_TICKS(500)) != pdTRUE) {
    logMessage("captureCameraImage: camera busy");
    return currentImage;
  }

  logMemorySnapshot("capture-start");
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    xSemaphoreGive(cameraMutex);
    cameraCaptureFailures++;
    logMessage("captureCameraImage: esp_camera_fb_get failed failures=%lu", (unsigned long)cameraCaptureFailures);
    logMemorySnapshot("capture-failed");
    return currentImage; // Retourner l'ancienne image si la capture échoue
  }

  logMessage(
    "captureCameraImage: frame ok len=%u width=%u height=%u format=%d",
    (unsigned int)fb->len,
    (unsigned int)fb->width,
    (unsigned int)fb->height,
    (int)fb->format
  );

  // Convertir en base64
  const size_t base64Length = ((fb->len + 2) / 3) * 4;
  String imageBase64;
  if (!imageBase64.reserve(base64Length + 32)) {
    cameraCaptureFailures++;
    logMessage("captureCameraImage: reserve failed requested=%u", (unsigned int)(base64Length + 32));
    esp_camera_fb_return(fb);
    xSemaphoreGive(cameraMutex);
    logMemorySnapshot("capture-reserve-failed");
    return currentImage;
  }

  imageBase64 = "data:image/jpeg;base64,";
  imageBase64 += base64_encode(fb->buf, fb->len);
  esp_camera_fb_return(fb);
  xSemaphoreGive(cameraMutex);

  // Mettre à jour l'image actuelle et le timestamp
  currentImage = imageBase64;
  lastImageCapture = millis();
  logMessage("captureCameraImage: encoded image_len=%u", (unsigned int)currentImage.length());
  logMemorySnapshot("capture-done");

  return imageBase64;
}


// Fonction pour générer la page HTML
String generateHTML() {
  String html;

  html.reserve(8192);
  html += R"===(<!DOCTYPE html>
<html>
<head>
  <meta charset="utf-8">
  <title>ESP32 Camera Monitor</title>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <style>
    body { font-family: Arial, sans-serif; margin: 0; padding: 20px; background-color: #f0f0f0; }
    .container { display: flex; flex-wrap: wrap; gap: 20px; }
    .camera { flex: 1; min-width: 300px; background: white; padding: 10px; border-radius: 5px; }
    .thermal { flex: 1; min-width: 300px; background: white; padding: 10px; border-radius: 5px; }
    .debug { flex: 1; min-width: 300px; background: #fff3cd; padding: 10px; border-radius: 5px; }
    img { display: block; width: 100%; height: auto; background: #ddd; }
    .temp { font-size: 24px; color: #d32f2f; font-weight: bold; }
    .status { font-size: 14px; color: #666; margin-top: 5px; }
    button { padding: 10px 15px; margin: 5px; cursor: pointer; font-size: 14px; border-radius: 4px; border: 1px solid #ddd; background: #007bff; color: white; }
    button:hover { background: #0056b3; }
    button.stop { background: #dc3545; }
    button.stop:hover { background: #c82333; }
    #thermalLogData { font-size: 12px; font-family: monospace; max-height: 300px; overflow-y: auto; background: #f9f9f9; padding: 10px; border-radius: 4px; margin-top: 10px; }
    .log-entry { margin: 2px 0; padding: 2px; }
  </style>
</head>
<body>
  <div class="container">
    <div class="camera">
      <h2>Camera Image</h2>
      <img id="camera-image" alt="Camera Image">
      <div id="camera-status" class="status">Chargement image...</div>
    </div>
    <div class="thermal">
      <h2>Thermal Data</h2>
      <div id="thermal-temp" class="temp">Temperature: )===";
  html += getThermalData();
  html += R"===( °C</div>
      <div id="thermal-status" class="status">)===";
  html += getThermalStatus();
  html += R"===(</div>
    </div>
    <div class="debug">
      <h2>Debug: Thermal Logging</h2>
      <p>Mesures disponibles via le terminal ou Telnet. La page web ne lance plus de contrôles ou d’actualisations automatiques.</p>
    </div>
  </div>
</body>
</html>
)===";
  return html;
}

// Encodage base64 pour convertir les données de la caméra en chaîne de caractères pour l'affichage web
String base64_encode(const uint8_t *data, size_t length) {
  const char *base64_chars =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZ"
    "abcdefghijklmnopqrstuvwxyz"
    "0123456789+/";

  String ret;
  ret.reserve(length * 2);

  for (size_t i = 0; i < length; i += 3) {
    uint32_t octet_a = i < length ? data[i] : 0;
    uint32_t octet_b = i+1 < length ? data[i+1] : 0;
    uint32_t octet_c = i+2 < length ? data[i+2] : 0;

    uint32_t triple = (octet_a << 0x10) + (octet_b << 0x08) + octet_c;

    ret += base64_chars[(triple >> 18) & 0x3F];
    ret += base64_chars[(triple >> 12) & 0x3F];
    ret += i+1 < length ? base64_chars[(triple >> 6) & 0x3F] : '=';
    ret += i+2 < length ? base64_chars[(triple >> 0) & 0x3F] : '=';
  }
  return ret;
}

  // Check if logging duration has expired
  if (millis() - thermalLoggingStartTime > THERMAL_LOGGING_DURATION) {
    thermalLoggingActive = false;
    logMessage("Thermal logging stopped (duration expired)");
    return;
  }

  // Sample at regular intervals
  if (millis() - lastThermalSampleTime < THERMAL_SAMPLE_INTERVAL) {
    return;
  }
  lastThermalSampleTime = millis();

  if (thermalLogIndex < THERMAL_LOG_SIZE) {
    thermalLog[thermalLogIndex].timestamp = millis() - thermalLoggingStartTime;
    thermalLog[thermalLogIndex].maxTemp = maxTemp;
    thermalLog[thermalLogIndex].minTemp = minTemp;
    thermalLog[thermalLogIndex].avgTemp = avgTemp;
    thermalLogIndex++;
  }



  // Sample at regular intervals
  if (millis() - lastThermalSampleTime < THERMAL_SAMPLE_INTERVAL) {
    return;
  }
  lastThermalSampleTime = millis();

  // Get fresh thermal data
  if (!thermalSensorReady) {
    logMessage("forceThermalSampling: sensor not ready");
    return;
  }

  if (mlx.getFrame(frame) != 0) {
    logMessage("forceThermalSampling: getFrame failed");
    return; // Skip this sample if sensor fails
  }

  float maxTemp = -100.0f;
  float minTemp = 100.0f;
  float sumTemp = 0.0f;
  
  for (int i = 0; i < 768; i++) {
    if (frame[i] > maxTemp) {
      maxTemp = frame[i];
    }
    if (frame[i] < minTemp) {
      minTemp = frame[i];
    }
    sumTemp += frame[i];
  }
  
  float avgTemp = sumTemp / 768.0f;
  recordThermalReading(maxTemp, minTemp, avgTemp);
  
  if (thermalLogIndex % 5 == 0) { // Log every 5 samples to avoid spam
    logMessage("forceThermalSampling: recorded sample %d, max=%.1f°C", thermalLogIndex, maxTemp);
  }


// Fonction pour configurer le serveur web
void setupWebServer() {
  // Route pour la page principale
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
    httpRootRequests++;
    logMessage("HTTP GET / count=%lu", (unsigned long)httpRootRequests);
    request->send(200, "text/html; charset=utf-8", generateHTML());
  });

  // Route pour l'image de la caméra
  server.on("/camera", HTTP_GET, [](AsyncWebServerRequest *request){
    httpCameraRequests++;
    logMessage("HTTP GET /camera count=%lu", (unsigned long)httpCameraRequests);
    String image = captureCameraImage();
    if (image.length() > 0) {
      request->send(200, "text/plain", image);
    } else {
      request->send(500, "text/plain", "Failed to capture image");
    }
  });

  // Route pour démarrer l'enregistrement thermique
  server.on("/thermal/start", HTTP_GET, [](AsyncWebServerRequest *request){
    thermalLoggingActive = true;
    thermalLoggingStartTime = millis();
    lastThermalSampleTime = millis();
    thermalLogIndex = 0;
    logMessage("Thermal logging started");
    request->send(200, "text/plain", "Thermal logging started");
  });

  // Route pour arrêter l'enregistrement thermique
  server.on("/thermal/stop", HTTP_GET, [](AsyncWebServerRequest *request){
    thermalLoggingActive = false;
    logMessage("Thermal logging stopped manually, recorded %d samples", thermalLogIndex);
    request->send(200, "text/plain", "Thermal logging stopped");
  });

  // Route pour obtenir les données thermiques enregistrées
  server.on("/thermal/log", HTTP_GET, [](AsyncWebServerRequest *request){
    String json = getThermalLogJSON();
    request->send(200, "application/json", json);
  });

  // Route pour obtenir le statut de l'enregistrement
  server.on("/thermal/status", HTTP_GET, [](AsyncWebServerRequest *request){
    String status = "{\"logging\":" + String(thermalLoggingActive ? "true" : "false") + 
                    ",\"samples\":" + String(thermalLogIndex) + "}";
    request->send(200, "application/json", status);
  });

  // Route pour les données thermiques
  server.on("/thermal", HTTP_GET, [](AsyncWebServerRequest *request){
    String temp = getThermalData();
    request->send(200, "text/plain", temp);
  });

  // Démarrer le serveur
  server.begin();
  logMessage("HTTP server started");
}


void setup() {
  // put your setup code here, to run once:

  Serial.begin(115200);
  Serial.setDebugOutput(true);
  Serial.println();
  delay(200);

  bootCount++;
  bootResetReason = esp_reset_reason();
  logMessage("BOOT #%lu reset=%s (%d)", (unsigned long)bootCount, resetReasonToString(bootResetReason), (int)bootResetReason);
  logMessage("PSRAM found=%d size=%u", psramFound() ? 1 : 0, (unsigned int)ESP.getPsramSize());
  logMemorySnapshot("boot");

  //LEDs et Optocoupleur 
  pinMode(RED_LED, OUTPUT);
  pinMode(BLUE_LED, OUTPUT);
  pinMode(GREEN_LED, OUTPUT);
  pinMode(RELAY_OPTO, OUTPUT);

  digitalWrite(RED_LED, LOW);
  digitalWrite(BLUE_LED, LOW);
  digitalWrite(GREEN_LED, HIGH);
  setAlarmRelay(false, "boot");

  // OV2640
 
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.frame_size = FRAMESIZE_QVGA;
  config.pixel_format = PIXFORMAT_JPEG; // Use JPEG for quality and easy conversion
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.jpeg_quality = 16;
  config.fb_count = 1;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    logMessage("Camera init failed with error 0x%x", err);
    return;
  }
  logMessage("Camera init OK");
  logMessage("Camera config width=%u height=%u jpeg_quality=%d fb_count=%d", CAMERA_FRAME_WIDTH, CAMERA_FRAME_HEIGHT, config.jpeg_quality, config.fb_count);

  // Setup du buffer pour envoyer les données de la caméra à l'IA
//   capture_buf = (uint8_t*)ps_malloc(EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT * 3);
//   snapshot_buf = (uint8_t*)ps_malloc(EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT * 3);

  // Utilise heap_caps_malloc pour un contrôle total sur l'alignement
  capture_buf = (uint8_t*)heap_caps_malloc(CAMERA_FRAME_WIDTH * CAMERA_FRAME_HEIGHT * 3, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  snapshot_buf = (uint8_t*)heap_caps_malloc(EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT * 3, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

  if (capture_buf == NULL || snapshot_buf == NULL) {
    logMessage("Failed to allocate camera buffers in PSRAM!");
    setAlarmRelay(true, "camera-buffer-allocation-failed");
    digitalWrite(RED_LED, HIGH);
    digitalWrite(GREEN_LED, LOW);
    while (1) {
      delay(1000);
    }
  }

  cameraMutex = xSemaphoreCreateMutex();
  if (cameraMutex == nullptr) {
    logMessage("Failed to create camera mutex");
    while (1) {
      delay(1000);
    }
  }

  // PIM366
  initThermalSensor(SDA_PIN, SCL_PIN);

  // WIFI
  connectToWiFi();
  if (WiFi.status() == WL_CONNECTED) {
    setupOTA();
    // No web server: only Telnet logging is enabled.
  }

  // Start Netcat Server
  ncLog.begin();
  if (WiFi.status() == WL_CONNECTED) {
    String ip = WiFi.localIP().toString();
    logMessage("Netcat log server listening on %s:%u", ip.c_str(), logPort);
  }
}

void checkMemory() {
    size_t freeSPIRAM = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    size_t freeInternal = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);

    Serial.print("Mémoire libre: SPIRAM=");
    Serial.print(freeSPIRAM);
    Serial.print("B, Internal=");
    Serial.print(freeInternal);
    Serial.println("B");

    if (freeSPIRAM < 100000 && !memoryLowWarning) {
        memoryLowWarning = true;
        Serial.println("!! AVERTISSEMENT: Mémoire faible !!");
        if (NETCAT_VERBOSE_LOGS) {
            ncLog.println("!! AVERTISSEMENT: Mémoire faible !!");
        }
    }
    else if (freeSPIRAM > 150000 && memoryLowWarning) {
        memoryLowWarning = false;
        Serial.println("Mémoire revenue à un niveau normal");
    }

    logMemorySnapshot("checkMemory");
}

void loop() {
  const size_t freeSPIRAM = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
  updateFireAlertTimeout();

  if (freeSPIRAM < 200000) {
      if (!lowMemoryActive) {
          lowMemoryActive = true;
          lowMemorySince = millis();
          logMessage("LOW MEMORY detected, entering protection mode");
          logMemorySnapshot("low-memory-enter");
      }

      if (!currentImage.isEmpty()) {
          currentImage = "";
          logMessage("LOW MEMORY: cleared cached image");
      }

      if (millis() - lowMemorySince > LOW_MEMORY_RESTART_DELAY_MS) {
          logMessage("LOW MEMORY persisted for %lu ms, restarting", (unsigned long)(millis() - lowMemorySince));
          logMemorySnapshot("low-memory-restart");
          delay(100);
          ESP.restart();
      }

      serviceBackgroundTasks();
      delay(250);
      return;
  } else if (lowMemoryActive) {
      lowMemoryActive = false;
      logMessage("LOW MEMORY recovered");
      logMemorySnapshot("low-memory-recovered");
  }

  serviceBackgroundTasks();
  logPeriodicStatus();

  if (otaInProgress) {
    delay(10);
    return;
  }

  // Leave a short OTA window after boot before starting the heavy camera/AI work.
  if (millis() < otaGracePeriodMs) {
    delay(10);
    return;
  }

  if (millis() - lastMemoryCheck > MEMORY_CHECK_INTERVAL) {
      checkMemory();
      lastMemoryCheck = millis();
  }

  current_max_temp = maxTemperature();

  if (!fireAlertActive) {
      digitalWrite(RED_LED, LOW);
      digitalWrite(BLUE_LED, LOW);
      digitalWrite(GREEN_LED, HIGH);
  }

  // 1. Capture camera frame
  if (cameraMutex == nullptr) {
      logMessage("loop capture aborted: camera mutex not initialized");
      return;
  }

  if (xSemaphoreTake(cameraMutex, pdMS_TO_TICKS(500)) != pdTRUE) {
      logMessage("loop capture skipped: camera busy");
      return;
  }

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
      xSemaphoreGive(cameraMutex);
      cameraCaptureFailures++;
      logMessage("loop capture failed failures=%lu", (unsigned long)cameraCaptureFailures);
      logMemorySnapshot("loop-capture-failed");
      // Essayer de réinitialiser la caméra
      esp_camera_deinit();
      if (esp_camera_init(&config) != ESP_OK) {
          logMessage("Failed to reinitialize camera");
      }
      return;
  }

  const uint32_t frameWidth = fb->width;
  const uint32_t frameHeight = fb->height;

  // 2. Convert JPEG to RGB888 and resize
  // convert to RGB888
  bool converted = fmt2rgb888(fb->buf, fb->len, PIXFORMAT_JPEG, capture_buf);
  esp_camera_fb_return(fb); // return frame buffer
  xSemaphoreGive(cameraMutex);
  if (!converted) {
      logMessage("JPEG to RGB888 conversion failed");
      logMemorySnapshot("jpeg-convert-failed");
      return;
  }

  serviceBackgroundTasks();
  if (otaInProgress) {
    return;
  }

  // resize to model input size
  ei::image::processing::crop_and_interpolate_rgb888(
      capture_buf,
      frameWidth,
      frameHeight,
      snapshot_buf,
      EI_CLASSIFIER_INPUT_WIDTH,
      EI_CLASSIFIER_INPUT_HEIGHT);

  serviceBackgroundTasks();
  if (otaInProgress) {
    return;
  }

  // 3. Envoyer les données à l'IA
  ei::signal_t signal;
  signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
  signal.get_data = &get_camera_data;

  // 4. Run AI Inference on OV2640
  ei_impulse_result_t result = { 0 };

  EI_IMPULSE_ERROR err = run_classifier(&signal, &result, false);
  if (err != EI_IMPULSE_OK) {
      flame_detected = false;
      Serial.printf("run_classifier failed (%d)\n", err);
      return;
  }

  detect_flame(result);
  serviceBackgroundTasks();
  if (otaInProgress) {
    return;
  }

  // 5. If flame is detected count the number of times it is detected 
  flame_detections[frame_count] = flame_detected;
  frame_count = (frame_count + 1) % 6;

  flame_count = 0;
  for(int i=0; i<6; i++) {
    if (flame_detections[i]) { flame_count++; }
  }

  // Check if safety mechanism should be acitvated
  if (flame_count >= 2 && !isnan(current_max_temp) && current_max_temp > temp_threshold) { 
      flame_count = 0;
      fireDetected(); // Trigger alarm if 2 out of the last 6 frames detected a flame and the temperature recorded exceeds the threshold.
  } 

//   triggerEmergencyShriek();

}

// put function definitions here:

bool connectToWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setHostname(otaHostname);
  WiFi.setSleep(false);

  if (!WiFi.config(local_IP, gateway, subnet)) {
    Serial.println("STA failed to configure static IP, falling back to DHCP");
  }

  WiFi.begin(ssid, password);

  Serial.print("WiFi connecting");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < wifiConnectTimeoutMs) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("");
  if (WiFi.status() == WL_CONNECTED) {
    wifiWasConnected = true;
    Serial.println("WiFi connected");
    Serial.print("Hostname: ");
    Serial.println(otaHostname);
    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());
    return true;
  }

  wifiWasConnected = false;
  Serial.println("WiFi connection timeout");
  return false;
}

void setupOTA() {
  if (!otaConfigured) {
    ArduinoOTA.setHostname(otaHostname);
    ArduinoOTA.setPort(otaPort);
    ArduinoOTA.setPassword(otaPassword);
    ArduinoOTA.setMdnsEnabled(true);

    ArduinoOTA
      .onStart([]() {
        otaInProgress = true;
        lastOtaProgressPercent = 0;
        Serial.println("OTA update started");
        if (NETCAT_VERBOSE_LOGS) {
          ncLog.println("OTA update started");
        }
      })
      .onEnd([]() {
        Serial.println("\nOTA update complete");
        if (NETCAT_VERBOSE_LOGS) {
          ncLog.println("OTA update complete");
        }
        otaInProgress = false;
      })
      .onProgress([](unsigned int progress, unsigned int total) {
        const unsigned int percent = (progress * 100U) / total;
        if (percent != lastOtaProgressPercent && percent % 10U == 0U) {
          Serial.printf("OTA progress: %u%%\n", percent);
          lastOtaProgressPercent = percent;
        }
      })
      .onError([](ota_error_t error) {
        otaInProgress = false;
        Serial.printf("OTA error[%u]: %s\n", error, otaErrorToString(error));
        if (NETCAT_VERBOSE_LOGS) {
          ncLog.printf("OTA error[%u]: %s\n", error, otaErrorToString(error));
        }
      });

    otaConfigured = true;
  }

  ArduinoOTA.begin();
  String ip = WiFi.localIP().toString();
  Serial.printf("OTA ready on %s:%u (%s)\n", otaHostname, otaPort, ip.c_str());
}

void serviceBackgroundTasks() {
  ncLog.handle();
  flushPendingFireAlertLog();
  ensureWiFiConnection();
  if (WiFi.status() == WL_CONNECTED) {
    ArduinoOTA.handle();
  }
  delay(0);
}

void ensureWiFiConnection() {
    const wl_status_t status = WiFi.status();
    if (status == WL_CONNECTED) {
        if (!wifiWasConnected) {
            wifiWasConnected = true;
            wifiReconnectAttempts = 0;
            Serial.println("WiFi reconnected");
            Serial.print("IP address: ");
            Serial.println(WiFi.localIP());
            setupOTA();
        }
        return;
    }

    if (wifiWasConnected) {
        wifiWasConnected = false;
        Serial.println("WiFi connection lost");
    }

    const unsigned long now = millis();
    if (now - lastWiFiReconnectAttempt < wifiReconnectDelay) {
        return;
    }

    lastWiFiReconnectAttempt = now;
    Serial.println("Retrying WiFi connection...");

    if (wifiReconnectAttempts >= MAX_WIFI_RECONNECT_ATTEMPTS) {
        Serial.println("Max WiFi reconnect attempts reached, waiting longer...");
        wifiReconnectDelay = min(wifiReconnectDelay * 2, 60000UL); // Double le délai, max 60s
    }

    WiFi.disconnect();
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(otaHostname);
    WiFi.setSleep(false);
    if (!WiFi.config(local_IP, gateway, subnet)) {
        Serial.println("STA failed to configure static IP, falling back to DHCP");
    }
    WiFi.begin(ssid, password);
    wifiReconnectAttempts++;
}

const char *otaErrorToString(ota_error_t error) {
  switch (error) {
    case OTA_AUTH_ERROR:
      return "authentication failed";
    case OTA_BEGIN_ERROR:
      return "begin failed";
    case OTA_CONNECT_ERROR:
      return "connect failed";
    case OTA_RECEIVE_ERROR:
      return "receive failed";
    case OTA_END_ERROR:
      return "end failed";
    default:
      return "unknown error";
  }
}

// Handler détection de feu

void fireDetected() {
    if (!fireAlertActive) {
        fireAlertActive = true;
        fireAlertStartTime = millis();
        fireStartTime = fireAlertStartTime;
        lastAlertTime = 0;

        // Activer la sirène via relais
        setAlarmRelay(true, "fire-detected");
        digitalWrite(RED_LED, HIGH);
        digitalWrite(GREEN_LED, LOW);

        Serial.println("!! FEU DETECTE !!");
        Serial.println("!! ARRET D'URGENCE DECLENCHE !!");
        fireAlertLogPending = true;
        flushPendingFireAlertLog();
    }

    // Envoyer notification Pushover
    triggerEmergencyShriek();
}

void updateFireAlertTimeout() {
    if (!fireAlertActive) {
        return;
    }

    if (millis() - fireAlertStartTime > FIRE_ALERT_DURATION) {
        fireAlertActive = false;
        setAlarmRelay(false, "fire-alert-timeout");
        digitalWrite(RED_LED, LOW);
        digitalWrite(GREEN_LED, HIGH);
        Serial.println("Alerte terminée (durée maximale atteinte)");
        if (NETCAT_VERBOSE_LOGS) {
            ncLog.println("Alerte terminée (durée maximale atteinte)");
        }
    }
}

// Setup Caméra et IA

int get_camera_data(size_t offset, size_t length, float *out_ptr) {
    // We point to the snapshot_buf where the resized image lives
    size_t pixel_ix = offset * 3; 
    size_t pixels_left = length;
    size_t out_ptr_ix = 0;

    while (pixels_left != 0) {
        // fmt2rgb888 can return BGR byte order on ESP32 camera JPEG frames.
        // Edge Impulse expects packed RGB values.
        out_ptr[out_ptr_ix] = (snapshot_buf[pixel_ix + 2] << 16) |
                              (snapshot_buf[pixel_ix + 1] << 8) | snapshot_buf[pixel_ix + 0];

        out_ptr_ix++;
        pixel_ix += 3;
        pixels_left--;
    }
    return 0;
}

void detect_flame(ei_impulse_result_t result) {
  flame_detected = false;
  lastFlameBoxCount = 0;
  lastFlameBestScore = 0.0f;
  lastFlameBestX = -1;
  lastFlameBestY = -1;
  lastFlameMinX = -1;
  lastFlameMaxX = -1;
  lastFlameMinY = -1;
  lastFlameMaxY = -1;

  for (size_t ix = 0; ix < result.bounding_boxes_count; ix++) {
    auto bb = result.bounding_boxes[ix];

    if (bb.value >= SCORE_THRESHOLD) { 
        const int boxX = (int)bb.x;
        const int boxY = (int)bb.y;
        flame_detected = true;
        if (lastFlameBoxCount == 0) {
            lastFlameMinX = boxX;
            lastFlameMaxX = boxX;
            lastFlameMinY = boxY;
            lastFlameMaxY = boxY;
        } else {
            lastFlameMinX = min(lastFlameMinX, boxX);
            lastFlameMaxX = max(lastFlameMaxX, boxX);
            lastFlameMinY = min(lastFlameMinY, boxY);
            lastFlameMaxY = max(lastFlameMaxY, boxY);
        }
        lastFlameBoxCount++;
        if (bb.value > lastFlameBestScore) {
            lastFlameBestScore = bb.value;
            lastFlameBestX = boxX;
            lastFlameBestY = boxY;
        }
    }
  }
}

// Alarme en cas de feu

void triggerEmergencyShriek() {
    unsigned long now = millis();
    
    // Check if we are within the 20-minute window and it's time for a new shriek
    if (now - lastAlertTime >= alertInterval && now - fireStartTime <= maxAlertDuration) {
        if (WiFi.status() != WL_CONNECTED) {
            Serial.println("WiFi disconnected, skipping emergency shriek.");
            return;
        }

        HTTPClient http;
        http.begin("https://api.pushover.net/1/messages.json");
        http.addHeader("Content-Type", "application/x-www-form-urlencoded");

        // priority=2: Bypasses silent/DND
        // sound=siren: The specific fire alarm sound
        String httpRequestData = "token=" + String(apiToken) + 
                                 "&user=" + String(groupKey) + 
                                 "&message=!!! FEU DETECTÉ !!! Vérifier la Machine Laser." +
                                 "&priority=2&retry=30&expire=1200&sound=siren";

        int httpResponseCode = http.POST(httpRequestData);
        
        if (httpResponseCode > 0) {
            lastAlertTime = now;
            Serial.println("Emergency shriek sent to group.");
        }
        http.end();
    }
}

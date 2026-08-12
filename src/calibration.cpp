#include "calibration.h"

// Global thermal sensor objects and states definition
Adafruit_MLX90640 mlx;
float frame[768]; 
float lastThermalTemperature = NAN;
bool thermalSensorReady = false;
uint32_t thermalReadFailures = 0;
String thermalStatus = "initialisation";
String i2cDevices = "scan pending";

// Thermal logging variables
ThermalReading thermalLog[THERMAL_LOG_SIZE];
int thermalLogIndex = 0;
bool thermalLoggingActive = false;
unsigned long thermalLoggingStartTime = 0;
const unsigned long THERMAL_LOGGING_DURATION = 3000; // 3 seconds
unsigned long lastThermalSampleTime = 0;
const unsigned long THERMAL_SAMPLE_INTERVAL = 100;   // 100ms interval

// External logger helper declaration
extern void logMessage(const char *fmt, ...);

String scanI2CDevices(TwoWire &wire) {
  String devices;
  for (uint8_t addr = 1; addr < 127; addr++) {
    wire.beginTransmission(addr);
    const uint8_t error = wire.endTransmission();
    if (error == 0) {
      if (!devices.isEmpty()) {
        devices += ", ";
      }
      char buf[8];
      snprintf(buf, sizeof(buf), "0x%02X", addr);
      devices += buf;
    }
  }
  return devices.isEmpty() ? "none" : devices;
}

bool initThermalSensor(uint8_t sdaPin, uint8_t sclPin) {
  Wire.begin(sdaPin, sclPin);
  Wire.setClock(400000);
  i2cDevices = scanI2CDevices(Wire);
  logMessage("I2C scan: %s", i2cDevices.c_str());

  thermalSensorReady = mlx.begin(MLX90640_I2CADDR_DEFAULT, &Wire);
  if (!thermalSensorReady) {
    thermalStatus = "MLX90640 non detecte";
    logMessage("MLX90640 not found!");
    return false;
  }

  mlx.setMode(MLX90640_CHESS);
  mlx.setResolution(MLX90640_ADC_18BIT);
  mlx.setRefreshRate(MLX90640_8_HZ);
  thermalStatus = "MLX90640 initialise";
  logMessage("MLX90640 init OK");
  return true;
}

float maxTemperature() {
  if (!thermalSensorReady) {
    thermalStatus = "MLX90640 absent";
    return NAN;
  }

  if (mlx.getFrame(frame) != 0) {
    thermalReadFailures++;
    thermalStatus = "lecture MLX90640 en echec";
    if (thermalReadFailures == 1 || thermalReadFailures % 10 == 0) {
      logMessage("MLX90640 getFrame failed count=%lu", (unsigned long)thermalReadFailures);
    }
    return lastThermalTemperature;
  }

  thermalReadFailures = 0;
  const bool firstValidFrame = isnan(lastThermalTemperature);
  thermalStatus = "lecture thermique OK";

  float maxTemp = -100.0f;
  float minTemp = 100.0f;
  float sumTemp = 0.0f;
  
  for (int i = 0; i < 768; i++) {
    if (frame[i] > maxTemp) maxTemp = frame[i];
    if (frame[i] < minTemp) minTemp = frame[i];
    sumTemp += frame[i];
  }
  
  float avgTemp = sumTemp / 768.0f;
  lastThermalTemperature = maxTemp;

  logMessage("thermal read: max=%.1f min=%.1f avg=%.1f", maxTemp, minTemp, avgTemp);

  if (thermalLoggingActive) {
    recordThermalReading(maxTemp, minTemp, avgTemp);
  }
  
  if (firstValidFrame) {
    logMessage("MLX90640 first valid frame max=%.1f C", maxTemp);
  }
  return maxTemp;
}

void recordThermalReading(float maxTemp, float minTemp, float avgTemp) {
  if (!thermalLoggingActive) return;

  if (millis() - thermalLoggingStartTime > THERMAL_LOGGING_DURATION) {
    thermalLoggingActive = false;
    logMessage("Thermal logging stopped (duration expired)");
    return;
  }

  if (millis() - lastThermalSampleTime < THERMAL_SAMPLE_INTERVAL) return;
  lastThermalSampleTime = millis();

  if (thermalLogIndex < THERMAL_LOG_SIZE) {
    thermalLog[thermalLogIndex].timestamp = millis() - thermalLoggingStartTime;
    thermalLog[thermalLogIndex].maxTemp = maxTemp;
    thermalLog[thermalLogIndex].minTemp = minTemp;
    thermalLog[thermalLogIndex].avgTemp = avgTemp;
    thermalLogIndex++;
  }
}

String getThermalLogJSON() {
  String json = "[";
  for (int i = 0; i < thermalLogIndex; i++) {
    if (i > 0) json += ",";
    json += "{\"t\":" + String(thermalLog[i].timestamp) + 
            ",\"max\":" + String(thermalLog[i].maxTemp, 2) + 
            ",\"min\":" + String(thermalLog[i].minTemp, 2) + 
            ",\"avg\":" + String(thermalLog[i].avgTemp, 2) + "}";
  }
  json += "]";
  return json;
}

void forceThermalSampling() {
  if (!thermalLoggingActive) return;
  if (millis() - lastThermalSampleTime < THERMAL_SAMPLE_INTERVAL) return;
  
  lastThermalSampleTime = millis();

  if (!thermalSensorReady) {
    logMessage("forceThermalSampling: sensor not ready");
    return;
  }

  if (mlx.getFrame(frame) != 0) {
    logMessage("forceThermalSampling: getFrame failed");
    return;
  }

  float maxTemp = -100.0f, minTemp = 100.0f, sumTemp = 0.0f;
  for (int i = 0; i < 768; i++) {
    if (frame[i] > maxTemp) maxTemp = frame[i];
    if (frame[i] < minTemp) minTemp = frame[i];
    sumTemp += frame[i];
  }
  
  float avgTemp = sumTemp / 768.0f;
  recordThermalReading(maxTemp, minTemp, avgTemp);
}

String getThermalData() {
  if (!thermalSensorReady) return "N/A";
  if (isnan(lastThermalTemperature)) {
    const float temp = maxTemperature();
    if (!isnan(temp)) return String(temp, 1);
  }
  if (isnan(lastThermalTemperature)) return "N/A";
  return String(lastThermalTemperature, 1);
}

String getThermalStatus() {
  String status = thermalStatus;
  status += " | I2C: ";
  status += i2cDevices;
  status += " | read failures: ";
  status += String(thermalReadFailures);
  return status;
}
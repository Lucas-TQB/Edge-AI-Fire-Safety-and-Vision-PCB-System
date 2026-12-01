#include "calibration.h"

// Global thermal sensor objects and state
Adafruit_MLX90640 mlx;
float frame[THERMAL_PIXEL_COUNT];
float lastThermalTemperature = NAN;
bool thermalSensorReady = false;
uint32_t thermalReadFailures = 0;
String thermalStatus = "initializing";
String i2cDevices = "scan pending";

// Logger defined in main.cpp (streams to the Netcat client)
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
    thermalStatus = "MLX90640 not detected";
    logMessage("MLX90640 not found!");
    return false;
  }

  mlx.setMode(MLX90640_CHESS);
  mlx.setResolution(MLX90640_ADC_18BIT);
  mlx.setRefreshRate(MLX90640_8_HZ);
  thermalStatus = "MLX90640 initialized";
  logMessage("MLX90640 init OK");
  return true;
}

ThermalStats computeThermalStats(const float *pixels, size_t count) {
  ThermalStats stats = {-INFINITY, INFINITY, 0.0f};
  float sum = 0.0f;
  for (size_t i = 0; i < count; i++) {
    if (pixels[i] > stats.maxTemp) stats.maxTemp = pixels[i];
    if (pixels[i] < stats.minTemp) stats.minTemp = pixels[i];
    sum += pixels[i];
  }
  stats.avgTemp = count > 0 ? sum / (float)count : NAN;
  return stats;
}

float maxTemperature() {
  if (!thermalSensorReady) {
    thermalStatus = "MLX90640 absent";
    return NAN;
  }

  if (mlx.getFrame(frame) != 0) {
    thermalReadFailures++;
    thermalStatus = "MLX90640 read failed";
    if (thermalReadFailures == 1 || thermalReadFailures % 10 == 0) {
      logMessage("MLX90640 getFrame failed count=%lu", (unsigned long)thermalReadFailures);
    }
    return lastThermalTemperature;
  }

  thermalReadFailures = 0;
  const bool firstValidFrame = isnan(lastThermalTemperature);
  thermalStatus = "thermal read OK";

  const ThermalStats stats = computeThermalStats(frame, THERMAL_PIXEL_COUNT);
  lastThermalTemperature = stats.maxTemp;

  logMessage("thermal read: max=%.1f min=%.1f avg=%.1f", stats.maxTemp, stats.minTemp, stats.avgTemp);

  if (firstValidFrame) {
    logMessage("MLX90640 first valid frame max=%.1f C", stats.maxTemp);
  }
  return stats.maxTemp;
}

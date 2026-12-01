#ifndef CALIBRATION_H
#define CALIBRATION_H

#include <Arduino.h>
#include <Adafruit_MLX90640.h>

// MLX90640: 32 x 24 pixel array
#define THERMAL_PIXEL_COUNT 768

// Global MLX90640 instance and frame buffer
extern Adafruit_MLX90640 mlx;
extern float frame[THERMAL_PIXEL_COUNT];
extern float lastThermalTemperature;
extern bool thermalSensorReady;
extern uint32_t thermalReadFailures;
extern String thermalStatus;
extern String i2cDevices;

// Summary statistics of one thermal frame (degC)
struct ThermalStats {
  float maxTemp;
  float minTemp;
  float avgTemp;
};

// Function declarations
String scanI2CDevices(TwoWire &wire);
bool initThermalSensor(uint8_t sdaPin, uint8_t sclPin);
ThermalStats computeThermalStats(const float *pixels, size_t count);
float maxTemperature();

#endif // CALIBRATION_H

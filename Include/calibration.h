#ifndef CALIBRATION_H
#define CALIBRATION_H

#include <Arduino.h>
#include <Adafruit_MLX90640.h>

// Global MLX90640 instance & frame buffer declarations
extern Adafruit_MLX90640 mlx;
extern float frame[768];
extern float lastThermalTemperature;
extern bool thermalSensorReady;
extern uint32_t thermalReadFailures;
extern String thermalStatus;
extern String i2cDevices;

// Thermal Logging Structure
#define THERMAL_LOG_SIZE 100
struct ThermalReading {
  unsigned long timestamp;
  float maxTemp;
  float minTemp;
  float avgTemp;
};

extern ThermalReading thermalLog[THERMAL_LOG_SIZE];
extern int thermalLogIndex;
extern bool thermalLoggingActive;

// Function Declarations
String scanI2CDevices(TwoWire &wire);
bool initThermalSensor(uint8_t sdaPin, uint8_t sclPin);
float maxTemperature();
void recordThermalReading(float maxTemp, float minTemp, float avgTemp);
String getThermalLogJSON();
void forceThermalSampling();
String getThermalData();
String getThermalStatus();

#endif // CALIBRATION_H
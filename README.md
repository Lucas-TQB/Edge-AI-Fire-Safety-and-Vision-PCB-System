# Real-Time Laser Cutter Fire Prevention System 

An embedded safety and monitoring system designed to detect fire hazards inside industrial/lab laser cutter enclosures. The system uses dual vision modalities—optical vision via an Edge Impulse FOMO AI model linked to the Seeed Studio XIAO ESP32-S3 Sense camera module and thermal array sensing via an MLX90640—to trigger hardware emergency stops and push alerts before catastrophic fire damage occurs.

---

## Hardware Architecture

- **Microcontroller and Vision Module:** Seeed Studio XIAO ESP32-S3 Sense (Integrated OV2640 camera and PSRAM)
- **Thermal Infrared Sensor:** Pimoroni PIM366 MLX90640 Thermal Camera module ($32 \times 24$ array via I2C)
- **Actuation & Safety Interlock:** Optocoupler driving an industrial safety relay (`RF1V-4A2BLD1-D24`) connected to the laser machine's emergency stop circuit (`PREVENTA S11/S12`)
- **Status Indicators:** RGB LED array for real-time system state feedback
- **Custom PCB:** Designed in EAGLE with onboard 24V DC to 5V DC step-down regulator (`OKI-78SR-5/1.5-W36H-C`)

---

## Hardware & PCB Design

### Circuit Schematic
![Schematic](Docs/Fire_Prevention_System_Schematic.png)

### Board Layout
![PCB Layout](Docs/Fire_Prevention_System_PCB.png)

---

## Key Features

1. **Dual-Confirmation Detection Algorithm:**
   - **FOMO Edge AI Detection:** Runs on-device visual detection (`240x240` input frame) trained using Edge Impulse.
   - **Thermal Array Thresholding:** Evaluates maximum array temperatures against configured thresholds.
   - Safety mechanism triggers only when both visual flame cues ($2+$ detections in a $6$-frame moving window) and thermal thresholds are violated.

2. **Industrial Interlock & Safety Response:**
   - Instantly actuates an optocoupler-driven safety relay to cut laser machine power upon alarm.
   - Triggers Pushover API HTTP alerts (`priority=2` emergency siren mode) directly over Wi-Fi to the employees' phones.

3. **Remote Diagnostic & Monitoring:**
   - Built-in Netcat log server streaming real-time status diagnostics over TCP.
   - Async Web Server serving live camera base64 frames and thermal telemetry.
   - ArduinoOTA support for over-the-air firmware updates.
   - Onboard PSRAM heap monitoring with automated recovery against memory pressure.

---

## Software & Setup

### Prerequisites
- [PlatformIO](https://platformio.org/) or Arduino IDE configured for ESP32-S3.
- Required Libraries:
  - `Adafruit_MLX90640`
  - `AsyncTCP` & `ESPAsyncWebServer`
  - `ArduinoOTA`
  - `HTTPClient`

### PlatformIO Configuration (`platformio.ini`)

```ini
[env:seeed_xiao_esp32s3]
platform = espressif32
board = seeed_xiao_esp32s3
framework = arduino
monitor_speed = 115200
board_build.arduino.memory_type = qio_qspi
board_build.f_flash = 80000000L
board_build.psram_type = qio
build_flags = 
    -DBOARD_HAS_PSRAM
    -DCORE_DEBUG_LEVEL=1

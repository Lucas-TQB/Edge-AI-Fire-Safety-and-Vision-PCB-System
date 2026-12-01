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

1. **Dual-Confirmation Detection Algorithm (sensor fusion):**
   - **FOMO Edge AI Detection:** Runs on-device visual detection (`240x240` input frame) trained using Edge Impulse.
   - **Thermal Array Thresholding:** Evaluates the hottest MLX90640 pixel against a configured threshold.
   - The safety mechanism triggers only when both visual flame cues ($2+$ detections in a $6$-frame moving window) and the thermal threshold ($> 90\,^\circ\text{C}$) are violated. See [Design choice: why sensor fusion](#design-choice-why-sensor-fusion).

2. **Industrial Interlock & Safety Response:**
   - Instantly actuates an optocoupler-driven safety relay to cut laser machine power upon alarm.
   - Triggers Pushover API HTTP alerts (`priority=2` emergency siren mode) directly over Wi-Fi to the employees' phones.

3. **Remote Diagnostics & Robustness:**
   - Built-in Netcat log server streaming real-time status diagnostics over TCP.
   - ArduinoOTA support for over-the-air firmware updates, with a 15 s OTA grace window after boot before the camera/AI workload starts (so a bad build can always be re-flashed).
   - FreeRTOS mutex guarding access to the camera driver.
   - Camera re-initialisation after a failed frame capture.
   - Wi-Fi reconnection with backoff (after 5 failed attempts the retry delay doubles, capped at 60 s).
   - PSRAM heap monitoring: a low-memory protection mode that pauses inference and restarts the board automatically if memory pressure persists for more than 15 s.

---

## Design choice: why sensor fusion

A laser cutter is a hostile environment for a vision-only detector: the beam spot, reflections off the bed and bright cutting sparks all look like small flames on a single frame. A thermal-only detector has the opposite problem: the cutting point is legitimately hot during normal operation.

The firmware therefore requires **two independent pieces of evidence** before tripping the emergency stop (`loop()` in `src/main.cpp`):

1. **Temporal vote on the camera:** a flame must be detected in **at least 2 of the last 6 frames** (circular buffer). A one-frame glint can't trigger the alarm, but a real flame, which persists, is caught within a few frames.
2. **Thermal confirmation:** the hottest of the 768 MLX90640 pixels must exceed **90 °C**. Bright but cold sources (LED reflections, sparks seen by the camera) can't trigger the alarm on their own.

Requiring both cuts false alarms (each one stops a job and pages staff) without giving up responsiveness on a real fire.

A colour-order detail matters here as well: `fmt2rgb888()` returns pixels in BGR byte order on the ESP32 camera driver, while Edge Impulse expects packed `0xRRGGBB`. `get_camera_data()` swaps the channels. Without the swap, orange flames would reach the model as blue.

---

## Model and results

| | |
|---|---|
| Architecture | Edge Impulse **FOMO** (Faster Objects, More Objects), object detection |
| Classes | single class: `flame` |
| Input | 240 × 240 RGB |
| Output | 30 × 30 grid (1/8 of input resolution), one centroid per active cell |
| Quantization | **int8**-quantized, compiled with the EON compiler (`tflite_learn_882615_7_compiled.cpp`) |
| Confidence threshold | 0.35 |
| Dataset | My own photos taken inside the laser machine, plus public flame images |
| Result | **94% recall** on the held-out test set |

**What I did vs. what Edge Impulse provided**

- **My work:** data collection and labelling, training configuration, all firmware in `src/` and `Include/` (camera pipeline, BGR→RGB fix, sensor fusion, relay interlock, alerts, robustness features), and the PCB design in `Eagle/`.
- **Edge Impulse:** the FOMO architecture and the inference SDK.

### About `Lib/Fire_Detection_Inferencing`

This folder is the **exported Edge Impulse Arduino library**. It is generated code (model weights in `tflite-model/`, `model-parameters/model_metadata.h`, `model-parameters/model_variables.h`, and the `edge-impulse-sdk`). It is included only so the firmware builds. It is © Edge Impulse Inc. and covered by the Edge Impulse terms of service in its file headers, not by this repository's code. Everything outside `Lib/` is my own code.

---

## Software & Setup

### Prerequisites
- [PlatformIO](https://platformio.org/) or Arduino IDE configured for ESP32-S3.
- Required Libraries:
  - `Adafruit_MLX90640`
  - `ArduinoOTA` and `HTTPClient` (bundled with the ESP32 Arduino core)
  - The Edge Impulse library in `Lib/Fire_Detection_Inferencing`

Before flashing, replace the placeholder Wi-Fi, OTA and Pushover credentials at the top of `src/main.cpp`.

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
lib_deps =
    adafruit/Adafruit MLX90640
```

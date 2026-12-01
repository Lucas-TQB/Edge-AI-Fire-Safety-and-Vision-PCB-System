# Real-Time Laser Cutter Fire Prevention System 

An embedded system that watches the inside of a laser cutter for fire. It combines a camera running an Edge Impulse FOMO model on a Seeed Studio XIAO ESP32-S3 Sense with an MLX90640 thermal sensor. When both agree there is a flame, it opens the machine's emergency stop and sends a push alert to staff phones, so a small fire is stopped before it spreads.

---

## Hardware Architecture

- **Microcontroller and Vision Module:** Seeed Studio XIAO ESP32-S3 Sense (Integrated OV2640 camera and PSRAM)
- **Thermal Infrared Sensor:** Pimoroni PIM366 MLX90640 Thermal Camera module (32×24 array via I2C)
- **Actuation & Safety Interlock:** Optocoupler driving an industrial safety relay (`RF1V-4A2BLD1-D24`) connected to the laser machine's emergency stop circuit (`PREVENTA S11/S12`)
- **Status Indicators:** status LEDs (red, green, blue) for real-time system state feedback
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
   - The safety mechanism triggers only when both visual flame cues (2+ detections in a 6-frame moving window) and the thermal threshold (> 90 °C) are violated. See [Design choice: why sensor fusion](#design-choice-why-sensor-fusion).

2. **Safety interlock and alerts:**
   - Instantly actuates an optocoupler-driven safety relay to open the laser's emergency-stop circuit upon alarm.
   - Triggers Pushover API HTTP alerts (`priority=2` emergency siren mode) directly over Wi-Fi to the employees' phones.

3. **Remote diagnostics and fault handling:**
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
| Dataset | 455 images: 200 with flames, 255 background (my own photos inside the laser cutter plus public flame images) |
| Split | 406 train (180 flame / 226 background), 49 test (20 flame / 29 background) |
| Result (int8 model, held-out test set) | Recall 0.94 · Precision 0.74 · F1 0.83 · Accuracy 81.82% (Edge Impulse FOMO metrics, counted per flame object, non-background class) |
| In service | No false trips since February 2026 on the laser cutter |

The test set is small (49 images), so these numbers are indicative rather than definitive. The model is tuned towards recall: a missed fire is far worse than a false detection. The lower precision (0.74) is what the 2-of-6 frame vote and the thermal confirmation are there to absorb, and in real use they have kept the system free of false trips.

**Data collection.** Flame samples were collected with a lighter inside the enclosure as a safe stand-in for a real fire. Flames were also produced with the laser cutter itself, so the dataset contains real applied examples of what the system has to catch, not only lighter flames. Public flame images were added on top of these.

**Sample training/test images** (320×240 frames from the OV2640, see [`dataset_samples/`](dataset_samples)):

| | | | |
|---|---|---|---|
| ![Lighter flame, close-up](dataset_samples/flame_lighter_closeup.jpg) | ![Lighter flame inside the cutter](dataset_samples/flame_lighter_inside_cutter.jpg) | ![Laser bed, background sample](dataset_samples/background_laser_bed.jpg) | ![Flame near the cutting head](dataset_samples/flame_laser_cutting_head.jpg) |

**What I did vs. what Edge Impulse provided**

- **My work:** data collection and labelling, training configuration, all firmware in `src/` and `include/` (camera pipeline, BGR→RGB fix, sensor fusion, relay interlock, alerts, robustness features), and the PCB design in `Eagle/`.
- **Edge Impulse:** the FOMO architecture and the inference SDK.

### About `lib/Fire_Detection_Inferencing`

This folder is the **exported Edge Impulse Arduino library**. It is generated code (model weights in `tflite-model/`, `model-parameters/model_metadata.h`, `model-parameters/model_variables.h`, and the `edge-impulse-sdk`). It is included only so the firmware builds. It is © Edge Impulse Inc. and covered by the Edge Impulse terms of service in its file headers, not by this repository's code. Everything outside `lib/` is my own code.

---

## Software & Setup

### Prerequisites
- [PlatformIO](https://platformio.org/) or Arduino IDE configured for ESP32-S3.
- Required Libraries:
  - `Adafruit_MLX90640`
  - `ArduinoOTA` and `HTTPClient` (bundled with the ESP32 Arduino core)
  - The Edge Impulse library in `lib/Fire_Detection_Inferencing`

Before flashing, replace the placeholder Wi-Fi, OTA and Pushover credentials at the top of `src/main.cpp`.

### Build and flash

The repository is a ready-to-build PlatformIO project; the configuration is in [`platformio.ini`](platformio.ini) (XIAO ESP32-S3 with PSRAM enabled, `Adafruit MLX90640` pulled in through `lib_deps`).

```sh
pio run                 # build
pio run -t upload       # flash over USB
pio device monitor      # serial monitor at 115200 baud
```

---

## Use of AI tools

The hardware, PCB, dataset, model training and firmware were done by me, and the system was already working on the laser cutter before any AI assistance. Once the project already worked, I used an AI assistant (Claude) to clean up the repository for publication: removing dead code, translating comments and logs to English, and tidying this README.

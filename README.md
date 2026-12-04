<div align="center">

# ISCHEMIC STRESS INDEX (ISI)
### Decoding Silent Cardiac Stress Through Optical Physiology

![ESP32](https://img.shields.io/badge/ESP32-Embedded-blue) ![Arduino](https://img.shields.io/badge/Arduino-C%2B%2B-00979D) ![PPG](https://img.shields.io/badge/PPG-MAX30102-red) ![Research](https://img.shields.io/badge/Status-Research_Prototype-orange) ![IP](https://img.shields.io/badge/Patent_Application-Published-green)

**Biomedical Instrumentation | Biomedical Signal Processing | Embedded Systems | Edge Computing**

</div>

## Overview
The Ischemic Stress Index (ISI) is a non-invasive research prototype that combines fingertip photoplethysmography (PPG) with embedded physiological signal processing to compute a composite cardiac physiological stress score on a 0–100 scale. An ESP32 processes red and infrared signals from a MAX30102 sensor locally, without requiring cloud connectivity.

The framework integrates heart rate (HR), PPG-derived pulse interval variability (SDNN), estimated peripheral oxygen saturation (SpO₂), and heart rate recovery (HRR), using state-dependent weights for rest and recovery modes.

## System Architecture
```mermaid
flowchart TD
 A[MAX30102 Red and IR PPG] --> B[ESP32 Signal Conditioning]
 B --> C[Adaptive Peak Detection and Interval Cleaning]
 C --> D[HR / SDNN / SpO2 / HRR]
 D --> E[Normalization and Mode Selection]
 E --> F[Composite ISI Score]
 F --> G[OLED Display]
 F --> H[Local Wi-Fi Dashboard]
 F --> I[LittleFS History]
```

## Technical Specifications
| Parameter | Implementation |
|---|---|
| Microcontroller | ESP32 |
| Optical sensor | MAX30102 |
| Nominal sampling rate | 100 Hz |
| Signal conditioning | 0.5 Hz baseline tracker and 5 Hz smoothing |
| Acquisition duration | 180 seconds |
| SpO₂ estimation window | 2 seconds |
| HR aggregation window | 10 seconds |
| Output | OLED and self-hosted Wi-Fi dashboard |
| History | Up to 48 hours, subject to record capacity |

## Reported Experimental Results
| Scenario | ISI | Prototype category |
|---|---:|---|
| Baseline | 0.0 | Low |
| Autonomic variation | 29.8 | Low |
| Reduced SpO₂ | 48.5 | Moderate |
| Elevated workload | 50.7 | High |
| Post-exertion | 61.5 | High |
| Recovery | 30.0 | Moderate |

These are results reported in the project documentation, not independently reproduced or evidence of clinical diagnostic accuracy.

## Repository Contents
| Resource | Link |
|---|---|
| Arduino firmware | [Source code](firmware/Ischemic_Stress_Index_Coding/Ischemic_Stress_Index_Coding.ino) |
| Detailed project report | [Documentation](documentation/Detailed_Documentation.pdf) |
| Annotated hardware code | [Code reference](documentation/Hardware_Code.pdf) |
| Literature review | [Research survey](research/Literature_Survey.pdf) |
| Patent technical file | [Technical file](patent/Patent_Technical_File.pdf) |
| Patent application publication | [Official publication](patent/Patent_Publication.pdf) |
| Research posters | [Poster 01](posters/Poster_01.pdf) · [Poster 02](posters/Poster_02.pdf) |
| Presentation | [Slides](presentation/ISI_Presentation.pptx) |

## Firmware Setup
The supplied sketch targets ESP32 using Arduino IDE. Install the ESP32 board package and the following libraries: AsyncTCP, ESPAsyncWebServer, ArduinoJson, SparkFun MAX3010x Sensor Library, Adafruit GFX and Adafruit SSD1306. WiFi, Wire and LittleFS are provided by the ESP32 Arduino core.

The sketch uses GPIO21 (SDA), GPIO22 (SCL), and OLED I2C address 0x3C. Verify display-controller compatibility and calibration constants before use. The source has not been compiled or hardware-tested as part of repository preparation. Change the default local access-point password before deployment.

## Intellectual Property and Research Team
**Published patent application:** A SYSTEM AND METHOD FOR DETERMINING AN ISCHEMIC STRESS INDEX FROM PHOTOPLETHYSMOGRAPHY SIGNALS.

Published on 4 September 2026 in the Indian Patent Office Journal. Applicant: Alliance University, Bengaluru. Inventors (as identified in the project report): Harshan J, Eswar K Naidu, Gagan U, Rahul S and Dr. Reeba Korah.

No open-source license is granted by this README. Distribution and reuse are subject to authorization from the relevant rights holders.

## Limitations and Future Work
The ISI is an experimental physiological stress-stratification indicator. It does not diagnose myocardial ischemia, predict heart attacks, or replace clinical assessment. Clinical validation, calibration verification and further artifact robustness testing remain necessary.

## Institution
Alliance School of Applied Engineering, Alliance University, Bengaluru, India.

<div align="center">

# ISCHEMIC STRESS INDEX (ISI)
### PPG-based physiological stress assessment on an embedded platform

![ESP32](https://img.shields.io/badge/ESP32-Embedded-blue) ![Arduino](https://img.shields.io/badge/Arduino-C%2B%2B-00979D) ![PPG](https://img.shields.io/badge/PPG-MAX30102-red) ![Research](https://img.shields.io/badge/Status-Research_Prototype-orange) ![IP](https://img.shields.io/badge/Patent_Application-Published-green)

**Biomedical Instrumentation | Biomedical Signal Processing | Embedded Systems | Edge Computing**

</div>

## 1. Introduction
Photoplethysmography (PPG) measures optical changes associated with peripheral blood volume. ISI investigates whether multiple PPG-derived features can be combined into a bounded physiological stress indicator using low-cost embedded hardware. The system is a research prototype, not a validated ischemia detector.

## 2. Motivation and limitations of existing approaches
Conventional pulse oximetry primarily reports pulse rate and estimated oxygen saturation; these alone do not characterize all physiological responses to workload. ECG provides electrical cardiac information that PPG cannot directly measure. This project explores complementary multi-feature optical monitoring rather than replacing ECG or clinical assessment. PPG remains sensitive to motion, contact pressure, perfusion and optical interference.

## 3. System architecture
```mermaid
flowchart TD
 A[MAX30102 red and infrared PPG] --> B[ESP32 signal conditioning]
 B --> C[Peak detection and interval cleaning]
 C --> D[HR and pulse interval SDNN]
 B --> E[SpO2 estimation]
 D --> F[Mode selection and recovery estimation]
 E --> G[Feature normalization]
 F --> G
 G --> H[Weighted ISI]
 C --> J[LF/HF estimation]
 H --> K[OLED and local dashboard]
 J --> K
 H --> L[LittleFS history]
```

## 4. Mathematical framework
Let $\operatorname{clip}(x)=\min(1,\max(0,x))$. The supplied firmware uses the following heuristic normalization anchors:

$$n_{HR}=\operatorname{clip}\left(\frac{HR-75}{45}\right)$$
$$n_{SDNN}=\operatorname{clip}\left(\frac{40-SDNN}{25}\right)$$
$$n_{SpO_2}=\operatorname{clip}\left(\frac{98-SpO_2}{8}\right)$$
$$n_{Rec}=\operatorname{clip}\left(\frac{12-HRR_1}{12}\right)$$

The recovery term is zero in rest mode. Recovery mode is selected when the mean of available HR windows in the first 30 seconds exceeds 100 bpm.

$$ISI=100(w_1n_{HR}+w_2n_{SDNN}+w_3n_{SpO_2}+w_4n_{Rec})$$

| Mode | HR | SDNN | SpO₂ | Recovery |
|---|---:|---:|---:|---:|
| Rest | 0.30 | 0.35 | 0.35 | 0.00 |
| Recovery | 0.15 | 0.20 | 0.15 | 0.50 |

![Feature weights](assets/feature_weights.png)

*Figure 1. State-dependent firmware weights; design parameters, not learned clinical coefficients.*

LF/HF is estimated and displayed separately; it does not contribute to the ISI formula. The normalization anchors and mode threshold are engineering choices requiring validation.

## 5. Hardware implementation and dashboard

The CARDIOTECH research prototype integrates an optical sensing platform, embedded processing, an OLED interface and a locally hosted monitoring dashboard.

<p align="center">
  <img src="assets/prototype.jpg" width="320" alt="CARDIOTECH physical prototype">
</p>

*Figure 2. Physical research prototype enclosure.*

![Embedded dashboard](assets/dashboard_overview.jpg)

*Figure 3. Local dashboard showing the reported prototype outputs.*

| OLED score | Physiological parameters |
| :---: | :---: |
| <img src="assets/oled_isi_score.jpg" width="320"> | <img src="assets/oled_physiological_parameters.jpg" width="320"> |
| Prototype ISI output | PPG-derived measurements |
| <img src="assets/oled_comparison.jpg" width="320"> | <img src="assets/oled_parameter_explanation.jpg" width="320"> |
| Previous assessment comparison | Rule-based parameter explanation |

![Historical dashboard](assets/dashboard_history.jpg)

*Figure 4. Historical assessment visualization.*

### Demonstration record (4 December 2026)

| Parameter | Displayed value |
| --- | ---: |
| Heart rate | 81.0 bpm |
| Estimated SpO2 | 99.1% |
| Pulse interval SDNN | 54.3 ms |
| LF/HF | 2.81 |
| ISI | 4.0 |
| Complementary score | 96.0 |

These photographs document prototype functionality, not clinical validation. The dashboard indicates no finger detected at the time of capture; the displayed values should not be interpreted as live measurements. Risk and health labels are experimental interface outputs, not validated clinical classifications. LF/HF from a short PPG recording requires further methodological validation.


## 6. Experimental setup and methodology
| Parameter | Configuration |
|---|---|
| Sensor | MAX30102 |
| Processor | ESP32 |
| Nominal sampling rate | 100 Hz |
| Recording duration | 180 s |
| Signal conditioning | 0.5 Hz baseline tracker; 5 Hz smoothing |
| SpO₂ window | 2 s |
| HR aggregation window | 10 s |

```mermaid
flowchart LR
 A[Finger placement] --> B[Signal acquisition]
 B --> C[Filtering and feature extraction]
 C --> D[Mode selection and ISI computation]
 D --> E[Display and record]
```

The project report describes 72 real-time recordings and additional PhysioNet evaluation, with ECG and pulse oximetry as reference modalities. Raw records and independent reproduction have not been established in this README. See [Chapter 8 of the project report](documentation/Detailed_Documentation.pdf) for the reported protocol.

## 7. Results
| Scenario | HR (bpm) | SDNN (ms) | SpO₂ (%) | Reported ISI |
|---|---:|---:|---:|---:|
| Baseline | 72 | 45 | 98 | 0.0 |
| Autonomic variation | 88 | 28 | 97 | 29.8 |
| Reduced SpO₂ | 90 | 25 | 94 | 48.5 |
| Elevated workload | 108 | 20 | 96 | 50.8 |
| Post-exertion | 102 | 22 | 95 | 61.5 |
| Recovery | 93 | 28 | 97 | 30.0 |

![Reported scenario scores](assets/scenario_results.png)

*Figure 5. Scenario-level values transcribed from Table 9.1 of the project report. These are not population means or independently reproduced measurements.*

## 8. Discussion
The reported scenarios show higher composite scores when selected features deviate from the normalization anchors. The post-exertion scenario has the largest reported score. This behavior is consistent with the weighted design but does not demonstrate diagnostic discrimination. The recovery score rounds to 30.0 from 29.975, so threshold classification should use unrounded values consistently. The report labels the recovery scenario as recovery mode despite its listed HR of 93 bpm; the firmware uses early-window HR, not necessarily the reported aggregate HR. The exact recording is needed to verify mode selection.

The December dashboard and OLED demonstrate matching displayed outputs within rounding. They do not establish accuracy against a reference instrument. The historical screenshot illustrates the interface, not a validated longitudinal trend.

## 9. Limitations and future work
- PPG-derived pulse interval variability is not interchangeable with ECG-derived HRV under all conditions.
- Short-window LF/HF estimates require validation and should not be interpreted as a direct measure of autonomic balance.
- Validate signal quality, oxygen calibration, repeatability, missing-data handling and mode selection against synchronized reference measurements.
- Document sample provenance, participant counts, recording conditions, firmware version and uncertainty; obtain applicable ethics approval before further human studies.
- Replace clinical-sounding risk and health labels with experimental score terminology. ISI does not diagnose ischemia, predict heart attacks or replace clinical assessment.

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

## Institution
Alliance School of Applied Engineering, Alliance University, Bengaluru, India.

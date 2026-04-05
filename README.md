# 🌿 SIGIPLYS Hydroponic Controller V2.0 — ML/AI Enhanced

An ESP8266-based indoor hydroponic automation system that extends V1.1
with four on-device machine learning modules: a Kalman filter for sensor
fusion, a linear regression trend predictor for preemptive fan control,
a Daily Light Integral (DLI) adaptive lighting scheduler, and Welford
online anomaly detection for sensor health monitoring.

All ML algorithms run entirely on the ESP8266 microcontroller — no cloud
inference, no extra hardware.

---

## 📋 Table of Contents

- [What's New in V2](#whats-new-in-v2)
- [ML Module Overview](#ml-module-overview)
- [Hardware Requirements](#hardware-requirements)
- [Wiring Reference](#wiring-reference)
- [Software Dependencies](#software-dependencies)
- [Configuration](#configuration)
- [Blynk Setup](#blynk-setup)
- [Uploading to the ESP8266](#uploading-to-the-esp8266)
- [Serial Monitor Output](#serial-monitor-output)
- [Tuning the ML Parameters](#tuning-the-ml-parameters)
- [License](#license)

---

## 🆕 What's New in V2

| Feature | V1.1 | V2.0 |
|---|---|---|
| Fan control | Fixed time schedule | Temperature-based with predictive pre-activation |
| LED control | Fixed time schedule | Adaptive DLI-based duty cycle |
| Temperature reading | Raw DHT22 | Kalman-filtered smooth estimate |
| Sensor health | None | Welford z-score anomaly detection |
| Blynk channels | 3 (T, H, PAR) | 10 (raw + filtered + ML outputs) |
| Growth stage awareness | None | 4 stages with configurable DLI targets |
| OLED display | T, H, PAR, time | + Kalman temp, DLI, slope, duty, anomaly flag |

All 12 bugs from V1.0 are also fixed. See `SIGIPLYS_V1_IMPROVED.ino`
for the full bug-fix log.

---

## 🤖 ML Module Overview

### [ML-1] Kalman Filter — Temperature Sensor Fusion

The DHT22 has ±0.5°C accuracy and can return noisy or transient
readings. A one-dimensional Kalman filter combines each raw reading
with a dynamic model of how temperature actually changes to produce
a smooth, low-latency estimate. All downstream control decisions use
this filtered value rather than the raw sensor output.

**Why Kalman?** It is optimal for linear Gaussian systems, uses O(1)
memory, and updates in O(1) time — ideal for a microcontroller.

Tuneable parameters in the sketch:
```cpp
KalmanFilter kfTemp = {
  25.0f,   // x  — initial temperature estimate (°C)
  1.0f,    // p  — initial estimation uncertainty
  0.005f,  // q  — process noise: how fast temp can change per sample
  0.25f    // r  — measurement noise: based on DHT22 ±0.5°C spec
};
```

---

### [ML-2] Linear Regression Trend Prediction — Predictive Fan

The last 10 Kalman-filtered temperature readings are stored in a
circular buffer (covering the last 20 seconds). A closed-form
least-squares slope is fitted to the buffer on every DHT poll:
slope = (N·Σ(x·y) − Σx·Σy) / (N·Σx² − (Σx)²)

The slope is projected 5 samples (~10 seconds) ahead to get a
predicted temperature. If the prediction exceeds the fan-on threshold,
the fan activates now — before the grow chamber actually overheats.

Blynk V7 shows the live slope (°C/sample). Blynk V9 shows whether
the fan is in hysteresis mode (0) or predictive mode (1).

Tuneable parameters:
```cpp
#define TREND_WINDOW   10     // samples to keep in history
#define PREDICT_STEPS   5     // steps ahead to project
const float FAN_ON_TEMP  = 28.0f;   // °C — activate at this temperature
const float FAN_OFF_TEMP = 26.0f;   // °C — deactivate (hysteresis gap)
```

---

### [ML-3] DLI Adaptive Lighting Controller

Daily Light Integral (DLI) is the total daily photon dose received by
the plant canopy, measured in mol/m²/day. It is the single most
important variable in controlled-environment agriculture and determines
growth rate, leaf area, and yield.

Every second the system accumulates:
dliAccum += avglux [µmol/m²/s] × 1 [s] × 1×10⁻⁶  →  mol/m²

At the top of each hour it computes the DLI deficit against the
expected fraction of the day's target and adjusts the LED on-time
(duty cycle, expressed as minutes ON per hour) for the next hour.
The duty cycle moves by at most 5% per hour to avoid sudden light
level changes that could stress the plants.

DLI targets per growth stage (mol/m²/day):

| Stage | Target | Typical crop use |
|---|---|---|
| Germination | 6  | Seeds / plugs |
| Seedling    | 10 | Transplant trays |
| Vegetative  | 14 | Lettuce, herbs (optimum) |
| Pre-harvest | 17 | Basil, spinach, fruiting stage |

The growth stage can be changed live from the Blynk dashboard (V10).

---

### [ML-4] Welford Online Anomaly Detection

Welford's single-pass algorithm maintains a numerically stable running
mean and variance for temperature, humidity, and PAR with O(1) update
cost and O(1) memory — no history buffer required.

Any reading whose z-score exceeds 3.5 σ is flagged as an anomaly:
- `!!` appears on the OLED display
- Blynk V8 is set to 1
- A warning is printed to the serial monitor

This catches sensor disconnects, wiring faults, I²C bus errors, and
slow sensor drift automatically, without any labelled training data.
The detector requires 30 readings to warm up before it starts flagging,
so false alarms during startup are suppressed.

Tuneable parameters:
```cpp
const float    Z_THRESHOLD = 3.5f;   // σ beyond mean to flag
const uint32_t MIN_SAMPLES = 30;     // warmup period
```

---

## 🔧 Hardware Requirements

Hardware is identical to V1.1 — no additional components are needed
for the ML features.

| Component | Quantity | Notes |
|---|---|---|
| ESP8266 NodeMCU | 1 | Tested on NodeMCU v3 (CP2102) |
| DHT22 | 1 | Temperature & humidity |
| BH1750 | 4 | Light intensity (PPFD) |
| TCA9548A | 1 | I²C multiplexer for 4× BH1750 |
| DS3231 RTC | 1 | Real-time clock module |
| SH1106G OLED | 1 | 128×64, I²C, 0x3C address |
| Relay module | 5ch | For fan, red×2, blue×2 |
| Red LED strip | 2 | Hydroponic grow lights |
| Blue LED strip | 2 | Hydroponic grow lights |
| DC fan | 1 | Circulation |

---

## 🔌 Wiring Reference

### ESP8266 GPIO Map

| GPIO | NodeMCU Pin | Connected To |
|---|---|---|
| GPIO4  | D2 | Relay → Red LED strip 1 |
| GPIO15 | D8 | Relay → Red LED strip 2 |
| GPIO13 | D7 | Relay → Blue LED strip 1 |
| GPIO14 | D5 | Relay → Blue LED strip 2 |
| GPIO12 | D6 | Relay → Circulation fan |
| GPIO0  | D3 | DHT22 data pin |
| GPIO4  | D1 | I²C SCL (shared bus) |
| GPIO5  | D2 | I²C SDA (shared bus) |

### TCA9548A Bus Assignment

| Bus | Sensor |
|---|---|
| 2 | BH1750 #1 |
| 4 | BH1750 #2 |
| 6 | BH1750 #3 |
| 7 | BH1750 #4 |

---

## 📦 Software Dependencies

Same libraries as V1.1, plus `math.h` (bundled with the ESP8266
toolchain — no installation needed).

Install through **Arduino IDE → Sketch → Include Library → Manage Libraries**:

| Library | Author | Version tested |
|---|---|---|
| `Blynk` | Volodymyr Shymanskyy | ≥ 1.3.2 |
| `ESP8266WiFi` | ESP8266 Community | bundled |
| `NTPClient` | Fabrice Weinberg | ≥ 3.2.1 |
| `RTClib` | Adafruit | ≥ 2.1.1 |
| `DHT sensor library` | Adafruit | ≥ 1.4.4 |
| `BH1750` | Christopher Laws | ≥ 1.3.0 |
| `Adafruit GFX Library` | Adafruit | ≥ 1.11.5 |
| `Adafruit SH110X` | Adafruit | ≥ 2.1.8 |

---

## ⚙️ Configuration
```cpp
// WiFi credentials
const char *WIFI_SSID = "YOUR_SSID";
const char *WIFI_PASS = "YOUR_PASSWORD";

// Blynk auth token
#define BLYNK_AUTH_TOKEN "YOUR_BLYNK_TOKEN"

// Growth stage — set before flashing; also changeable via Blynk V10
GrowthStage currentStage = VEGETATIVE;

// Fan temperature thresholds (°C)
const float FAN_ON_TEMP  = 28.0f;
const float FAN_OFF_TEMP = 26.0f;

// Kalman filter noise parameters
KalmanFilter kfTemp = { 25.0f, 1.0f, 0.005f, 0.25f };

// Anomaly detection sensitivity
const float    Z_THRESHOLD = 3.5f;
const uint32_t MIN_SAMPLES = 30;
```

---

## 📱 Blynk Setup

Create 10 Datastreams (virtual pins) in your Blynk template:

| Virtual Pin | Name | Data Type | Unit | ML Source |
|---|---|---|---|---|
| V1  | Temperature (raw)   | Double | °C          | DHT22 |
| V2  | Humidity            | Double | %           | DHT22 |
| V3  | PAR Average         | Double | µmol/m²/s   | BH1750 ×4 |
| V4  | Temperature (Kf)    | Double | °C          | [ML-1] Kalman |
| V5  | DLI Accumulated     | Double | mol/m²      | [ML-3] DLI |
| V6  | LED Duty Cycle      | Double | %           | [ML-3] DLI |
| V7  | Temp Slope          | Double | °C/sample   | [ML-2] Trend |
| V8  | Anomaly Flag        | Integer | 0/1        | [ML-4] Welford |
| V9  | Fan Mode            | Integer | 0/1        | [ML-2] Predictive |
| V10 | Growth Stage        | Integer | 0–3        | [ML-3] DLI |

For V10 add a **Segmented Switch** widget with options:
`0=Germ`, `1=Seedling`, `2=Vegetative`, `3=Pre-harvest`

Recommended dashboard widgets:
- **Gauge** → V1, V2, V3, V4
- **Chart** → V1 + V4 (overlay raw vs Kalman)
- **Chart** → V5 (DLI progress vs target)
- **Label** → V6 (duty %), V7 (slope)
- **LED indicator** → V8 (anomaly), V9 (fan mode)
- **Segmented Switch** → V10 (growth stage selector)

---

## 🚀 Uploading to the ESP8266

1. Open `SIGIPLYS_V2_ML.ino` in Arduino IDE
2. Go to **Tools** and set:
   - **Board:** `NodeMCU 1.0 (ESP-12E Module)`
   - **CPU Frequency:** `80 MHz`
   - **Flash Size:** `4MB (FS:2MB OTA:~1019KB)`
   - **Upload Speed:** `115200`
   - **Port:** select your COM/tty port
3. Click **Upload**
4. Open **Serial Monitor** at **115200 baud**
5. Watch the ML engine initialise

---

## 🖥️ Serial Monitor Output

Example output during normal operation:
[INFO] SIGIPLYS Hydroponic Controller V2.0 (ML/AI)
[ML-3] Growth stage: Veg | Target DLI: 14.0 mol/m2/day
[INFO] V2.0 ML engine active.
[FAN] Predictive ON (T_pred=28.14°C in ~10s)
[DLI] Hour=14 DLI=0.2134/14.0 target | deficit=0.6074 | duty=80%
[ANOMALY] Temperature! T=45.20 | mean=27.31
[DATA] 14:32:05 | T=27.30(Kf=27.28 slp=0.0041) | H=68.2% | PAR=312.4 |
DLI=0.2134/14.0 | Duty=80% | Fan=ON(predictive) | Stage=Veg | Anomaly=no

---

## 🎛️ Tuning the ML Parameters

| Parameter | Default | Increase if... | Decrease if... |
|---|---|---|---|
| Kalman `q` (process noise) | 0.005 | Temperature responds slowly to changes | Filter lags real temperature |
| Kalman `r` (measurement noise) | 0.25 | DHT22 readings are very noisy | Filter trusts raw readings too little |
| `TREND_WINDOW` | 10 | You want prediction based on a longer history | Prediction reacts too slowly |
| `PREDICT_STEPS` | 5 | You want earlier fan pre-activation | Fan activates too far in advance |
| `FAN_ON_TEMP` | 28.0°C | Your crop tolerates more heat | Overheating events observed |
| `Z_THRESHOLD` | 3.5 | Too many false anomaly alerts | Real sensor faults not being caught |
| `DUTY_STEP` | 0.05 | Faster DLI corrections needed | LED schedule changes too abruptly |

---

## 📄 License

MIT License — free to use, modify, and distribute with attribution.
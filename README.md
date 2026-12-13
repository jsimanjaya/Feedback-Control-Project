# Feedback Control Project

This repository contains all the software related files, including: 1) sample trunk-angle data, an 2) ESP32 feedback-controller
Arduino .ino file, and 3) miscellaneous scripts for simulating and evaluating a PD vibrotactile controller.

## Contents

### ESP32 controller

- `esp32_pd_imu_led/esp32_pd_imu_led.ino` — Arduino sketch for an ESP32 and
  ISM330DHCX IMU. It uses four LED/tactor outputs and a buzzer for directional
  trunk-motion feedback.

### Sample joint-angle data

- `Sample Joint Angle Data/1 Segment Model/` — one-segment trunk-angle trials
  for neutral posture, flexion/extension, lateral bending, and rotation.
- `Sample Joint Angle Data/2 Segment Model/` — equivalent two-segment trial
  workbooks and preview images.
- `Sample Joint Angle Data/Marked 1 Segment Model/` — manually labelled
  flexion/extension and lateral-bending intervals.

### Analysis and simulation scripts

- `pd_sim_trial.py` — simulates the PD controller using a trunk-angle workbook.
- `sweep_calibration_window.m` — evaluates controller parameter combinations
  against manually marked movement intervals.
- `classification_error_plot.m` — plots classification error from parameter
  sweep results.
- `manual_labeling_dashboard.m` — MATLAB interface for manually labelling
  movement intervals in a trial.

## ESP32 hardware

- ESP32 development board
- Adafruit ISM330DHCX IMU
- Four LEDs or vibration tactors
- Buzzer

The sketch uses I2C SDA on GPIO 21 and SCL on GPIO 22. The four output pins
are GPIO 25, 26, 27, and 33; the buzzer uses GPIO 32.

## Arduino setup

1. Install ESP32 board support in the Arduino IDE.
2. Install the **Adafruit ISM330DHCX** library.
3. Open `esp32_pd_imu_led/esp32_pd_imu_led.ino`.
4. Select your ESP32 board and serial port, then upload.
5. Open Serial Monitor at **115200 baud** and follow the calibration prompts.

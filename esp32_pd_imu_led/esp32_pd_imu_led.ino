/*
  Real-time feedback controller
  ======================================
  This program reads an ISM330DHCX motion sensor, learns a user's neutral,
  flexion-extension, and lateral bending postures, then controls four LEDs (or vibration tactors later) and a buzzer.

  Hardware connections used:
    - ISM330DHCX I2C SDA -> ESP32 GPIO 21
    - ISM330DHCX I2C SCL -> ESP32 GPIO 22
    - ISM330DHCX I2C address -> 0x6A
    - Front-left, front-right, back-left, back-right outputs -> pins 25, 26,
      27, and 33 respectively
    - Buzzer -> GPIO 32

  Startup sequence:
    1. Hold a neutral posture for 7 seconds.
    2. For 7 seconds, smoothly move through flexion extension, left bend, and right bend. Include all four directions at least once.
    3. The controller calculates personalized thresholds and starts feedback.
*/

#include <Wire.h>                 // ESP32 I2C communication functions.
#include <Adafruit_ISM330DHCX.h>  // Driver for the ISM330DHCX IMU.
#include <stdlib.h>               

Adafruit_ISM330DHCX imu;  

const int BUZZER = 32;  // GPIO pin connected to the buzzer

// Buzzer pitch in hertz: 1 kHz at minimum feedback and 4 kHz at full.
const int LOW_INTENSITY_FREQUENCY = 1000;
const int FULL_INTENSITY_FREQUENCY = 4000;

// GPIO pins for LEDs 
const int LED_FL = 25;
const int LED_FR = 26;
const int LED_BL = 27;
const int LED_BR = 33;

// Controller settings
const float SAMPLE_HZ = 100.0f;  // Read/process the sensor 100 times/sec
const float SAMPLE_DT = 1.0f / SAMPLE_HZ;  
const float KP = 1.0f;    
const float KD = 0.50f;     
const float FILTER_HZ = 3.0f;  // Lowpass filter cutoff
const float HYST_FRAC = 0.30f; // Off threshold = 30% of the on threshold
const float MIN_INTENSITY = 0.20f; // Smallest nonzero output
const float THRESHOLD_PERCENTILE = 75.0f;
const float THRESHOLD_SCALE = 0.30f;  // Start feedback at 30% of trial value
const unsigned long STREAM_INTERVAL_MS = 25;  // Send dashboard data at 40 Hz.

// Each recording window is 7 seconds = 700 samples at 100 Hz
const unsigned long CALIBRATION_MS = 7000;
const size_t MAX_CAL_SAMPLES = 700;

// The calibration now two steps: neutral and a mixed movement trial.
enum TrialStage {
  NEUTRAL,
  MIXED_MOVEMENT,
  CONTROLLER_ACTIVE
};

// Stores pitch and roll samples from one 7-second calibration posture
struct TrialBuffer {
  float pitch[MAX_CAL_SAMPLES];
  float roll[MAX_CAL_SAMPLES];
  size_t count = 0;

  // Marks this buffer empty. Old values stay in memory but are ignored
  void clear() { count = 0; }

  // Adds one paired pitch/roll reading, unless the buffer is full
  void add(float newPitch, float newRoll) {
    if (count < MAX_CAL_SAMPLES) {
      pitch[count] = newPitch;
      roll[count] = newRoll;
      count++;
    }
  }
};

// 4th-order Butterworth = two 2nd-order lowpass stages in series
// No native function in Arduino IDE.
struct Biquad {
  // Filter coefficients (b values for input terms; a values for output terms).
  float b0 = 0, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
  // Delay/state values: the filter's small memory of earlier samples.
  float z1 = 0, z2 = 0;

  // Calculates coefficients for one 2nd-order low-pass filter stage.
  // Two of these stages together create the 4th-order Butterworth filter.
  void begin(float cutoffHz, float sampleHz, float q) {
    const float w0 = 2.0f * PI * cutoffHz / sampleHz;
    const float alpha = sinf(w0) / (2.0f * q);
    const float cosW0 = cosf(w0);

    const float rawB0 = (1.0f - cosW0) * 0.5f;
    const float rawB1 = 1.0f - cosW0;
    const float rawB2 = rawB0;
    const float rawA0 = 1.0f + alpha;
    const float rawA1 = -2.0f * cosW0;
    const float rawA2 = 1.0f - alpha;

    b0 = rawB0 / rawA0;
    b1 = rawB1 / rawA0;
    b2 = rawB2 / rawA0;
    a1 = rawA1 / rawA0;
    a2 = rawA2 / rawA0;
  }

  // Filters one new value and returns the smoother result
  float process(float input) {
    const float output = b0 * input + z1;
    z1 = b1 * input - a1 * output + z2;
    z2 = b2 * input - a2 * output;
    return output;
  }
};

TrialStage stage = NEUTRAL;  // Current part of calibration, or active control.
unsigned long stageStartMs = 0;
unsigned long previousMicros = 0;
unsigned long lastStreamMs = 0;

TrialBuffer neutralTrial;
TrialBuffer movementTrial;

// Neutral reference and fixed body axes in pitch/roll space.
// Pitch -> flexion/extension (AP) 
// Roll -> left/right bend (ML)
// The axes adapt to the orientation in which the IMU was worn.
float pitchZero = 0;
float rollZero = 0;
const float apPitchAxis = 1;
const float apRollAxis = 0;
const float mlPitchAxis = 0;
const float mlRollAxis = 1;

// Separately learned positive/negative PD thresholds and saturation limits
// Default values are replaced after calibration.
float apPosThreshold = 8;
float apNegThreshold = -8;
float mlPosThreshold = 8;
float mlNegThreshold = -8;

int apState = 0;  // -1: back, 0: neutral, +1: front.
int mlState = 0;  // -1: left, 0: neutral, +1: right
float previousAP = 0;
float previousML = 0;

Biquad apFilter1;
Biquad apFilter2;
Biquad mlFilter1;
Biquad mlFilter2;

// Sets one LED/tactor PWM output.
// Intensity is a fraction from 0.0 (off) to 1.0 (full output); constrain() clamps accidental out-of-range values.
void setLED(int pin, float intensity) {
  intensity = constrain(intensity, 0.0f, 1.0f);
  ledcWrite(pin, static_cast<uint32_t>(255.0f * intensity));
}

// Turns off all outputs. The buzzer is handled separately.
void allOutputsOff() {
  setLED(LED_FL, 0);
  setLED(LED_FR, 0);
  setLED(LED_BL, 0);
  setLED(LED_BR, 0);
}

// Clears live filter history, previous positions, and motion states after
// calibration, so an old calibration reading cannot create a false movement.
void resetRealtimeFilter() {
  apFilter1.reset();
  apFilter2.reset();
  mlFilter1.reset();
  mlFilter2.reset();
  previousAP = 0;
  previousML = 0;
  apState = 0;
  mlState = 0;
}

// Begins a calibration step, records its start time, and prints user guidance to the Arduino Serial Monitor.
void startStage(TrialStage nextStage, const char *instruction) {
  stage = nextStage;
  stageStartMs = millis();
  allOutputsOff();
  Serial.println();
  Serial.println(instruction);
  Serial.println("Hold still for 7 seconds while samples are collected.");
}

// Returns the sample buffer that belongs to the current calibration stage.
// nullptr means that no posture is currently being recorded.
TrialBuffer *bufferForStage() {
  switch (stage) {
    case NEUTRAL: return &neutralTrial;
    case MIXED_MOVEMENT: return &movementTrial;
    default: return nullptr;
  }
}

// Moves to the combined movement trial, then activates the controller.
void finishStage() {
  switch (stage) {
    case NEUTRAL:
      startStage(MIXED_MOVEMENT,
                 "Movement calibration: over 7 seconds, smoothly flex, extend, bend left, and bend right. " 
                 "Do each direction at least once.");
      break;
    case MIXED_MOVEMENT:
      stage = CONTROLLER_ACTIVE;
      break;
    default:
      break;
  }
}

// Returns the arithmetic average of an array. It returns zero for no samples
// so that an empty input cannot cause division by zero.
float meanOf(const float *values, size_t count) {
  if (count == 0) return 0;
  float sum = 0;
  for (size_t i = 0; i < count; i++) sum += values[i];
  return sum / count;
}

// Comparison function required by qsort(). It tells qsort how to order floats.
int floatCompare(const void *a, const void *b) {
  const float first = *static_cast<const float *>(a);
  const float second = *static_cast<const float *>(b);
  return (first > second) - (first < second);
}

// Finds percentile q (0 to 100) after sorting values in place. For example,
// percentile(..., 95) is a value greater than or equal to 95% of the samples.
float percentile(float *values, size_t count, float q) {
  if (count == 0) return 0;
  qsort(values, count, sizeof(float), floatCompare);
  const float index = (q / 100.0f) * (count - 1);
  const size_t low = static_cast<size_t>(floorf(index));
  const size_t high = static_cast<size_t>(ceilf(index));
  const float fraction = index - low;
  return values[low] + fraction * (values[high] - values[low]);
}

// Converts sensor pitch/roll into the calibrated front/back coordinate.
float projectAP(float pitch, float roll) {
  return (pitch - pitchZero) * apPitchAxis +
         (roll - rollZero) * apRollAxis;
}

// Converts sensor pitch/roll into the calibrated right/left coordinate.
float projectML(float pitch, float roll) {
  return (pitch - pitchZero) * mlPitchAxis +
         (roll - rollZero) * mlRollAxis;
}

// Replays one recorded trial through the processing used during live feedback. 
// useAP=true selects front/back; false selects right/left.
// Results go into scratch[] so calibration uses the same values as runtime.
size_t buildPD(const TrialBuffer &trial, bool useAP) {
  Biquad filter1;
  Biquad filter2;
  filter1.begin(FILTER_HZ, SAMPLE_HZ, 0.5411961f);
  filter2.begin(FILTER_HZ, SAMPLE_HZ, 1.3065630f);

  float previous = 0;  // Previous filtered position, needed to estimate speed.
  for (size_t i = 0; i < trial.count; i++) {
    const float raw = useAP ? projectAP(trial.pitch[i], trial.roll[i])
                            : projectML(trial.pitch[i], trial.roll[i]);
    const float filtered = filter2.process(filter1.process(raw));
    // Change in position multiplied by samples/second estimates angular speed.
    const float rate = (filtered - previous) * SAMPLE_HZ;
    previous = filtered;
    scratch[i] = KP * filtered + KD * rate;
  }
  return trial.count;
}

// Returns the q-th percentile magnitude of PD values in only one direction.
// positive=true keeps positive values; false keeps negative values.
float signedPercentile(const TrialBuffer &trial, bool useAP,
                       bool positive, float q) {
  const size_t count = buildPD(trial, useAP);
  size_t selected = 0;
  for (size_t i = 0; i < count; i++) {
    if ((positive && scratch[i] > 0) || (!positive && scratch[i] < 0)) {
      scratch[selected++] = fabsf(scratch[i]);
    }
  }
  return percentile(scratch, selected, q);
}

// Returns the q-th percentile of absolute PD values, used for neutral noise.
float absolutePercentile(const TrialBuffer &trial, bool useAP, float q) {
  const size_t count = buildPD(trial, useAP);
  for (size_t i = 0; i < count; i++) scratch[i] = fabsf(scratch[i]);
  return percentile(scratch, count, q);
}

// Learns the neutral reference and directional thresholds from the two trials.
void completeCalibration() {
  // Average neutral pitch/roll becomes the zero point for later movement.
  pitchZero = meanOf(neutralTrial.pitch, neutralTrial.count);
  rollZero = meanOf(neutralTrial.roll, neutralTrial.count);

  // Pitch is AP and roll is ML, so the combined trial can provide positive and
  // negative values for every direction without separate posture recordings.
  // Neutral motion still sets a lower noise-bound for each threshold.
  const float apNoise = absolutePercentile(neutralTrial, true, NOISE_PERCENTILE);
  const float mlNoise = absolutePercentile(neutralTrial, false, NOISE_PERCENTILE);

  apPosThreshold = max(signedPercentile(movementTrial, true, true, THRESHOLD_PERCENTILE) * THRESHOLD_SCALE, apNoise);
  apNegThreshold = -max(signedPercentile(movementTrial, true, false, THRESHOLD_PERCENTILE) * THRESHOLD_SCALE, apNoise);
  mlPosThreshold = max(signedPercentile(movementTrial, false, true, THRESHOLD_PERCENTILE) * THRESHOLD_SCALE, mlNoise);
  mlNegThreshold = -max(signedPercentile(movementTrial, false, false, THRESHOLD_PERCENTILE) * THRESHOLD_SCALE, mlNoise);

  // Clear calibration history before beginning live feedback.
  resetRealtimeFilter();

  Serial.println();
  Serial.println("Calibration complete: feedback active.");
  Serial.printf("AP thresholds: front %.2f, back %.2f | ", apPosThreshold, apNegThreshold);
  Serial.printf("ML thresholds: right %.2f, left %.2f\n", mlPosThreshold, mlNegThreshold);
  Serial.printf(
    "CONFIG,%.3f,%.3f,%.3f,%.3f\n",
    apPosThreshold, apNegThreshold, mlPosThreshold, mlNegThreshold
  );
  Serial.println(
    "DATA_HEADER,time_ms,ap_filtered,ml_filtered,ap_pd,ml_pd,"
    "front_left,front_right,back_left,back_right,buzzer_intensity"
  );
}

// Applies hysteresis to prevent rapid flickering. Returns -1, 0, or +1.
int updateHysteresis(float value, int currentState, float positiveThreshold, float negativeThreshold) {
  // Off limits are closer to zero than on limits.
  const float positiveOff = positiveThreshold * HYST_FRAC;
  const float negativeOff = negativeThreshold * HYST_FRAC;

  if (currentState == 0) {
    if (value >= positiveThreshold) return 1;
    if (value <= negativeThreshold) return -1;
  } else if (currentState == 1) {
    if (value < positiveOff) {
      return value <= negativeThreshold ? -1 : 0;
    }
  } else {
    if (value > negativeOff) {
      return value >= positiveThreshold ? 1 : 0;
    }
  }
  return currentState;
}

// Returns a fixed active output. The state already says whether this direction
// passed its threshold, so no saturation or graded scaling is needed.
float pdIntensity(int state) {
  if (state == 0) return 0;
  return MIN_INTENSITY;
}

// Plays a tone whose pitch represents the strongest feedback intensity.
// An intensity of zero silences the buzzer.
void setBuzzerFromIntensity(float intensity) {
  intensity = constrain(intensity, 0.0f, 1.0f);

  if (intensity <= 0.0f) {
    ledcWriteTone(BUZZER, 0);
    return;
  }

  // Linearly map 0..1 intensity to the selected frequency range.
  int frequency = LOW_INTENSITY_FREQUENCY +
    (intensity * (FULL_INTENSITY_FREQUENCY - LOW_INTENSITY_FREQUENCY));

  ledcWriteTone(BUZZER, frequency);
  ledcWrite(BUZZER, 128);  // stable 50% duty-cycle tone
}

// Arduino runs setup() once at power-up. It prepares serial, sensor, PWM
// outputs, and filters before starting the first calibration step.
void setup() {
  Serial.begin(115200);
  delay(2000);
  Wire.begin(21, 22);  // Start I2C with SDA on GPIO 21 and SCL on GPIO 22.

  Serial.println("Waiting for ISM330DHCX at I2C address 0x6A...");
  while (!imu.begin_I2C(0x6A, &Wire)) {
    Serial.println("IMU not found; retrying in 1 second.");
    delay(1000);
  }

  // Arbitrary values used from IMU documentation and matches 100 Hz use case.
  imu.setAccelRange(LSM6DS_ACCEL_RANGE_2_G);
  imu.setGyroRange(LSM6DS_GYRO_RANGE_500_DPS);
  imu.setAccelDataRate(LSM6DS_RATE_104_HZ);
  imu.setGyroDataRate(LSM6DS_RATE_104_HZ);

  // Attach outputs to ESP32 PWM: 1 kHz frequency and 8-bit (0-255) duty.
  ledcAttach(LED_FL, 1000, 8);
  ledcAttach(LED_FR, 1000, 8);
  ledcAttach(LED_BL, 1000, 8);
  ledcAttach(LED_BR, 1000, 8);
  allOutputsOff();

  // Two second-order stages per axis make one fourth-order filter.
  apFilter1.begin(FILTER_HZ, SAMPLE_HZ, 0.5411961f);
  apFilter2.begin(FILTER_HZ, SAMPLE_HZ, 1.3065630f);
  mlFilter1.begin(FILTER_HZ, SAMPLE_HZ, 0.5411961f);
  mlFilter2.begin(FILTER_HZ, SAMPLE_HZ, 1.3065630f);

  ledcAttach(BUZZER, LOW_INTENSITY_FREQUENCY, 8);
  ledcWriteTone(BUZZER, 0);

  previousMicros = micros();
  startStage(NEUTRAL, "Neutral posture calibration.");
}

// Arduino repeats loop() forever. It runs the controller at 100 Hz, either
// collecting calibration samples or calculating directional feedback.
void loop() {
  const unsigned long now = micros();
  if (now - previousMicros < 10000) return;  // 100-Hz controller loop.
  previousMicros = now;

  // getEvent() returns all three; this sketch uses acceleration for tilt.
  sensors_event_t accel, gyro, temp;
  imu.getEvent(&accel, &gyro, &temp);

  // Convert m/s² to g, then turn the gravity vector into tilt angles in degrees.
  const float ax = accel.acceleration.x / 9.80665f;
  const float ay = accel.acceleration.y / 9.80665f;
  const float az = accel.acceleration.z / 9.80665f;
  const float pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / PI;
  const float roll = atan2f(ay, az) * 180.0f / PI;

  // Calibration records positions only; all feedback stays off.
  if (stage != CONTROLLER_ACTIVE) {
    TrialBuffer *buffer = bufferForStage();
    if (buffer != nullptr) buffer->add(pitch, roll);
    allOutputsOff();

    if (millis() - stageStartMs >= CALIBRATION_MS) {
      finishStage();
      if (stage == CONTROLLER_ACTIVE) completeCalibration();
    }
    return;
  }

  // Express tilt along learned front/back and right/left axes, then smooth it.
  const float apRaw = projectAP(pitch, roll);
  const float mlRaw = projectML(pitch, roll);
  const float apFiltered = apFilter2.process(apFilter1.process(apRaw));
  const float mlFiltered = mlFilter2.process(mlFilter1.process(mlRaw));

  // Estimate movement speed from the change since the previous 100-Hz sample.
  const float apRate = (apFiltered - previousAP) * SAMPLE_HZ;
  const float mlRate = (mlFiltered - previousML) * SAMPLE_HZ;
  previousAP = apFiltered;
  previousML = mlFiltered;

  // PD combines position (P) and movement speed (D) into a control value.
  const float apPD = KP * apFiltered + KD * apRate;
  const float mlPD = KP * mlFiltered + KD * mlRate;

  apState = updateHysteresis(apPD, apState, apPosThreshold, apNegThreshold);
  mlState = updateHysteresis(mlPD, mlState, mlPosThreshold, mlNegThreshold);

  // With saturation removed, every active direction has the same intensity.
  const float apLevel = pdIntensity(apState);
  const float mlLevel = pdIntensity(mlState);

  // A single buzzer shows the stronger of the two directional intensities.
  const float buzzerIntensity = max(apLevel, mlLevel);
  setBuzzerFromIntensity(buzzerIntensity);
  // Four output levels begin off and are assigned according to direction.
  float fl = 0, fr = 0, bl = 0, br = 0;
  const float cornerLevel = max(apLevel, mlLevel);

  // A diagonal activates its matching corner; a cardinal direction activates
  // its two corresponding outputs (front, back, left, or right).
  if (apState == 1 && mlState == 1) fr = cornerLevel;
  else if (apState == 1 && mlState == -1) fl = cornerLevel;
  else if (apState == -1 && mlState == 1) br = cornerLevel;
  else if (apState == -1 && mlState == -1) bl = cornerLevel;
  else if (apState == 1) { fl = apLevel; fr = apLevel; }
  else if (apState == -1) { bl = apLevel; br = apLevel; }
  else if (mlState == 1) { fr = mlLevel; br = mlLevel; }
  else if (mlState == -1) { fl = mlLevel; bl = mlLevel; }

  setLED(LED_FL, fl);
  setLED(LED_FR, fr);
  setLED(LED_BL, bl);
  setLED(LED_BR, br);

  // Stream a compact row to the Python dashboard at 40 Hz, not every 100-Hz
  // control cycle, so serial printing does not slow the controller.
  if (millis() - lastStreamMs >= STREAM_INTERVAL_MS) {
    lastStreamMs = millis();
    Serial.printf(
      "DATA,%lu,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
      lastStreamMs, apFiltered, mlFiltered, apPD, mlPD,
      fl, fr, bl, br, buzzerIntensity
    );
  }
}

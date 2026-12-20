/************************************************************
  ESP32 WEARABLE VIGOROUS-MOVEMENT ALERT + EMERGENCY SMS

  Board: ESP32 DevKit V1

  Sensors:
    MPU6500
    MAX30102
    NEO-6M GPS
    SIM800L GSM

  Features:
    Hand-shaking detection sustained for 10 seconds
    5-second cancellation countdown
    Buzzer and red LED alarm
    Automatic emergency SMS
    GPS location in SMS when available
    Physical SOS and Cancel buttons
    Blynk IoT monitoring
    MAX30102 estimated HR and SpO2 (experimental; not medical-grade)

  GPIO CHANGES:
    Green LED = GPIO 33
    Buzzer    = GPIO 25
************************************************************/

#define BLYNK_TEMPLATE_ID   "YOUR_TEMPLATE_ID"
#define BLYNK_TEMPLATE_NAME "ESP32 Wearable"
#define BLYNK_AUTH_TOKEN    "YOUR_BLYNK_AUTH_TOKEN"

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <Wire.h>
#include <TinyGPSPlus.h>
#include "MAX30105.h"
#include "spo2_algorithm.h"

// ---------------- WIFI ----------------

char ssid[] = "YOUR_WIFI_NAME";
char pass[] = "YOUR_WIFI_PASSWORD";

// ---------------- EMERGENCY NUMBER ----------------

const char EMERGENCY_PHONE[] = "+91XXXXXXXXXX";

// ---------------- PIN CONFIGURATION ----------------

#define MPU_ADDR       0x68

#define GPS_RX         16
#define GPS_TX         17

#define GSM_RX         27
#define GSM_TX         26

#define GREEN_LED      33
#define RED_LED        32
#define BUZZER_PIN     25

#define SOS_BUTTON     18
#define CANCEL_BUTTON 19

// ---------------- OBJECTS ----------------

HardwareSerial GPSserial(2);
HardwareSerial GSMserial(1);

TinyGPSPlus gps;
MAX30105 maxSensor;

BlynkTimer timer;

// ---------------- SENSOR VARIABLES ----------------

bool mpuReady = false;
bool maxReady = false;

float accX = 0;
float accY = 0;
float accZ = 0;

float gyroX = 0;
float gyroY = 0;
float gyroZ = 0;

float accelerationMagnitude = 0;
float gyroMagnitude = 0;

long irValue = 0;
long redValue = 0;

// MAX30102 pulse-oximetry buffers (100 samples per calculation window)
static const int MAX_BUFFER_SIZE = 100;
uint32_t redBuffer[MAX_BUFFER_SIZE];
uint32_t irBuffer[MAX_BUFFER_SIZE];
int32_t calculatedHeartRate = 0;
int32_t calculatedSpO2 = 0;
int8_t heartRateValid = 0;
int8_t spo2Valid = 0;
bool vitalsValid = false;
bool maxFingerPresent = false;
int maxSamplesCollected = 0;
unsigned long lastVitalsPrint = 0;

// Adjust this threshold only after observing your sensor's raw IR values.
const uint32_t IR_FINGER_THRESHOLD = 50000;

// ---------------- CONTINUOUS HAND-SHAKING ALERT SETTINGS ----------------

// Starting thresholds for gentle-to-moderate repeated hand shaking.
// Tune these from Serial Monitor readings while wearing the device.
// Acceleration magnitude includes gravity, so compare its deviation from 1 g.
const float ACCEL_SHAKE_DEVIATION_G = 0.20;  // |magnitude - 1 g|
const float GYRO_SHAKE_THRESHOLD_DPS = 35.0; // combined gyro magnitude

const unsigned long REQUIRED_SHAKE_DURATION_MS = 10000; // 10 continuous seconds
const unsigned long SHAKE_GAP_TOLERANCE_MS = 300;       // allow brief pauses
const unsigned long CANCEL_COUNTDOWN_MS = 5000;
const unsigned long MOTION_COOLDOWN_MS = 60000;

// ---------------- HAND-SHAKING STATE ----------------

bool shakingInProgress = false;
unsigned long shakeStartTime = 0;
unsigned long lastShakeSampleTime = 0;
unsigned long motionCooldownUntil = 0;

// ---------------- ALARM STATE ----------------

bool alertActive = false;
bool smsSent = false;

String alertReason = "";
String systemStatus = "SYSTEM STARTING";

unsigned long alertStartTime = 0;
unsigned long lastBuzzerTime = 0;

bool buzzerState = false;

// ---------------- BUTTON TIMING ----------------

unsigned long lastSOSPress = 0;
unsigned long lastCancelPress = 0;

const unsigned long BUTTON_DEBOUNCE_MS = 800;

// ---------------- SENSOR TIMING ----------------

unsigned long lastMPURead = 0;
unsigned long lastMAXRead = 0;

// ---------------- DECLARATIONS ----------------

bool setupMPU6500();
bool readMPU6500();

void processVigorousMovement();
void startMovementAlert();
void cancelAlert();

void triggerManualSOS();
void sendEmergencySMS();
bool sendSMS(String message);

bool waitForGSMResponse(
  const char *expected,
  unsigned long timeout
);

void updateGPS();
void updateBuzzer();
void updateBlynk();
void readMAX30102();

// ====================================================
// MPU6500 INITIALIZATION
// ====================================================

bool setupMPU6500() {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);

  if (Wire.endTransmission() != 0) {
    return false;
  }

  delay(100);

  // Accelerometer +/-4g

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);
  Wire.write(0x08);

  if (Wire.endTransmission() != 0) {
    return false;
  }

  // Gyroscope +/-500 dps

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x08);

  if (Wire.endTransmission() != 0) {
    return false;
  }

  // Digital low-pass filter

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A);
  Wire.write(0x03);
  Wire.endTransmission();

  // Check identity

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x75);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom(MPU_ADDR, 1) != 1) {
    return false;
  }

  uint8_t who = Wire.read();

  Serial.print("MPU WHO_AM_I: 0x");
  Serial.println(who, HEX);

  return (
    who == 0x70 ||
    who == 0x68 ||
    who == 0x71 ||
    who == 0x73
  );
}

// ====================================================
// READ MPU6500
// ====================================================

bool readMPU6500() {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom(MPU_ADDR, 14) != 14) {
    return false;
  }

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();

  int16_t temperature = (Wire.read() << 8) | Wire.read();

  int16_t gx = (Wire.read() << 8) | Wire.read();
  int16_t gy = (Wire.read() << 8) | Wire.read();
  int16_t gz = (Wire.read() << 8) | Wire.read();

  accX = ax / 8192.0;
  accY = ay / 8192.0;
  accZ = az / 8192.0;

  gyroX = gx / 65.5;
  gyroY = gy / 65.5;
  gyroZ = gz / 65.5;

  accelerationMagnitude = sqrt(
    accX * accX +
    accY * accY +
    accZ * accZ
  );

  gyroMagnitude = sqrt(
    gyroX * gyroX +
    gyroY * gyroY +
    gyroZ * gyroZ
  );

  return true;
}

// ====================================================
// GPS
// ====================================================

void updateGPS() {

  while (GPSserial.available()) {
    gps.encode(GPSserial.read());
  }
}

// ====================================================
// MAX30102
// ====================================================

void readMAX30102() {

  if (!maxReady) {
    return;
  }

  // Drain every available FIFO sample; call this function frequently from loop().
  maxSensor.check();

  while (maxSensor.available()) {

    redValue = maxSensor.getRed();
    irValue = maxSensor.getIR();
    maxSensor.nextSample();

    maxFingerPresent = (irValue > IR_FINGER_THRESHOLD);

    if (!maxFingerPresent) {
      maxSamplesCollected = 0;
      vitalsValid = false;
      heartRateValid = 0;
      spo2Valid = 0;
      continue;
    }

    redBuffer[maxSamplesCollected] = (uint32_t)redValue;
    irBuffer[maxSamplesCollected] = (uint32_t)irValue;
    maxSamplesCollected++;

    if (maxSamplesCollected >= MAX_BUFFER_SIZE) {

      maxim_heart_rate_and_oxygen_saturation(
        irBuffer,
        MAX_BUFFER_SIZE,
        redBuffer,
        &calculatedSpO2,
        &spo2Valid,
        &calculatedHeartRate,
        &heartRateValid
      );

      vitalsValid =
        heartRateValid &&
        spo2Valid &&
        calculatedHeartRate >= 40 &&
        calculatedHeartRate <= 200 &&
        calculatedSpO2 >= 70 &&
        calculatedSpO2 <= 100;

      if (vitalsValid) {
        Serial.print("Estimated Heart Rate: ");
        Serial.print(calculatedHeartRate);
        Serial.println(" BPM");

        Serial.print("Estimated SpO2: ");
        Serial.print(calculatedSpO2);
        Serial.println(" %");
      } else {
        Serial.println("MAX30102: readings invalid/unreliable; reposition sensor.");
      }

      Serial.print("Raw RED: ");
      Serial.print(redValue);
      Serial.print(" | Raw IR: ");
      Serial.println(irValue);

      // Overlap windows by shifting half the samples to keep updating.
      for (int i = 0; i < MAX_BUFFER_SIZE / 2; i++) {
        redBuffer[i] = redBuffer[i + MAX_BUFFER_SIZE / 2];
        irBuffer[i] = irBuffer[i + MAX_BUFFER_SIZE / 2];
      }
      maxSamplesCollected = MAX_BUFFER_SIZE / 2;
    }
  }
}

// ====================================================
// CONTINUOUS HAND-SHAKING DETECTION
// ====================================================

void processVigorousMovement() {

  if (!mpuReady || alertActive) {
    shakingInProgress = false;
    return;
  }

  unsigned long now = millis();

  if (now < motionCooldownUntil) {
    return;
  }

  // Detect repeated movement using either acceleration variation
  // around 1 g or angular velocity. These are tunable prototype thresholds.
  bool shakeDetected =
    (fabs(accelerationMagnitude - 1.0) >= ACCEL_SHAKE_DEVIATION_G) ||
    (gyroMagnitude >= GYRO_SHAKE_THRESHOLD_DPS);

  if (shakeDetected) {

    if (!shakingInProgress) {
      shakingInProgress = true;
      shakeStartTime = now;
      Serial.println("HAND-SHAKING DETECTED - KEEP MOVING FOR 10 SECONDS");
    }

    lastShakeSampleTime = now;

    unsigned long shakeDuration = now - shakeStartTime;

    if (shakeDuration >= REQUIRED_SHAKE_DURATION_MS) {

      Serial.println("10 SECONDS OF CONTINUOUS HAND-SHAKING DETECTED");
      Serial.print("Acceleration magnitude: ");
      Serial.print(accelerationMagnitude, 2);
      Serial.println(" g");

      Serial.print("Gyroscope magnitude: ");
      Serial.print(gyroMagnitude, 1);
      Serial.println(" dps");

      shakingInProgress = false;
      shakeStartTime = 0;
      lastShakeSampleTime = 0;

      startMovementAlert();
      motionCooldownUntil = now + MOTION_COOLDOWN_MS;
    }
  }
  else if (
    shakingInProgress &&
    (now - lastShakeSampleTime > SHAKE_GAP_TOLERANCE_MS)
  ) {
    // Movement stopped for longer than the allowed short pause:
    // reset the 10-second timer.
    shakingInProgress = false;
    shakeStartTime = 0;
    lastShakeSampleTime = 0;
    Serial.println("HAND-SHAKING STOPPED - 10-SECOND TIMER RESET");
  }
}

// ====================================================
// START MOVEMENT ALERT
// ====================================================

void startMovementAlert() {

  if (alertActive) {
    return;
  }

  alertActive = true;
  smsSent = false;

  alertReason = "VIGOROUS MOVEMENT DETECTED";

  alertStartTime = millis();

  buzzerState = false;
  lastBuzzerTime = 0;

  systemStatus = "MOVEMENT ALERT - CANCEL WITHIN 20 SECONDS";

  digitalWrite(GREEN_LED, LOW);
  digitalWrite(RED_LED, HIGH);

  Serial.println("==============================");
  Serial.println("MOVEMENT ALARM STARTED");
  Serial.println("PRESS CANCEL WITHIN 5 SECONDS");
  Serial.println("==============================");
}

// ====================================================
// CANCEL ALERT
// ====================================================

void cancelAlert() {

  if (!alertActive) {
    return;
  }

  alertActive = false;
  smsSent = false;

  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(RED_LED, LOW);
  digitalWrite(GREEN_LED, HIGH);

  buzzerState = false;

  systemStatus = "ALERT CANCELLED";

  Serial.println("ALERT CANCELLED BY USER");

  if (Blynk.connected()) {
    Blynk.virtualWrite(V0, systemStatus);
    Blynk.virtualWrite(V5, 0);
  }
}

// ====================================================
// BUZZER AND COUNTDOWN
// ====================================================

void updateBuzzer() {

  if (!alertActive) {

    digitalWrite(BUZZER_PIN, LOW);
    return;
  }

  unsigned long now = millis();

  if (now - lastBuzzerTime >= 250) {

    lastBuzzerTime = now;

    buzzerState = !buzzerState;

    digitalWrite(
      BUZZER_PIN,
      buzzerState ? HIGH : LOW
    );
  }

  digitalWrite(RED_LED, HIGH);
  digitalWrite(GREEN_LED, LOW);

  unsigned long elapsed = now - alertStartTime;

  unsigned long remaining =
    elapsed >= CANCEL_COUNTDOWN_MS
    ? 0
    : (CANCEL_COUNTDOWN_MS - elapsed) / 1000;

  static unsigned long lastCountdownPrint = 0;

  if (now - lastCountdownPrint >= 1000) {

    lastCountdownPrint = now;

    Serial.print("SMS COUNTDOWN: ");
    Serial.print(remaining);
    Serial.println(" seconds");
  }

  if (elapsed >= CANCEL_COUNTDOWN_MS && !smsSent) {

    smsSent = true;

    Serial.println("COUNTDOWN COMPLETE");
    Serial.println("SENDING EMERGENCY SMS");

    sendEmergencySMS();

    alertActive = false;

    digitalWrite(BUZZER_PIN, LOW);
    digitalWrite(RED_LED, LOW);
    digitalWrite(GREEN_LED, HIGH);
  }
}

// ====================================================
// MANUAL SOS
// ====================================================

void triggerManualSOS() {

  if (alertActive) {
    return;
  }

  Serial.println("MANUAL SOS ACTIVATED");

  alertActive = true;
  alertReason = "MANUAL SOS EMERGENCY";

  digitalWrite(GREEN_LED, LOW);
  digitalWrite(RED_LED, HIGH);
  digitalWrite(BUZZER_PIN, HIGH);

  systemStatus = "MANUAL SOS - SENDING SMS";

  // Manual SOS sends SMS immediately.

  sendEmergencySMS();

  alertActive = false;

  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(RED_LED, LOW);
  digitalWrite(GREEN_LED, HIGH);
}

// ====================================================
// WAIT FOR GSM RESPONSE
// ====================================================

bool waitForGSMResponse(
  const char *expected,
  unsigned long timeout
) {

  String response = "";

  unsigned long start = millis();

  while (millis() - start < timeout) {

    while (GSMserial.available()) {

      char c = GSMserial.read();

      Serial.write(c);

      response += c;

      if (response.indexOf(expected) >= 0) {
        return true;
      }

      if (response.length() > 500) {
        response.remove(0, 250);
      }
    }

    delay(2);
  }

  return false;
}

// ====================================================
// SEND SMS
// ====================================================

bool sendSMS(String message) {

  Serial.println("Starting SMS submission...");

  while (GSMserial.available()) {
    GSMserial.read();
  }

  GSMserial.println("AT");

  if (!waitForGSMResponse("OK", 3000)) {
    Serial.println("GSM NOT RESPONDING");
    return false;
  }

  GSMserial.println("AT+CMEE=2");

  if (!waitForGSMResponse("OK", 3000)) {
    return false;
  }

  GSMserial.println("AT+CSCS=\"GSM\"");

  if (!waitForGSMResponse("OK", 3000)) {
    return false;
  }

  GSMserial.println("AT+CMGF=1");

  if (!waitForGSMResponse("OK", 3000)) {
    Serial.println("SMS TEXT MODE FAILED");
    return false;
  }

  GSMserial.print("AT+CMGS=\"");
  GSMserial.print(EMERGENCY_PHONE);
  GSMserial.println("\"");

  if (!waitForGSMResponse(">", 5000)) {
    Serial.println("SMS PROMPT NOT RECEIVED");
    return false;
  }

  GSMserial.print(message);
  GSMserial.write(26);

  Serial.println("Waiting for network response...");

  if (!waitForGSMResponse("+CMGS:", 20000)) {
    Serial.println("SMS SUBMISSION FAILED");
    return false;
  }

  if (!waitForGSMResponse("OK", 5000)) {
    Serial.println("SMS FINAL OK NOT RECEIVED");
    return false;
  }

  Serial.println("SMS ACCEPTED BY NETWORK");

  return true;
}

// ====================================================
// EMERGENCY SMS WITH GPS
// ====================================================

void sendEmergencySMS() {

  Serial.println("Preparing emergency SMS...");

  String message = "";

  message += "ESP32 WEARABLE EMERGENCY ALERT\n";
  message += "Alert: ";
  message += alertReason;
  message += "\n";
  message += "SEIZURE-LIKE EVENT DETECTED (MOVEMENT-BASED ALERT)\n";

  message += "Acceleration: ";
  message += String(accelerationMagnitude, 2);
  message += " g\n";

  message += "Gyro: ";
  message += String(gyroMagnitude, 1);
  message += " dps\n";

  // These are algorithm-derived estimates, not medical-grade readings.
  if (vitalsValid) {
    message += "Approx. Heart Rate: ";
    message += String(calculatedHeartRate);
    message += " BPM\n";
    message += "Approx. Oxygen Level (SpO2): ";
    message += String(calculatedSpO2);
    message += " %\n";
  } else {
    message += "Heart Rate: Not available\n";
    message += "Oxygen Level (SpO2): Not available\n";
  }

  if (
    gps.location.isValid() &&
    gps.location.age() < 30000
  ) {

    double latitude = gps.location.lat();
    double longitude = gps.location.lng();

    message += "GPS LOCATION:\n";

    message += "Latitude: ";
    message += String(latitude, 6);
    message += "\n";

    message += "Longitude: ";
    message += String(longitude, 6);
    message += "\n";

    message += "Map: https://maps.google.com/?q=";
    message += String(latitude, 6);
    message += ",";
    message += String(longitude, 6);
  }

  else {

    message += "GPS: LOCATION NOT AVAILABLE";
  }

  Serial.println(message);

  bool success = sendSMS(message);

  if (success) {

    systemStatus = "EMERGENCY SMS SUBMITTED";

    Serial.println("EMERGENCY SMS SUCCESSFUL");

    if (Blynk.connected()) {

      Blynk.logEvent(
        "possible_event",
        "Wearable emergency alert: " + alertReason
      );
    }
  }

  else {

    systemStatus = "SMS FAILED - CHECK GSM";

    Serial.println("EMERGENCY SMS FAILED");
  }

  if (Blynk.connected()) {

    Blynk.virtualWrite(V0, systemStatus);
    Blynk.virtualWrite(V5, 0);
  }
}

// ====================================================
// BLYNK UPDATE
// ====================================================

void updateBlynk() {

  if (!Blynk.connected()) {
    return;
  }

  Blynk.virtualWrite(V0, systemStatus);

  if (maxReady) {
    if (vitalsValid) {
      Blynk.virtualWrite(V8, calculatedHeartRate);
      Blynk.virtualWrite(V9, calculatedSpO2);
    } else {
      Blynk.virtualWrite(V8, 0);
      Blynk.virtualWrite(V9, 0);
    }
  }

  if (
    gps.location.isValid() &&
    gps.location.age() < 30000
  ) {

    Blynk.virtualWrite(V2, gps.location.lat());
    Blynk.virtualWrite(V3, gps.location.lng());
  }

  Blynk.virtualWrite(V4, accelerationMagnitude);
  Blynk.virtualWrite(V5, alertActive ? 1 : 0);
}

// ====================================================
// BLYNK BUTTONS
// ====================================================

// V6 = Cancel button

BLYNK_WRITE(V6) {

  if (param.asInt() == 1) {
    cancelAlert();
  }
}

// V7 = Manual SOS button

BLYNK_WRITE(V7) {

  if (param.asInt() == 1) {
    triggerManualSOS();
  }
}

// ====================================================
// SETUP
// ====================================================

void setup() {

  Serial.begin(115200);

  delay(1000);

  Serial.println();
  Serial.println("================================");
  Serial.println("ESP32 WEARABLE MOVEMENT ALERT");
  Serial.println("================================");

  pinMode(GREEN_LED, OUTPUT);
  pinMode(RED_LED, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);

  pinMode(SOS_BUTTON, INPUT_PULLUP);
  pinMode(CANCEL_BUTTON, INPUT_PULLUP);

  digitalWrite(GREEN_LED, LOW);
  digitalWrite(RED_LED, LOW);
  digitalWrite(BUZZER_PIN, LOW);

  // ---------------- I2C ----------------

  Wire.begin(21, 22);
  Wire.setClock(100000);

  // ---------------- MPU6500 ----------------

  Serial.println("Checking MPU6500...");

  mpuReady = setupMPU6500();

  Serial.println(
    mpuReady ? "MPU6500 READY" : "MPU6500 NOT FOUND"
  );

  // ---------------- MAX30102 ----------------

  Serial.println("Checking MAX30102...");

  maxReady = maxSensor.begin(
    Wire,
    I2C_SPEED_STANDARD
  );

  if (maxReady) {

    Serial.println("MAX30102 READY");

    // brightness, sample average, LED mode (2=Red+IR),
    // sample rate, pulse width, ADC range
    maxSensor.setup(0x1F, 4, 2, 100, 411, 4096);

    maxSensor.setPulseAmplitudeRed(0x1F);
    maxSensor.setPulseAmplitudeIR(0x1F);
    maxSensor.setPulseAmplitudeGreen(0);
  }

  else {

    Serial.println("MAX30102 NOT FOUND");
  }

  // ---------------- GPS ----------------

  GPSserial.begin(
    9600,
    SERIAL_8N1,
    GPS_RX,
    GPS_TX
  );

  Serial.println("GPS UART STARTED");

  // ---------------- GSM ----------------

  GSMserial.begin(
    9600,
    SERIAL_8N1,
    GSM_RX,
    GSM_TX
  );

  Serial.println("GSM UART STARTED");

  delay(1500);

  // ---------------- WIFI ----------------

  Serial.println("Connecting to WiFi...");

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, pass);

  unsigned long wifiStart = millis();

  while (
    WiFi.status() != WL_CONNECTED &&
    millis() - wifiStart < 15000
  ) {

    delay(500);
    Serial.print(".");
  }

  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {

    Serial.println("WIFI CONNECTED");

    Serial.print("IP: ");
    Serial.println(WiFi.localIP());

    Blynk.config(BLYNK_AUTH_TOKEN);
    Blynk.connect(3000);
  }

  else {

    Serial.println("WIFI NOT CONNECTED");
    Serial.println("GSM SMS CAN STILL WORK");
  }

  timer.setInterval(1000L, updateBlynk); // V8=estimated BPM, V9=estimated SpO2

  systemStatus = "WEARABLE MONITORING ACTIVE";

  digitalWrite(GREEN_LED, HIGH);

  Serial.println();
  Serial.println("================================");
  Serial.println("SYSTEM READY");
  Serial.println("10-SECOND HAND-SHAKING DETECTION ACTIVE");
  Serial.print("Shake thresholds: |acc magnitude - 1g| >= ");
  Serial.print(ACCEL_SHAKE_DEVIATION_G);
  Serial.print(" g OR gyro >= ");
  Serial.print(GYRO_SHAKE_THRESHOLD_DPS);
  Serial.println(" dps for 10 seconds.");
  Serial.println("GREEN LED: GPIO 33");
  Serial.println("BUZZER: GPIO 25");
  Serial.println("RED LED: GPIO 32");
  Serial.println("================================");
}

// ====================================================
// MAIN LOOP
// ====================================================

void loop() {

  // GPS

  updateGPS();

  // WiFi and Blynk

  if (WiFi.status() == WL_CONNECTED) {

    if (!Blynk.connected()) {
      Blynk.connect(500);
    }

    Blynk.run();
  }

  timer.run();

  unsigned long now = millis();

  // MPU6500: 50 Hz

  if (
    mpuReady &&
    now - lastMPURead >= 20
  ) {

    lastMPURead = now;

    if (readMPU6500()) {

      processVigorousMovement();

      Serial.print("ACC: ");

      Serial.print(accX, 2);
      Serial.print(", ");

      Serial.print(accY, 2);
      Serial.print(", ");

      Serial.print(accZ, 2);

      Serial.print(" | MAG: ");
      Serial.print(accelerationMagnitude, 2);

      Serial.print(" g | GYRO: ");
      Serial.print(gyroMagnitude, 1);

      Serial.println(" dps");
    }
  }

  // MAX30102 FIFO: service continuously to avoid losing samples.
  readMAX30102();

  // Physical SOS button

  if (
    digitalRead(SOS_BUTTON) == LOW &&
    now - lastSOSPress >= BUTTON_DEBOUNCE_MS
  ) {

    lastSOSPress = now;

    triggerManualSOS();
  }

  // Physical Cancel button

  if (
    digitalRead(CANCEL_BUTTON) == LOW &&
    now - lastCancelPress >= BUTTON_DEBOUNCE_MS
  ) {

    lastCancelPress = now;

    cancelAlert();
  }

  // Alarm

  updateBuzzer();

  // Normal LED status

  if (!alertActive) {

    digitalWrite(RED_LED, LOW);
    digitalWrite(GREEN_LED, HIGH);
  }
}
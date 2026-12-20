// ---------------- BLYNK CONFIGURATION ----------------
#define BLYNK_TEMPLATE_ID   "YOUR_TEMPLATE_ID"
#define BLYNK_TEMPLATE_NAME "ESP32 Wearable"
#define BLYNK_AUTH_TOKEN    "YOUR_BLYNK_AUTH_TOKEN"
#define BLYNK_PRINT Serial

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <Wire.h>
#include <TinyGPSPlus.h>
#include "MAX30105.h"

// ---------------- WIFI CONFIGURATION ----------------
char ssid[] = "YOUR_WIFI_NAME";
char pass[] = "YOUR_WIFI_PASSWORD";

// ---------------- EMERGENCY NUMBER ------------------
// Enter your number privately in international format.
const char EMERGENCY_PHONE[] = "+91XXXXXXXXXX";// change this number

// ---------------- PIN CONFIGURATION -----------------
#define I2C_SDA       21
#define I2C_SCL       22

#define GPS_RX        16
#define GPS_TX        17

#define GSM_RX        27
#define GSM_TX        26

#define GREEN_LED     33
#define RED_LED       32
#define BUZZER_PIN    25

#define SOS_BUTTON    18
#define CANCEL_BUTTON 19

// ---------------- OBJECTS ---------------------------
HardwareSerial gpsSerial(2);
HardwareSerial gsmSerial(1);

TinyGPSPlus gps;
MAX30105 particleSensor;
BlynkTimer timer;

// ---------------- MPU CONFIGURATION -----------------
#define MPU_ADDRESS 0x68

bool mpuAvailable = false;
bool maxAvailable = false;

float ax = 0, ay = 0, az = 0;
float gx = 0, gy = 0, gz = 0;
float accelerationMagnitude = 0;

uint16_t mpuWhoAmI = 0;

// ---------------- SENSOR VALUES ---------------------
long maxIR = 0;

double latitude = 0;
double longitude = 0;

bool gpsFixed = false;
bool gsmRegistered = false;

// ---------------- SYSTEM STATE -----------------------
bool alarmActive = false;
bool smsSent = false;

bool previousSOS = HIGH;
bool previousCancel = HIGH;

unsigned long lastWiFiAttempt = 0;
unsigned long lastBlynkAttempt = 0;
unsigned long lastSensorRead = 0;
unsigned long lastGPSRead = 0;
unsigned long lastBlink = 0;

bool redState = false;

// ---------------- FUNCTION DECLARATIONS --------------
bool mpuWrite(uint8_t reg, uint8_t value);
bool mpuReadBytes(uint8_t reg, uint8_t *data, uint8_t len);
bool readMPU();
void readGPS();
void readMAX30102();
void updateBlynk();
void checkButtons();
void updateAlarmOutputs();
void triggerSOS(const char *reason);
void cancelAlarm();
bool sendEmergencySMS();
bool waitForGSM(const char *expected, uint32_t timeout);
void initializeGSM();
void checkGSMRegistration();
void reconnectWiFi();
void reconnectBlynk();

// =====================================================
// MPU6500 LOW-LEVEL FUNCTIONS
// =====================================================

bool mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool mpuReadBytes(uint8_t reg, uint8_t *data, uint8_t len) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(reg);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  uint8_t received = Wire.requestFrom(
    (uint8_t)MPU_ADDRESS,
    (uint8_t)len
  );

  if (received != len) {
    return false;
  }

  for (uint8_t i = 0; i < len; i++) {
    data[i] = Wire.read();
  }

  return true;
}

bool initializeMPU() {
  uint8_t who = 0;

  if (!mpuReadBytes(0x75, &who, 1)) {
    Serial.println("MPU6500 NOT FOUND");
    return false;
  }

  Serial.print("MPU WHO_AM_I: 0x");
  Serial.println(who, HEX);

  // MPU6500 commonly reports 0x70.
  // MPU6050 commonly reports 0x68.
  if (who != 0x70 && who != 0x68 &&
      who != 0x71 && who != 0x73) {
    Serial.println("Unsupported MPU identity");
    return false;
  }

  // Wake up sensor
  mpuWrite(0x6B, 0x00);
  delay(100);

  // Accelerometer range: +/-4g
  mpuWrite(0x1C, 0x08);

  // Gyroscope range: +/-500 degrees/sec
  mpuWrite(0x1B, 0x08);

  // Digital low-pass filter
  mpuWrite(0x1A, 0x03);

  delay(100);

  Serial.println("MPU INITIALIZED");
  return true;
}

bool readMPU() {
  uint8_t data[14];

  if (!mpuReadBytes(0x3B, data, 14)) {
    return false;
  }

  int16_t rawAX = (int16_t)((data[0] << 8) | data[1]);
  int16_t rawAY = (int16_t)((data[2] << 8) | data[3]);
  int16_t rawAZ = (int16_t)((data[4] << 8) | data[5]);

  int16_t rawGX = (int16_t)((data[8] << 8) | data[9]);
  int16_t rawGY = (int16_t)((data[10] << 8) | data[11]);
  int16_t rawGZ = (int16_t)((data[12] << 8) | data[13]);

  // +/-4g: 8192 LSB/g
  // Convert to m/s2
  ax = (rawAX / 8192.0) * 9.80665;
  ay = (rawAY / 8192.0) * 9.80665;
  az = (rawAZ / 8192.0) * 9.80665;

  // +/-500 degrees/sec: 65.5 LSB/(degree/sec)
  // Convert to rad/s
  gx = (rawGX / 65.5) * 0.0174533;
  gy = (rawGY / 65.5) * 0.0174533;
  gz = (rawGZ / 65.5) * 0.0174533;

  accelerationMagnitude = sqrt(
    ax * ax + ay * ay + az * az
  );

  return true;
}

// =====================================================
// MAX30102
// =====================================================

bool initializeMAX30102() {
  if (!particleSensor.begin(Wire, I2C_SPEED_STANDARD)) {
    Serial.println("MAX30102 NOT FOUND");
    return false;
  }

  // Default sensor configuration
  particleSensor.setup();

  particleSensor.setPulseAmplitudeRed(0x1F);
  particleSensor.setPulseAmplitudeIR(0x1F);
  particleSensor.setPulseAmplitudeGreen(0);

  Serial.println("MAX30102 INITIALIZED");
  return true;
}

void readMAX30102() {
  if (!maxAvailable) return;

  maxIR = particleSensor.getIR();
}

// =====================================================
// GPS
// =====================================================

void readGPS() {
  while (gpsSerial.available()) {
    gps.encode(gpsSerial.read());
  }

  gpsFixed = gps.location.isValid() &&
             gps.location.age() < 10000;

  if (gpsFixed) {
    latitude = gps.location.lat();
    longitude = gps.location.lng();
  }
}

// =====================================================
// GSM HELPERS
// =====================================================

bool waitForGSM(const char *expected, uint32_t timeout) {
  String response = "";
  unsigned long start = millis();

  while (millis() - start < timeout) {
    while (gsmSerial.available()) {
      char c = gsmSerial.read();
      Serial.write(c);
      response += c;

      if (response.indexOf(expected) >= 0) {
        return true;
      }

      // Keep response from growing indefinitely.
      if (response.length() > 500) {
        response.remove(0, 250);
      }
    }

    delay(5);
  }

  return false;
}

void initializeGSM() {
  Serial.println("Initializing SIM800L...");

  gsmSerial.println("AT");
  delay(1000);

  gsmSerial.println("ATE0");
  delay(500);

  gsmSerial.println("AT+CMEE=2");
  delay(500);

  gsmSerial.println("AT+CSCS=\"GSM\"");
  delay(500);

  gsmSerial.println("AT+CMGF=1");
  delay(500);

  gsmSerial.println("AT+CPIN?");
  delay(1000);

  checkGSMRegistration();
}

void checkGSMRegistration() {
  gsmSerial.println("AT+CREG?");
  delay(500);

  String response = "";

  while (gsmSerial.available()) {
    response += (char)gsmSerial.read();
  }

  gsmRegistered =
    response.indexOf(",1") >= 0 ||
    response.indexOf(",5") >= 0;

  Serial.print("GSM: ");
  Serial.println(gsmRegistered ? "REGISTERED" : "NOT REGISTERED");
}

// =====================================================
// EMERGENCY SMS
// =====================================================

bool sendEmergencySMS() {
  Serial.println();
  Serial.println("Sending emergency SMS...");

  // Apply the exact settings that worked in your
  // previous SIM800L diagnostic test.
  gsmSerial.println("AT+CMEE=2");
  delay(500);

  gsmSerial.println("AT+CSCS=\"GSM\"");
  delay(500);

  gsmSerial.println("AT+CMGF=1");
  delay(500);

  // Confirm modem is ready.
  gsmSerial.println("AT");
  if (!waitForGSM("OK", 5000)) {
    Serial.println("GSM AT command failed");
    return false;
  }

  while (gsmSerial.available()) {
    gsmSerial.read();
  }

  gsmSerial.print("AT+CMGS=\"");
  gsmSerial.print(EMERGENCY_PHONE);
  gsmSerial.println("\"");

  // Wait for SMS prompt.
  if (!waitForGSM(">", 10000)) {
    Serial.println("SMS prompt not received");
    return false;
  }

  String message = "";
  message += "EMERGENCY ALERT - WEARABLE SYSTEM\n";
  message += "Manual SOS activated.\n";

  message += "Acceleration (m/s2): ";
  message += String(ax, 2) + ", ";
  message += String(ay, 2) + ", ";
  message += String(az, 2) + "\n";

  message += "Gyro (rad/s): ";
  message += String(gx, 2) + ", ";
  message += String(gy, 2) + ", ";
  message += String(gz, 2) + "\n";

  message += "MAX30102 IR: ";
  message += String(maxIR) + "\n";

  if (gpsFixed) {
    message += "Location:\n";
    message += "Latitude: ";
    message += String(latitude, 6) + "\n";
    message += "Longitude: ";
    message += String(longitude, 6) + "\n";

    message += "Google Maps:\n";
    message += "https://maps.google.com/?q=";
    message += String(latitude, 6);
    message += ",";
    message += String(longitude, 6);
  } else {
    message += "GPS: NO FIX";
  }

  gsmSerial.print(message);
  delay(500);

  // Ctrl+Z submits the SMS.
  gsmSerial.write(26);

  Serial.println("Waiting for network response...");

  bool submitted = waitForGSM("+CMGS:", 60000);

  if (!submitted) {
    Serial.println("SMS submission failed");
    return false;
  }

  // Wait for final modem OK.
  bool modemOK = waitForGSM("OK", 10000);

  if (modemOK) {
    Serial.println("SMS SUBMITTED SUCCESSFULLY");
    return true;
  }

  Serial.println("No final OK received");
  return false;
}

// =====================================================
// ALARM CONTROL
// =====================================================

void triggerSOS(const char *reason) {
  if (alarmActive) return;

  alarmActive = true;
  smsSent = false;

  Serial.println();
  Serial.println("================================");
  Serial.println("       EMERGENCY ALERT");
  Serial.println("================================");
  Serial.println(reason);

  digitalWrite(GREEN_LED, LOW);
  digitalWrite(RED_LED, HIGH);
  digitalWrite(BUZZER_PIN, HIGH);

  // Update Blynk alarm status.
  if (Blynk.connected()) {
    Blynk.virtualWrite(V5, 1);
    Blynk.logEvent(
      "possible_event",
      "Wearable SOS activated. Check the wearer."
    );
  }

  // Send only one SMS per alarm activation.
  smsSent = sendEmergencySMS();

  Serial.println("SMS result: ");
  Serial.println(smsSent ? "SUBMITTED" : "FAILED");
}

void cancelAlarm() {
  alarmActive = false;
  smsSent = false;
  redState = false;

  digitalWrite(RED_LED, LOW);
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(GREEN_LED, HIGH);

  Serial.println("ALARM CANCELLED");

  if (Blynk.connected()) {
    Blynk.virtualWrite(V5, 0);
    Blynk.virtualWrite(V0, "ALARM OFF");
  }
}

void updateAlarmOutputs() {
  if (alarmActive) {
    if (millis() - lastBlink >= 400) {
      lastBlink = millis();
      redState = !redState;

      digitalWrite(RED_LED, redState);
      digitalWrite(BUZZER_PIN, redState);
    }
  } else {
    digitalWrite(RED_LED, LOW);
    digitalWrite(BUZZER_PIN, LOW);
    digitalWrite(GREEN_LED, HIGH);
  }
}

// =====================================================
// BUTTONS
// =====================================================

void checkButtons() {
  bool currentSOS = digitalRead(SOS_BUTTON);
  bool currentCancel = digitalRead(CANCEL_BUTTON);

  // SOS pressed
  if (previousSOS == HIGH && currentSOS == LOW) {
    triggerSOS("Physical SOS button pressed");
  }

  // Cancel pressed
  if (previousCancel == HIGH && currentCancel == LOW) {
    cancelAlarm();
  }

  previousSOS = currentSOS;
  previousCancel = currentCancel;
}

// =====================================================
// BLYNK
// =====================================================

BLYNK_CONNECTED() {
  Serial.println("BLYNK CONNECTED");
  Blynk.virtualWrite(V0, "SYSTEM ONLINE");
}

void updateBlynk() {
  if (!Blynk.connected()) return;

  Blynk.virtualWrite(V0, alarmActive ? "ALARM ON" : "NORMAL");
  Blynk.virtualWrite(V1, maxIR);

  if (gpsFixed) {
    Blynk.virtualWrite(V2, latitude);
    Blynk.virtualWrite(V3, longitude);
  }

  Blynk.virtualWrite(V4, accelerationMagnitude);
  Blynk.virtualWrite(V5, alarmActive ? 1 : 0);
}

// App SOS button: configure a Blynk Button on V7.
// Use PUSH mode.
BLYNK_WRITE(V7) {
  if (param.asInt() == 1) {
    triggerSOS("Blynk application SOS button pressed");
  }
}

// App Cancel button: configure a Blynk Button on V6.
// Use PUSH mode.
BLYNK_WRITE(V6) {
  if (param.asInt() == 1) {
    cancelAlarm();
  }
}

// =====================================================
// WIFI AND BLYNK RECONNECTION
// =====================================================

void reconnectWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;

  if (millis() - lastWiFiAttempt >= 10000) {
    lastWiFiAttempt = millis();

    Serial.println("Reconnecting WiFi...");
    WiFi.disconnect();
    WiFi.begin(ssid, pass);
  }
}

void reconnectBlynk() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (Blynk.connected()) return;

  if (millis() - lastBlynkAttempt >= 5000) {
    lastBlynkAttempt = millis();

    Serial.println("Connecting to Blynk...");
    Blynk.connect(1000);
  }
}

// =====================================================
// SERIAL STATUS
// =====================================================

void printStatus() {
  Serial.println();
  Serial.println("-------- SENSOR DATA --------");

  if (mpuAvailable) {
    Serial.printf(
      "ACC (m/s2): %.2f, %.2f, %.2f\n",
      ax, ay, az
    );

    Serial.printf(
      "GYRO (rad/s): %.2f, %.2f, %.2f\n",
      gx, gy, gz
    );

    Serial.printf(
      "ACC MAGNITUDE: %.2f m/s2\n",
      accelerationMagnitude
    );
  } else {
    Serial.println("MPU: NOT AVAILABLE");
  }

  if (maxAvailable) {
    Serial.print("MAX30102 IR: ");
    Serial.println(maxIR);
  } else {
    Serial.println("MAX30102: NOT AVAILABLE");
  }

  if (gpsFixed) {
    Serial.print("GPS LAT: ");
    Serial.println(latitude, 6);

    Serial.print("GPS LONG: ");
    Serial.println(longitude, 6);
  } else {
    Serial.println("GPS: NO FIX");
  }

  Serial.print("GSM: ");
  Serial.println(gsmRegistered ? "REGISTERED" : "CHECK NETWORK");

  Serial.print("WiFi: ");
  Serial.println(
    WiFi.status() == WL_CONNECTED ? "CONNECTED" : "DISCONNECTED"
  );

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("WiFi IP: ");
    Serial.println(WiFi.localIP());

    Serial.print("WiFi RSSI: ");
    Serial.println(WiFi.RSSI());
  }

  Serial.print("BLYNK: ");
  Serial.println(Blynk.connected() ? "CONNECTED" : "DISCONNECTED");

  Serial.print("ALARM: ");
  Serial.println(alarmActive ? "ON" : "OFF");

  Serial.print("SMS: ");
  Serial.println(smsSent ? "SUBMITTED" : "NOT SUBMITTED");

  Serial.println("-----------------------------");
}

// =====================================================
// SETUP
// =====================================================

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("================================");
  Serial.println(" ESP32 WEARABLE ALERT SYSTEM");
  Serial.println("================================");

  // GPIO setup
  pinMode(GREEN_LED, OUTPUT);
  pinMode(RED_LED, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);

  pinMode(SOS_BUTTON, INPUT_PULLUP);
  pinMode(CANCEL_BUTTON, INPUT_PULLUP);

  digitalWrite(GREEN_LED, LOW);
  digitalWrite(RED_LED, LOW);
  digitalWrite(BUZZER_PIN, LOW);

  // I2C setup
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);

  Serial.println("Initializing MPU...");
  mpuAvailable = initializeMPU();

  Serial.println("Initializing MAX30102...");
  maxAvailable = initializeMAX30102();

  // GPS UART
  gpsSerial.begin(
    9600,
    SERIAL_8N1,
    GPS_RX,
    GPS_TX
  );

  Serial.println("GPS UART READY");

  // GSM UART
  gsmSerial.begin(
    9600,
    SERIAL_8N1,
    GSM_RX,
    GSM_TX
  );

  delay(2000);
  initializeGSM();

  // WiFi
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, pass);

  Serial.println("Connecting to WiFi...");

  unsigned long wifiStart = millis();

  while (WiFi.status() != WL_CONNECTED &&
         millis() - wifiStart < 15000) {
    delay(500);
    Serial.print(".");
  }

  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("WiFi connected. IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("WiFi not connected. Will retry.");
  }

  // Blynk non-blocking configuration
  Blynk.config(
    BLYNK_AUTH_TOKEN,
    "blynk.cloud",
    80
  );

  if (WiFi.status() == WL_CONNECTED) {
    Blynk.connect(5000);
  }

  digitalWrite(GREEN_LED, HIGH);

  Serial.println();
  Serial.println("SYSTEM INITIALIZATION COMPLETE");
  Serial.println("Press SOS button for emergency SMS.");
  Serial.println("Press CANCEL button to stop alarm.");
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {
  // Keep GPS data flowing.
  readGPS();

  // WiFi and Blynk
  reconnectWiFi();
  reconnectBlynk();

  if (Blynk.connected()) {
    Blynk.run();
  }

  // Read sensors every 200 ms.
  if (millis() - lastSensorRead >= 200) {
    lastSensorRead = millis();

    if (mpuAvailable) {
      if (!readMPU()) {
        Serial.println("MPU read error");
      }
    }

    readMAX30102();
  }

  // Buttons and alarm
  checkButtons();
  updateAlarmOutputs();

  // Blynk data every 2 seconds
  static unsigned long lastBlynkUpdate = 0;

  if (millis() - lastBlynkUpdate >= 2000) {
    lastBlynkUpdate = millis();
    updateBlynk();
  }

  // Serial status every 3 seconds
  static unsigned long lastPrint = 0;

  if (millis() - lastPrint >= 3000) {
    lastPrint = millis();
    printStatus();
  }

  // GSM registration check every 30 seconds
  static unsigned long lastGSMCheck = 0;

  if (millis() - lastGSMCheck >= 30000) {
    lastGSMCheck = millis();
    checkGSMRegistration();
  }

  delay(5);
}

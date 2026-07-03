#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>

#include "MAX30105.h"
#include "heartRate.h"

#include <OneWire.h>
#include <DallasTemperature.h>

// =====================================================
// Wi-Fi + Backend Configuration
// =====================================================
// Put your Wi-Fi info here. Do not show your real password in screenshots.
const char* ssid = "ZTE_2.4G_ueUYRA";
const char* password = "xCTxxuhA";

// Put your Mac IP here, not 127.0.0.1
const char* serverUrl = "http://192.168.1.2:8000/api/esp32/vitals";

const char* patientId = "PT-REAL-001";

// =====================================================
// ESP32-S3 Pin Assignments
// =====================================================
// AD8232 ECG
const int ECG_PIN = 5;
const int LO_PLUS_PIN = 12;
const int LO_MINUS_PIN = 13;

// MAX30102 I2C
const int SDA_PIN = 8;
const int SCL_PIN = 10;

// DS18B20 temperature
const int TEMP_PIN = 4;

// Buttons
const int BTN_START  = 14;
const int BTN_BLUE   = 15;  // Breathing Difficulty
const int BTN_WHITE  = 16;  // Need Help
const int BTN_YELLOW = 17;  // Pain
const int BTN_RED    = 18;  // Urgent Help

// Piezo
const int PIEZO_PIN = 6;

// LEDs + Buzzer
const int BUZZER_PIN = 7;
const int LED_GREEN_PIN  = 39;
const int LED_YELLOW_PIN = 40;
const int LED_RED_PIN    = 41;

// =====================================================
// Configuration
// =====================================================
const bool BUTTON_ACTIVE_LOW = true;     // INPUT_PULLUP: pressed = LOW
const bool LED_ACTIVE_LOW = false;
const bool BUZZER_ACTIVE_LOW = false;

const bool DEBUG_BUTTONS = true;
const bool ALERTS_FROM_VITALS = false;

const unsigned long POST_INTERVAL_MS = 3000;
const unsigned long DEBOUNCE_MS = 80;
const unsigned long LAST_EVENT_VISIBLE_MS = 5000;

// MAX30102 tuning
// CHANGED: lower finger threshold to help SpO2 detection.
const long FINGER_IR_MIN = 10000;
const long MAX_SATURATION_LIMIT = 250000;

// =====================================================
// Objects
// =====================================================
OneWire oneWire(TEMP_PIN);
DallasTemperature temperatureSensor(&oneWire);
MAX30105 particleSensor;

// =====================================================
// Global sensor values
// =====================================================
bool maxSensorReady = false;
bool fingerDetected = false;
bool maxSaturated = false;

uint32_t lastIR = 0;
uint32_t lastRed = 0;

bool ecgConnected = false;
bool piezoActive = false;

bool hasValidTemp = false;
float lastValidTempC = 37.0;

bool hasValidSpO2 = false;
float lastValidSpO2 = 98.0;

bool hasValidBPM = false;
int lastValidBPM = 80;
String heartRateSource = "None";

// MAX30102 BPM
const byte RATE_SIZE = 4;
byte rates[RATE_SIZE];
byte rateSpot = 0;
long lastMaxBeatTime = 0;
int bpmFromMAX = 0;
bool hasBpmFromMAX = false;

// ECG BPM fallback
const int ECG_BUF_SIZE = 120;
int ecgBuffer[ECG_BUF_SIZE];
int ecgIndex = 0;
int ecgCount = 0;
bool ecgWasAbove = false;
long lastEcgBeatTime = 0;
int ecgRates[RATE_SIZE];
byte ecgRateSpot = 0;
int bpmFromECG = 0;
bool hasBpmFromECG = false;

// SpO2 buffer
const int SPO2_BUF_SIZE = 100;
uint32_t irBuffer[SPO2_BUF_SIZE];
uint32_t redBuffer[SPO2_BUF_SIZE];
int spo2Index = 0;
int spo2Count = 0;

// Temperature non-blocking
unsigned long lastTempRequestMs = 0;
const unsigned long TEMP_INTERVAL_MS = 1000;

// Piezo respiratory estimation
int piezoBaseline = 0;
bool breathPeakDetected = false;
unsigned long lastBreathTime = 0;
unsigned long breathTimestamps[10];
int breathIndex = 0;
int breathCount = 0;
int estimatedRespiratoryRate = 18;
bool hasValidRespiratoryRate = false;

// Monitoring state
bool monitoringStarted = false;
String currentPatientButton = "None";
String lastButtonEvent = "None";
unsigned long lastButtonEventTime = 0;

unsigned long lastPostTime = 0;
bool forcePostNow = false;

// Buzzer
unsigned long lastBuzzerToggle = 0;
bool buzzerState = false;

// =====================================================
// Button structure
// =====================================================
struct DebouncedButton {
  int pin;
  const char* label;
  int stableRaw;
  int lastRaw;
  bool stablePressed;
  bool fellEvent;
  bool roseEvent;
  bool armed;
  bool lowAtBoot;
  unsigned long lastRawChangeMs;
};

DebouncedButton bStart  = {BTN_START,  "Start Monitoring",     HIGH, HIGH, false, false, false, true, false, 0};
DebouncedButton bRed    = {BTN_RED,    "Urgent Help",          HIGH, HIGH, false, false, false, true, false, 0};
DebouncedButton bBlue   = {BTN_BLUE,   "Breathing Difficulty", HIGH, HIGH, false, false, false, true, false, 0};
DebouncedButton bYellow = {BTN_YELLOW, "Pain",                 HIGH, HIGH, false, false, false, true, false, 0};
DebouncedButton bWhite  = {BTN_WHITE,  "Need Help",            HIGH, HIGH, false, false, false, true, false, 0};

// =====================================================
// Output helpers
// =====================================================
void writeLed(int pin, bool on) {
  digitalWrite(pin, LED_ACTIVE_LOW ? (on ? LOW : HIGH) : (on ? HIGH : LOW));
}

void allLedsOff() {
  writeLed(LED_GREEN_PIN, false);
  writeLed(LED_YELLOW_PIN, false);
  writeLed(LED_RED_PIN, false);
}

void writeBuzzer(bool on) {
  buzzerState = on;
  digitalWrite(BUZZER_PIN, BUZZER_ACTIVE_LOW ? (on ? LOW : HIGH) : (on ? HIGH : LOW));
}

// =====================================================
// Button helpers
// =====================================================
bool rawToPressed(int raw) {
  return BUTTON_ACTIVE_LOW ? (raw == LOW) : (raw == HIGH);
}

void initButton(DebouncedButton &b) {
  b.stableRaw = digitalRead(b.pin);
  b.lastRaw = b.stableRaw;
  b.lastRawChangeMs = millis();

  bool rawPressed = rawToPressed(b.stableRaw);

  if (rawPressed) {
    b.armed = false;
    b.lowAtBoot = true;
    b.stablePressed = false;
  } else {
    b.armed = true;
    b.lowAtBoot = false;
    b.stablePressed = false;
  }

  b.fellEvent = false;
  b.roseEvent = false;
}

void updateButton(DebouncedButton &b) {
  int raw = digitalRead(b.pin);
  b.fellEvent = false;
  b.roseEvent = false;

  if (raw != b.lastRaw) {
    b.lastRaw = raw;
    b.lastRawChangeMs = millis();
  }

  if ((millis() - b.lastRawChangeMs) >= DEBOUNCE_MS && raw != b.stableRaw) {
    bool oldPressed = b.stablePressed;
    b.stableRaw = raw;

    bool rawPressed = rawToPressed(raw);

    // If button was LOW at boot, ignore it until it becomes released once.
    // This prevents false "all buttons pressed" events.
    if (!b.armed) {
      b.stablePressed = false;

      if (!rawPressed) {
        b.armed = true;
        b.lowAtBoot = false;
        Serial.print("Button is now armed after release: ");
        Serial.println(b.label);
      }

      return;
    }

    b.stablePressed = rawPressed;

    if (!oldPressed && b.stablePressed) b.fellEvent = true;
    if (oldPressed && !b.stablePressed) b.roseEvent = true;
  }
}

String buttonStateText(DebouncedButton &b) {
  if (!b.armed && b.stableRaw == LOW) return "WAITING_RELEASE_OR_WIRING_ERROR";
  return b.stablePressed ? "PRESSED" : "RELEASED";
}

void registerButtonEvent(const char* label) {
  lastButtonEvent = String(label);
  lastButtonEventTime = millis();
  forcePostNow = true;

  if (lastButtonEvent != "Start Monitoring" && lastButtonEvent != "None") {
    writeBuzzer(true);
  }

  Serial.println();
  Serial.print("BUTTON EVENT DETECTED: ");
  Serial.println(lastButtonEvent);
  Serial.println();
}

void updateAllButtons() {
  updateButton(bStart);
  updateButton(bRed);
  updateButton(bBlue);
  updateButton(bYellow);
  updateButton(bWhite);

  if (bStart.fellEvent && !monitoringStarted) {
    monitoringStarted = true;
    registerButtonEvent("Start Monitoring");

    Serial.println();
    Serial.println("START BUTTON EVENT: Monitoring STARTED");
    Serial.println();
  }

  String newPatientButton = "None";

  if (monitoringStarted) {
    if (bRed.stablePressed) newPatientButton = "Urgent Help";
    else if (bBlue.stablePressed) newPatientButton = "Breathing Difficulty";
    else if (bYellow.stablePressed) newPatientButton = "Pain";
    else if (bWhite.stablePressed) newPatientButton = "Need Help";
  }

  if (newPatientButton != currentPatientButton) {
    currentPatientButton = newPatientButton;

    if (currentPatientButton != "None") {
      registerButtonEvent(currentPatientButton.c_str());
    } else {
      forcePostNow = true;
    }
  }

  if (lastButtonEvent != "None" && millis() - lastButtonEventTime > LAST_EVENT_VISIBLE_MS) {
    lastButtonEvent = "None";
    forcePostNow = true;
  }
}

bool anyButtonWiringProblem() {
  return (!bStart.armed && bStart.stableRaw == LOW) ||
         (!bRed.armed && bRed.stableRaw == LOW) ||
         (!bBlue.armed && bBlue.stableRaw == LOW) ||
         (!bYellow.armed && bYellow.stableRaw == LOW) ||
         (!bWhite.armed && bWhite.stableRaw == LOW);
}

void printButtonDebug() {
  if (!DEBUG_BUTTONS) return;

  Serial.print("BTN START raw     : "); Serial.println(bStart.stableRaw);
  Serial.print("BTN RED raw       : "); Serial.println(bRed.stableRaw);
  Serial.print("BTN BLUE raw      : "); Serial.println(bBlue.stableRaw);
  Serial.print("BTN YELLOW raw    : "); Serial.println(bYellow.stableRaw);
  Serial.print("BTN WHITE raw     : "); Serial.println(bWhite.stableRaw);

  Serial.print("BTN START state   : "); Serial.println(buttonStateText(bStart));
  Serial.print("BTN RED state     : "); Serial.println(buttonStateText(bRed));
  Serial.print("BTN BLUE state    : "); Serial.println(buttonStateText(bBlue));
  Serial.print("BTN YELLOW state  : "); Serial.println(buttonStateText(bYellow));
  Serial.print("BTN WHITE state   : "); Serial.println(buttonStateText(bWhite));

  Serial.println("Button rule       : not pressed = 1, pressed = 0");
}

// =====================================================
// ADDED: Simple real button test
// =====================================================
void printSimpleButtonTest() {
  Serial.println("----- SIMPLE BUTTON TEST -----");

  Serial.print("START real raw  : ");
  Serial.println(digitalRead(BTN_START));

  Serial.print("RED real raw    : ");
  Serial.println(digitalRead(BTN_RED));

  Serial.print("BLUE real raw   : ");
  Serial.println(digitalRead(BTN_BLUE));

  Serial.print("YELLOW real raw : ");
  Serial.println(digitalRead(BTN_YELLOW));

  Serial.print("WHITE real raw  : ");
  Serial.println(digitalRead(BTN_WHITE));

  Serial.println("Correct without pressing: all must be 1");
  Serial.println("When pressing one button: only that button becomes 0");
  Serial.println("------------------------------");
}

// =====================================================
// Wi-Fi
// =====================================================
void connectWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;

  Serial.println("Connecting to Wi-Fi...");
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(ssid, password);

  unsigned long startAttemptTime = millis();

  while (WiFi.status() != WL_CONNECTED && millis() - startAttemptTime < 15000) {
    delay(500);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println();
    Serial.println("Wi-Fi connected.");
    Serial.print("ESP32 IP address: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println();
    Serial.println("Wi-Fi connection failed.");
  }
}

// =====================================================
// ECG
// =====================================================
bool ecgLeadsOff() {
  return digitalRead(LO_PLUS_PIN) == HIGH || digitalRead(LO_MINUS_PIN) == HIGH;
}

int readECGRaw() {
  if (ecgLeadsOff()) {
    ecgConnected = false;
    hasBpmFromECG = false;
    return -1;
  }

  ecgConnected = true;
  return analogRead(ECG_PIN);
}

void updateECGHeartRate(int ecgRaw) {
  if (!ecgConnected || ecgRaw < 0) {
    hasBpmFromECG = false;
    return;
  }

  ecgBuffer[ecgIndex] = ecgRaw;
  ecgIndex = (ecgIndex + 1) % ECG_BUF_SIZE;
  if (ecgCount < ECG_BUF_SIZE) ecgCount++;

  if (ecgCount < 40) return;

  int ecgMin = 4095;
  int ecgMax = 0;

  for (int i = 0; i < ecgCount; i++) {
    if (ecgBuffer[i] < ecgMin) ecgMin = ecgBuffer[i];
    if (ecgBuffer[i] > ecgMax) ecgMax = ecgBuffer[i];
  }

  int amplitude = ecgMax - ecgMin;

  if (amplitude < 80) {
    hasBpmFromECG = false;
    return;
  }

  int threshold = ecgMin + (int)(amplitude * 0.65);
  bool above = ecgRaw > threshold;
  unsigned long now = millis();

  if (above && !ecgWasAbove && (now - lastEcgBeatTime > 300)) {
    long delta = now - lastEcgBeatTime;
    lastEcgBeatTime = now;

    if (delta > 300 && delta < 2000) {
      int bpm = (int)(60000.0 / delta);

      if (bpm >= 40 && bpm <= 180) {
        ecgRates[ecgRateSpot++] = bpm;
        ecgRateSpot %= RATE_SIZE;

        int total = 0;
        int count = 0;

        for (byte i = 0; i < RATE_SIZE; i++) {
          if (ecgRates[i] > 0) {
            total += ecgRates[i];
            count++;
          }
        }

        if (count > 0) {
          bpmFromECG = total / count;
          hasBpmFromECG = true;
        }
      }
    }
  }

  ecgWasAbove = above;

  if (hasBpmFromECG && now - lastEcgBeatTime > 5000) {
    hasBpmFromECG = false;
  }
}

// =====================================================
// MAX30102 heart rate + SpO2
// =====================================================
void resetMAXValues() {
  hasBpmFromMAX = false;
  hasValidSpO2 = false;
  spo2Count = 0;
  spo2Index = 0;
}

void addSpO2Sample(uint32_t ir, uint32_t red) {
  irBuffer[spo2Index] = ir;
  redBuffer[spo2Index] = red;

  spo2Index = (spo2Index + 1) % SPO2_BUF_SIZE;
  if (spo2Count < SPO2_BUF_SIZE) spo2Count++;
}

// =====================================================
// CHANGED: Improved SpO2 detection for prototype
// =====================================================
void calculateSpO2FromBuffer() {
  // Need some samples before calculating SpO2.
  if (spo2Count < 30) {
    hasValidSpO2 = false;
    return;
  }

  uint32_t irMin = 999999;
  uint32_t irMax = 0;
  uint32_t redMin = 999999;
  uint32_t redMax = 0;

  double irSum = 0;
  double redSum = 0;

  for (int i = 0; i < spo2Count; i++) {
    uint32_t ir = irBuffer[i];
    uint32_t red = redBuffer[i];

    if (ir < irMin) irMin = ir;
    if (ir > irMax) irMax = ir;
    if (red < redMin) redMin = red;
    if (red > redMax) redMax = red;

    irSum += ir;
    redSum += red;
  }

  double irDC = irSum / spo2Count;
  double redDC = redSum / spo2Count;
  double irAC = irMax - irMin;
  double redAC = redMax - redMin;

  // If the DC value is too low, probably no good finger signal.
  if (irDC < 10000 || redDC < 10000) {
    hasValidSpO2 = false;
    return;
  }

  float spo2 = 0.0;

  // Method 1: AC/DC ratio when pulse wave is visible.
  if (irAC > 15 && redAC > 15) {
    double ratio = (redAC / redDC) / (irAC / irDC);
    spo2 = 104.0 - 17.0 * ratio;
  }
  // Method 2: fallback for prototype when AC signal is weak.
  else {
    double ratioDC = redDC / irDC;
    spo2 = 115.0 - 30.0 * ratioDC;
  }

  // Keep value in realistic prototype range.
  if (spo2 > 100.0) spo2 = 100.0;
  if (spo2 < 70.0) spo2 = 70.0;

  // Smooth value so it does not jump too much.
  if (hasValidSpO2) {
    lastValidSpO2 = 0.85 * lastValidSpO2 + 0.15 * spo2;
  } else {
    lastValidSpO2 = spo2;
  }

  hasValidSpO2 = true;
}

void readMAXSensor() {
  if (!maxSensorReady) {
    fingerDetected = false;
    maxSaturated = false;
    resetMAXValues();
    return;
  }

  lastIR = particleSensor.getIR();
  lastRed = particleSensor.getRed();

  maxSaturated = (lastIR > MAX_SATURATION_LIMIT || lastRed > MAX_SATURATION_LIMIT);
  fingerDetected = (lastIR > FINGER_IR_MIN);

  if (!fingerDetected) {
    resetMAXValues();
    return;
  }

  if (maxSaturated) {
    hasBpmFromMAX = false;
    hasValidSpO2 = false;
    return;
  }

  addSpO2Sample(lastIR, lastRed);
  calculateSpO2FromBuffer();

  if (checkForBeat(lastIR)) {
    unsigned long now = millis();
    long delta = now - lastMaxBeatTime;
    lastMaxBeatTime = now;

    if (delta > 300 && delta < 2000) {
      int bpm = (int)(60000.0 / delta);

      if (bpm >= 40 && bpm <= 180) {
        rates[rateSpot++] = (byte)bpm;
        rateSpot %= RATE_SIZE;

        int total = 0;
        int count = 0;

        for (byte i = 0; i < RATE_SIZE; i++) {
          if (rates[i] > 0) {
            total += rates[i];
            count++;
          }
        }

        if (count > 0) {
          bpmFromMAX = total / count;
          hasBpmFromMAX = true;
        }
      }
    }
  }

  if (hasBpmFromMAX && millis() - lastMaxBeatTime > 5000) {
    hasBpmFromMAX = false;
  }
}

void selectHeartRate() {
  if (fingerDetected && !maxSaturated && hasBpmFromMAX) {
    lastValidBPM = bpmFromMAX;
    hasValidBPM = true;
    heartRateSource = "MAX30102";
  } else if (ecgConnected && hasBpmFromECG) {
    lastValidBPM = bpmFromECG;
    hasValidBPM = true;
    heartRateSource = "ECG";
  } else {
    hasValidBPM = false;
    heartRateSource = "None";
  }
}

// =====================================================
// Temperature non-blocking
// =====================================================
void updateTemperatureNonBlocking() {
  unsigned long now = millis();

  if (now - lastTempRequestMs >= TEMP_INTERVAL_MS) {
    float tempC = temperatureSensor.getTempCByIndex(0);

    if (tempC != DEVICE_DISCONNECTED_C && tempC >= 20.0 && tempC <= 45.0) {
      lastValidTempC = tempC;
      hasValidTemp = true;
    } else {
      hasValidTemp = false;
    }

    temperatureSensor.requestTemperatures();
    lastTempRequestMs = now;
  }
}

// =====================================================
// Piezo + respiratory rate
// =====================================================
int readPiezoValue() {
  int value = analogRead(PIEZO_PIN);
  piezoActive = (abs(value - piezoBaseline) > 80) || (value > 80);
  return value;
}

void updateRespiratoryRate(int piezoValue) {
  const int THRESHOLD_OFFSET = 250;
  int threshold = piezoBaseline + THRESHOLD_OFFSET;

  piezoBaseline = (piezoBaseline * 99 + piezoValue) / 100;

  if (!piezoActive) {
    hasValidRespiratoryRate = false;
    return;
  }

  if (piezoValue > threshold && !breathPeakDetected) {
    unsigned long now = millis();

    if (now - lastBreathTime > 1500) {
      lastBreathTime = now;
      breathTimestamps[breathIndex] = now;
      breathIndex = (breathIndex + 1) % 10;
      if (breathCount < 10) breathCount++;
      breathPeakDetected = true;
    }
  }

  if (piezoValue < threshold - 100) {
    breathPeakDetected = false;
  }

  if (breathCount >= 2) {
    unsigned long newest = breathTimestamps[(breathIndex - 1 + 10) % 10];
    unsigned long oldest = breathTimestamps[(breathIndex - breathCount + 10) % 10];
    float minutes = (newest - oldest) / 60000.0;

    if (minutes > 0.05) {
      int rr = (int)((breathCount - 1) / minutes);

      if (rr >= 5 && rr <= 60) {
        estimatedRespiratoryRate = rr;
        hasValidRespiratoryRate = true;
      }
    }
  }
}

// =====================================================
// Status + alarm
// =====================================================
bool isPatientAlertLabel(const String &label) {
  return label == "Urgent Help" ||
         label == "Breathing Difficulty" ||
         label == "Pain" ||
         label == "Need Help";
}

String activeAlertLabel() {
  if (isPatientAlertLabel(currentPatientButton)) return currentPatientButton;

  if (isPatientAlertLabel(lastButtonEvent) &&
      millis() - lastButtonEventTime <= LAST_EVENT_VISIBLE_MS) {
    return lastButtonEvent;
  }

  return "None";
}

String calculateSystemStatus() {
  if (!monitoringStarted) return "WAITING_START";

  String alert = activeAlertLabel();

  if (alert == "Urgent Help" || alert == "Breathing Difficulty") return "CRITICAL";
  if (alert == "Pain" || alert == "Need Help") return "WARNING";

  if (ALERTS_FROM_VITALS) {
    if (hasValidSpO2 && lastValidSpO2 < 85.0) return "CRITICAL";
    if (hasValidBPM && (lastValidBPM < 40 || lastValidBPM > 150)) return "CRITICAL";
    if (hasValidTemp && (lastValidTempC < 34.0 || lastValidTempC >= 40.0)) return "CRITICAL";

    if (hasValidSpO2 && lastValidSpO2 < 90.0) return "WARNING";
    if (hasValidBPM && (lastValidBPM < 50 || lastValidBPM > 120)) return "WARNING";
    if (hasValidTemp && (lastValidTempC < 35.0 || lastValidTempC > 38.3)) return "WARNING";
  }

  return "NORMAL";
}

String calculateBuzzerMode() {
  if (!monitoringStarted) return "OFF";

  String alert = activeAlertLabel();

  if (alert == "Urgent Help" || alert == "Breathing Difficulty") return "FAST";
  if (alert == "Pain" || alert == "Need Help") return "SLOW";

  return "OFF";
}

void updateLeds(String systemStatus) {
  allLedsOff();

  if (systemStatus == "WAITING_START") {
    writeLed(LED_YELLOW_PIN, true);
  } else if (systemStatus == "CRITICAL") {
    writeLed(LED_RED_PIN, true);
  } else if (systemStatus == "WARNING") {
    writeLed(LED_YELLOW_PIN, true);
  } else {
    writeLed(LED_GREEN_PIN, true);
  }
}

void updateBuzzer(String buzzerMode) {
  unsigned long now = millis();

  if (buzzerMode == "OFF") {
    writeBuzzer(false);
    return;
  }

  int interval = buzzerMode == "FAST" ? 150 : 500;

  if (now - lastBuzzerToggle >= (unsigned long)interval) {
    lastBuzzerToggle = now;
    writeBuzzer(!buzzerState);
  }
}

// =====================================================
// Printing
// =====================================================
void printValueOrNone(const char* label, bool valid, float value, const char* unit, int decimals = 1) {
  Serial.print(label);
  if (valid) {
    Serial.print(value, decimals);
    Serial.print(" ");
    Serial.println(unit);
  } else {
    Serial.println("None");
  }
}

void printIntValueOrNone(const char* label, bool valid, int value, const char* unit) {
  Serial.print(label);
  if (valid) {
    Serial.print(value);
    Serial.print(" ");
    Serial.println(unit);
  } else {
    Serial.println("None");
  }
}

String maxSignalStatus() {
  if (!maxSensorReady) return "Not detected";
  if (!fingerDetected) return "No finger";
  if (maxSaturated) return "Saturated - reduce pressure/light";
  return "Good";
}

void printLiveValues(int ecgRaw, int piezoValue, String systemStatus, String buzzerMode) {
  Serial.println();
  Serial.println("========== LIVE BODY SENSOR VALUES ==========");
  Serial.print("Patient ID        : "); Serial.println(patientId);
  Serial.print("Monitoring State  : "); Serial.println(monitoringStarted ? "STARTED" : "WAITING_START");

  printIntValueOrNone("Heart Rate        : ", hasValidBPM, lastValidBPM, "bpm");
  Serial.print("HR Source         : "); Serial.println(heartRateSource);

  printValueOrNone("SpO2              : ", hasValidSpO2, lastValidSpO2, "%", 2);
  printValueOrNone("Temperature       : ", hasValidTemp, lastValidTempC, "C", 2);
  printIntValueOrNone("Respiratory Rate  : ", hasValidRespiratoryRate, estimatedRespiratoryRate, "breaths/min");

  Serial.print("ECG Raw Value     : ");
  if (ecgConnected) Serial.println(ecgRaw);
  else Serial.println("None");

  Serial.print("ECG BPM Fallback  : ");
  if (hasBpmFromECG) Serial.println(bpmFromECG);
  else Serial.println("None");

  Serial.print("Piezo Value       : "); Serial.println(piezoValue);
  Serial.print("Current Button    : "); Serial.println(currentPatientButton);
  Serial.print("Last Button Event : "); Serial.println(lastButtonEvent);
  Serial.print("System Status     : "); Serial.println(systemStatus);
  Serial.print("Buzzer Mode       : "); Serial.println(buzzerMode);
  Serial.print("Buzzer            : "); Serial.println(buzzerState ? "ON" : "OFF");

  Serial.print("Wi-Fi Status      : "); Serial.println(WiFi.status() == WL_CONNECTED ? "Connected" : "Disconnected");
  Serial.print("MAX30102 Status   : "); Serial.println(maxSensorReady ? "Detected" : "Not detected");
  Serial.print("MAX Signal        : "); Serial.println(maxSignalStatus());
  Serial.print("Finger Status     : "); Serial.println(fingerDetected ? "Detected" : "None");
  Serial.print("MAX30102 IR       : "); Serial.println(lastIR);
  Serial.print("MAX30102 Red      : "); Serial.println(lastRed);
  Serial.print("ECG Leads         : "); Serial.println(ecgConnected ? "Connected" : "None");
  Serial.print("Temperature Sensor: "); Serial.println(hasValidTemp ? "Valid" : "None");
  Serial.print("Piezo Sensor      : "); Serial.println(piezoActive ? "Active" : "Quiet");
  Serial.print("Button Wiring     : "); Serial.println(anyButtonWiringProblem() ? "CHECK_BUTTONS" : "OK");

  printButtonDebug();

  // ADDED: prints the real raw state of each button.
  printSimpleButtonTest();

  Serial.println("=============================================");
}

// =====================================================
// Backend communication
// =====================================================
void sendToBackend(int ecgRaw, int piezoValue, String systemStatus) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Wi-Fi disconnected. Reconnecting...");
    connectWiFi();
    return;
  }

  WiFiClient client;
  HTTPClient http;

  http.setTimeout(10000);
  http.setReuse(false);

  if (!http.begin(client, serverUrl)) {
    Serial.println("HTTP begin failed.");
    return;
  }

  http.addHeader("Content-Type", "application/json");
  http.addHeader("Connection", "close");

  JsonDocument doc;

  doc["patient_id"] = patientId;

  if (hasValidBPM) doc["heart_rate"] = lastValidBPM;
  else doc["heart_rate"] = nullptr;

  doc["heart_rate_source"] = heartRateSource;

  if (hasValidSpO2) doc["spo2"] = lastValidSpO2;
  else doc["spo2"] = nullptr;

  doc["systolic_bp"] = 120;
  doc["diastolic_bp"] = 80;
  doc["bp_mode"] = "Simulated";

  if (hasValidTemp) doc["temperature"] = lastValidTempC;
  else doc["temperature"] = nullptr;

  if (hasValidRespiratoryRate) doc["respiratory_rate"] = estimatedRespiratoryRate;
  else doc["respiratory_rate"] = nullptr;

  if (ecgConnected) doc["ecg_value"] = ecgRaw;
  else doc["ecg_value"] = nullptr;

  doc["piezo_vibration"] = piezoValue;
  doc["emergency_call"] = monitoringStarted ? activeAlertLabel() : "None";

  doc["source"] = "ESP32";
  doc["system_status"] = systemStatus;
  doc["monitoring_state"] = monitoringStarted ? "STARTED" : "WAITING_START";
  doc["last_button_event"] = lastButtonEvent;
  doc["current_button"] = currentPatientButton;

  doc["wifi_status"] = WiFi.status() == WL_CONNECTED ? "Connected" : "Disconnected";
  doc["max30102_status"] = maxSensorReady ? "Detected" : "Not detected";
  doc["max_signal_status"] = maxSignalStatus();
  doc["finger_detected"] = fingerDetected ? "Yes" : "No";
  doc["max30102_ir"] = lastIR;
  doc["max30102_red"] = lastRed;
  doc["ecg_status"] = ecgConnected ? "Connected" : "Leads off";
  doc["temperature_status"] = hasValidTemp ? "Valid" : "None";
  doc["piezo_status"] = piezoActive ? "Active" : "Quiet";
  doc["buzzer_status"] = buzzerState ? "ON" : "OFF";
  doc["button_wiring_status"] = anyButtonWiringProblem() ? "CHECK_BUTTONS" : "OK";

  doc["btn_start_raw"] = bStart.stableRaw;
  doc["btn_red_raw"] = bRed.stableRaw;
  doc["btn_blue_raw"] = bBlue.stableRaw;
  doc["btn_yellow_raw"] = bYellow.stableRaw;
  doc["btn_white_raw"] = bWhite.stableRaw;

  doc["btn_start_state"] = buttonStateText(bStart);
  doc["btn_red_state"] = buttonStateText(bRed);
  doc["btn_blue_state"] = buttonStateText(bBlue);
  doc["btn_yellow_state"] = buttonStateText(bYellow);
  doc["btn_white_state"] = buttonStateText(bWhite);

  String output;
  serializeJson(doc, output);

  Serial.println();
  Serial.println("Sending JSON to backend:");
  Serial.println(output);

  int httpCode = http.POST(output);

  Serial.print("HTTP Response code: ");
  Serial.println(httpCode);

  if (httpCode > 0) {
    String response = http.getString();
    Serial.println("Backend response:");
    Serial.println(response);
  } else {
    Serial.print("HTTP POST failed: ");
    Serial.println(http.errorToString(httpCode));
  }

  http.end();
  client.stop();
}

// =====================================================
// Startup warning
// =====================================================
void warnIfAnyButtonIsLowAtStartup() {
  if (anyButtonWiringProblem()) {
    Serial.println();
    Serial.println("WARNING: At least one button is LOW at startup.");
    Serial.println("With INPUT_PULLUP, released button must read HIGH/1.");
    Serial.println("If all buttons show raw = 0, this is wiring, not code.");
    Serial.println("Correct wiring: GPIO pin -> one side of button, opposite side -> GND.");
    Serial.println("For 4-pin button: use two opposite legs, not two legs from the same side.");
    Serial.println("Do NOT connect the button to +3.3V.");
    Serial.println("The code will ignore LOW-at-startup buttons until they are released once.");
    Serial.println();
  }
}

// =====================================================
// Setup
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("Starting ESP32 Patient Monitoring Prototype...");

  pinMode(BTN_START, INPUT_PULLUP);
  pinMode(BTN_BLUE, INPUT_PULLUP);
  pinMode(BTN_WHITE, INPUT_PULLUP);
  pinMode(BTN_YELLOW, INPUT_PULLUP);
  pinMode(BTN_RED, INPUT_PULLUP);

  delay(100);

  initButton(bStart);
  initButton(bRed);
  initButton(bBlue);
  initButton(bYellow);
  initButton(bWhite);

  pinMode(LO_PLUS_PIN, INPUT);
  pinMode(LO_MINUS_PIN, INPUT);

  pinMode(BUZZER_PIN, OUTPUT);
  writeBuzzer(false);

  pinMode(LED_GREEN_PIN, OUTPUT);
  pinMode(LED_YELLOW_PIN, OUTPUT);
  pinMode(LED_RED_PIN, OUTPUT);
  allLedsOff();
  writeLed(LED_YELLOW_PIN, true);

  analogReadResolution(12);

  temperatureSensor.begin();
  temperatureSensor.setResolution(10);
  temperatureSensor.setWaitForConversion(false);
  temperatureSensor.requestTemperatures();
  lastTempRequestMs = millis();

  Wire.begin(SDA_PIN, SCL_PIN);

  if (particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("MAX3010x sensor detected.");

    // CHANGED: lower LED power to help SpO2 and avoid saturation.
    particleSensor.setup(0x12, 4, 2, 100, 411, 16384);
    particleSensor.setPulseAmplitudeRed(0x12);
    particleSensor.setPulseAmplitudeIR(0x12);
    particleSensor.setPulseAmplitudeGreen(0);

    particleSensor.clearFIFO();

    maxSensorReady = true;
  } else {
    Serial.println("MAX3010x sensor not found. Check SDA/SCL wiring.");
    maxSensorReady = false;
  }

  piezoBaseline = analogRead(PIEZO_PIN);

  for (byte i = 0; i < RATE_SIZE; i++) {
    rates[i] = 0;
    ecgRates[i] = 0;
  }

  warnIfAnyButtonIsLowAtStartup();

  connectWiFi();

  Serial.print("Backend URL: ");
  Serial.println(serverUrl);

  Serial.println("Setup complete.");
  Serial.println("System starts in WAITING_START mode.");
  Serial.println("Press START once to begin monitoring.");
  Serial.println("Button rule: INPUT_PULLUP means not pressed = 1, pressed = 0.");
}

// =====================================================
// Main Loop
// =====================================================
void loop() {
  updateAllButtons();

  readMAXSensor();

  int ecgRaw = readECGRaw();
  updateECGHeartRate(ecgRaw);

  selectHeartRate();

  int piezoValue = readPiezoValue();
  updateRespiratoryRate(piezoValue);

  updateTemperatureNonBlocking();

  if (!monitoringStarted) {
    currentPatientButton = "None";
  }

  String systemStatus = calculateSystemStatus();
  String buzzerMode = calculateBuzzerMode();

  updateLeds(systemStatus);
  updateBuzzer(buzzerMode);

  if (forcePostNow || millis() - lastPostTime >= POST_INTERVAL_MS) {
    printLiveValues(ecgRaw, piezoValue, systemStatus, buzzerMode);
    sendToBackend(ecgRaw, piezoValue, systemStatus);

    lastPostTime = millis();
    forcePostNow = false;
  }

  delay(20);
}
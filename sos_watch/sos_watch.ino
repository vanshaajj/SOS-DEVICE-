/*
  ===========================================================
  SOS WATCH - Fall Detection + SOS Button + Pulse Monitoring
  ===========================================================
  Hardware:
    - Arduino Nano V3
    - MAX30100 Pulse Oximeter (I2C)
    - MPU6500 Accelerometer/Gyro (I2C)
    - SIM900A GSM Modem (TTL, SoftwareSerial)
    - NEO-6M GPS Module (SoftwareSerial)
    - 2-pin tact switch (SOS button)
    - 10mm buzzer
    - 5mm RGB LED (Common Anode)

  Libraries required (install via Library Manager):
    - TinyGPS++            by Mikal Hart
    - MAX30100lib           ("arduino-MAX30100" by OXullo Intersecans)
    (Wire.h and SoftwareSerial.h are built in)

  IMPORTANT HARDWARE NOTES - READ BEFORE WIRING:
    1. SIM900A needs 2A peak current at ~4.0V. DO NOT power it from
       the Arduino 5V pin or USB - it will brown out / reset randomly.
       Use a dedicated Li-ion (3.7-4.2V) supply or a 4V/2A regulated
       source, with a large capacitor (1000uF+) across its power pins.
    2. MAX30100 and MPU6500 both sit on the same I2C bus (A4=SDA,
       A5=SCL) - they use different addresses so this is fine.
    3. GPS and GSM are both SoftwareSerial - only one can "listen"
       at a time on a Nano. The code switches with .listen() when
       needed, so this is handled for you, but don't add a third
       SoftwareSerial device.
    4. RGB LED is COMMON ANODE - common pin goes to 5V, and each
       color pin is active LOW. The code already accounts for this.
  ===========================================================
*/

#include <Wire.h>
#include <SoftwareSerial.h>
#include <TinyGPS++.h>
#include <MAX30100_PulseOximeter.h>

// ---------------- PIN DEFINITIONS ----------------
#define SOS_BUTTON_PIN   4
#define BUZZER_PIN       6
#define LED_R_PIN        9
#define LED_G_PIN        10
#define LED_B_PIN        11

#define GPS_RX_PIN       3   // Nano pin <- GPS TX
#define GPS_TX_PIN       2   // Nano pin -> GPS RX (rarely used)
#define GSM_RX_PIN       8   // Nano pin <- SIM900A TX
#define GSM_TX_PIN       7   // Nano pin -> SIM900A RX

#define MPU6500_ADDR     0x68

// ---------------- OBJECTS ----------------
SoftwareSerial gpsSerial(GPS_RX_PIN, GPS_TX_PIN);
SoftwareSerial gsmSerial(GSM_RX_PIN, GSM_TX_PIN);
TinyGPSPlus gps;
PulseOximeter pox;

// ---------------- CONFIG - EDIT THESE ----------------
const char ADMIN_NUMBER[] = "+917060070013";   // <-- put admin's number here

const float FALL_FREEFALL_THRESHOLD = 0.4;     // g-force, near-zero = free fall
const float FALL_IMPACT_THRESHOLD   = 2.5;     // g-force, spike = impact
const unsigned long FALL_WINDOW_MS  = 1000;    // must impact within this window

const uint8_t HR_LOW_LIMIT   = 40;             // bpm
const uint8_t HR_HIGH_LIMIT  = 140;            // bpm
const uint8_t SPO2_LOW_LIMIT = 90;             // %

const unsigned long SMS_COOLDOWN_MS = 30000UL; // don't spam SMS, 30s gap min

// ---------------- STATE ----------------
bool freeFallDetected = false;
unsigned long freeFallTime = 0;
unsigned long lastSMSTime = 0;
bool lastButtonState = HIGH;

void onBeatDetected() {
  // called by MAX30100 lib on each heartbeat - optional debug hook
}

void setup() {
  Serial.begin(9600);        // USB debug monitor
  gpsSerial.begin(9600);
  gsmSerial.begin(9600);

  pinMode(SOS_BUTTON_PIN, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_R_PIN, OUTPUT);
  pinMode(LED_G_PIN, OUTPUT);
  pinMode(LED_B_PIN, OUTPUT);

  digitalWrite(BUZZER_PIN, LOW);
  setLED(0, 255, 0);         // green = safe, on boot

  Wire.begin();

  Serial.println(F("Initializing MPU6500..."));
  initMPU6500();

  Serial.println(F("Initializing MAX30100..."));
  if (!pox.begin()) {
    Serial.println(F("MAX30100 init FAILED - check wiring"));
  } else {
    pox.setIRLedCurrent(MAX30100_LED_CURR_7_6MA);
    pox.setOnBeatDetectedCallback(onBeatDetected);
  }

  initGSM();

  Serial.println(F("SOS Watch ready."));
}

void loop() {
  pox.update();
  readGPSData();
  checkSOSButton();
  checkFallDetection();
  checkPulse();
}

// ================= FALL DETECTION (MPU6500) =================

void initMPU6500() {
  Wire.beginTransmission(MPU6500_ADDR);
  Wire.write(0x6B);   // PWR_MGMT_1
  Wire.write(0x00);   // wake up the sensor
  Wire.endTransmission();

  Wire.beginTransmission(MPU6500_ADDR);
  Wire.write(0x1C);   // ACCEL_CONFIG
  Wire.write(0x00);   // +/- 2g range
  Wire.endTransmission();
}

float getAccelMagnitude() {
  Wire.beginTransmission(MPU6500_ADDR);
  Wire.write(0x3B);   // ACCEL_XOUT_H register
  Wire.endTransmission(false);
  Wire.requestFrom((int)MPU6500_ADDR, 6);

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();

  float axg = ax / 16384.0;   // convert raw to g (for +/-2g range)
  float ayg = ay / 16384.0;
  float azg = az / 16384.0;

  return sqrt(axg * axg + ayg * ayg + azg * azg);
}

void checkFallDetection() {
  float accelMag = getAccelMagnitude();

  if (!freeFallDetected) {
    if (accelMag < FALL_FREEFALL_THRESHOLD) {
      freeFallDetected = true;
      freeFallTime = millis();
    }
  } else {
    if (millis() - freeFallTime > FALL_WINDOW_MS) {
      freeFallDetected = false;              // window expired, no impact seen
    } else if (accelMag > FALL_IMPACT_THRESHOLD) {
      freeFallDetected = false;
      triggerAlert("Fall Detected");
    }
  }
}

// ================= SOS BUTTON =================

void checkSOSButton() {
  bool state = digitalRead(SOS_BUTTON_PIN);
  if (state == LOW && lastButtonState == HIGH) {
    delay(50);                                // debounce
    if (digitalRead(SOS_BUTTON_PIN) == LOW) {
      triggerAlert("SOS Button Pressed");
    }
  }
  lastButtonState = state;
}

// ================= PULSE MONITORING (MAX30100) =================

void checkPulse() {
  static unsigned long lastCheck = 0;
  if (millis() - lastCheck < 2000) return;    // check every 2s
  lastCheck = millis();

  float heartRate = pox.getHeartRate();
  float spo2 = pox.getSpO2();

  if (heartRate > 0) {                        // 0 = no finger / no valid reading
    Serial.print(F("HR: ")); Serial.print(heartRate);
    Serial.print(F(" SpO2: ")); Serial.println(spo2);

    if (heartRate < HR_LOW_LIMIT || heartRate > HR_HIGH_LIMIT || spo2 < SPO2_LOW_LIMIT) {
      triggerAlert("Abnormal Pulse/SpO2");
    }
  }
}

// ================= LED =================

void setLED(uint8_t r, uint8_t g, uint8_t b) {
  // Common Anode RGB LED -> logic is inverted (0 = full brightness)
  analogWrite(LED_R_PIN, 255 - r);
  analogWrite(LED_G_PIN, 255 - g);
  analogWrite(LED_B_PIN, 255 - b);
}

// ================= ALERT HANDLING =================

void triggerAlert(const char* reason) {
  Serial.print(F("ALERT: "));
  Serial.println(reason);

  setLED(255, 0, 0);          // red = danger
  soundBuzzer();

  if (millis() - lastSMSTime > SMS_COOLDOWN_MS) {
    sendSMSAlert(reason);
    lastSMSTime = millis();
  }

  delay(3000);                // hold red state briefly so it's noticeable
  setLED(0, 255, 0);          // back to green = safe
}

void soundBuzzer() {
  for (int i = 0; i < 5; i++) {
    digitalWrite(BUZZER_PIN, HIGH);
    delay(200);
    digitalWrite(BUZZER_PIN, LOW);
    delay(200);
  }
}

// ================= GPS =================

void readGPSData() {
  gpsSerial.listen();
  while (gpsSerial.available() > 0) {
    gps.encode(gpsSerial.read());
  }
}

// ================= GSM / SMS =================

void initGSM() {
  gsmSerial.listen();
  delay(1000);
  sendATCommand("AT", 1000);
  sendATCommand("AT+CMGF=1", 1000);           // SMS text mode
}

void sendATCommand(const char* cmd, unsigned int waitMs) {
  gsmSerial.println(cmd);
  delay(waitMs);
  while (gsmSerial.available()) {
    Serial.write(gsmSerial.read());            // echo module response to monitor
  }
}

void sendSMSAlert(const char* reason) {
  gsmSerial.listen();

  char msg[160];
  char latStr[12], lngStr[12];

  if (gps.location.isValid()) {
    dtostrf(gps.location.lat(), 1, 6, latStr);
    dtostrf(gps.location.lng(), 1, 6, lngStr);
    snprintf(msg, sizeof(msg),
      "SOS WATCH ALERT: %s\nLocation: https://maps.google.com/?q=%s,%s",
      reason, latStr, lngStr);
  } else {
    snprintf(msg, sizeof(msg),
      "SOS WATCH ALERT: %s\nGPS location not available yet.",
      reason);
  }

  gsmSerial.print("AT+CMGS=\"");
  gsmSerial.print(ADMIN_NUMBER);
  gsmSerial.println("\"");
  delay(500);
  gsmSerial.print(msg);
  delay(200);
  gsmSerial.write(26);        // Ctrl+Z sends the message
  delay(3000);

  Serial.println(F("SMS sent."));
}

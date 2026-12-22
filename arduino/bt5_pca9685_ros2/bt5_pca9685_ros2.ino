/*
 * BT5 5-DOF Robotic Arm + Gripper — Live ROS 2 Serial Controller
 * Hardware: Arduino Uno + PCA9685 16-Channel 12-bit PWM Servo Driver
 *
 * Library required (Arduino Library Manager):
 *   "Adafruit PWM Servo Driver Library" by Adafruit
 *
 * Wiring:
 *   Arduino Uno  ->  PCA9685
 *   A4 (SDA)     ->  SDA
 *   A5 (SCL)     ->  SCL
 *   5V           ->  VCC  (logic power ONLY)
 *   GND          ->  GND  (MUST share common ground with external servo PSU!)
 *   External 5V-6V (3A-5A) PSU -> V+ and GND screw terminal on PCA9685
 *
 * PCA9685 Channel mapping:
 *   CH 0 -> joint1 (Base yaw)
 *   CH 1 -> joint2 (Shoulder pitch)
 *   CH 2 -> joint3 (Elbow pitch)
 *   CH 3 -> joint4 (Wrist roll)
 *   CH 4 -> joint5 (Wrist pitch)
 *   CH 5 -> gripper (optional)
 *
 * Serial protocol (115200 baud, newline terminated):
 *   "a0,a1,a2,a3,a4\n"     -> target angles in degrees (0..180)
 *   "a0,a1,a2,a3,a4,a5\n"  -> includes gripper on CH 5
 *   "HOME\n"               -> smoothly return all servos to home
 *   "STATUS\n"             -> print current & target angles
 *   "PING\n"               -> replies "PONG"
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);

const uint8_t NUM_SERVOS = 6;  // 5 arm joints + 1 optional gripper
const float SERVO_FREQ = 50.0; // Standard analog/digital servo frequency (Hz)

// PCA9685 channels for joint1..joint5, gripper
const uint8_t SERVO_CH[NUM_SERVOS] = {0, 1, 2, 3, 4, 5};

// Pulse width calibration in microseconds (adjust for your MG90S/SG90/MG996R)
// Typical MG90S/SG90: 500..2400 us  |  Typical safe range: 600..2400 us
const uint16_t SERVO_MIN_US[NUM_SERVOS] = {550, 550, 550, 550, 550, 600};
const uint16_t SERVO_MAX_US[NUM_SERVOS] = {2450, 2450, 2450, 2450, 2450, 2300};

// Mechanical calibration offsets (added to commanded degrees; 0 = nominal)
const float SERVO_OFFSET_DEG[NUM_SERVOS] = {0, 0, 0, 0, 0, 0};

// Direction multiplier: +1 normal, -1 reversed (matches physical mounting)
const int8_t SERVO_DIR[NUM_SERVOS] = {1, 1, 1, 1, 1, 1};

// Safe software angle limits (degrees)
const float SERVO_MIN_DEG[NUM_SERVOS] = {5, 10, 10, 5, 5, 20};
const float SERVO_MAX_DEG[NUM_SERVOS] = {175, 170, 170, 175, 175, 160};

// Home pose (degrees)
const float HOME_DEG[NUM_SERVOS] = {90, 90, 90, 90, 90, 90};

// Smooth motion speed limit (degrees per second)
const float MAX_SPEED_DPS = 120.0;

float currentDeg[NUM_SERVOS];
float targetDeg[NUM_SERVOS];
unsigned long lastUpdateMs = 0;

char lineBuf[96];
uint8_t lineLen = 0;

// Convert angle (0..180 deg) to PCA9685 pulse microseconds and write
void writeServoRaw(uint8_t i, float logicalDeg) {
  float clamped = constrain(logicalDeg, SERVO_MIN_DEG[i], SERVO_MAX_DEG[i]);
  float physDeg = 90.0f + SERVO_DIR[i] * (clamped - 90.0f) + SERVO_OFFSET_DEG[i];
  physDeg = constrain(physDeg, 0.0f, 180.0f);

  uint16_t us = (uint16_t)(
    SERVO_MIN_US[i] + (physDeg / 180.0f) * (SERVO_MAX_US[i] - SERVO_MIN_US[i])
  );
  pca.writeMicroseconds(SERVO_CH[i], us);
}

void goHome() {
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    targetDeg[i] = HOME_DEG[i];
  }
}

void printStatus() {
  Serial.print(F("CURR: "));
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    Serial.print(currentDeg[i], 1);
    if (i + 1 < NUM_SERVOS) Serial.print(',');
  }
  Serial.print(F(" | TGT: "));
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    Serial.print(targetDeg[i], 1);
    if (i + 1 < NUM_SERVOS) Serial.print(',');
  }
  Serial.println();
}

void handleLine(char *line) {
  // Trim leading spaces
  while (*line == ' ' || *line == '\t') line++;
  if (*line == '\0') return;

  if (strcasecmp(line, "PING") == 0) {
    Serial.println(F("PONG"));
    return;
  }
  if (strcasecmp(line, "HOME") == 0) {
    goHome();
    Serial.println(F("OK HOME"));
    return;
  }
  if (strcasecmp(line, "STATUS") == 0) {
    printStatus();
    return;
  }

  // Parse CSV angle list: a0,a1,a2,a3,a4[,a5]
  float parsed[NUM_SERVOS];
  uint8_t count = 0;
  char *tok = strtok(line, ",");
  while (tok != NULL && count < NUM_SERVOS) {
    parsed[count++] = atof(tok);
    tok = strtok(NULL, ",");
  }

  if (count >= 5) {
    for (uint8_t i = 0; i < count; i++) {
      targetDeg[i] = constrain(parsed[i], SERVO_MIN_DEG[i], SERVO_MAX_DEG[i]);
    }
  } else {
    Serial.println(F("ERR expected 5 or 6 comma-separated angles"));
  }
}

void readSerialNonBlocking() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      lineBuf[lineLen] = '\0';
      handleLine(lineBuf);
      lineLen = 0;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      // Overflow guard
      lineLen = 0;
    }
  }
}

void updateServosSmooth() {
  unsigned long now = millis();
  if (now - lastUpdateMs < 10) return;  // 100 Hz smooth interpolation loop
  float dt = (now - lastUpdateMs) / 1000.0f;
  lastUpdateMs = now;
  float maxStep = MAX_SPEED_DPS * dt;

  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    float diff = targetDeg[i] - currentDeg[i];
    if (fabs(diff) > 0.05f) {
      if (fabs(diff) <= maxStep) {
        currentDeg[i] = targetDeg[i];
      } else {
        currentDeg[i] += (diff > 0 ? maxStep : -maxStep);
      }
      writeServoRaw(i, currentDeg[i]);
    }
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin();

  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(SERVO_FREQ);
  delay(20);

  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    currentDeg[i] = HOME_DEG[i];
    targetDeg[i] = HOME_DEG[i];
    writeServoRaw(i, HOME_DEG[i]);
    delay(60);  // Stagger startup current draw
  }

  lastUpdateMs = millis();
  Serial.println(F("BT5_READY"));
}

void loop() {
  readSerialNonBlocking();
  updateServosSmooth();
}

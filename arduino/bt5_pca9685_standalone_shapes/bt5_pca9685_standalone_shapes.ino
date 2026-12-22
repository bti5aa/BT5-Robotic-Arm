/*
 * BT5 5-DOF Robotic Arm — Standalone Shape Drawing Firmware (NO PC/ROS required!)
 * Hardware: Arduino Uno + PCA9685 16-Channel PWM Servo Driver
 *
 * Uses exact IK-verified waypoints exported from bt5_urdf/urdf/robot.urdf
 * (stored in PROGMEM via bt5_waypoints.h so Arduino Uno SRAM stays tiny!).
 *
 * Library required (Arduino Library Manager):
 *   "Adafruit PWM Servo Driver Library" by Adafruit
 *
 * Serial Monitor Commands (115200 baud, Newline):
 *   C  -> Draw BIG Circle (18 cm diameter)
 *   S  -> Draw BIG Square (18 x 18 cm)
 *   Y  -> Write BIG Letter Y (18 cm tall)
 *   M  -> Write BIG Letter M (18 cm tall)
 *   H  -> Write BIG Letter H (18 cm tall)
 *   W  -> Write BIG "Y M H" side-by-side (34 x 18 cm)
 *   A  -> Demo ALL shapes (Circle -> Square -> Y M H)
 *   0  -> Return to HOME (90 deg on all servos)
 *   J<ch>=<deg>  -> Manual calibration (e.g., J0=90, J1=110)
 *   G=<deg>      -> Set gripper servo CH 5 (e.g., G=60 close, G=120 open)
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "bt5_waypoints.h"

Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);

const uint8_t NUM_ARM = 5;
const uint8_t GRIPPER_CH = 5;
const float SERVO_FREQ = 50.0;

// PCA9685 channel map for joint1..joint5
const uint8_t SERVO_CH[NUM_ARM] = {0, 1, 2, 3, 4};

// Pulse calibration (microseconds) — adjust if your servo stops early/late
const uint16_t SERVO_MIN_US[6] = {550, 550, 550, 550, 550, 600};
const uint16_t SERVO_MAX_US[6] = {2450, 2450, 2450, 2450, 2450, 2300};

// Mechanical calibration offsets (deg) and direction (+1 / -1)
const float SERVO_OFFSET_DEG[NUM_ARM] = {0, 0, 0, 0, 0};
const int8_t SERVO_DIR[NUM_ARM] = {1, 1, 1, 1, 1};

// Optional gripper servo position (holds pen firmly!)
const float GRIPPER_PEN_ANGLE = 75.0f;

// Interpolation speed (degrees per second)
const float SPEED_DPS = 90.0f;
const uint16_t STEP_DELAY_MS = 15;

float currDeg[NUM_ARM] = {90, 90, 90, 90, 90};
char cmdBuf[32];
uint8_t cmdLen = 0;

void writeChannel(uint8_t chIdx, float deg) {
  deg = constrain(deg, 0.0f, 180.0f);
  uint16_t us = (uint16_t)(
    SERVO_MIN_US[chIdx] + (deg / 180.0f) * (SERVO_MAX_US[chIdx] - SERVO_MIN_US[chIdx])
  );
  uint8_t pcaCh = (chIdx < NUM_ARM) ? SERVO_CH[chIdx] : GRIPPER_CH;
  pca.writeMicroseconds(pcaCh, us);
}

void writeJoint(uint8_t i, float logicalDeg) {
  float phys = 90.0f + SERVO_DIR[i] * (logicalDeg - 90.0f) + SERVO_OFFSET_DEG[i];
  writeChannel(i, phys);
}

// Smoothly move all 5 joints together using linear interpolation
void moveSmoothTo(const float tgt[NUM_ARM], float speedDps) {
  float maxDiff = 0.0f;
  for (uint8_t i = 0; i < NUM_ARM; i++) {
    float d = fabs(tgt[i] - currDeg[i]);
    if (d > maxDiff) maxDiff = d;
  }
  if (maxDiff < 0.2f) return;

  float totalSec = maxDiff / max(10.0f, speedDps);
  uint16_t steps = max((uint16_t)1, (uint16_t)((totalSec * 1000.0f) / STEP_DELAY_MS));

  float startDeg[NUM_ARM];
  for (uint8_t i = 0; i < NUM_ARM; i++) startDeg[i] = currDeg[i];

  for (uint16_t s = 1; s <= steps; s++) {
    float t = (float)s / (float)steps;
    // Smooth cosine easing for gentle starts/stops
    float ease = 0.5f - 0.5f * cosf(PI * t);
    for (uint8_t i = 0; i < NUM_ARM; i++) {
      currDeg[i] = startDeg[i] + ease * (tgt[i] - startDeg[i]);
      writeJoint(i, currDeg[i]);
    }
    delay(STEP_DELAY_MS);
  }
}

void goHome() {
  float home[NUM_ARM] = {90, 90, 90, 90, 90};
  Serial.println(F("-> HOME"));
  moveSmoothTo(home, 60.0f);
}

void playShape(const Bt5Waypoint *arr, uint16_t len, const __FlashStringHelper *label) {
  Serial.print(F("-> Drawing "));
  Serial.print(label);
  Serial.print(F(" ("));
  Serial.print(len);
  Serial.println(F(" pts)"));

  Bt5Waypoint wp;
  float tgt[NUM_ARM];
  for (uint16_t k = 0; k < len; k++) {
    memcpy_P(&wp, &arr[k], sizeof(Bt5Waypoint));
    for (uint8_t i = 0; i < NUM_ARM; i++) {
      tgt[i] = (float)wp.j[i];
    }
    // Faster when pen is up (retract/reposition), steady when drawing
    float spd = wp.pen_down ? SPEED_DPS : (SPEED_DPS * 1.15f);
    moveSmoothTo(tgt, spd);
  }
  Serial.println(F("   Done!"));
}

void printMenu() {
  Serial.println(F("\n=== BT5 Robotic Arm (PCA9685 Standalone) ==="));
  Serial.println(F("C: Big Circle   S: Big Square"));
  Serial.println(F("Y: Big Y        M: Big M        H: Big H"));
  Serial.println(F("W: Big Y M H    A: Demo All     0: Home"));
  Serial.println(F("Calibrate: J0=90 .. J4=90 | Gripper: G=75"));
}

void handleCmd(char *cmd) {
  while (*cmd == ' ' || *cmd == '\t') cmd++;
  if (*cmd == '\0') return;

  // Manual calibration: J<idx>=<deg>
  if ((cmd[0] == 'J' || cmd[0] == 'j') && cmd[2] == '=') {
    int idx = cmd[1] - '0';
    if (idx >= 0 && idx < NUM_ARM) {
      float deg = constrain(atof(cmd + 3), 0.0f, 180.0f);
      float tgt[NUM_ARM];
      for (uint8_t i = 0; i < NUM_ARM; i++) tgt[i] = currDeg[i];
      tgt[idx] = deg;
      moveSmoothTo(tgt, 60.0f);
      Serial.print(F("Set J")); Serial.print(idx); Serial.print(F(" = ")); Serial.println(deg, 1);
      return;
    }
  }

  // Gripper angle: G=<deg>
  if ((cmd[0] == 'G' || cmd[0] == 'g') && cmd[1] == '=') {
    float deg = constrain(atof(cmd + 2), 0.0f, 180.0f);
    writeChannel(GRIPPER_CH, deg);
    Serial.print(F("Set Gripper = ")); Serial.println(deg, 1);
    return;
  }

  char c = toupper(cmd[0]);
  switch (c) {
    case 'C': playShape(SHAPE_CIRCLE, SHAPE_CIRCLE_LEN, F("CIRCLE")); break;
    case 'S': playShape(SHAPE_SQUARE, SHAPE_SQUARE_LEN, F("SQUARE")); break;
    case 'Y': playShape(SHAPE_Y, SHAPE_Y_LEN, F("LETTER Y")); break;
    case 'M': playShape(SHAPE_M, SHAPE_M_LEN, F("LETTER M")); break;
    case 'H': playShape(SHAPE_H, SHAPE_H_LEN, F("LETTER H")); break;
    case 'W': playShape(SHAPE_YMH, SHAPE_YMH_LEN, F("Y M H")); break;
    case 'A':
      playShape(SHAPE_CIRCLE, SHAPE_CIRCLE_LEN, F("CIRCLE"));
      delay(1200);
      playShape(SHAPE_SQUARE, SHAPE_SQUARE_LEN, F("SQUARE"));
      delay(1200);
      playShape(SHAPE_YMH, SHAPE_YMH_LEN, F("Y M H"));
      delay(1200);
      goHome();
      break;
    case '0': goHome(); break;
    case '?': printMenu(); break;
    default:
      Serial.println(F("Unknown command. Send '?' for menu."));
      break;
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin();

  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(SERVO_FREQ);
  delay(20);

  for (uint8_t i = 0; i < NUM_ARM; i++) {
    writeJoint(i, currDeg[i]);
    delay(80);
  }
  writeChannel(GRIPPER_CH, GRIPPER_PEN_ANGLE);

  printMenu();
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      cmdBuf[cmdLen] = '\0';
      handleCmd(cmdBuf);
      cmdLen = 0;
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    } else {
      cmdLen = 0;
    }
  }
}

// RDC subtasks 1, 2+3 and 4 in one program. Single file for PlatformIO: src/main.cpp.
// ESP32-S3, TB6612FNG, 8-sensor IR bar, 5 x VL53L0X (LL, LEFT, FRONT, RIGHT, RR), TCS34725,
// SSD1306, arm and claw servos. Red button = GPIO 21, green button = GPIO 18.
//
// START-UP (task 1's set-up, with the start screen added after its colour screen):
//   1. Colour sensor unplugged / switched off -> the ToFs get their addresses (task 1), then
//      task 2+3's two extra ToFs, LL and RR (see setupTask23Tofs() at the bottom).
//   2. Plug the colour sensor in (green = skip).
//   3. Colour screen (task 1): red = next colour, green = ok. Task 4 uses this colour too.
//   4. START SCREEN: red = next start task, green = ok.
//        1   -> task 1, then task 2+3, then task 4
//        2+3 -> task 2+3, then task 4
//        4   -> task 4 only
//   5. Start at 1: task 1's own start screen (creep time), green = start.
//      Start at 2+3 or 4: the run starts 1 s after green is released.
//
// The tasks run one after the other with no button press in between:
//   - task 2+3 starts when task 1 has finished (its return_end()),
//   - task 4 starts when task 2+3 has stopped at its white line. If task 2+3 stops any other way
//     (red button = B2, FRONT stop, a timeout, entry failed), the run ends there.
// Task 4's colour = task 1's ballColour: the colour picked on the colour screen or, with SENSOR,
//   the colour task 1 read from the ball. Starting at 2+3 or 4 there is no reading, so pick
//   RED / GREEN / BLUE then (SENSOR: task 4 stops with "no colour").
// After the run the robot stays stopped; press reset (EN) for a new run.
//
// Each task's code is unchanged, in its own namespace (t1, t23, t4), so no names clash. The new
// code is at the bottom (RUN ORDER): the start screen, the hand-over between the tasks, and the
// parts of each task's own setup() that the hand-over needs.

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <VL53L0X.h>
#include <VL53L1X.h>
#include <Adafruit_TCS34725.h>
#include <ESP32Servo.h>
#include <stdio.h>
#include <stdarg.h>
#include <math.h>

#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif
#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 2
#endif


// #####################################################################
// #####################################################################
// ##
// ##  TASK 1 - grid search, ball pick-up and colour, exit at END
// ##  (task-1 code, unchanged, inside namespace t1)
// ##
// #####################################################################
// #####################################################################
namespace t1 {

// RDC subtask 1: grid search, ball pick-up and colour, exit at END.
// Legged robot, ESP32-S3, TB6612FNG, 8-sensor IR bar, VL53L0X/VL53L1X ToFs, TCS34725, SSD1306.

void motorsOff();
void motors(int pin1, int pin2, int pin3, int pin4);
float readTofCm(uint8_t i);
char detectColor();

// Colour detection
#define MIN_CLEAR 200        // clear channel below this = nothing in front of the sensor
#define MARGIN    1.15       // winning channel must beat both others by 15%
#define WB_R 1.173           // white-balance gains
#define WB_G 1.0
#define WB_B 1.124

bool task1Done = false;

// =====================================================================
//  PINS
// =====================================================================
const int redb   = 21;       // buttons, INPUT_PULLUP, pressed = LOW
const int greenb = 18;

const int lmotf   = 15;      // TB6612FNG: left = motor B, right = motor A
const int lmotb   = 14;
const int rmotf   = 11;
const int rmotb   = 12;
const int lmotspd = 13;
const int rmotspd = 10;

const int sensor_count = 8;  // IR bar, left -> right
const int IR_sensors[sensor_count] = {39, 40, 41, 42, 47, 46, 19, 20};

enum TofModel : uint8_t { TOF_NONE = 0, TOF_L0X = 1, TOF_L1X = 2 };
const uint8_t TOF_FRONT = 0, TOF_LEFT = 1, TOF_RIGHT = 2;
const uint8_t tofXshut[3] = {1, 2, 3};
const uint8_t tofAddr[3]  = {0x32, 0x30, 0x31};
const uint8_t unusedXshut[2] = {8, 9};   // ToF #4 / #5: held LOW so they stay off the bus
TofModel tofType[3] = {TOF_NONE, TOF_NONE, TOF_NONE};

const int i2c_sda = 4;
const int i2c_scl = 5;

const int arm_pin  = 16;
const int claw_pin = 17;
const int buzzer   = 38;

// =====================================================================
//  TUNING
// =====================================================================
int baseSpeed = 150;

const int arm_lower   = 155;
const int arm_upper   = 50;
const int claw_closed = 0;
const int claw_open   = 55;

float kp = 0.6;
float ki = 0.0;
float kd = 20;
const float weights[sensor_count] = {-1500, -650, -125, -50, 50, 125, 650, 1500};

const int  minSpeed   = 90;
const int  maxSpeed   = 250;
const int  creepSpeed = 180;
const int  turnSpeed  = 150;
const int  alignSpeed = 150;      // pivot speed when centring

// Turns. Patterns are written left -> right: leftmost bit = sensor 0.
const uint8_t leftTurnStopMask  = 0b00111100;   // a turn stops when any of these sees the new line
const uint8_t rightTurnStopMask = 0b00001110;
const uint8_t l0SearchStopMask  = 0b00011100;   // search, right turn at L0 only: stops when any of these sees the line
const uint8_t l0ReturnStopMask  = 0b00011111;   // ball at L0, return right turn at M0 only: same, sensors 4-8 (1-based)
const unsigned long turnLeaveMinMs = 350;       // minimum spin before looking for the new line
const unsigned long leftBlindMs    = 1000;      // return path, left turns at leftBlindAt: extra blind spin
const char* const   leftBlindAt    = "R0R1";
const unsigned long p1SkipMs       = 3000;      // ball at L0 return right turn at M0, ball at L1 return right turn at L0,
                                                // and search right turn at L0 only:
                                                // still in phase 1 this long and a stop-pattern sensor sees a line = the new line
const unsigned long turnTimeout    = 8000;
const unsigned long alignTimeout   = 4000;

// Creep = walk forward onto the cross before turning
unsigned long creepMs = 1750;                   // start value; red button on the start screen changes it
const unsigned long creepMinMs   = 1000;        // red button cycles creepMs from creepMinMs to creepMaxMs
const unsigned long creepMaxMs   = 1800;
const unsigned long creepStepMs  = 50;
const unsigned long shortCreepMs = 400;         // turns on the crosses in shortCreepAt
const char* const   shortCreepAt = "M0L0";
const unsigned long startCreepMs = 800;         // right turn onto the START line
const unsigned long m0CreepMs    = 1000;        // search, right turn at M0 detected as a cross (line end: shortCreepMs)

// Search only, after the turn on M0: reverse back to the M0 T
const unsigned long tBackMaxMs = 2000;          // safety limit for that reverse
const int m0TSensors = 4;                       // T found when at least this many sensors see the line

// Cross detection
const int crossConfirm = 3;                     // readings in a row with >= 4 sensors = a cross
const unsigned long crossLockMs = 2000;         // no cross counted this long after a cross / turn
const unsigned long m0LockMs    = 3000;         // search, leg M0 -> L0 only (after the reverse to the M0 T)
const char* const rearmBallAt = "L0L1";         // return path for these balls: detector armed when the lock ends
const unsigned long m0LostMs = 300;             // no line this long right after a crossing = line end (past the T)

// Ball
const float         ballStopCm    = 8.5;        // search stops when the averaged front reading is below this
const int           TOF_AVG_N     = 5;
const float         grabCm        = 7.5;        // final approach: grab below this
const float         backOffCm     = 15.0;       // back up to this before centring
const unsigned long backOffMaxMs  = 3000;
const unsigned long approachMaxMs = 6000;
const uint8_t grabCentred[] = {0b00111000, 0b00011100, 0b00011000};   // line counts as centred
const int           grabTries     = 3;          // colour sensor reads NONE after a grab = grab again, up to this many grabs

// Return path
const unsigned long backTimeout = 8000;         // reverse to the last cross after the grab
const int           backConfirm = 4;            // readings in a row with >= 4 sensors = the cross behind
const unsigned long backReadMs  = 30;
const unsigned long nodeMs      = 5000;         // usual time from one cross to the next
const unsigned long skipNodeMs  = 7000;         // a leg longer than this = a cross was missed
const unsigned long l0UpMaxMs   = 20000;        // ball at L0: safety limits
const unsigned long l0RowMaxMs  = 20000;
const unsigned long l0BarLockMs = 1000;         // ball at L0: ignore crossings this long after the left turn
const uint8_t       l0BarMask   = 0b10000001;   // ball at L0: L2 = a crossing that reaches both these end sensors,
const unsigned long l0BarWindowMs = 600;        // each end within this time of the other (not needed at the same time)
const int           l0EndConfirm  = 2;          // an end counts after this many readings in a row
const unsigned long m0LostCreepMs = 900;        // ball at L0: creep before the left turn at the top T

const unsigned long exitTimeout  = 20000;
const unsigned long lineEndMs    = 600;         // no line this long = end of the line at END
const unsigned long startTimeout = 15000;
const int   tofMaxMM     = 2000;
const int   front_thresh = 1;                   // cm, wall stop on the final run

// =====================================================================
//  STATE
// =====================================================================
bool rearmAtUnlock = false;
unsigned long legMs = 0;
bool hasTcs = false;
char ballColour = 'N';          // kept for subtask 4
const char colourChoices[4] = {'R', 'G', 'B', 'S'};   // colour screen: 'S' = read it with the sensor
char manualColour = 'S';
bool onJunction = false;

Servo servo_arm;
Servo servo_claw;
VL53L0X tofL0[3];
VL53L1X tofL1[3];
Adafruit_SSD1306 display(128, 64, &Wire, -1);
Adafruit_TCS34725 tcs = Adafruit_TCS34725(TCS34725_INTEGRATIONTIME_600MS, TCS34725_GAIN_16X);

uint16_t out;
int count = 0;
float weighted = 0;

// Sensor i -> bit (7 - i); count = sensors on the line
uint16_t readsensors() {
  out = 0;
  weighted = 0;
  count = 0;
  for (int i = 0; i < sensor_count; i++) {
    out <<= 1;
    if (!digitalRead(IR_sensors[i])) {
      out |= 1;
      weighted += weights[i];
      count++;
    }
  }
  delay(5);
  return out;
}

// =====================================================================
//  OLED
// =====================================================================
uint16_t lastR = 0, lastG = 0, lastB = 0, lastC = 0;
bool colourRead = false;

const char* colourName(char c) {
  switch (c) {
    case 'R': return "RED";
    case 'G': return "GREEN";
    case 'B': return "BLUE";
    default:  return "NONE";
  }
}

// "> target" in big text, a note under it; after the pickup also the colour and raw R/G/B/C
void showStatus(const char *target, const char *note) {
  char line[22];
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(0, 0);
  display.print("> ");
  display.print(target);
  display.setTextSize(1);
  display.setCursor(0, 18);
  display.print(note);
  if (colourRead) {
    display.setTextSize(2);
    display.setCursor(0, 32);
    display.print(colourName(ballColour));
    display.setTextSize(1);
    display.setCursor(0, 48);
    if (hasTcs) {
      snprintf(line, sizeof(line), "R%u G%u B%u", lastR, lastG, lastB);
      display.print(line);
      display.setCursor(0, 56);
      snprintf(line, sizeof(line), "C%u", lastC);
      display.print(line);
    } else {
      display.print("no colour sensor");
    }
  }
  display.display();
}

void oled(const char *line1, const char *line2) {
  display.clearDisplay();
  display.setCursor(0, 0);
  display.println(line1);
  display.println(line2);
  display.display();
}

// =====================================================================
//  MOTION
// =====================================================================
void clawOperation() {
  servo_arm.write(arm_upper);
  servo_claw.write(claw_closed);
  for (int i = claw_closed; i <= claw_open; i++)  { servo_claw.write(i); delay(20); }   // open
  for (int i = arm_upper;   i <= arm_lower; i++)  { servo_arm.write(i);  delay(20); }   // lower
  delay(500);
  for (int i = claw_open;   i >= claw_closed; i--) { servo_claw.write(i); delay(20); }  // grip
  for (int i = arm_lower;   i >= arm_upper;   i--) { servo_arm.write(i);  delay(20); }  // raise
}

float error = 0;
float last_error = 0;
float integral = 0;
float derivative = 0;
float correction = 0;
int lspeed = 0;
int rspeed = 0;

void front_pid() {
  readsensors();
  if (count > 0) error = weighted / count;
  else           error = last_error;
  integral += error;
  derivative = error - last_error;
  correction = kp * error + ki * integral + kd * derivative;
  last_error = error;
  lspeed = constrain((int)(baseSpeed + correction), minSpeed, maxSpeed);
  rspeed = constrain((int)(baseSpeed - correction), minSpeed, maxSpeed);
  analogWrite(lmotspd, lspeed);
  analogWrite(rmotspd, rspeed);
  delay(30);
}

// True once per cross: crossConfirm readings in a row with >= 4 sensors; re-arms on <= 2
int crossHits = 0;
bool junctionEdge() {
  if (count >= 4) {
    if (!onJunction && ++crossHits >= crossConfirm) { onJunction = true; crossHits = 0; return true; }
  } else {
    crossHits = 0;
    if (count <= 2) onJunction = false;
  }
  return false;
}

void creepForward(unsigned long ms) {
  motors(lmotf, rmotf, rmotb, lmotb);
  analogWrite(lmotspd, creepSpeed);
  analogWrite(rmotspd, creepSpeed);
  delay(ms);
  motorsOff();
  delay(50);
}

// Phase 1 (only if a line goes straight on): spin until the old line has left the leave pattern.
// Optional blind spin. Phase 2: spin until a stop-pattern sensor sees the new line.
// stopOverride != 0 replaces the left / right stop pattern for this turn.
// p1MaxMs > 0: still in phase 1 after p1MaxMs and a stop-pattern sensor sees a line = the new line, turn ends.
bool spinToLine(bool left, bool lineAhead, unsigned long blindMs = 0, uint8_t stopOverride = 0,
                unsigned long p1MaxMs = 0) {
  if (left) motors(lmotb, rmotf, rmotb, lmotf);
  else      motors(lmotf, rmotb, rmotf, lmotb);
  analogWrite(lmotspd, turnSpeed);
  analogWrite(rmotspd, turnSpeed);

  unsigned long t0 = millis();
  bool ok = true;

  const uint8_t stopMask  = stopOverride ? stopOverride : (left ? leftTurnStopMask : rightTurnStopMask);
  const uint8_t leaveMask = (left ? 0b11111100 : 0b00111111) | stopMask;
  bool found = false;
  while (lineAhead && ((readsensors() & leaveMask) || millis() - t0 < turnLeaveMinMs)) {
    if (p1MaxMs && millis() - t0 >= p1MaxMs && (out & stopMask)) { found = true; break; }
    if (millis() - t0 > turnTimeout) { ok = false; break; }
  }

  unsigned long tb = millis();
  while (ok && !found && millis() - tb < blindMs) {
    if (millis() - t0 > turnTimeout) { ok = false; break; }
    delay(5);
  }

  while (ok && !found && !(readsensors() & stopMask)) {
    if (millis() - t0 > turnTimeout) { ok = false; break; }
  }

  motorsOff();
  delay(100);
  motors(lmotf, rmotf, rmotb, lmotb);
  return ok;
}

// After a turn: pivot until the middle two sensors are on the line (up to 3 tries)
bool centreOnLine() {
  unsigned long t0 = millis();
  for (int tries = 0; tries < 3; tries++) {
    readsensors();
    if (out & 0b00011000) return true;
    if (count == 0) return false;
    bool lineOnLeft = __builtin_popcount(out & 0b11110000) > __builtin_popcount(out & 0b00001111);
    if (lineOnLeft) motors(lmotb, rmotf, rmotb, lmotf);
    else            motors(lmotf, rmotb, rmotf, lmotb);
    analogWrite(lmotspd, alignSpeed);
    analogWrite(rmotspd, alignSpeed);
    while (!(readsensors() & 0b00011000)) {
      if (millis() - t0 > alignTimeout) { motorsOff(); return false; }
      if (count == 0) break;
    }
    motorsOff();
    delay(100);
  }
  readsensors();
  return (out & 0b00011000) != 0;
}

bool frontBlocked() { return readTofCm(TOF_FRONT) < front_thresh; }

// Grab, read the colour; NONE = grab again (up to grabTries grabs). Then carry on either way.
// ballColour = the colour chosen on the colour screen (SENSOR: the last reading).
void grabBall(const char *node) {
  char note[22];
  char seen = 'N';
  motorsOff();
  delay(100);
  for (int i = 1; i <= grabTries; i++) {
    if (i > 1) {
      snprintf(note, sizeof(note), "no colour: grab %d/%d", i, grabTries);
      showStatus(node, note);
    }
    clawOperation();
    seen = detectColor();                                      // raw R/G/B/C shown on the OLED
    if (seen != 'N' || !hasTcs) break;
  }
  ballColour = (manualColour != 'S') ? manualColour : seen;
}

// =====================================================================
//  GRID
//
//   END
//    |
//  --+------+------+--   row 2    L2   M2*  R2*
//    |      |      |
//    +------+------+     row 1    L1*  M1*  R1*
//    |      |      |
//  --+------+------+--   row 0    L0*  M0*  R0
//                  |
//                START            * = possible ball spot
//
//  Search from R0 facing N: R1, R2, M2, M1, M0, L0, L1 (the front ToF checks every leg).
//  Ball seen on leg k: line up, grab, reverse onto the cross we came from (still facing the
//  ball), then returnRoute[k]: first letter = turn there, then one letter per cross.
//  S = straight on, L / R = turn with a line straight ahead, l / r = turn with nothing ahead.
// =====================================================================
const char searchActs[] = "SlLSrRS";
const char* const legEnd[7] = {"R1", "R2", "M2", "M1", "M0", "L0", "L1"};

const char* const returnRoute[7] = {
  "LSR",       // ball R1: R0 L, M0 S, L0 R
  "LSr",       // ball R2: R1 L, M1 S, L1 r
  "LRSr",      // ball M2: R2 L, R1 R, M1 S, L1 r
  "RR",        // ball M1: M2 R, L2 R
  "Rr",        // ball M0: M1 R, L1 r
  "RLr",       // ball L0: not used, see returnFromL0()
  "RSLSlSR",   // ball L1: L0 R, M0 S, R0 L, R1 S, R2 l, M2 S, L2 R
};

// On a crossing line: both sides equal, so the side branch can't pull the PID
void crossStraight() {
  analogWrite(lmotspd, baseSpeed);
  analogWrite(rmotspd, baseSpeed);
  delay(30);
}

// Front ToF moving average (cm); a missing reading counts as 400
float tofHist[TOF_AVG_N];
int   tofHistIdx = 0;
float lastFrontAvg = 400;
void resetFrontAvg() {
  for (int i = 0; i < TOF_AVG_N; i++) tofHist[i] = 400;
  tofHistIdx = 0;
  lastFrontAvg = 400;
}
float frontAvgCm() {
  tofHist[tofHistIdx] = readTofCm(TOF_FRONT);
  tofHistIdx = (tofHistIdx + 1) % TOF_AVG_N;
  float sum = 0;
  for (int i = 0; i < TOF_AVG_N; i++) sum += tofHist[i];
  lastFrontAvg = sum / TOF_AVG_N;
  return lastFrontAvg;
}

// Follow the line to the next cross. Returns true = stopped for the ball (checkBall),
// false = reached a cross. endIsCross: a crossing line followed by no line at all for
// m0LostMs also ends the leg (lineEndSeen = true).
bool lineEndSeen = false;
bool followLeg(bool checkBall, bool endIsCross = false, unsigned long lockMs = crossLockMs) {
  unsigned long t0 = millis();
  if (checkBall) resetFrontAvg();
  bool rearm = rearmAtUnlock && !checkBall;
  unsigned long lastCrossAt = 0, lostSince = 0;
  lineEndSeen = false;
  while (true) {
    readsensors();
    if (endIsCross) {
      if (count >= 4)     { lastCrossAt = millis(); lostSince = 0; }
      else if (count > 0) { lostSince = 0; }
      else {
        if (lostSince == 0) lostSince = millis();
        if (lastCrossAt && lostSince - lastCrossAt < 500 && millis() - lostSince >= m0LostMs) {
          lineEndSeen = true; legMs = millis() - t0; return false;
        }
      }
    }

    bool locked = millis() - t0 < lockMs;
    if (locked) { onJunction = true; crossHits = 0; }
    else {
      if (rearm) { onJunction = false; crossHits = 0; rearm = false; }
      if (junctionEdge()) { legMs = millis() - t0; return false; }
    }
    if (checkBall && frontAvgCm() < ballStopCm) return true;
    if (count >= 4) {
      crossStraight();
    } else {
      front_pid();
      if (!locked && junctionEdge()) { legMs = millis() - t0; return false; }
    }
  }
}

// On a cross: 'S' = keep going; 'L' / 'R' / 'l' / 'r' = creep, turn, centre
void atCross(char a, unsigned long blindMs = 0, unsigned long creep = creepMs, uint8_t stopOverride = 0,
             unsigned long p1MaxMs = 0) {
  bool lineAhead = (a == 'L' || a == 'R');
  a = toupper(a);
  if (a != 'L' && a != 'R') return;
  creepForward(creep);
  spinToLine(a == 'L', lineAhead, blindMs, stopOverride, p1MaxMs);
  analogWrite(lmotspd, 0);
  analogWrite(rmotspd, 0);
  centreOnLine();
  analogWrite(lmotspd, 0);
  analogWrite(rmotspd, 0);
  motors(lmotf, rmotf, rmotb, lmotb);
  onJunction = true;
  last_error = 0;
}

// After the grab: reverse until the bar has passed back over the cross we came from
void backToLastCross() {
  motors(lmotb, rmotb, lmotf, rmotf);
  analogWrite(lmotspd, creepSpeed);
  analogWrite(rmotspd, creepSpeed);
  bool seen = false;
  int hits = 0, clear = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < backTimeout) {
    readsensors();
    if (count >= 4) {
      clear = 0;
      if (!seen && ++hits >= backConfirm) seen = true;
    } else {
      hits = 0;
      if (seen && ++clear >= 3) break;
    }
    delay(backReadMs);
  }
  motorsOff();
  delay(50);
}

bool grabLineCentred(uint16_t v) {
  for (uint8_t p : grabCentred) if (v == p) return true;
  return false;
}

// Pivot towards the line until it is under the middle sensors (a grabCentred pattern,
// 3 readings in a row), or alignTimeout
void centreMiddle() {
  unsigned long t0 = millis();
  int good = 0;
  while (millis() - t0 < alignTimeout) {
    readsensors();
    if (grabLineCentred(out)) {
      motorsOff();
      if (++good >= 3) break;
      delay(30);
      continue;
    }
    good = 0;
    if (count == 0) break;
    if (weighted < 0) motors(lmotb, rmotf, rmotb, lmotf);
    else              motors(lmotf, rmotb, rmotf, lmotb);
    analogWrite(lmotspd, alignSpeed);
    analogWrite(rmotspd, alignSpeed);
  }
  motorsOff();
  delay(100);
}

// Ball seen: back off to backOffCm, centre on the line, approach to grabCm
void lineUpForGrab(const char *node) {
  motorsOff();
  delay(100);

  showStatus(node, "ball: backing off");
  for (int i = 0; i < TOF_AVG_N; i++) frontAvgCm();
  motors(lmotb, rmotb, lmotf, rmotf);
  analogWrite(lmotspd, creepSpeed);
  analogWrite(rmotspd, creepSpeed);
  unsigned long t0 = millis();
  while (millis() - t0 < backOffMaxMs && frontAvgCm() < backOffCm) {}
  motorsOff();
  delay(100);

  showStatus(node, "ball: centring");
  centreMiddle();

  showStatus(node, "ball: approach");
  resetFrontAvg();
  motors(lmotf, rmotf, rmotb, lmotb);
  last_error = 0;
  integral = 0;
  t0 = millis();
  while (millis() - t0 < approachMaxMs) {
    if (frontAvgCm() < grabCm) break;
    readsensors();
    if (count >= 4) crossStraight();
    else            front_pid();
  }
  motorsOff();
  analogWrite(lmotspd, 0);
  analogWrite(rmotspd, 0);
  delay(100);
}

// Reverse straight until at least minSensors see the line for backConfirm readings in a row
// (the T behind the robot), or maxMs. Returns true if the T was found.
bool backToT(int minSensors, unsigned long maxMs) {
  motors(lmotb, rmotb, lmotf, rmotf);
  analogWrite(lmotspd, creepSpeed);
  analogWrite(rmotspd, creepSpeed);
  int hits = 0;
  bool found = false;
  unsigned long t0 = millis();
  while (millis() - t0 < maxMs) {
    readsensors();
    if (count >= minSensors) { if (++hits >= backConfirm) { found = true; break; } }
    else hits = 0;
    delay(backReadMs);
  }
  motorsOff();
  analogWrite(lmotspd, 0);
  analogWrite(rmotspd, 0);
  delay(100);
  return found;
}

// Search only, right after the turn on M0 (leg 4): reverse back to the M0 T, then walk on.
// m0LockMs at the start of the next leg ignores the M0 T if the reverse timed out past it.
void afterSearchTurn(int leg) {
  if (leg != 4) return;
  showStatus("L0", "back to M0 T");
  backToT(m0TSensors, tBackMaxMs);
  motors(lmotf, rmotf, rmotb, lmotb);
  onJunction = true;
  last_error = 0;
}

// Ball at L0: follow the line over any crossing until it ends right after a crossing line
bool followToLineEnd(unsigned long maxMs) {
  unsigned long t0 = millis(), lastCrossAt = 0, lostSince = 0;
  motors(lmotf, rmotf, rmotb, lmotb);
  last_error = 0;
  while (millis() - t0 < maxMs) {
    readsensors();
    if (count >= 4)     { lastCrossAt = millis(); lostSince = 0; }
    else if (count > 0) { lostSince = 0; }
    else {
      if (lostSince == 0) lostSince = millis();
      if (lastCrossAt && lostSince - lastCrossAt < 500 && millis() - lostSince >= m0LostMs) return true;
    }
    if (count >= 4) crossStraight();
    else            front_pid();
  }
  return false;
}

// Ball at L0: follow the line until a crossing reaches both end sensors in l0BarMask, each
// within l0BarWindowMs of the other (so a crossing met at an angle still counts). M2 has a line
// to the south only, so it never reaches the north end.
bool followToFullBar(unsigned long maxMs) {
  const uint8_t leftEnd = l0BarMask & 0xF0, rightEnd = l0BarMask & 0x0F;
  unsigned long t0 = millis(), leftAt = 0, rightAt = 0;
  int leftHits = 0, rightHits = 0;
  motors(lmotf, rmotf, rmotb, lmotb);
  last_error = 0;
  while (millis() - t0 < maxMs) {
    readsensors();
    if (millis() - t0 >= l0BarLockMs) {
      leftHits  = (out & leftEnd)  ? leftHits + 1  : 0;
      rightHits = (out & rightEnd) ? rightHits + 1 : 0;
      if (leftHits  >= l0EndConfirm) leftAt  = millis();
      if (rightHits >= l0EndConfirm) rightAt = millis();
      if (leftAt && rightAt && (leftAt > rightAt ? leftAt - rightAt : rightAt - leftAt) <= l0BarWindowMs) return true;
    }
    if (count >= 4) crossStraight();
    else            front_pid();
  }
  return false;
}

// Ball at L0, no cross counting: right on M0 (or R0), north to the line end at the top T,
// left, west to L2 (line on both sides), right
void returnFromL0() {
  atCross('R', 0, shortCreepMs, l0ReturnStopMask, p1SkipMs);
  showStatus("M2/R2", "L0: up to the T");
  bool ok = followToLineEnd(l0UpMaxMs);
  showStatus("M2/R2", ok ? "L0: left at the T" : "L0: no T, left");
  atCross('l', 0, m0LostCreepMs);
  showStatus("L2", "L0: west to L2");
  ok = followToFullBar(l0RowMaxMs);
  showStatus("L2", ok ? "L0: right at L2" : "L0: no L2, right");
  atCross('R');
}

// Final run: follow the line straight on until it ends (or a wall / timeout)
void return_end() {
  showStatus("END", colourRead ? "final run" : "final run, no ball");
  unsigned long t0 = millis();
  unsigned long lostSince = 0;
  const char *why = "timeout";
  while (millis() - t0 < exitTimeout) {
    readsensors();
    if (count == 0) {
      if (lostSince == 0) lostSince = millis();
      if (millis() - lostSince >= lineEndMs) { why = "line end"; break; }
    } else {
      lostSince = 0;
    }
    if (frontBlocked()) { why = "wall"; break; }
    if (count >= 4) crossStraight();
    else            front_pid();
  }
  motorsOff();
  analogWrite(lmotspd, 0);
  analogWrite(rmotspd, 0);
  delay(100);
  task1Done = true;
  char doneNote[22];
  snprintf(doneNote, sizeof(doneNote), "%s, creep %lu", why, creepMs);
  showStatus("DONE", doneNote);
}

// =====================================================================
//  RETURN PATH: route letters + missed-cross check
//  The robot tracks its grid position. A leg longer than skipNodeMs = a cross was walked
//  over (one more per further nodeMs). A missed 'S' changes nothing; a missed turn puts the
//  robot off its route and from there planReturn picks each action (fewest turns).
//  Grid: column 0 = L, 1 = M, 2 = R; row 0 = START side. Heading 0 N, 1 E, 2 S, 3 W.
// =====================================================================
const int DCOL[4] = {0, 1, 0, -1};
const int DROW[4] = {1, 0, -1, 0};

// Cross the robot reverses onto after a grab on leg k, and the way it faces there
const int8_t backCol[7]  = {2, 2, 2, 1, 1, 1, 0};   // R0, R1, R2, M2, M1, M0, L0
const int8_t backRow[7]  = {0, 1, 2, 2, 1, 0, 0};
const int8_t backHead[7] = {0, 0, 3, 2, 2, 3, 0};

bool inGrid(int c, int r) { return c >= 0 && c <= 2 && r >= 0 && r <= 2; }

// Is cross `name` (e.g. "R1") in a list like "R0R1"?
bool inNodeList(const char *list, const char *name) {
  for (; list[0] && list[1]; list += 2)
    if (list[0] == name[0] && list[1] == name[1]) return true;
  return false;
}

void nodeName(int c, int r, char *buf) {
  if (!inGrid(c, r)) { buf[0] = '-'; buf[1] = '-'; }
  else               { buf[0] = "LMR"[c]; buf[1] = '0' + r; }
  buf[2] = 0;
}

// Does a line leave cross (c, r) in direction d? (whole grid + the short lines off its edges)
bool gridLine(int c, int r, int d) {
  if (inGrid(c + DCOL[d], r + DROW[d])) return true;
  if (c == 0 && r == 0 && d == 3) return true;              // west of L0
  if (c == 2 && r == 0 && (d == 1 || d == 2)) return true;  // east of R0, START line
  if (c == 0 && r == 2 && (d == 3 || d == 0)) return true;  // west of L2, END line
  if (c == 2 && r == 2 && d == 1) return true;              // east of R2
  return false;
}

// Heading N up column L with the ball's cross not ahead: return_end() takes over
bool atExit(int c, int r, int h, int bc, int br) { return c == 0 && h == 0 && !(bc == 0 && br > r); }

// planAct[c][r][h] = action on reaching (c, r) heading h, avoiding the ball's cross.
// Cost: 10 per turn, 1 per cross.
const int PLAN_NONE = 10000;
int  planCost[3][3][4];
char planAct[3][3][4];
void planReturn(int bc, int br) {
  for (int c = 0; c < 3; c++) for (int r = 0; r < 3; r++) for (int h = 0; h < 4; h++) {
    planCost[c][r][h] = PLAN_NONE;
    planAct[c][r][h] = 0;
  }
  const char acts[3] = {'S', 'L', 'R'};
  for (int pass = 0; pass < 40; pass++)
    for (int c = 0; c < 3; c++) for (int r = 0; r < 3; r++) for (int h = 0; h < 4; h++) {
      if (c == bc && r == br) continue;
      for (int k = 0; k < 3; k++) {
        const int h2 = (k == 0) ? h : (k == 1) ? (h + 3) % 4 : (h + 1) % 4;
        if (!gridLine(c, r, h2)) continue;
        int cost = (k == 0) ? 0 : 10;
        if (!atExit(c, r, h2, bc, br)) {
          const int c2 = c + DCOL[h2], r2 = r + DROW[h2];
          if (!inGrid(c2, r2) || (c2 == bc && r2 == br) || planCost[c2][r2][h2] >= PLAN_NONE) continue;
          cost += 1 + planCost[c2][r2][h2];
        }
        if (cost < planCost[c][r][h]) { planCost[c][r][h] = cost; planAct[c][r][h] = acts[k]; }
      }
    }
}

void returnHome(int leg) {
  const char *a = returnRoute[leg];
  int c = backCol[leg], r = backRow[leg], h = backHead[leg];
  const int bc = c + DCOL[h], br = r + DROW[h];      // ball's cross: its stand is still there
  bool planning = false;
  char act = *a++;
  char name[3], note[32];
  planReturn(bc, br);
  while (true) {
    nodeName(c, r, name);
    atCross(act, (toupper(act) == 'L' && inNodeList(leftBlindAt, name)) ? leftBlindMs : 0,
            inNodeList(shortCreepAt, name) ? shortCreepMs : creepMs, 0,
            (leg == 6 && toupper(act) == 'R' && inNodeList("L0", name)) ? p1SkipMs : 0);
    if (toupper(act) == 'L') h = (h + 3) % 4;
    if (toupper(act) == 'R') h = (h + 1) % 4;
    if (planning ? atExit(c, r, h, bc, br) : *a == 0) return;
    nodeName(c + DCOL[h], r + DROW[h], name);
    showStatus(name, planning ? "returning (own route)" : "returning");
    followLeg(false);

    int missed = (legMs > skipNodeMs) ? 1 + (int)((legMs - skipNodeMs) / nodeMs) : 0;
    int skipped = 0;
    for (; missed > 0; missed--) {
      const int c1 = c + DCOL[h], r1 = r + DROW[h];       // the cross walked over
      const int c2 = c1 + DCOL[h], r2 = r1 + DROW[h];     // the one after it
      if (!inGrid(c2, r2) || (c1 == bc && r1 == br) || (c2 == bc && r2 == br)) break;
      c = c1; r = r1; skipped++;
      if (!planning) {
        if (toupper(*a) == 'S') a++;
        else planning = true;
      }
    }
    c += DCOL[h]; r += DROW[h];                           // the cross just found
    if (skipped) {
      nodeName(c, r, name);
      snprintf(note, sizeof(note), "missed %d: at %s", skipped, name);
      showStatus(name, note);
    }

    if (!planning && *a == 0) planning = true;
    if (!planning) {
      act = *a++;
    } else {
      act = planAct[c][r][h];
      if (act == 0) return;
      if (act != 'S' && !gridLine(c, r, h)) act = tolower(act);
    }
  }
}

void task1() {
  char note[22], node[3];
  for (int leg = 0; leg < 7; leg++) {
    showStatus(legEnd[leg], "searching");
    const bool downM = (leg == 3 || leg == 4);          // M2 -> M1 -> M0: line end = past M0
    if (followLeg(true, downM, leg == 5 ? m0LockMs : crossLockMs)) {
      lineUpForGrab(legEnd[leg]);
      rearmAtUnlock = inNodeList(rearmBallAt, legEnd[leg]);
      snprintf(note, sizeof(note), "ball %.1fcm: grab", lastFrontAvg);
      showStatus(legEnd[leg], note);
      grabBall(legEnd[leg]);
      colourRead = true;
      nodeName(backCol[leg], backRow[leg], node);
      showStatus(node, "reversing");
      backToLastCross();
      if (leg == 5) returnFromL0();
      else          returnHome(leg);
      return_end();
      return;
    }
    if (downM && lineEndSeen) {
      showStatus("M0", "line end = M0");
      leg = 4;
      atCross(searchActs[leg], 0, shortCreepMs);
      afterSearchTurn(leg);
      continue;
    }
    atCross(searchActs[leg], 0,
            leg == 4 ? m0CreepMs : inNodeList(shortCreepAt, legEnd[leg]) ? shortCreepMs : creepMs,
            leg == 5 ? l0SearchStopMask : 0, leg == 5 ? p1SkipMs : 0);
    afterSearchTurn(leg);
  }
  return_end();
}

// =====================================================================
//  SENSORS
// =====================================================================
void holdAllTofsOff() {
  for (uint8_t i = 0; i < 3; i++) { pinMode(tofXshut[i], OUTPUT); digitalWrite(tofXshut[i], LOW); }
  for (uint8_t i = 0; i < 2; i++) { pinMode(unusedXshut[i], OUTPUT); digitalWrite(unusedXshut[i], LOW); }
  delay(25);
}

// Which chip answers at 0x29?
TofModel detectTofAt29() {
  Wire.beginTransmission(0x29);                 // VL53L1X: model ID 0xEACC at 0x010F
  Wire.write(0x01);
  Wire.write(0x0F);
  if (Wire.endTransmission(false) == 0 && Wire.requestFrom((uint8_t)0x29, (uint8_t)2) == 2) {
    uint16_t id16 = ((uint16_t)Wire.read() << 8) | Wire.read();
    if (id16 == 0xEACC) return TOF_L1X;
  }
  Wire.beginTransmission(0x29);                 // VL53L0X: model ID 0xEE at 0xC0
  Wire.write(0xC0);
  if (Wire.endTransmission(false) == 0 && Wire.requestFrom((uint8_t)0x29, (uint8_t)1) == 1) {
    if (Wire.read() == 0xEE) return TOF_L0X;
  }
  return TOF_NONE;
}

// Wake front, left, right one at a time and move each off 0x29
void initTofs() {
  for (uint8_t i = 0; i < 3; i++) {
    tofType[i] = TOF_NONE;
    digitalWrite(tofXshut[i], HIGH);
    delay(25);

    TofModel m = detectTofAt29();
    if (m == TOF_L0X) {
      tofL0[i].setBus(&Wire);
      tofL0[i].setTimeout(100);                 // before init()
      tofL0[i].setAddress(tofAddr[i]);
      if (tofL0[i].init()) {
        tofL0[i].setSignalRateLimit(0.25);
        tofL0[i].setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 14);
        tofL0[i].setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 10);
        tofL0[i].setMeasurementTimingBudget(20000);
        tofL0[i].startContinuous(5);
        tofType[i] = TOF_L0X;
      }
    } else if (m == TOF_L1X) {
      tofL1[i].setBus(&Wire);
      tofL1[i].setTimeout(100);
      tofL1[i].setAddress(tofAddr[i]);
      if (tofL1[i].init()) {
        tofL1[i].setDistanceMode(VL53L1X::Medium);
        tofL1[i].setMeasurementTimingBudget(33000);
        tofL1[i].startContinuous(35);
        tofType[i] = TOF_L1X;
      }
    }
    if (tofType[i] == TOF_NONE) digitalWrite(tofXshut[i], LOW);
    Serial.printf("ToF %u (XSHUT %u): %s\n", i, tofXshut[i],
                  tofType[i] == TOF_L0X ? "VL53L0X" : tofType[i] == TOF_L1X ? "VL53L1X" : "MISSING");
  }
}

const char* tofName(uint8_t i) {
  return tofType[i] == TOF_L0X ? "L0" : tofType[i] == TOF_L1X ? "L1" : "--";
}

bool tcsPresent() {
  Wire.beginTransmission(TCS34725_ADDRESS);
  return Wire.endTransmission() == 0;
}

void motors(int pin1, int pin2, int pin3, int pin4) {
  digitalWrite(pin1, HIGH);
  digitalWrite(pin2, HIGH);
  digitalWrite(pin3, LOW);
  digitalWrite(pin4, LOW);
}

void motorsOff() {
  digitalWrite(lmotf, LOW);
  digitalWrite(rmotf, LOW);
  digitalWrite(lmotb, LOW);
  digitalWrite(rmotb, LOW);
}

// Distance in cm; 400 = no reading / out of range
float readTofCm(uint8_t i) {
  uint16_t mm;
  if (tofType[i] == TOF_L0X) {
    mm = tofL0[i].readRangeContinuousMillimeters();
    if (tofL0[i].timeoutOccurred()) return 400;
  } else if (tofType[i] == TOF_L1X) {
    mm = tofL1[i].read();
    if (tofL1[i].timeoutOccurred() || tofL1[i].ranging_data.range_status != VL53L1X::RangeValid) return 400;
  } else {
    return 400;
  }
  if (mm > tofMaxMM) return 400;
  return mm / 10.0;
}

char detectColor() {
  if (!hasTcs) return 'N';
  delay(300);
  uint16_t r, g, b, c;
  tcs.getRawData(&r, &g, &b, &c);
  lastR = r; lastG = g; lastB = b; lastC = c;
  delay(100);

  if (c < MIN_CLEAR) return 'N';
  float fr = r * WB_R, fg = g * WB_G, fb = b * WB_B;
  if (fr > fg * MARGIN && fr > fb * MARGIN) {
    if (r > 450) return 'R';
    else         return 'B';
  }
  if (fg > fr * MARGIN && fg > fb * MARGIN) return 'G';
  return 'N';
}

// =====================================================================
//  SETUP / LOOP
// =====================================================================
// task 1's setup(), split into three parts so the run order (bottom of the file) can set up
// task 2+3's two extra ToFs and show the start screen between its steps. The code in the parts
// is unchanged. tofLine and colourLine were local to setup(); two parts use them, so they are
// kept here.
char tofLine[24];
char colourLine[24];

// setup() part 1: pins, I2C, OLED, colour sensor off the bus, ToFs
void setupHardware() {
  Serial.begin(115200);
  delay(500);

  pinMode(greenb, INPUT_PULLUP);
  pinMode(redb,   INPUT_PULLUP);

  pinMode(lmotf, OUTPUT);  pinMode(lmotb, OUTPUT);
  pinMode(rmotf, OUTPUT);  pinMode(rmotb, OUTPUT);
  pinMode(lmotspd, OUTPUT); pinMode(rmotspd, OUTPUT);
  motorsOff();
  pinMode(buzzer, OUTPUT); digitalWrite(buzzer, LOW);
  for (int i = 0; i < sensor_count; i++) pinMode(IR_sensors[i], INPUT);

  holdAllTofsOff();

  Wire.begin(i2c_sda, i2c_scl, 100000);
  Wire.setTimeOut(50);

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    display.begin(SSD1306_SWITCHCAPVCC, 0x3D);
  }
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  // The colour sensor is also at 0x29: it must be unplugged while the ToFs are addressed
  while (tcsPresent()) {
    oled("Colour sensor found", "Unplug it for now");
    delay(200);
  }

  oled("Addressing ToFs...", "");
  initTofs();
  snprintf(tofLine, sizeof(tofLine), "F:%s L:%s R:%s", tofName(TOF_FRONT), tofName(TOF_LEFT), tofName(TOF_RIGHT));
}

// setup() part 2: colour sensor, servos, colour screen
void setupColour() {
  // Now plug in the colour sensor (green = carry on without it)
  hasTcs = false;
  while (true) {
    if (tcsPresent() && tcs.begin(TCS34725_ADDRESS, &Wire)) { hasTcs = true; break; }
    if (!digitalRead(greenb)) break;
    display.clearDisplay();
    display.setCursor(0, 0);
    display.println(tofLine);
    display.println("Plug in colour sensor");
    display.println("(green = skip)");
    display.display();
    delay(200);
  }
  while (!digitalRead(greenb)) delay(10);
  delay(200);

  // Timers 0/1 reserved for the servos, so the motor PWM can't take them
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  servo_arm.setPeriodHertz(50);
  servo_claw.setPeriodHertz(50);
  servo_arm.attach(arm_pin, 500, 2400);
  servo_claw.attach(claw_pin, 500, 2400);
  servo_arm.write(arm_upper);
  servo_claw.write(claw_closed);
  delay(100);

  // Colour screen: red = next colour, green = ok
  int ci = 0;
  while (digitalRead(greenb)) {
    if (!digitalRead(redb)) {
      ci = (ci + 1) % 4;
      while (!digitalRead(redb)) delay(10);
      delay(30);
    }
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println("Ball colour:");
    display.setTextSize(2);
    display.println(colourChoices[ci] == 'S' ? "SENSOR" : colourName(colourChoices[ci]));
    display.setTextSize(1);
    display.println("red = next");
    display.println("green = ok");
    display.display();
    delay(50);
  }
  manualColour = colourChoices[ci];
  while (!digitalRead(greenb)) delay(10);
  delay(200);
  snprintf(colourLine, sizeof(colourLine), "colour %s", manualColour == 'S' ? "SENSOR" : colourName(manualColour));
}

// setup() part 3 (task 1 only): start screen (creep time), walk onto the START line, turn
// right, follow it to R0
void setupStart() {
  // Start screen: red = next creep time, green = start
  char creepLine[24];
  while (digitalRead(greenb)) {
    if (!digitalRead(redb)) {
      creepMs = (creepMs + creepStepMs > creepMaxMs) ? creepMinMs : creepMs + creepStepMs;
      while (!digitalRead(redb)) delay(10);
      delay(30);
    }
    snprintf(creepLine, sizeof(creepLine), "creep %lums red=+%lu", creepMs, creepStepMs);
    char btnLine[24];
    snprintf(btnLine, sizeof(btnLine), "G%d=%d  R%d=%d", greenb, digitalRead(greenb), redb, digitalRead(redb));
    display.clearDisplay();
    display.setCursor(0, 0);
    display.println(tofLine);
    display.println("Press green to start");
    display.println(btnLine);
    display.println(creepLine);
    display.println(colourLine);
    display.display();
    delay(50);
  }
  oled("Starting in 1 s", creepLine);
  delay(1000);

  // Placed facing west across the START line: walk onto it, turn right
  showStatus("LINE", "to start line");
  motors(lmotf, rmotf, rmotb, lmotb);
  analogWrite(lmotspd, baseSpeed);
  analogWrite(rmotspd, baseSpeed);
  unsigned long ts = millis();
  int lineHits = 0;
  while (true) {
    readsensors();
    if (count >= 4) { if (++lineHits >= crossConfirm) break; }
    else lineHits = 0;
    if (millis() - ts > startTimeout) {
      motorsOff();
      analogWrite(lmotspd, 0);
      analogWrite(rmotspd, 0);
      showStatus("LINE", "STOP: no start line");
      while (true);
    }
  }

  showStatus("LINE", "turning right");
  atCross('r', 0, startCreepMs);

  error = 0; last_error = 0; integral = 0;
  onJunction = false;

  // Follow the START line to R0
  showStatus("R0", "to first cross");
  motors(lmotf, rmotf, rmotb, lmotb);
  unsigned long t0 = millis();
  while (true) {
    readsensors();
    if (junctionEdge()) break;
    if (millis() - t0 > startTimeout) {
      motorsOff();
      analogWrite(lmotspd, 0);
      analogWrite(rmotspd, 0);
      showStatus("R0", "STOP: no first cross");
      while (true);
    }
    front_pid();
  }

  onJunction = true;            // on R0 facing N: task1 starts here
}

void loop() {
  if (!task1Done) task1();
}

}  // namespace t1


// #####################################################################
// #####################################################################
// ##
// ##  TASK 2+3 - curved corridor, then the second corridor to the white line
// ##  (task-2+3 code, unchanged, inside namespace t23)
// ##
// #####################################################################
// #####################################################################
namespace t23 {

// RDC Subtasks #2 + #3 in one run: task 2, then task 3.
// Single file for PlatformIO: src/main.cpp. Settings are in section 1.
// 5 x VL53L0X: LL (45 deg), LEFT, FRONT, RIGHT, RR (45 deg).
//
// Button 2 (GPIO 21): start run / stop run.
//
// TASK 2 - from the end of task 1 (yellow dot) through the curved corridor.
//   With START_WITH_ENTRY the robot starts at the end of task 1: back to the line,
//   back ~2 s more, turn left (timed), back to a line again and square up on it (all
//   line sensors on the line), forward - holding LEFT (moving average) at
//   CORRIDOR_THRESH_MM to stay on line - until LEFT and RIGHT both see a wall < 30 cm
//   (in the corridor), then wall following.
//   Wall following: a wall is there if LEFT / RIGHT reads below WALL_THRESH_MM (25 cm).
//   Both walls: centred when LEFT == RIGHT (no correction within +/-5 mm); one wall:
//   hold that sensor at 130 mm; LEFT / RIGHT are kept above 125 mm. No side walls
//   (the last part of the corridor): centre on LL / RR instead (LL - 110 == RR); if
//   they see nothing either, walk straight.
//   Wall ahead while walking INTO the corridor (entry step 6 only): FRONT (moving
//   average) below 200 mm -> stop, walk back to 250 mm, spin on the spot until FRONT
//   > 300 mm (tries the other way if it doesn't open up). In the corridor FRONT is
//   only used for the end of task 2 (below).
//
// END OF TASK 2 -> TASK 3: FRONT reads < T2_END_FRONT_MM (70) -> wall following
//   stops and the robot walks straight forward until LEFT and RIGHT both read
//   < WALL_THRESH_MM (250) -> inside the task-3 corridor. Task 3 starts at once,
//   without stopping.
//
// TASK 3 - wall following; at the second left wall: reverse, turn left until FRONT
//   sees nothing (2000), walk into the corridor, then task-2 wall following until a
//   white line.
//   Steering (HOLD_RIGHT = true): while the right wall is there, steer on RIGHT only -
//   hold it at RIGHT_TARGET_MM, the reading when the robot is centred in the 30 cm
//   corridor. LEFT, LL / RR and the side guard are not used for steering then.
//   If the right wall is missing, the normal wall-following modes take over.
//   1. Wall following, holding RIGHT (above). LEFT is watched for wall -> gap ->
//      wall again (LEFT below / above WALL_THRESH_MM, confirmed over a few readings).
//      LL / RR are not used (no LLRR mode: no side walls -> walk straight).
//   2. At the second left wall: stop, reverse until FRONT >= BACK_TO_FRONT_MM (160).
//   3. Turn left on the spot until FRONT >= TURN_FRONT_MM (2000 = nothing seen).
//      LL / RR not used.
//   4. Walk straight forward until LEFT and RIGHT both read < WALK_WALL_MM
//      (= WALL_THRESH_MM, 250) - inside the corridor. Then ENTRY_BUFFER_MS (3 s)
//      with all wall-following errors zeroed: the robot walks straight on.
//   5. Wall following as in task 2 (LEFT == RIGHT, LLRR mode with LL - 110 == RR,
//      FRONT <= FRONT_HALT_MM (70) -> stop) until the line array sees a white line
//      (LINE_STOP_MIN_BITS..LINE_STOP_MAX_BITS sensors = 2-3) -> stop.
//
// Start options (top of section 1): WALL_FOLLOW_TEST 1 = no task-2 entry sequence
// (robot placed inside the task-2 corridor); START_AT_TASK3 = true = skip task 2
// (robot placed inside the task-3 corridor, as the task-3 code).
//
// OLED (SSD1306 128x64, I2C bus 0): live readings in IDLE, mode / error during a run.
// Serial (115200): IDLE prints raw readings every 0.5 s; RUN prints one line per step.

// #####################################################################
// ##  1. SETTINGS - edit these
// #####################################################################
// START OPTIONS
// WALL_FOLLOW_TEST
//   1 = turning code left out: no task-2 entry sequence (back to the line, 90 deg
//       turn, squaring up) and no turn on the spot at a wall ahead. Place the robot
//       inside the task-2 corridor and press B2 - it starts task-2 wall following at
//       once. Task 3 follows as normal.
//   0 = full run from the end of task 1.
#define WALL_FOLLOW_TEST 0
// START_AT_TASK3
//   true  = skip task 2: place the robot inside the task-3 corridor and press B2 -
//           it starts task 3 at once (as the task-3 code).
//   false = start with task 2.
constexpr bool START_AT_TASK3 = false;

// =====================================================================
//  Pins  (from configurations.pdf)
// =====================================================================
constexpr int PIN_SDA = 4;          // I2C bus 0
constexpr int PIN_SCL = 5;

// ToF sensors (VL53L0X) - your table. All start at 0x29; each is woken by its
// XSHUT pin in turn and given the address below.
//   LEFT / RIGHT : side sensors pointing straight out
//   LL / RR      : at the front of the left / right side, turned 45 deg forward
//   FRONT        : points straight ahead
constexpr int TOF_COUNT = 5;
constexpr const char* TOF_NAME[TOF_COUNT]  = {"LL",   "LEFT", "FRONT", "RIGHT", "RR"};
constexpr uint8_t     TOF_XSHUT[TOF_COUNT] = {8,      2,      1,       3,       9};
constexpr uint8_t     TOF_ADDR[TOF_COUNT]  = {0x33,   0x30,   0x32,    0x31,    0x34};

// Position of each sensor in the table above
constexpr int T_LL = 0, T_LEFT = 1, T_FRONT = 2, T_RIGHT = 3, T_RR = 4;

// TB6612FNG (STBY hardwired to 3.3 V)
// Motor pins - same names as in your code. Forward pin HIGH + backward pin LOW
// = that side walks forward.
constexpr int lmotf   = 15;   // left motor forward
constexpr int lmotb   = 14;   // left motor backward
constexpr int rmotf   = 11;   // right motor forward
constexpr int rmotb   = 12;   // right motor backward
constexpr int lmotspd = 13;   // left motor speed (PWM)
constexpr int rmotspd = 10;   // right motor speed (PWM)

constexpr int TURN_PWM_DEFAULT = 150;  // turning speed on the spot (0-255)

// 8-bit IR line sensor (Raykha). Pins from configurations.pdf - use the same
// order as IR_sensors[] in your task-1 code. A sensor reads LOW on the line.
constexpr int IR_COUNT        = 8;
constexpr int IR_SENSORS[IR_COUNT] = {39, 40, 41, 42, 47, 46, 19, 20};
constexpr int LINE_MIN_BITS   = 1;    // this many sensors on the line = line detected
constexpr bool LINE_FIRST_IS_LEFT = true;  // IR_SENSORS[0] is at the robot's LEFT end of
                                      // the array. Check on the IDLE screen: line under
                                      // the left end -> leftmost LINE digit should be 1

constexpr int PIN_BTN_START = 21;   // Button 2: start / stop (INPUT_PULLUP, pressed = LOW)
// OLED on I2C bus 0 (shared with the ToF sensors). ASSUMED: 0.96" SSD1306
// 128x64 at 0x3C (some modules are 0x3D).
constexpr uint8_t  OLED_ADDR      = 0x3C;
constexpr int      OLED_W         = 128;
constexpr int      OLED_H         = 64;
constexpr int      OLED_RUN_EVERY = 6;     // update the run screen every N steps (0 = off)

// =====================================================================
//  Geometry (mm). y = sideways distance from the robot's centre line to the
//  sensor window.
//
//              FRONT
//      LL \     |     / RR    <- front of each side, turned 45 deg forward
//          |         |
//    LEFT -|         |- RIGHT <- pointing straight out
//          |         |
//
//  Mount LEFT / RIGHT level with, or ahead of, the point the robot turns about.
//  Behind it, centring on them is unstable.
// =====================================================================
// Arena (task 2): left-hand bend, inner wall radius 700 mm, outer 1000 mm,
// then a straight stretch with no walls before task 3.
constexpr float CORRIDOR_MM     = 300;  // rulebook: 30 cm between walls

constexpr float SENSOR_GAP_MM  = 98.5; // LEFT to RIGHT sensor face, measured (9.85 cm)

// Centring with LEFT / RIGHT only (raw readings):
//   two walls : steer until LEFT == RIGHT   (error = (LEFT - RIGHT) / 2)
//   one wall  : keep that side sensor SIDE_TARGET_MM from its wall
//               = 300/2 - 98.5/2 = 100.75 mm (~10 cm)
constexpr float SIDE_TARGET_MM = CORRIDOR_MM / 2 - SENSOR_GAP_MM / 2;
// SIDE_TARGET_MM is also "what LEFT / RIGHT read when the robot is centred".
// CHECK IT: put the robot centred and straight in the 30 cm corridor and look at
// LEFT / RIGHT on the IDLE screen. If they read clearly more than ~100 (VL53L0X
// often read 10-30 mm high), replace the formula with your reading, e.g. = 128;

// Two-wall mode only: make a wall look this much closer than it is (mm), so the
// robot keeps further from it. It settles half this far off the centre line,
// towards the other wall (10 mm -> 5 mm). The same value on both sides cancels
// out, so set the side you want the robot to stay away from.
constexpr float WALL_CLOSER_LEFT_MM  = 0;    // inner wall in the left bend
constexpr float WALL_CLOSER_RIGHT_MM = 10;   // outer wall (the one it hugged)

// =====================================================================
//  Wall check (LEFT / RIGHT)
// =====================================================================
constexpr float WALL_THRESH_MM  = 250;  // LEFT/RIGHT reading above this = wall absent
                                        // on that side (gap / end of the walls)
constexpr int   REACCEPT        = 2;    // a wall that went absent counts as there again
                                        // after this many readings below the threshold

// No side walls (LEFT and RIGHT both above WALL_THRESH_MM): centre on LL / RR instead,
// with the same steering. LL reads LL_OFFSET_MM more than RR when the robot is
// centred, so the robot steers until LL - 110 == RR.
// Used in task-2 wall following and in task-3 wall following after the walk-in.
// Not in task 3 before that (steps 1-4): no side walls -> walk straight.
constexpr float LL_OFFSET_MM    = 110;   // LL - RR when centred
constexpr float DIAG_THRESH_MM  = 500;  // LL / RR above this = nothing there -> walk
                                        // straight (BLIND) instead

// =====================================================================
//  Start of task 2 (end of task 1, yellow dot):
//    1. walk backwards until the line sensor sees the line
//    2. keep walking backwards for ENTRY_BACK_AFTER_LINE_MS
//    3. turn left on the spot for ENTRY_TURN_MS (+ ENTRY_PAUSE_MS)
//    4. walk backwards again until the line sensor sees a line
//    5. square up on that line: each side walks until its end of the array is on
//       the line, until all sensors are on it -> robot square to the line, which
//       also fixes any error in the timed turn
//    6. walk forward until LEFT and RIGHT both read < ENTRY_WALL_MM (either one,
//       if ENTRY_NEED_BOTH_WALLS is false), steering to hold the LEFT reading
//       (moving average) at CORRIDOR_THRESH_MM
//    7. wall following
// =====================================================================
constexpr bool     START_WITH_ENTRY  = true;  // false = robot placed inside the corridor
constexpr int      ENTRY_REVERSE_PWM = 150;   // walking-backwards speed
constexpr uint32_t ENTRY_REVERSE_MAX_MS = 5000; // give up if no line by then
constexpr uint32_t ENTRY_BACK_AFTER_LINE_MS = 2000; // keep walking backwards this long after the line
constexpr int      ENTRY_TURN_DIR    = +1;    // +1 = turn left, -1 = turn right
constexpr int      ENTRY_TURN_PWM    = TURN_PWM_DEFAULT;  // turning speed
constexpr uint32_t ENTRY_TURN_MS     = 4750;  // TUNE: turn time (about 90 deg)
constexpr uint32_t ENTRY_PAUSE_MS    = 0;     // optional stand-still after the turn
constexpr uint32_t ENTRY_LINE2_MAX_MS = 5000;  // after the turn: give up if no line by then
constexpr int      ENTRY_ALIGN_PWM   = 120;   // one side's speed while squaring up (slow,
                                              // but enough for the legs to move)
constexpr int      ENTRY_ALIGN_BITS  = IR_COUNT;  // aligned = this many sensors on the line
constexpr int      ENTRY_ALIGN_PASSES = 5;     // edge passes (each one makes it squarer)
constexpr uint32_t ENTRY_ALIGN_MAX_MS = 8000;  // give up squaring up after this, carry on
constexpr float    ENTRY_WALL_MM     = 300;   // walk straight until LEFT or RIGHT
                                              // reads less than this (30 cm)
constexpr bool     ENTRY_NEED_BOTH_WALLS = true;  // true = wait until BOTH see a wall.
                                              // false = start steering as soon as one
                                              // does: the robot turns slowly, so if it
                                              // comes out of the turn at an angle it
                                              // must start correcting early
constexpr uint32_t ENTRY_FORWARD_MAX_MS = 8000; // safety: stop if not reached by then

// Entry step 6 only (until the robot is inside the corridor, not after): keep the
// LEFT reading, as a moving average, at CORRIDOR_THRESH_MM.
// At ~78 cm, turning makes LEFT read longer (the beam hits the wall at a slant),
// so steering on LEFT alone runs away. Instead, LEFT sets a small wanted heading
// (at most CORRIDOR_MAX_DEG off the squared-up direction), and the steering
// follows a heading estimate made from the steering sent and the turn rate of the
// timed 90 deg turn (no gyro needed). LEFT readings below ENTRY_WALL_MM (the
// corridor's own wall) or with nothing seen aren't used; then the robot goes back
// to the squared-up direction.
constexpr float    CORRIDOR_THRESH_MM  = 800;   // LEFT to hold (mm)
constexpr int      CORRIDOR_AVG_N      = 5;     // readings in the moving average
constexpr float    CORRIDOR_BAND_MM    = 20;    // no correction within +/- this
constexpr float    CORRIDOR_DEG_PER_MM = 0.15f; // wanted heading per mm off (60 mm -> 9 deg)
constexpr float    CORRIDOR_MAX_DEG    = 10;    // never more than this off the line direction
constexpr float    CORRIDOR_U_PER_DEG  = 0.05f; // steering per degree of heading error

// =====================================================================
//  End of task 2 -> start of task 3
//    1. Task-2 wall following until FRONT reads < T2_END_FRONT_MM for
//       T2_FRONT_CONFIRM readings in a row.
//    2. Then no more wall following: the robot walks straight forward
//       (BASE_PWM with STRAIGHT_TRIM, as in BLIND) until LEFT and RIGHT both read
//       < WALL_THRESH_MM (250) for T2_WALLS_CONFIRM readings in a row (inside the
//       task-3 corridor).
//    Then task 3 starts at once, without stopping. Each step is ~60 ms.
// =====================================================================
constexpr float T2_END_FRONT_MM    = 70;     // FRONT below this = end of task 2 seen
constexpr int   T2_FRONT_CONFIRM   = 1;      // ...for this many readings in a row
constexpr int   T2_WALLS_CONFIRM   = 1;      // then LEFT and RIGHT both < WALL_THRESH_MM
                                             // this many readings in a row -> task 3
                                             // (1 = as soon as they do)

// =====================================================================
//  Task 3
// =====================================================================
// Steer on RIGHT only: while the right wall is there, hold RIGHT at RIGHT_TARGET_MM.
constexpr bool  HOLD_RIGHT      = true;            // false = task-2 steering (LEFT == RIGHT)
constexpr float RIGHT_TARGET_MM = SIDE_TARGET_MM;  // centred: 300/2 - 98.5/2 = 100.75 mm
// CHECK IT: stand the robot centred and straight in the corridor, read RIGHT on the
// IDLE screen and put that number here (e.g. = 118;). VL53L0X often read 10-30 mm
// high, so the formula alone can leave the robot off-centre.

// Second left wall: LEFT sees a wall, then a gap, then a wall again -> the moment
// the second wall is confirmed, reverse + turn (below). Each step is ~60 ms.
constexpr int   STOP_WALL_CONFIRM  = 2;      // LEFT < WALL_THRESH_MM this many readings in
                                             // a row = wall (1st and 2nd wall)
constexpr int   STOP_GAP_CONFIRM   = 5;      // LEFT >= WALL_THRESH_MM this many readings in
                                             // a row = gap (so one bad reading isn't a gap)

// =====================================================================
//  At the second left wall: reverse, turn left, walk in, then wall following
// =====================================================================
constexpr float    BACK_TO_FRONT_MM  = 160;    // reverse until FRONT reads at least this
constexpr int      BACK_PWM          = 150;    // reversing speed
constexpr int      BACK_CONFIRM      = 2;      // ...for this many readings in a row
constexpr uint32_t BACK_MAX_MS       = 6000;   // safety: stop if not reached by then

// Turn left on the spot until FRONT >= TURN_FRONT_MM (looking down the open corridor).
// 2000 = NO_WALL_MM, what FRONT gives when it sees nothing (out of range / timeout).
// Lower TURN_FRONT_MM (e.g. 1000) to accept a far wall ahead as "open".
// Spinning speed: TURN_PWM (motors section, 150 - the same as in the task-3 code).
constexpr float    TURN_FRONT_MM     = 2000;   // FRONT at or above this (mm)
constexpr int      TURN_CONFIRM      = 2;      // ...for this many readings in a row
constexpr uint32_t TURN_MIN_MS       = 500;   // spin at least this long before checking
                                               // (~10 deg at the task-2 rate of 90 deg in
                                               // 4.75 s), so a match early in the turn
                                               // doesn't end it
constexpr uint32_t TURN_MAX_MS       = 9000;   // safety: stop if not matched by then
constexpr uint32_t MOVE_PAUSE_MS     = 200;    // stand still between the moves

// Walk into the corridor: straight forward (in the direction the turn ended in)
// until LEFT and RIGHT both read < WALK_WALL_MM (inside the corridor); wall
// following takes over without stopping.
// Optional (WALK_HOLD_RIGHT = true): on the way, keep the RIGHT reading, as a moving
// average, at WALK_RIGHT_MM (task-2 entry-walk logic): RIGHT's error sets a small
// wanted heading (at most WALK_MAX_DEG off the turn's direction), and the steering
// follows a heading estimate made from the steering sent and the turn rate
// (TURN90_MS) - no gyro needed. RIGHT readings at or above WALK_RIGHT_MAX_MM
// (nothing there) aren't used.
constexpr bool     WALK_HOLD_RIGHT    = false; // false = walk straight
constexpr float    WALK_RIGHT_MM      = 230;   // RIGHT to hold (only if WALK_HOLD_RIGHT)
constexpr float    WALK_RIGHT_MAX_MM  = 400;   // RIGHT at or above this = nothing there,
                                               // not used (keep it well above
                                               // WALK_RIGHT_MM + WALK_BAND_MM)
constexpr int      WALK_AVG_N         = 5;     // readings in the moving average
constexpr float    WALK_BAND_MM       = 20;    // no correction within +/- this
constexpr float    WALK_DEG_PER_MM    = 0.15f; // wanted heading per mm off (60 mm -> 9 deg)
constexpr float    WALK_MAX_DEG       = 10;    // never more than this off the turn's direction
constexpr float    WALK_U_PER_DEG     = 0.05f; // steering per degree of heading error
constexpr uint32_t TURN90_MS          = 4750;  // time for a 90 deg spin at TURN_PWM (task 2),
                                               // gives the turn rate for the heading estimate
constexpr float    WALK_WALL_MM       = WALL_THRESH_MM;  // inside: LEFT and RIGHT both
                                               // below this (250)
constexpr uint32_t WALK_MAX_MS        = 8000;  // safety: stop if not inside by then

// Right after entering the corridor (walk-in done): for ENTRY_BUFFER_MS all
// wall-following errors are zeroed (no centring, no D, no side guard) - the robot
// walks straight on (STRAIGHT_TRIM). Wall following starts fresh after it.
// The FRONT and line stops below still work during it. 0 = no buffer.
constexpr uint32_t ENTRY_BUFFER_MS    = 3000;

constexpr bool     HOLD_RIGHT_AFTER_TURN = false;  // wall following after the walk-in:
                                                   // false = task-2 steering (LEFT == RIGHT),
                                                   // true = hold RIGHT

// Task-3 wall following after the walk-in: FRONT reading at or below this ->
// stop the run (motors off, back to IDLE; B2 = run again). Not used in task 2.
constexpr float    FRONT_HALT_MM      = 70;

// Wall following after the walk-in ends at a white line: the line array has
// LINE_STOP_MIN_BITS..LINE_STOP_MAX_BITS sensors on the line for LINE_STOP_CONFIRM
// readings in a row -> stop (motors off, back to IDLE). A line straight across the
// path can light all 8 at once - set LINE_STOP_MAX_BITS = 8 to stop on that too.
constexpr int      LINE_STOP_MIN_BITS = 2;
constexpr int      LINE_STOP_MAX_BITS = 3;
constexpr int      LINE_STOP_CONFIRM  = 2;

// =====================================================================
//  Corridor steering (LEFT / RIGHT)
//    e = mm off target (+ve = robot too far right)
//    u = steering, -U_MAX..+U_MAX (+ve = turn left):
//        left motor = BASE_PWM * (1 - u), right motor = BASE_PWM * (1 + u)
//  Starting values only - tune on a mock corridor.
// =====================================================================
constexpr float KP       = 0.010f;    // u per mm off target
constexpr float KD       = 0.6f;      // u per mm/step of drift (damps weaving, reacts to
                                      // heading before the robot is far off-centre)
constexpr float D_SMOOTH = 0.92f;     // drift smoothing (higher = smoother, slower)
constexpr float U_MAX    = 0.7f;      // steering limit. The robot turns slowly (~15 deg/s
                                      // even on the spot), so it needs the full range:
                                      // 0.7 = left 45 / right 255 PWM

// Dead band: within +/- CENTER_BAND_MM of the target the robot doesn't correct
// at all. 5 mm in a 30 cm corridor = robot centre anywhere 14.5-15.5 cm from
// either wall. Outside the band the correction starts from zero (no sudden jump).
constexpr float CENTER_BAND_MM = 5;

// Side guard: LEFT and RIGHT must stay above SIDE_MIN_MM. If one of them drops
// below it, the robot steers away from that wall (KP_SIDE_GUARD per mm below)
// and the centring may not steer towards it. If BOTH are below it the corridor
// is too narrow for the rule, so the guard stays out and normal centring runs.
// With one wall, the robot holds that sensor at SIDE_MIN_MM + CENTER_BAND_MM
// (if that is more than SIDE_TARGET_MM), so the two rules don't fight.
constexpr float SIDE_MIN_MM    = 125;
constexpr float KP_SIDE_GUARD  = 0.02f;   // 10 mm below -> u 0.2

// BLIND (no walls at all, not even for LL / RR): walk straight.
// If your robot drifts sideways when walking with no walls, set this to the
// steering that makes it go straight (+ve = turn left). Also used in entry step 3.
constexpr float STRAIGHT_TRIM = 0.0f;

// Wall ahead. FRONT is smoothed with a moving average of FRONT_AVG_N readings.
// Below FRONT_STOP_MM: stop, walk back until FRONT_BACK_MM, then spin on the spot
// until FRONT_CLEAR_MM. It spins towards the more open side first (LEFT vs RIGHT);
// if after FRONT_SPIN_CHECK_MS the front has not opened up by FRONT_SPIN_GAIN_MM,
// it spins the other way. Only while walking into the corridor (entry step 6) -
// not during wall following.
constexpr int      FRONT_AVG_N        = 4;     // readings in the moving average
constexpr float    FRONT_STOP_MM      = 200;
constexpr float    FRONT_BACK_MM      = 250;
constexpr float    FRONT_CLEAR_MM     = 300;
constexpr int      FRONT_BACK_PWM     = 150;   // walking-backwards speed
constexpr uint32_t FRONT_SPIN_CHECK_MS = 1500; // ~20 deg at ~15 deg/s
constexpr float    FRONT_SPIN_GAIN_MM = 10;
constexpr uint32_t FRONT_BACK_MAX_MS  = 3000;  // safety limits
constexpr uint32_t FRONT_SPIN_MAX_MS  = 8000;
constexpr int      FRONT_ENTRY_TRIES  = 3;     // entry walk: give up after this many

// =====================================================================
//  Motors / timing
// =====================================================================
constexpr int BASE_PWM = 150;          // 0-255. Keep BASE_PWM*(1+U_MAX) <= 255
static_assert(BASE_PWM * (1 + U_MAX) <= 255.5f, "BASE_PWM * (1 + U_MAX) must be <= 255");
constexpr int TURN_PWM = TURN_PWM_DEFAULT;   // spinning on the spot (wall ahead, entry)

constexpr uint32_t PWM_FREQ = 20000;
constexpr uint8_t  PWM_BITS = 8;
constexpr int LEFT_PWM_CH = 2, RIGHT_PWM_CH = 3; // LEDC channels (core 2.x only)

constexpr uint32_t TOF_BUDGET_US = 20000;  // 20 ms per reading
constexpr float    NO_WALL_MM    = 2000;   // value used for timeout / out of range


// #####################################################################
// ##  2. CONTROLLER - steering logic only (no hardware calls)
// #####################################################################
// LEFT / RIGHT only. A wall is there if its reading is below WALL_THRESH_MM.
// Modes:
//   RIGHT  (HOLD_RIGHT) right wall there -> hold RIGHT at RIGHT_TARGET_MM, no guard
//   BOTH   both walls          -> steer until LEFT == RIGHT
//   LEFT   right wall absent   -> hold LEFT at the one-wall distance (130 mm)
//   RIGHT  left wall absent    -> hold RIGHT at the one-wall distance (130 mm)
//   DIAG   no side walls       -> centre on LL / RR: steer until LL - 110 == RR
//          (only when setUseDiag(true); otherwise BLIND)
//   BLIND  nothing at all      -> walk straight

// Side sensor indices (controller order)
enum { S_LEFT = 0, S_LL = 1, S_RR = 2, S_RIGHT = 3, S_COUNT = 4 };

// NOTE: `wf` further down fills this in this exact order.
struct WFParams {
  float wallThresh;                  // LEFT / RIGHT above this = wall absent (mm)
  int   reaccept;                    // readings below wallThresh before a wall counts again
  float sideTarget;                  // one wall: LEFT / RIGHT reading to hold (mm)
  float Kp, Kd, dSmooth, uMax;
  float straightTrim;                // BLIND steering
  float closerL, closerR;            // BOTH: make that wall look this much closer (mm)
  float centerBand;                  // |e| below this: no correction (mm)
  float sideMin, kSideGuard;         // LEFT / RIGHT guard: minimum reading, steering per mm
  float diagThresh, llOffset;        // DIAG mode: LL / RR presence, LL - RR when centred
  bool  holdRight;                   // right wall there: steer on RIGHT only
  float rightTarget;                 // ...holding it at this reading (mm)
};

struct WFOutput {
  enum Mode   { BOTH, LEFT, RIGHT, DIAG, BLIND };
  Mode   mode;
  float  u;                  // steering: +ve = turn left
  // for display / logging
  bool   wallL, wallR;       // left / right wall there (LEFT / RIGHT < WALL_THRESH_MM)
  float  e, p, d;            // error (mm), P part, D part
  bool   inBand;             // inside the dead band: no centring correction
  bool   guardL, guardR;     // LEFT / RIGHT below SIDE_MIN_MM (guard acting)
  float  g;                  // guard steering
};

inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
inline float median3(float a, float b, float c) {       // middle of three values
  float lo = a < b ? a : b, hi = a < b ? b : a;
  float m = hi < c ? hi : c;
  return lo > m ? lo : m;
}

class WallFollower {
 public:
  explicit WallFollower(const WFParams& p) : p_(p) { reset(); }
  void reset();                                          // call before each run
  WFOutput update(const float side[S_COUNT]);            // one control step
  void setHoldRight(bool on) { p_.holdRight = on; }      // switch RIGHT-only steering
  void setUseDiag(bool on)   { useDiag_ = on; }          // false = LL / RR not used
  void requestDReset() { resetD_ = true; }               // next step: no drift carried over

 private:
  void debounce(bool rawOk, bool& ok, int& goodCount);

  WFParams p_;
  bool  wallL_ = true, wallR_ = true;   // wall there (debounced)
  int   goodL_ = 0, goodR_ = 0;
  bool  seeLL_ = true, seeRR_ = true;   // LL / RR see something (debounced)
  int   goodLL_ = 0, goodRR_ = 0;
  WFOutput::Mode prevMode_ = WFOutput::BOTH;
  float ePrev_ = 0, drift_ = 0;
  bool  resetD_ = true;
  bool  useDiag_ = true;                // LLRR mode allowed
};

void WallFollower::reset() {
  // Assume both walls are there (a reading above WALL_THRESH_MM drops one at once).
  wallL_ = wallR_ = true;
  goodL_ = goodR_ = p_.reaccept;
  seeLL_ = seeRR_ = true;
  goodLL_ = goodRR_ = p_.reaccept;
  prevMode_ = WFOutput::BOTH;
  ePrev_ = 0; drift_ = 0;
  resetD_ = true;
}

// Drop a wall at once, but only count it as there again after `reaccept` readings.
void WallFollower::debounce(bool rawOk, bool& ok, int& goodCount) {
  if (!rawOk) { ok = false; goodCount = 0; return; }
  if (!ok && ++goodCount >= p_.reaccept) ok = true;
}

WFOutput WallFollower::update(const float side[S_COUNT]) {
  WFOutput o{};

  // ---- 1. Which walls are there: LEFT / RIGHT below WALL_THRESH_MM (debounced).
  const float rL = side[S_LEFT], rR = side[S_RIGHT];
  debounce(rL < p_.wallThresh, wallL_, goodL_);
  debounce(rR < p_.wallThresh, wallR_, goodR_);
  const bool useL = wallL_, useR = wallR_;
  const float LL = side[S_LL], RR = side[S_RR];
  debounce(LL < p_.diagThresh, seeLL_, goodLL_);
  debounce(RR < p_.diagThresh, seeRR_, goodRR_);

  // One wall: hold that sensor here (not below the guard's minimum + dead band).
  const float tgt = fmaxf(p_.sideTarget, p_.sideMin + p_.centerBand);

  // ---- 2. Mode and error. e in mm, +ve = robot too far right -> turn left.
  //   BOTH : e = (LEFT - RIGHT) / 2   -> 0 when LEFT == RIGHT.
  //   LEFT : e = LEFT - tgt          -> 0 when LEFT reads tgt
  //   RIGHT: e = tgt - RIGHT         -> 0 when RIGHT reads tgt
  //   DIAG : e = ((LL - 110) - RR) / 2 * cos 45 -> 0 when LL - 110 == RR
  //   HOLD_RIGHT: e = rightTarget - RIGHT -> 0 when RIGHT reads rightTarget
  const bool rightOnly = p_.holdRight && useR;
  if (rightOnly)     { o.mode = WFOutput::RIGHT; o.e = p_.rightTarget - rR; }
  else if (useL && useR) { o.mode = WFOutput::BOTH;
                       o.e = ((rL - p_.closerL) - (rR - p_.closerR)) / 2; }
  else if (useL)     { o.mode = WFOutput::LEFT;  o.e = rL - tgt; }
  else if (useR)     { o.mode = WFOutput::RIGHT; o.e = tgt - rR; }
  else if (useDiag_ && seeLL_ && seeRR_) {
                       o.mode = WFOutput::DIAG;
                       o.e = ((LL - p_.llOffset) - RR) / 2 * 0.7071f; }
  else                 o.mode = WFOutput::BLIND;

  // ---- 3. Steering u = Kp * e + Kd * drift (drift = smoothed change of e),
  //      with a dead band, plus the side guard.
  if (o.mode != WFOutput::BLIND) {
    // Mode change: e now comes from a different wall -> no D-kick.
    if (o.mode != prevMode_ || resetD_) ePrev_ = o.e;
    if (resetD_) drift_ = 0;
    resetD_ = false;
    drift_ = p_.dSmooth * drift_ + (1 - p_.dSmooth) * (o.e - ePrev_);
    const float b = p_.centerBand;
    const float eOut = (o.e > b) ? o.e - b : (o.e < -b) ? o.e + b : 0;
    o.inBand = (eOut == 0);
    o.p = p_.Kp * eOut;
    o.d = o.inBand ? 0 : p_.Kd * drift_;
    float uc = o.p + o.d;                                  // centring

    // Side guard (only when exactly one of LEFT / RIGHT is below the minimum).
    // Not while holding RIGHT: it would fight the target (both sides read ~100 mm
    // when centred, below SIDE_MIN_MM).
    o.guardL = !rightOnly && wallL_ && rL < p_.sideMin;
    o.guardR = !rightOnly && wallR_ && rR < p_.sideMin;
    if (o.guardL && o.guardR) o.guardL = o.guardR = false;   // can't satisfy both
    if (o.guardL) { uc = fminf(uc, 0); o.g = -p_.kSideGuard * (p_.sideMin - rL); }  // -> right
    if (o.guardR) { uc = fmaxf(uc, 0); o.g =  p_.kSideGuard * (p_.sideMin - rR); }  // -> left

    o.u = clampf(uc + o.g, -p_.uMax, p_.uMax);
    ePrev_ = o.e;
  } else {
    o.u = p_.straightTrim;            // no walls: walk straight
  }
  prevMode_ = o.mode;

  o.wallL = wallL_; o.wallR = wallR_;
  return o;
}

// LEFT wall -> gap -> wall again (stop condition). One update per control step.
//   WAIT  : waiting for the 1st wall   (STOP_WALL_CONFIRM readings below the threshold)
//   WALL1 : on the 1st wall, waiting for the gap (STOP_GAP_CONFIRM readings above it)
//   GAP   : in the gap, waiting for the 2nd wall (STOP_WALL_CONFIRM readings below it)
//   WALL2 : 2nd wall seen -> stop
class LeftWall2Stop {
 public:
  enum State { WAIT, WALL1, GAP, WALL2 };
  void reset() { st_ = WAIT; cnt_ = 0; }
  bool update(float left) {                     // true once the 2nd wall is confirmed
    const bool wall = left < WALL_THRESH_MM;
    switch (st_) {
      case WAIT:  advance(wall,  STOP_WALL_CONFIRM, WALL1); break;
      case WALL1: advance(!wall, STOP_GAP_CONFIRM,  GAP);   break;
      case GAP:   advance(wall,  STOP_WALL_CONFIRM, WALL2); break;
      case WALL2: break;
    }
    return st_ == WALL2;
  }
  State state() const { return st_; }
  static const char* nameOf(State s) {
    static const char* N[] = {"wait", "wall", "gap", "WALL2"};
    return N[s];
  }
  const char* name() const { return nameOf(st_); }
 private:
  void advance(bool cond, int need, State next) {
    cnt_ = cond ? cnt_ + 1 : 0;
    if (cnt_ >= need) { st_ = next; cnt_ = 0; }
  }
  State st_ = WAIT;
  int   cnt_ = 0;
};

// End of task 2 (see section 1). One update per control step.
//   WAIT_FRONT : wall following, waiting for FRONT < T2_END_FRONT_MM
//                (T2_FRONT_CONFIRM readings)
//   WAIT_WALLS : FRONT seen; walking straight forward, waiting for LEFT and RIGHT
//                both < WALL_THRESH_MM (T2_WALLS_CONFIRM readings)
//   DONE       : inside the task-3 corridor -> task 3
class Task2End {
 public:
  enum State { WAIT_FRONT, WAIT_WALLS, DONE };
  void reset() { st_ = WAIT_FRONT; cnt_ = 0; }
  bool update(float front, float left, float right) {   // true once the walls are seen
    switch (st_) {
      case WAIT_FRONT: advance(front < T2_END_FRONT_MM, T2_FRONT_CONFIRM, WAIT_WALLS); break;
      case WAIT_WALLS: advance(left < WALL_THRESH_MM && right < WALL_THRESH_MM,
                               T2_WALLS_CONFIRM, DONE); break;
      case DONE:       break;
    }
    return st_ == DONE;
  }
  State state() const { return st_; }
  static const char* nameOf(State s) {
    static const char* N[] = {"front", "fwd", "DONE"};
    return N[s];
  }
  const char* name() const { return nameOf(st_); }
 private:
  void advance(bool cond, int need, State next) {
    cnt_ = cond ? cnt_ + 1 : 0;
    if (cnt_ >= need) { st_ = next; cnt_ = 0; }
  }
  State st_ = WAIT_FRONT;
  int   cnt_ = 0;
};


// #####################################################################
// ##  3. HARDWARE, OLED, setup() and loop()
// #####################################################################
// All five sensors, in the order of the table in section 1 (LL, LEFT, FRONT, RIGHT, RR).
static VL53L0X tof[TOF_COUNT];

// Which table entry feeds each controller input (S_LEFT, S_LL, S_RR, S_RIGHT).
static const int SIDE_TOF[S_COUNT] = {T_LEFT, T_LL, T_RR, T_RIGHT};

// Task 2 wall following: the task-2 settings (no RIGHT-only steering, LLRR mode on).
// Same steering as the task-2 code.
static WallFollower wf2(WFParams{
    WALL_THRESH_MM, REACCEPT,
    SIDE_TARGET_MM,
    KP, KD, D_SMOOTH, U_MAX,
    STRAIGHT_TRIM,
    WALL_CLOSER_LEFT_MM, WALL_CLOSER_RIGHT_MM,
    CENTER_BAND_MM,
    SIDE_MIN_MM, KP_SIDE_GUARD,
    DIAG_THRESH_MM, LL_OFFSET_MM,
    false, RIGHT_TARGET_MM});

// Task 3 wall following: the task-3 settings (HOLD_RIGHT; LLRR only after the walk-in).
static WallFollower wf3(WFParams{
    WALL_THRESH_MM, REACCEPT,
    SIDE_TARGET_MM,
    KP, KD, D_SMOOTH, U_MAX,
    STRAIGHT_TRIM,
    WALL_CLOSER_LEFT_MM, WALL_CLOSER_RIGHT_MM,
    CENTER_BAND_MM,
    SIDE_MIN_MM, KP_SIDE_GUARD,
    DIAG_THRESH_MM, LL_OFFSET_MM,
    HOLD_RIGHT, RIGHT_TARGET_MM});

static LeftWall2Stop leftStop;  // task 3: second left wall
static Task2End t2End;          // task 2: FRONT < 70, then forward until both side walls

enum class Mode { IDLE, RUN };
static Mode mode = Mode::IDLE;
static uint32_t stepNo = 0;
static int runPhase = 0;        // 0 = task 2, 1 = task 3 before the turn (hold RIGHT),
                                // 2 = task 3 after the walk-in
static uint16_t lastLine = 0;   // line array bits (phase 2), for log / screen
static int lineHits = 0;        // readings in a row with a white line (phase 2)
static uint32_t tBuffer = 0;    // when the entry buffer started (phase 2)
static bool inBuffer = false;   // entry buffer running: errors zeroed

// ---------------------------------------------------------------------
//  OLED: 8 lines x 21 characters
// ---------------------------------------------------------------------
// Keeps the I2C bus at 400 kHz after each update (the ToF sensors share it).
static Adafruit_SSD1306 oled(OLED_W, OLED_H, &Wire, -1, 400000UL, 400000UL);
static bool oledOk = false;
static char oledText[8][22];
static char oledBig[11];        // optional large text on rows 0-1 (10 characters max)

static void oledClear() {
  for (int r = 0; r < 8; r++) oledText[r][0] = 0;
  oledBig[0] = 0;
}
static void oledBigLine(const char* t) {          // large text in place of rows 0-1
  snprintf(oledBig, sizeof oledBig, "%s", t);
}
static void oledLine(int row, const char* fmt, ...) {
  if (row < 0 || row > 7) return;
  va_list a;
  va_start(a, fmt);
  vsnprintf(oledText[row], sizeof oledText[row], fmt, a);
  va_end(a);
}
static void oledShow() {
  if (!oledOk) return;
  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  int first = 0;
  if (oledBig[0]) {                 // big text (size 2 = 16 px high) on rows 0-1
    oled.setTextSize(2);
    oled.setCursor(0, 0);
    oled.print(oledBig);
    oled.setTextSize(1);
    first = 2;
  }
  for (int r = first; r < 8; r++) {
    oled.setCursor(0, r * 8);
    oled.print(oledText[r]);
  }
  oled.display();
}

static void oledSetup() {
  // periphBegin = false: Wire is already started on GPIO 4/5; don't restart it.
  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, true, false);
  if (!oledOk) Serial.println("OLED not found - check OLED_ADDR");
}

// ---------------------------------------------------------------------
//  Motors (TB6612FNG)
// ---------------------------------------------------------------------
static void pwmSetup(int pin, int ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;
  ledcAttach(pin, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(ch, PWM_FREQ, PWM_BITS);
  ledcAttachPin(pin, ch);
#endif
}

static void pwmWrite(int pin, int ch, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(ch, duty);
#endif
}

// speed: -255..255, +ve = forward
// One side: speed -255..255, +ve = forward.
static void driveOne(int fwdPin, int bwdPin, int pwmPin, int ch, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0)      { digitalWrite(fwdPin, HIGH); digitalWrite(bwdPin, LOW);  }
  else if (speed < 0) { digitalWrite(fwdPin, LOW);  digitalWrite(bwdPin, HIGH); }
  else                { digitalWrite(fwdPin, LOW);  digitalWrite(bwdPin, LOW);  }   // coast
  pwmWrite(pwmPin, ch, abs(speed));
}

// left / right: -255..255, +ve = forward. Turn left = (-, +).
static void setMotors(int left, int right) {
  driveOne(lmotf, lmotb, lmotspd, LEFT_PWM_CH,  left);
  driveOne(rmotf, rmotb, rmotspd, RIGHT_PWM_CH, right);
}

static void motorsSetup() {
  int outs[] = {lmotf, lmotb, rmotf, rmotb};
  for (int p : outs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pwmSetup(lmotspd, LEFT_PWM_CH);
  pwmSetup(rmotspd, RIGHT_PWM_CH);
  setMotors(0, 0);
}

// ---------------------------------------------------------------------
//  ToF sensors
// ---------------------------------------------------------------------
// All VL53L0X boot at 0x29. Keep all in reset, then wake one at a time
// and give each its own address.
static bool tofOk[TOF_COUNT];

static bool initOneTof(VL53L0X& s, int xshut, uint8_t addr, const char* name) {
  digitalWrite(xshut, HIGH);
  delay(10);
  s.setTimeout(100);
  if (!s.init()) {
    Serial.printf("ToF %s: init FAILED\n", name);
    return false;
  }
  s.setAddress(addr);
  s.setMeasurementTimingBudget(TOF_BUDGET_US);
  s.startContinuous();
  Serial.printf("ToF %s: OK at 0x%02X\n", name, addr);
  return true;
}

static bool tofSetup() {
  for (int i = 0; i < TOF_COUNT; i++) {            // all in reset -> none at 0x29
    pinMode(TOF_XSHUT[i], OUTPUT);
    digitalWrite(TOF_XSHUT[i], LOW);
  }
  delay(10);
  bool ok = true;
  for (int i = 0; i < TOF_COUNT; i++) {            // wake one at a time, re-address
    tofOk[i] = initOneTof(tof[i], TOF_XSHUT[i], TOF_ADDR[i], TOF_NAME[i]);
    ok &= tofOk[i];
  }
  return ok;
}

// One reading in mm. Timeout or out-of-range -> NO_WALL_MM ("nothing there").
static float readMm(VL53L0X& s) {
  uint16_t d = s.readRangeContinuousMillimeters();
  if (s.timeoutOccurred() || d >= 8000) return NO_WALL_MM;
  return d;
}

struct Ranges {
  float raw[TOF_COUNT];   // table order: LL, LEFT, FRONT, RIGHT, RR
  float side[S_COUNT];    // controller order: S_LEFT, S_LL, S_RR, S_RIGHT
  float F;
};

// Median of 3 fresh readings per sensor. All sensors measure at the same
// time, so this takes ~3 x 20 ms, which also sets the control period.
static Ranges readSensors() {
  float v[TOF_COUNT][3];
  for (int k = 0; k < 3; k++)
    for (int i = 0; i < TOF_COUNT; i++) v[i][k] = readMm(tof[i]);
  Ranges r;
  for (int i = 0; i < TOF_COUNT; i++) r.raw[i] = median3(v[i][0], v[i][1], v[i][2]);
  for (int s = 0; s < S_COUNT; s++)   r.side[s] = r.raw[SIDE_TOF[s]];
  r.F = r.raw[T_FRONT];
  return r;
}

// Moving average of the last N values.
template <int N> struct MovingAvgN {
  float buf[N];
  int   n = 0, i = 0;
  float sum = 0;
  void  reset() { n = 0; i = 0; sum = 0; }
  float add(float v) {
    if (n == N) sum -= buf[i]; else n++;
    buf[i] = v; sum += v;
    i = (i + 1) % N;
    return sum / n;
  }
};
using MovingAvg = MovingAvgN<FRONT_AVG_N>;          // FRONT (task-2 entry)

// ---------------------------------------------------------------------
//  Button 2 during a move (task-2 entry, task-3 reverse / turn / walk-in)
// ---------------------------------------------------------------------
// During a move: Button 2 pressed? Then stop the motors and wait for release.
static bool stopPressed() {
  if (digitalRead(PIN_BTN_START) != LOW) return false;
  setMotors(0, 0);
  while (digitalRead(PIN_BTN_START) == LOW) delay(5);
  return true;
}

#if !WALL_FOLLOW_TEST   // ---- turning code, left out in the wall-following test
// ---------------------------------------------------------------------
//  Start of task 2: timed 90 deg turn on the spot at the yellow dot
// ---------------------------------------------------------------------
// Wait, but give up if Button 2 is pressed. Returns false if stopped.
static bool waitOrStop(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    if (stopPressed()) return false;
    delay(5);
  }
  return true;
}

// ---------------------------------------------------------------------
//  Wall ahead: stop, walk back until FRONT >= FRONT_BACK_MM, then spin on the
//  spot until FRONT > FRONT_CLEAR_MM. Spins towards firstDir first (+1 = left,
//  -1 = right); if the front hasn't opened up by FRONT_SPIN_GAIN_MM after
//  FRONT_SPIN_CHECK_MS, spins the other way. Returns false if Button 2 was pressed.
// ---------------------------------------------------------------------
static bool clearFront(int firstDir) {
  MovingAvg avg;
  float f = 0;
  setMotors(0, 0);
  Serial.printf("FRONT: wall ahead - backing up to %.0f mm\n", FRONT_BACK_MM);
  oledClear(); oledBigLine("BACK UP");
  oledLine(3, "front < %.0f mm", FRONT_STOP_MM);
  oledLine(4, "back to %.0f mm", FRONT_BACK_MM);
  oledShow();

  // 1. Walk backwards until the front is FRONT_BACK_MM away.
  setMotors(-FRONT_BACK_PWM, -FRONT_BACK_PWM);
  uint32_t t0 = millis();
  while (millis() - t0 < FRONT_BACK_MAX_MS) {
    if (stopPressed()) return false;
    f = avg.add(readMm(tof[T_FRONT]));                   // ~20 ms per reading
    if (f >= FRONT_BACK_MM) break;
  }
  setMotors(0, 0);

  // 2. Spin until the front is clear; swap direction if it doesn't open up.
  int dir = firstDir;
  bool swapped = false;
  const float fStart = f;
  oledClear(); oledBigLine(dir > 0 ? "SPIN LEFT" : "SPIN RIGHT");
  oledLine(3, "until front > %.0f", FRONT_CLEAR_MM);
  oledShow();
  setMotors(-dir * TURN_PWM, dir * TURN_PWM);              // left: L back, R forward
  t0 = millis();
  uint32_t tDir = t0;
  while (millis() - t0 < FRONT_SPIN_MAX_MS) {
    if (stopPressed()) return false;
    f = avg.add(readMm(tof[T_FRONT]));
    if (f > FRONT_CLEAR_MM) break;
    if (!swapped && millis() - tDir > FRONT_SPIN_CHECK_MS && f < fStart + FRONT_SPIN_GAIN_MM) {
      dir = -dir;                                          // not opening up: other way
      swapped = true;
      tDir = millis();
      Serial.printf("FRONT: no change (%.0f mm) - spinning the other way\n", f);
      oledClear(); oledBigLine(dir > 0 ? "SPIN LEFT" : "SPIN RIGHT");
      oledLine(3, "other way, front %.0f", f);
      oledShow();
      setMotors(-dir * TURN_PWM, dir * TURN_PWM);
    }
  }
  setMotors(0, 0);
  Serial.printf("FRONT: %s, front %.0f mm\n", f > FRONT_CLEAR_MM ? "clear" : "SPIN TIMEOUT", f);
  return true;
}

#endif  // !WALL_FOLLOW_TEST

// ---------------------------------------------------------------------
//  Line sensor - read the same way as readsensors() in the task-1 code
// ---------------------------------------------------------------------
static void lineSetup() {
  for (int i = 0; i < IR_COUNT; i++) pinMode(IR_SENSORS[i], INPUT);
}

// Bit = 1 when that sensor reads LOW (on the line). First sensor = highest bit.
// `count` (optional) gets how many sensors are on the line.
static uint16_t readLine(int* count = nullptr) {
  uint16_t out = 0;
  int n = 0;
  for (int i = 0; i < IR_COUNT; i++) {
    out <<= 1;
    if (!digitalRead(IR_SENSORS[i])) {
      out |= 1;
      n++;
    }
  }
  delay(5);
  if (count) *count = n;
  return out;
}

static void lineBits(uint16_t v, char out[IR_COUNT + 1]) {   // e.g. "00011000"
  for (int i = 0; i < IR_COUNT; i++) out[i] = (v >> (IR_COUNT - 1 - i)) & 1 ? '1' : '0';
  out[IR_COUNT] = 0;
}

#if !WALL_FOLLOW_TEST   // ---- entry sequence, left out in the wall-following test
// ---------------------------------------------------------------------
//  Start of task 2 at the end of task 1. After this, wall following takes over.
//  Returns false if stopped (Button 2), the line wasn't found or no wall was seen.
// ---------------------------------------------------------------------
// Is the sensor at the robot's left (or right) end of the array on the line?
// readLine(): IR_SENSORS[0] = highest bit, IR_SENSORS[IR_COUNT-1] = bit 0.
static bool lineEndOn(uint16_t bits, bool leftEnd) {
  const bool firstSensor = (leftEnd == LINE_FIRST_IS_LEFT);
  return firstSensor ? ((bits >> (IR_COUNT - 1)) & 1) : (bits & 1);
}

// Square up on the line, in three phases:
//   1. Each side walks backwards (slowly) until its end of the array is on the
//      line, then holds. A side that came off the line again (went past it) walks
//      forwards. -> both ends on the line.
//   2. Each side walks forwards until its end of the array has just left the line,
//      then holds -> both ends sit at the same edge of the line. (All sensors on
//      the line alone still allows an angle of about line width / array length.)
//   3. Both sides walk backwards together until ENTRY_ALIGN_BITS sensors are on
//      the line for 3 readings in a row.
//   Phases 2-3 run ENTRY_ALIGN_PASSES times: while one side walks, the other
//   side's end still moves a little, so each pass removes part of the angle.
// `aligned` = finished before ENTRY_ALIGN_MAX_MS. Returns false only if Button 2.
static bool alignOnLine(bool& aligned, uint16_t& line) {
  bool reached[2] = {false, false};           // 0 = left end, 1 = right end
  int phase = 1, stable = 0, n = 0, pass = 1;
  aligned = false;
  uint32_t t0 = millis();
  while (millis() - t0 < ENTRY_ALIGN_MAX_MS) {
    if (stopPressed()) return false;
    line = readLine(&n);                                    // includes a 5 ms delay
    const bool on[2] = {lineEndOn(line, true), lineEndOn(line, false)};
    int speed[2] = {0, 0};
    if (phase == 1) {                                       // both ends onto the line
      if (on[0] && on[1]) { phase = 2; setMotors(0, 0); continue; }
      for (int s = 0; s < 2; s++) {
        if (on[s])            { speed[s] = 0; reached[s] = true; }        // on: hold
        else if (!reached[s])   speed[s] = -ENTRY_ALIGN_PWM;              // not there yet
        else                    speed[s] = +ENTRY_ALIGN_PWM;              // went past it
      }
    } else if (phase == 2) {                                // both ends to the front edge
      stable = (!on[0] && !on[1]) ? stable + 1 : 0;
      if (stable >= 3) { phase = 3; stable = 0; setMotors(0, 0); continue; }
      for (int s = 0; s < 2; s++) speed[s] = on[s] ? +ENTRY_ALIGN_PWM : 0;
    } else {                                                // back onto the line, together
      if (n >= ENTRY_ALIGN_BITS) {
        setMotors(0, 0);
        if (++stable >= 3) {
          if (pass >= ENTRY_ALIGN_PASSES) { aligned = true; break; }
          pass++; phase = 2; stable = 0;                    // once more, finer
        }
        continue;
      }
      stable = 0;
      speed[0] = speed[1] = -ENTRY_ALIGN_PWM;
    }
    setMotors(speed[0], speed[1]);                          // left side, right side
  }
  setMotors(0, 0);
  return true;
}

// Walk backwards until the line sensor sees a line. Returns 1 = found,
// 0 = not found within maxMs (motors stopped, message shown), -1 = Button 2.
static int backToLine(uint32_t maxMs, const char* step, uint16_t& line) {
  char bits[IR_COUNT + 1];
  oledLine(2, "%s Back to the line", step);
  oledLine(3, "");
  oledShow();
  setMotors(-ENTRY_REVERSE_PWM, -ENTRY_REVERSE_PWM);
  uint32_t t0 = millis();
  while (millis() - t0 < maxMs) {
    if (stopPressed()) return -1;
    int n;
    line = readLine(&n);                                   // includes a 5 ms delay
    if (n >= LINE_MIN_BITS) {
      lineBits(line, bits);
      Serial.printf("ENTRY %s: line found (%s) after %lu ms\n", step, bits,
                    (unsigned long)(millis() - t0));
      return 1;                                            // motors still reversing
    }
  }
  setMotors(0, 0);
  lineBits(line, bits);
  Serial.printf("ENTRY %s: line not found while walking backwards\n", step);
  oledLine(2, "%s LINE NOT FOUND", step);
  oledLine(3, "bits %s", bits);
  oledLine(5, "Check IR_SENSORS pins");
  oledShow();
  delay(3000);
  return 0;
}

static bool entrySequence() {
  char bits[IR_COUNT + 1];
  uint16_t line = 0;
  oledClear(); oledLine(0, "ENTRY"); oledShow();

  // 1. Walk backwards until the line sensor sees the line.
  if (backToLine(ENTRY_REVERSE_MAX_MS, "1", line) != 1) return false;

  // 2. Don't turn yet: keep walking backwards a bit past the line.
  oledLine(2, "2 Back %lu ms more", (unsigned long)ENTRY_BACK_AFTER_LINE_MS);
  oledShow();
  if (!waitOrStop(ENTRY_BACK_AFTER_LINE_MS)) return false;   // motors still reversing
  setMotors(0, 0);

  // 3. Turn left on the spot (timed).
  oledLine(2, "3 Turning (%lu ms)", (unsigned long)ENTRY_TURN_MS);
  oledShow();
  setMotors(-ENTRY_TURN_DIR * ENTRY_TURN_PWM, ENTRY_TURN_DIR * ENTRY_TURN_PWM);  // left: L back, R fwd
  if (!waitOrStop(ENTRY_TURN_MS)) return false;
  setMotors(0, 0);
  if (!waitOrStop(ENTRY_PAUSE_MS)) return false;

  // 4. Walk backwards again until the line sensor sees a line.
  if (backToLine(ENTRY_LINE2_MAX_MS, "4", line) != 1) return false;

  // 5. Square up on that line (all sensors on it).
  oledLine(2, "5 Align on line");
  oledShow();
  bool aligned;
  uint32_t t0 = millis();
  if (!alignOnLine(aligned, line)) return false;
  lineBits(line, bits);
  Serial.printf("ENTRY 5: %s (%s) after %lu ms\n", aligned ? "aligned" : "ALIGN TIMEOUT, carrying on",
                bits, (unsigned long)(millis() - t0));
  oledLine(2, aligned ? "5 Aligned" : "5 Align timeout");
  oledLine(3, "bits %s", bits);
  oledShow();

  // 6. Walk forward until LEFT and RIGHT both see a wall closer than ENTRY_WALL_MM
  //    (either one if !ENTRY_NEED_BOTH_WALLS). On the way, steer to hold the LEFT
  //    moving average at CORRIDOR_THRESH_MM. A wall ahead (FRONT average <
  //    FRONT_STOP_MM) -> stop / back up / spin, then carry on.
  //    Safety: stops after ENTRY_FORWARD_MAX_MS of walking.
  oledLine(2, ENTRY_NEED_BOTH_WALLS ? "6 Fwd till L&R < %.0f" : "6 Fwd till L|R < %.0f",
           ENTRY_WALL_MM);
  oledShow();
  setMotors((int)lroundf(BASE_PWM * (1 - STRAIGHT_TRIM)),
            (int)lroundf(BASE_PWM * (1 + STRAIGHT_TRIM)));
  t0 = millis();
  float left = NO_WALL_MM, right = NO_WALL_MM;
  bool atWalls = false;
  MovingAvg fAvg;
  MovingAvgN<CORRIDOR_AVG_N> leftAvg;                      // LEFT, for staying on line
  int tries = 0, k = 0;
  // Heading estimate (deg, + = left of the squared-up direction): turn rate per
  // unit of steering, from the timed turn (ENTRY_TURN_MS ~ 90 deg at ENTRY_TURN_PWM).
  const float degPerSecPerU = 90.0f / (ENTRY_TURN_MS / 1000.0f) * BASE_PWM / ENTRY_TURN_PWM;
  float head = 0, uPrev = STRAIGHT_TRIM;
  uint32_t tPrev = millis();
  while (millis() - t0 < ENTRY_FORWARD_MAX_MS && tries <= FRONT_ENTRY_TRIES) {
    if (stopPressed()) return false;
    if (fAvg.add(readMm(tof[T_FRONT])) < FRONT_STOP_MM) {  // wall ahead: clear it
      if (++tries > FRONT_ENTRY_TRIES) break;              // keeps finding walls: give up
      const uint32_t tm = millis();
      if (!clearFront(left >= right ? +1 : -1)) return false;
      t0 += millis() - tm;                                 // manoeuvre time doesn't count
      fAvg.reset();
      leftAvg.reset();                                     // heading changed: start again
      head = 0; uPrev = STRAIGHT_TRIM; tPrev = millis();
      oledClear(); oledLine(0, "ENTRY");
      oledLine(2, ENTRY_NEED_BOTH_WALLS ? "6 Fwd till L&R < %.0f" : "6 Fwd till L|R < %.0f",
               ENTRY_WALL_MM);
      oledShow();
      setMotors((int)lroundf(BASE_PWM * (1 - STRAIGHT_TRIM)),
                (int)lroundf(BASE_PWM * (1 + STRAIGHT_TRIM)));
      continue;
    }
    left  = readMm(tof[T_LEFT]);
    right = readMm(tof[T_RIGHT]);
    const bool seeL = left < ENTRY_WALL_MM, seeR = right < ENTRY_WALL_MM;
    if (ENTRY_NEED_BOTH_WALLS ? (seeL && seeR) : (seeL || seeR)) { atWalls = true; break; }

    // Stay on line: hold the LEFT moving average at CORRIDOR_THRESH_MM.
    const uint32_t now = millis();
    head += degPerSecPerU * (uPrev - STRAIGHT_TRIM) * (now - tPrev) / 1000.0f;
    tPrev = now;
    float want = 0, avgL = 0;                              // wanted heading (deg)
    if (left > ENTRY_WALL_MM && left < NO_WALL_MM) {
      avgL = leftAvg.add(left);
      const float e = avgL - CORRIDOR_THRESH_MM;           // + = too far from the left
      const float eOut = (e > CORRIDOR_BAND_MM) ? e - CORRIDOR_BAND_MM
                       : (e < -CORRIDOR_BAND_MM) ? e + CORRIDOR_BAND_MM : 0;
      want = clampf(CORRIDOR_DEG_PER_MM * eOut, -CORRIDOR_MAX_DEG, CORRIDOR_MAX_DEG);
    }
    const float u = clampf(STRAIGHT_TRIM + CORRIDOR_U_PER_DEG * (want - head), -U_MAX, U_MAX);
    uPrev = u;
    setMotors((int)lroundf(BASE_PWM * (1 - u)), (int)lroundf(BASE_PWM * (1 + u)));
    if (++k % 5 == 0) {                                    // OLED now and then (~25 ms)
      if (avgL > 0) oledLine(3, "LEFT avg %4.0f", avgL);
      else          oledLine(3, "LEFT %4.0f (not used)", left);
      oledLine(4, "head %+4.1f want %+4.1f", head, want);
      oledShow();
    }
  }
  Serial.printf("ENTRY: forward done (%s), LEFT=%.0f RIGHT=%.0f\n",
                atWalls ? "walls seen" : tries > FRONT_ENTRY_TRIES ? "walls ahead, gave up" : "TIMEOUT",
                left, right);
  if (!atWalls) {
    setMotors(0, 0);
    oledLine(2, "WALLS NOT FOUND");
    oledLine(3, "LEFT %4.0f RIGHT %4.0f", left, right);
    oledShow();
    delay(3000);
    return false;
  }
  oledLine(2, "7 In the corridor");
  oledLine(3, "LEFT %4.0f RIGHT %4.0f", left, right);
  oledShow();
  return true;                                               // keep walking: wall following takes over
}
#endif  // !WALL_FOLLOW_TEST

// ---------------------------------------------------------------------
//  Task 3, at the second left wall: reverse, turn, walk into the corridor
// ---------------------------------------------------------------------
// Reverse until FRONT >= BACK_TO_FRONT_MM (BACK_CONFIRM readings in a row).
// If it already reads that much standing still, don't move.
// Returns 1 = done (motors stopped), 0 = timeout, -1 = Button 2.
static int reverseToFront() {
  oledClear();
  oledBigLine("REVERSE");
  oledLine(3, "until FRONT >= %.0f", BACK_TO_FRONT_MM);
  oledShow();
  int hits = 0;
  float f = NO_WALL_MM;
  for (int i = 0; i < BACK_CONFIRM; i++) {                   // standing still
    f = readMm(tof[T_FRONT]);
    hits = (f >= BACK_TO_FRONT_MM) ? hits + 1 : 0;
  }
  if (hits >= BACK_CONFIRM) {
    Serial.printf("REVERSE: FRONT %.0f >= %.0f mm already - not moving\n", f, BACK_TO_FRONT_MM);
    return 1;
  }
  Serial.printf("REVERSE: FRONT %.0f mm - reversing to %.0f mm\n", f, BACK_TO_FRONT_MM);
  setMotors(-BACK_PWM, -BACK_PWM);
  const uint32_t t0 = millis();
  for (uint32_t step = 1; millis() - t0 < BACK_MAX_MS; step++) {
    if (stopPressed()) return -1;
    f = readMm(tof[T_FRONT]);                                // ~20 ms per reading
    hits = (f >= BACK_TO_FRONT_MM) ? hits + 1 : 0;
    if (hits >= BACK_CONFIRM) {
      setMotors(0, 0);
      Serial.printf("REVERSE: FRONT %.0f >= %.0f mm after %lu ms\n",
                    f, BACK_TO_FRONT_MM, (unsigned long)(millis() - t0));
      return 1;
    }
    if (step % 5 == 0) Serial.printf("REV  FRONT=%4.0f\n", f);
  }
  setMotors(0, 0);
  return 0;
}

// Spin left on the spot until FRONT >= TURN_FRONT_MM for TURN_CONFIRM readings in a
// row, after at least TURN_MIN_MS. LL / RR not used.
// Returns 1 = done (motors stopped), 0 = timeout, -1 = Button 2.
static int turnLeftToOpen() {
  oledClear();
  oledBigLine("TURN LEFT");
  oledLine(2, "until FRONT >= %.0f", TURN_FRONT_MM);
  oledShow();
  setMotors(-TURN_PWM, TURN_PWM);                            // left: L back, R forward
  const uint32_t t0 = millis();
  int hits = 0;
  for (uint32_t step = 1; millis() - t0 < TURN_MAX_MS; step++) {
    if (stopPressed()) return -1;
    const Ranges r = readSensors();                          // ~60 ms
    const float F = r.F;
    const bool armed = millis() - t0 >= TURN_MIN_MS;
    hits = (armed && F >= TURN_FRONT_MM) ? hits + 1 : 0;
    Serial.printf("TURN %3lu FRONT=%4.0f RIGHT=%4.0f%s\n", (unsigned long)step, F,
                  r.raw[T_RIGHT], !armed ? " (min time)" : "");
    if (hits >= TURN_CONFIRM) {
      setMotors(0, 0);
      Serial.printf("TURN: FRONT %.0f after %lu ms (RIGHT %.0f)\n", F,
                    (unsigned long)(millis() - t0), r.raw[T_RIGHT]);
      return 1;
    }
    if (OLED_RUN_EVERY > 0 && step % OLED_RUN_EVERY == 0) {
      oledLine(4, "FRONT %4.0f", F);
      oledLine(5, "RIGHT %4.0f", r.raw[T_RIGHT]);
      oledLine(6, armed ? "checking" : "min time");
      oledShow();
    }
  }
  setMotors(0, 0);
  return 0;
}

// Walk forward into the corridor until LEFT and RIGHT both read < WALK_WALL_MM:
// straight, or (WALK_HOLD_RIGHT) holding the RIGHT moving average at WALK_RIGHT_MM
// with the task-2 entry-walk logic.
// Returns 1 = inside (motors still walking), 0 = timeout, -1 = B2.
static int walkIntoCorridor() {
  oledClear();
  oledBigLine("WALK IN");
  if (WALK_HOLD_RIGHT) oledLine(2, "hold RIGHT %.0f", WALK_RIGHT_MM);
  else                 oledLine(2, "straight, L&R < %.0f", WALK_WALL_MM);
  oledShow();
  setMotors((int)lroundf(BASE_PWM * (1 - STRAIGHT_TRIM)),
            (int)lroundf(BASE_PWM * (1 + STRAIGHT_TRIM)));
  MovingAvgN<WALK_AVG_N> rightAvg;
  // Heading estimate (deg, + = left of the direction the turn ended in): turn rate
  // per unit of steering, from TURN90_MS (~90 deg at TURN_PWM).
  const float degPerSecPerU = 90.0f / (TURN90_MS / 1000.0f) * BASE_PWM / TURN_PWM;
  float head = 0, uPrev = STRAIGHT_TRIM;
  float left = NO_WALL_MM, right = NO_WALL_MM;
  const uint32_t t0 = millis();
  uint32_t tPrev = t0;
  for (uint32_t step = 1; millis() - t0 < WALK_MAX_MS; step++) {
    if (stopPressed()) return -1;
    const Ranges r = readSensors();                          // ~60 ms
    left  = r.raw[T_LEFT];
    right = r.raw[T_RIGHT];
    if (left < WALK_WALL_MM && right < WALK_WALL_MM) {       // inside the corridor
      Serial.printf("WALK: inside (LEFT=%.0f RIGHT=%.0f) after %lu ms\n",
                    left, right, (unsigned long)(millis() - t0));
      oledLine(3, "Inside: L %4.0f R %4.0f", left, right);
      oledShow();
      return 1;                                              // wall following takes over
    }

    // WALK_HOLD_RIGHT: hold the RIGHT moving average at WALK_RIGHT_MM. Otherwise
    // want stays 0 -> keep the turn's direction (walk straight).
    const uint32_t now = millis();
    head += degPerSecPerU * (uPrev - STRAIGHT_TRIM) * (now - tPrev) / 1000.0f;
    tPrev = now;
    float want = 0, avgR = 0;                                // wanted heading (deg)
    if (WALK_HOLD_RIGHT && right < WALK_RIGHT_MAX_MM) {
      avgR = rightAvg.add(right);
      const float e = WALK_RIGHT_MM - avgR;                  // + = too close to the right
      const float eOut = (e > WALK_BAND_MM) ? e - WALK_BAND_MM
                       : (e < -WALK_BAND_MM) ? e + WALK_BAND_MM : 0;
      want = clampf(WALK_DEG_PER_MM * eOut, -WALK_MAX_DEG, WALK_MAX_DEG);
    }
    const float u = clampf(STRAIGHT_TRIM + WALK_U_PER_DEG * (want - head), -U_MAX, U_MAX);
    uPrev = u;
    setMotors((int)lroundf(BASE_PWM * (1 - u)), (int)lroundf(BASE_PWM * (1 + u)));

    Serial.printf("WALK %3lu LEFT=%4.0f RIGHT=%4.0f avgR=%4.0f head=%+5.1f want=%+5.1f u=%+5.2f\n",
                  (unsigned long)step, left, right, avgR, head, want, u);
    if (OLED_RUN_EVERY > 0 && step % OLED_RUN_EVERY == 0) {
      if (avgR > 0) oledLine(3, "RIGHT avg %4.0f", avgR);
      else          oledLine(3, "RIGHT %4.0f", right);
      oledLine(4, "head %+4.1f want %+4.1f", head, want);
      oledLine(5, "LEFT %4.0f", left);
      oledShow();
    }
  }
  setMotors(0, 0);
  Serial.printf("WALK: TIMEOUT, LEFT=%.0f RIGHT=%.0f\n", left, right);
  return 0;
}

// Steps 2-4 of the run. Returns true if done (robot walking, inside the corridor);
// false = stopped / timeout (motors off, reason on the OLED).
static bool reverseAndTurn() {
  delay(MOVE_PAUSE_MS);
  int r = reverseToFront();
  const char* failed = r < 0 ? "B2 while reversing" : r == 0 ? "REVERSE TIMEOUT" : nullptr;
  if (!failed) {
    delay(MOVE_PAUSE_MS);
    r = turnLeftToOpen();
    failed = r < 0 ? "B2 while turning" : r == 0 ? "TURN TIMEOUT" : nullptr;
  }
  if (!failed) {
    delay(MOVE_PAUSE_MS);
    r = walkIntoCorridor();
    failed = r < 0 ? "B2 while walking in" : r == 0 ? "WALK-IN TIMEOUT" : nullptr;
  }
  if (failed) {
    setMotors(0, 0);
    Serial.printf("STOPPED: %s\n", failed);
    oledClear();
    oledBigLine("STOPPED");
    oledLine(3, "%s", failed);
    oledLine(7, "B2 = run again");
    oledShow();
    delay(1500);
    return false;
  }
  return true;                                  // still walking: wall following takes over
}

// ---------------------------------------------------------------------
//  Start of task 3 (end of task 2, or B2 with START_AT_TASK3): the same start as
//  the task-3 code - wall following holding RIGHT, no LL / RR, watching LEFT for
//  the second wall.
// ---------------------------------------------------------------------
static void startTask3() {
  wf3.reset();
  wf3.setHoldRight(HOLD_RIGHT);
  wf3.setUseDiag(false);            // no LL / RR before the walk-in
  leftStop.reset();                 // wait for the 1st left wall from here
  runPhase = 1;
  inBuffer = false;
}

// ---------------------------------------------------------------------
//  Logging and screens
// ---------------------------------------------------------------------
// Last column: task 2 -> "T2 front / fwd" (end of task 2: waiting for FRONT < 70,
// then walking forward until both side walls), task 3 before the turn
// -> "left wait / wall / gap" (second left wall), task 3 after the walk-in -> line bits.
static void logStep(const Ranges& r, const WFOutput& o) {
  char bits[IR_COUNT + 1];
  lineBits(lastLine, bits);
  const char* tag = runPhase == 0 ? "T2" : runPhase == 1 ? "left" : "line";
  const char* st  = runPhase == 0 ? t2End.name() : runPhase == 1 ? leftStop.name() : bits;
  static const char* MODE[] = {"BOTH", "LEFT", "RIGHT", "LLRR", "BLIND"};
  // walls: L / R = that wall there, - = absent (LEFT / RIGHT > WALL_THRESH_MM)
  Serial.printf("%4lu LL=%4.0f LEFT=%4.0f FRONT=%4.0f RIGHT=%4.0f RR=%4.0f | walls=%c%c | %-5s"
                " e=%6.1f%s P=%6.3f D=%6.3f G=%6.3f%s u=%6.3f | %s %s%s\n",
                (unsigned long)stepNo, r.raw[T_LL], r.raw[T_LEFT], r.raw[T_FRONT], r.raw[T_RIGHT], r.raw[T_RR],
                o.wallL ? 'L' : '-', o.wallR ? 'R' : '-',
                MODE[o.mode], o.e, o.inBand ? " band" : "",
                o.p, o.d, o.g, o.guardL ? " L<min" : o.guardR ? " R<min" : "", o.u,
                tag, st, inBuffer ? " BUFFER" : "");
}

// What the robot is doing right now, for the run screen.
static const char* actionText(const WFOutput& o) {
  if (runPhase == 0 && t2End.state() == Task2End::WAIT_WALLS)
                                       return "FORWARD";      // end of task 2: straight on
  if (inBuffer)                        return "BUFFER";       // errors zeroed after entry
  if (o.mode == WFOutput::BLIND)        return "STRAIGHT";     // nothing seen
  if (o.guardL)                        return "LEFT<125";     // side guard: steering right
  if (o.guardR)                        return "RIGHT<125";    // side guard: steering left
  if (o.inBand)                        return "CENTERING";    // in the dead band
  return (o.u > 0) ? "<< LEFT" : "RIGHT >>";                   // steering direction
}

// Run screen. Updated every OLED_RUN_EVERY steps: a full update takes ~25 ms
// on the shared I2C bus, so doing it every step would slow the control loop.
static void oledRun(const Ranges& r, const WFOutput& o) {
  static const char* MODE[] = {"BOTH", "LEFT", "RIGHT", "LLRR", "BLIND"};
  oledClear();
  oledBigLine(actionText(o));                                   // rows 0-1, large
  oledLine(2, "mode %-5s wall %c %c", MODE[o.mode], o.wallL ? 'L' : '-', o.wallR ? 'R' : '-');
  oledLine(3, "e %+6.1f mm u %+5.2f", o.e, o.u);
  oledLine(4, "LL   %4.0f  RR   %4.0f", r.raw[T_LL], r.raw[T_RR]);
  oledLine(5, "LEFT %4.0f RIGHT %4.0f", r.raw[T_LEFT], r.raw[T_RIGHT]);
  if (runPhase == 0) {
    oledLine(6, "T2 %-5s F%4.0f %lu", t2End.name(), r.F, (unsigned long)stepNo);
  } else if (runPhase == 1) {
    oledLine(6, "left %-6s step %lu", leftStop.name(), (unsigned long)stepNo);
  } else {
    char bits[IR_COUNT + 1];
    lineBits(lastLine, bits);
    oledLine(6, "LINE %s %lu", bits, (unsigned long)stepNo);
  }
  oledLine(7, "P %+5.2f  D %+5.2f", o.p, o.d);                  // the two parts of u
  oledShow();
}

static void oledIdle(const Ranges& r) {
  oledClear();
  oledLine(0, "IDLE        B2 = run");
  for (int i = 0; i < TOF_COUNT; i++)
    oledLine(1 + i, "%-5s %4.0f mm", TOF_NAME[i], r.raw[i]);
  char bits[IR_COUNT + 1];
  lineBits(readLine(), bits);
  oledLine(6, "LINE  %s", bits);
  oledLine(7, "%-8s LL-RR%+5.0f",                                // where B2 starts
           START_AT_TASK3 ? "T3" : WALL_FOLLOW_TEST ? "T2 wall" : "T2 entry",
           r.raw[T_LL] - r.raw[T_RR]);
  oledShow();
}

static bool buttonPressed(int pin) {          // waits for release
  if (digitalRead(pin) == HIGH) return false;
  delay(20);
  if (digitalRead(pin) == HIGH) return false;
  while (digitalRead(pin) == LOW) delay(5);
  return true;
}

// ---------------------------------------------------------------------
// Task 2+3's own setup(). Not called in the merged program: order::runTask23() and
// order::setupTask23Tofs() (bottom of the file) do its steps at the hand-over.
void setup() {
  Serial.begin(115200);
  delay(300);
  pinMode(PIN_BTN_START, INPUT_PULLUP);

  motorsSetup();
  lineSetup();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  oledSetup();
  oledClear();
  oledLine(0, "RDC TASK 2 + 3");
  oledLine(2, "Starting sensors...");
  oledShow();

  if (!tofSetup()) {
    Serial.println("ToF setup failed - check wiring / XSHUT pins / 0x29 conflicts");
    oledClear();
    oledLine(0, "ToF SETUP FAILED");
    for (int i = 0; i < TOF_COUNT; i++)
      oledLine(1 + i, "%-5s %s", TOF_NAME[i], tofOk[i] ? "ok" : "FAILED");
    oledLine(7, "Check wiring / XSHUT");
    oledShow();
    while (true) delay(1000);
  }

  Serial.println("Button 2 = run");
}

// What pressing B2 in IDLE did: start a run. Moved out of loop() unchanged, so the run order
// (bottom of the file) can start task 2+3 without a button press. loop() still calls it on B2.
static void startRun() {
  stepNo = 0;
  oledClear();
  oledLine(0, "RUN");
  oledLine(2, START_AT_TASK3   ? "Starting: task 3" :
              WALL_FOLLOW_TEST ? "Wall-follow TEST" :
              START_WITH_ENTRY ? "Starting: entry" : "Starting in corridor");
  oledShow();
  delay(500);                       // hand clear of the robot
  if (START_AT_TASK3) {             // robot placed inside the task-3 corridor
    startTask3();
  } else {
#if !WALL_FOLLOW_TEST
    if (START_WITH_ENTRY) {         // at the yellow dot, facing along the line
      if (!entrySequence()) {       // stopped, or line not found: back to IDLE
        setMotors(0, 0);
        return;
      }
    }                               // else: robot placed inside the corridor
#endif
    wf2.reset();                    // task-2 wall following
    t2End.reset();                  // wait for FRONT < 70, then forward until both walls
    inBuffer = false;
    runPhase = 0;
  }
  mode = Mode::RUN;
}

void loop() {
  if (mode == Mode::IDLE) {
    if (buttonPressed(PIN_BTN_START)) {
      startRun();
      return;
    }
    static uint32_t tPrint = 0;
    if (millis() - tPrint > 500) {
      tPrint = millis();
      Ranges r = readSensors();
      Serial.printf("IDLE  LL=%4.0f  LEFT=%4.0f  FRONT=%4.0f  RIGHT=%4.0f  RR=%4.0f\n",
                    r.raw[T_LL], r.raw[T_LEFT], r.raw[T_FRONT], r.raw[T_RIGHT], r.raw[T_RR]);
      oledIdle(r);
    }
    return;
  }

  // ----- RUN -----
  if (digitalRead(PIN_BTN_START) == LOW) {     // stop
    setMotors(0, 0);
    while (digitalRead(PIN_BTN_START) == LOW) delay(5);
    mode = Mode::IDLE;
    oledClear();
    oledLine(0, "STOPPED");
    oledLine(2, "after %lu steps", (unsigned long)stepNo);
    oledLine(4, "B2 = run again");
    oledShow();
    delay(1500);
    return;
  }

  Ranges r = readSensors();                     // ~60 ms
  // Task 2: FRONT only feeds the end-of-task-2 check (below), no stop. Task 3 before
  // the turn: FRONT isn't used. Task 3 after the walk-in: FRONT stop and white-line
  // stop (as the task-3 code).
  if (runPhase == 2 && r.F <= FRONT_HALT_MM) {  // wall right ahead: stop the run
    setMotors(0, 0);
    mode = Mode::IDLE;
    Serial.printf("FRONT %.0f mm <= %.0f mm: stopped after %lu steps\n",
                  r.F, FRONT_HALT_MM, (unsigned long)stepNo);
    oledClear();
    oledBigLine("STOPPED");
    oledLine(3, "FRONT %4.0f <= %.0f", r.F, FRONT_HALT_MM);
    oledLine(4, "after %lu steps", (unsigned long)stepNo);
    oledLine(6, "B2 = run again");
    oledShow();
    delay(1500);
    return;
  }
  if (runPhase == 2) {                          // wall following ends at a white line
    int n;
    lastLine = readLine(&n);
    lineHits = (n >= LINE_STOP_MIN_BITS && n <= LINE_STOP_MAX_BITS) ? lineHits + 1 : 0;
    if (lineHits >= LINE_STOP_CONFIRM) {
      setMotors(0, 0);
      mode = Mode::IDLE;
      char bits[IR_COUNT + 1];
      lineBits(lastLine, bits);
      Serial.printf("LINE %s (%d on the line): stopped after %lu steps\n",
                    bits, n, (unsigned long)stepNo);
      oledClear();
      oledBigLine("LINE");
      oledLine(3, "bits %s", bits);
      oledLine(4, "after %lu steps", (unsigned long)stepNo);
      oledLine(6, "B2 = run again");
      oledShow();
      delay(1500);
      return;
    }
  }
  // Task 2: wf2 (task-2 settings). Task 3: wf3 (task-3 settings).
  WallFollower& wf = (runPhase == 0) ? wf2 : wf3;
  // Entry buffer (task 3): for ENTRY_BUFFER_MS after the walk-in, all errors are
  // zeroed. The controller still runs (so it knows which walls are there), but its
  // output is replaced by "walk straight", and the D part is restarted every step
  // so wall following starts fresh when the buffer ends.
  if (inBuffer && millis() - tBuffer >= ENTRY_BUFFER_MS) {
    inBuffer = false;
    Serial.println("BUFFER over: wall following");
  }
  if (inBuffer) wf.requestDReset();
  WFOutput o = wf.update(r.side);
  if (inBuffer) {                               // errors zeroed: walk straight
    o.e = o.p = o.d = o.g = 0;
    o.inBand = true;
    o.guardL = o.guardR = false;
    o.u = STRAIGHT_TRIM;
  }
  stepNo++;

  if (runPhase == 0) {                          // task 2: FRONT < 70, then forward until both walls
    const Task2End::State before = t2End.state();
    const bool done = t2End.update(r.F, r.raw[T_LEFT], r.raw[T_RIGHT]);
    if (t2End.state() != before)
      Serial.printf("T2: %s -> %s (FRONT=%.0f LEFT=%.0f RIGHT=%.0f) at step %lu\n",
                    Task2End::nameOf(before), t2End.name(), r.F, r.raw[T_LEFT], r.raw[T_RIGHT],
                    (unsigned long)stepNo);
    if (done) {                                 // inside the task-3 corridor
      Serial.printf("TASK 2 DONE -> TASK 3 (LEFT=%.0f RIGHT=%.0f) after %lu steps\n",
                    r.raw[T_LEFT], r.raw[T_RIGHT], (unsigned long)stepNo);
      startTask3();                             // keeps walking: task 3 steers from the next step
      return;
    }
    if (t2End.state() == Task2End::WAIT_WALLS) {   // FRONT < 70 seen: no wall following,
      o.e = o.p = o.d = o.g = 0;                   // walk straight forward
      o.inBand = true;
      o.guardL = o.guardR = false;
      o.u = STRAIGHT_TRIM;
    }
  }

  if (runPhase == 1) {                          // task 3 before the turn: watch the left wall
    const LeftWall2Stop::State before = leftStop.state();
    const bool atWall2 = leftStop.update(r.raw[T_LEFT]);
    if (leftStop.state() != before)
      Serial.printf("LEFT: %s -> %s (LEFT=%.0f) at step %lu\n",
                    LeftWall2Stop::nameOf(before), leftStop.name(), r.raw[T_LEFT],
                    (unsigned long)stepNo);
    if (atWall2) {                              // 2nd left wall: reverse, turn, walk in
      setMotors(0, 0);
      Serial.printf("2nd LEFT wall (LEFT=%.0f, RIGHT=%.0f, FRONT=%.0f) after %lu steps\n",
                    r.raw[T_LEFT], r.raw[T_RIGHT], r.F, (unsigned long)stepNo);
      if (!reverseAndTurn()) { mode = Mode::IDLE; return; }
      wf3.reset();                              // fresh start in the new corridor
      wf3.setHoldRight(HOLD_RIGHT_AFTER_TURN);
      wf3.setUseDiag(true);                     // task-2 wall following, LLRR mode included
      runPhase = 2;
      lineHits = 0;                             // from here: stop at a white line
      tBuffer = millis();                       // entry buffer: errors zeroed
      inBuffer = ENTRY_BUFFER_MS > 0;
      Serial.printf("INSIDE: %lu ms buffer, then wall following\n",
                    (unsigned long)ENTRY_BUFFER_MS);
      return;
    }
  }

  logStep(r, o);
  if (OLED_RUN_EVERY > 0 && stepNo % OLED_RUN_EVERY == 0) oledRun(r, o);

  setMotors((int)lroundf(BASE_PWM * (1 - o.u)),     // u > 0: left slower -> turn left
            (int)lroundf(BASE_PWM * (1 + o.u)));
}

}  // namespace t23


// #####################################################################
// #####################################################################
// ##
// ##  TASK 4 - colour sorting
// ##  (the "TASK 4" block of the task-4 code, unchanged, inside namespace t4)
// ##
// #####################################################################
// #####################################################################
// =====================================================================
//  TASK 4 - colour sorting (standalone test sketch, use as src/main.cpp)
//
//  Place the robot on the white line, before the first coloured junction, facing along it.
//  Start from the menu (below). It follows the white line and counts the junctions:
//    colour 'R' (red)   -> turn left at junction 1
//    colour 'B' (blue)  -> turn left at junction 2
//    colour 'G' (green) -> turn left at junction 3
//  Junctions before the target are crossed straight over.
//  The turn is the same as at a cross in task 1 (atCross('L')): creep forward for t4CreepMs
//  (800 ms, all colours), spin left until any sensor in leftTurnStopMask (sensors 2-5) sees the
//  new line, centre on it.
//  Then it follows the coloured line with the PID and stops when the front ToF reads less than
//  t4StopCm on t4StopConfirm readings in a row (so one noisy low reading can't stop it).
//
//  In the box: lower the arm to t4ArmDrop (170, its own value: task 1's arm_lower stays 155), open
//  the claw (the task 1 pickup run backwards), raise the arm and close the claw. Reverse for
//  t4BackOffMs (2 s), turn 180, spinning away from the side the line is on (task 1's spinToLine
//  logic with a blind window: on a plain line it stops on the same line behind). Then pivot
//  (wheels in opposite directions) towards the side the IR bar sees the line on, until one or more
//  of the middle sensors (t4MiddleMask) is on it, and follow the coloured line forward to the
//  cross. Turn LEFT there (creep t4CreepMs): the robot now faces the white line, so left = towards
//  the finish.
//  No counting on the way back: follow the white line over any crossings until the line ends right
//  after a crossing line (task 1's followToLineEnd logic, in t4FollowToCorner) = the last corner.
//  No corner is taken in the first t4RightLockMs (2 s) after the left turn: a right that early is
//  most likely a misread junction (a real one is taken when the window ends).
//  Right turn there with nothing ahead (task 1's 'r', creep t4FinalCreepMs), follow the line, and
//  stop at the first reading with more than 5 sensors on the line (t4FinishSensors) = finish line.
//
//  Test menu (on the OLED before each run):
//    red press    -> next colour   RED -> BLUE -> GREEN
//    green press  -> start (release it, the run starts 1 s later)
//  After a run the result stays on the OLED; press either button to go back to the menu
//  (same colour, no reset needed).
//
//  The colour sensor is not used here. If it is plugged in at start-up, the OLED asks you to
//  unplug it (it shares 0x29 with the ToFs while they are being addressed), as in the main file.
//
//  As the task-4 file says, only its TASK 4 block is used: everything above that block in the
//  task-4 file is a copy of task 1's code, so task 4 uses task 1's (using namespace t1).
//  One value differed: crossLockMs is 3000 in the task-4 file and 2000 in task 1, so task 4
//  keeps its own 3000 below. The task-4 test menu (colour + start) is replaced by task 1's
//  colour screen and the start screen.
// =====================================================================
namespace t4 {
using namespace t1;

const unsigned long crossLockMs = 3000;    // after a junction, nothing new counts for this long
                                           // (task 4's own value, as in the task-4 file)

// =====================================================================
//  TASK 4 - copy from here into the main file
// =====================================================================

char colour = 'G';     // ball colour: 'R' = red, 'B' = blue, 'G' = green  (main file: colour = ballColour;)

// Which junction (counted along the white line) belongs to each colour
const int redJunction   = 1;
const int blueJunction  = 2;
const int greenJunction = 3;

const unsigned long t4CreepMs   = 800;     // creep before the turns at the colour junction (left turn in, and the
                                           // left turn back onto the white line after the 180), all 3 colours.
                                           // Task 1 uses creepMs.
const unsigned long t4FinalCreepMs = 400;  // TUNE: creep before the right turn at the last corner. Shorter: the
                                           // corner is found by the line ending, so the robot is already past it.
                                           // Task 1: m0LostCreepMs = creepMs - 600; same offset from ~1000 here
const int           t4FinishSensors = 6;   // finish line = the first reading with at least this many sensors (> 5)
const unsigned long t4CornerMaxMs = 25000; // safety: longest walk from the colour cross to the last corner (red ~16 s)
const unsigned long t4FinishMaxMs = 20000; // safety: longest walk from the last corner to the finish line
const float         t4StopCm    = 20.0;    // TUNE: on the coloured line, stop when the front ToF reads below this (cm)
const int           t4StopConfirm = 3;     // readings in a row below t4StopCm needed to stop
const unsigned long t4LegMaxMs  = 20000;   // safety: longest walk from one junction to the next
const unsigned long t4LineMaxMs = 15000;   // safety: longest walk along the coloured line (37.5 cm ~ 10 s)
const int           t4ArmDrop      = 170;  // TUNE: arm angle for putting the ball down in the box
                                           // (task 1's arm_lower = 155 is for the pickup and stays as it is)
const unsigned long t4BackOffMs    = 2000; // TUNE: after the release, reverse this long out of the box, then the 180
const unsigned long t4UTurnMaxMs   = 15000;// safety: the 180 takes ~6 s (~3 s per 90 deg); task 1's turnTimeout
                                           // (8 s, for 90 deg turns) is too tight for it
const unsigned long t4UTurnBlindMs = 1000; // TUNE: 180 only: after leaving the line, keep spinning this long
                                           // before looking for it again (task 1's blind window, leftBlindMs).
                                           // Stops a wobble re-lighting the line it has just left; ~30 deg
const uint8_t       t4MiddleMask   = 0b00011000; // after the 180: pivot until one or more of these sensors is on
                                           // the line (sensors 3 and 4; leftmost bit = sensor 0)
const unsigned long t4RightLockMs  = 2000; // TUNE: after the left turn back onto the white line, no right turn
                                           // (the last corner) is taken for this long: a "right" seen earlier is
                                           // most likely a misread junction. If the line comes back, it is dropped;
                                           // if the line really has ended (a real corner), it is taken when the
                                           // window ends

int junctionFor(char c) {
  switch (c) {
    case 'R': return redJunction;
    case 'B': return blueJunction;
    case 'G': return greenJunction;
    default:  return 0;                    // unknown colour
  }
}

void t4Stop() {
  motorsOff();
  analogWrite(lmotspd, 0);
  analogWrite(rmotspd, 0);
}

// Follow the white line to the next junction (>= 4 sensors on the line for crossConfirm readings).
// For the first lockMs nothing is counted, so the junction just passed can't count twice; the
// detector is armed again as soon as the lock ends (same idea as "rearm" in task 1).
// Returns false if no junction is found within t4LegMaxMs.
bool followToJunction(unsigned long lockMs) {
  unsigned long t0 = millis();
  bool rearm = lockMs > 0;
  motors(lmotf, rmotf, rmotb, lmotb);      // forward
  while (millis() - t0 < t4LegMaxMs) {
    readsensors();
    bool locked = millis() - t0 < lockMs;
    if (locked) { onJunction = true; crossHits = 0; }
    else {
      if (rearm) { onJunction = false; crossHits = 0; rearm = false; }
      if (junctionEdge()) return true;
    }
    if (count >= 4) {
      crossStraight();                     // on a junction we are passing: keep both sides equal
    } else {
      front_pid();
      if (!locked && junctionEdge()) return true;
    }
  }
  return false;
}

// Turn at a junction: same as atCross() in task 1.
// Creep for `creep` ms, spin until a sensor in leftTurnStopMask / rightTurnStopMask sees the new line,
// centre on it. lineAhead = false (task 1's lower-case 'l' / 'r'): nothing straight ahead, skip phase 1.
bool t4Turn(bool left, bool lineAhead, unsigned long creep) {
  creepForward(creep);
  bool ok = spinToLine(left, lineAhead);
  analogWrite(lmotspd, 0);                 // hold still before centring
  analogWrite(rmotspd, 0);
  centreOnLine();
  analogWrite(lmotspd, 0);
  analogWrite(rmotspd, 0);
  motors(lmotf, rmotf, rmotb, lmotb);      // forward again for the PID
  last_error = 0;                          // start clean on the new line
  integral = 0;
  return ok;
}

// Follow the coloured line with the PID until the front ToF reads below t4StopCm
// on t4StopConfirm readings in a row. Returns false if that doesn't happen within t4LineMaxMs.
float t4LastCm = 400;                      // last front reading (shown on the OLED at the end)
bool followColourLineToWall() {
  unsigned long t0 = millis();
  int hits = 0;
  motors(lmotf, rmotf, rmotb, lmotb);      // forward
  while (millis() - t0 < t4LineMaxMs) {
    t4LastCm = readTofCm(TOF_FRONT);
    if (t4LastCm < t4StopCm) { if (++hits >= t4StopConfirm) return true; }
    else hits = 0;                         // a single low reading doesn't count
    readsensors();
    if (count >= 4) crossStraight();       // white line just after the turn / coloured box floor: go straight
    else            front_pid();
  }
  return false;
}

// Put the ball down: the task 1 pickup (clawOperation) run backwards.
//   pickup:  open claw, lower arm, close claw, raise arm
//   release: lower arm, open claw, raise arm, close claw
void releaseBall() {
  for (int i = arm_upper;   i <= t4ArmDrop;   i++) { servo_arm.write(i);  delay(20); }   // lower arm (to t4ArmDrop)
  delay(500);
  for (int i = claw_closed; i <= claw_open;   i++) { servo_claw.write(i); delay(20); }   // open claw: ball out
  delay(500);
  for (int i = t4ArmDrop;   i >= arm_upper;   i--) { servo_arm.write(i);  delay(20); }   // raise arm, claw still open
  for (int i = claw_open;   i >= claw_closed; i--) { servo_claw.write(i); delay(20); }   // close claw
}

// Reverse straight out of the box for t4BackOffMs, then stop (the 180 comes next).
void backOutOfBox() {
  motors(lmotb, rmotb, lmotf, rmotf);      // both wheels backward
  analogWrite(lmotspd, creepSpeed);
  analogWrite(rmotspd, creepSpeed);
  delay(t4BackOffMs);
  t4Stop();
  delay(100);
}

// After the 180: pivot on the spot (wheels in opposite directions) until one or more of the middle
// sensors (t4MiddleMask) is on the line. Which way is decided by the IR bar right after the turn:
// line left of the middle -> pivot left, line right of the middle -> pivot right. If no sensor sees
// the line, the spin has gone past it: pivot back, against the spin. Gives up after alignTimeout.
bool t4AlignToMiddle(bool spunLeft) {
  readsensors();
  if (out & t4MiddleMask) return true;     // a middle sensor is already on the line
  bool pivotLeft;
  if (count == 0) pivotLeft = !spunLeft;   // no line under the bar: went past it, go back
  else            pivotLeft = (weighted < 0);   // weights are negative on the left: line left of the middle
  if (pivotLeft) motors(lmotb, rmotf, rmotb, lmotf);   // pivot left  (left wheel back, right forward)
  else           motors(lmotf, rmotb, rmotf, lmotb);   // pivot right (left wheel forward, right back)
  analogWrite(lmotspd, alignSpeed);
  analogWrite(rmotspd, alignSpeed);
  unsigned long t0 = millis();
  bool ok = true;
  while (!(readsensors() & t4MiddleMask)) {
    if (millis() - t0 > alignTimeout) { ok = false; break; }
  }
  t4Stop();
  delay(100);
  return ok;
}

// 180 degree turn on the plain coloured line, task 1 logic: spinToLine() spins until the line has
// left the leave sensors (phase 1), then keeps spinning blind for t4UTurnBlindMs (task 1's blind
// window), then until a sensor in the stop mask finds a line again (phase 2). On a plain line the
// next line is the same one behind the robot = 180 degrees.
// Same code as spinToLine(left, true, t4UTurnBlindMs), only with the longer t4UTurnMaxMs limit.
// Then t4AlignToMiddle() (not centreOnLine). Returns false on a timeout of the spin.
// Direction: spin AWAY from the side the line is on. Line left of the bar's centre = the robot sits
// to the right of the line, and a left spin would then stop well short of 180 (the left end of the
// bar reaches the line early); a right spin is the mirror of the good case. Centred: left.
bool t4UTurn() {
  readsensors();
  const bool left = (weighted >= 0);       // weights are negative on the left: < 0 = line left of centre
  if (left) motors(lmotb, rmotf, rmotb, lmotf);   // spin left  (same pins as spinToLine)
  else      motors(lmotf, rmotb, rmotf, lmotb);   // spin right
  analogWrite(lmotspd, turnSpeed);
  analogWrite(rmotspd, turnSpeed);
  const uint8_t stopMask  = left ? leftTurnStopMask : rightTurnStopMask;
  const uint8_t leaveMask = (left ? 0b11111100 : 0b00111111) | stopMask;
  unsigned long t0 = millis();
  bool ok = true;
  while ((readsensors() & leaveMask) || millis() - t0 < turnLeaveMinMs) {   // phase 1: leave the line
    if (millis() - t0 > t4UTurnMaxMs) { ok = false; break; }
  }
  unsigned long tb = millis();
  while (ok && millis() - tb < t4UTurnBlindMs) {                            // blind window
    if (millis() - t0 > t4UTurnMaxMs) { ok = false; break; }
    delay(5);
  }
  while (ok && !(readsensors() & stopMask)) {                               // phase 2: the line behind
    if (millis() - t0 > t4UTurnMaxMs) { ok = false; break; }
  }
  motorsOff();
  delay(100);
  analogWrite(lmotspd, 0);                 // hold still before aligning
  analogWrite(rmotspd, 0);
  if (ok) t4AlignToMiddle(left);           // pivot until a middle sensor is on the line
  analogWrite(lmotspd, 0);
  analogWrite(rmotspd, 0);
  motors(lmotf, rmotf, rmotb, lmotb);      // forward again for the PID
  last_error = 0;
  integral = 0;
  return ok;
}

// Follow the white line over any crossings until the line ends right after a crossing line: the
// last corner. This is task 1's followToLineEnd() (>= 4 sensors, then within 500 ms no line at all
// for m0LostMs), but a crossing only counts after crossConfirm readings in a row, as in
// junctionEdge(): a one-reading wobble just before a coloured line the IR reads weakly can't look
// like the corner.
// Called right after the left turn back onto the white line: for the first t4RightLockMs no corner
// is taken (a right that early is most likely a misread junction). The check runs again on every
// reading, so a misread whose line comes back is dropped, and a real corner (line still gone) is
// taken as soon as the window ends. Returns false if no corner within maxMs.
bool t4FollowToCorner(unsigned long maxMs) {
  unsigned long t0 = millis(), lastCrossAt = 0, lostSince = 0;
  int hits = 0;
  motors(lmotf, rmotf, rmotb, lmotb);      // forward
  last_error = 0;
  while (millis() - t0 < maxMs) {
    readsensors();
    if (count >= 4) {                      // on a crossing line (confirmed after crossConfirm readings)
      if (++hits >= crossConfirm) lastCrossAt = millis();
      lostSince = 0;
    } else if (count > 0) {                // plain line
      hits = 0;
      lostSince = 0;
    } else {                               // nothing under the bar
      hits = 0;
      if (lostSince == 0) lostSince = millis();
      if (lastCrossAt && lostSince - lastCrossAt < 500 && millis() - lostSince >= m0LostMs
          && millis() - t0 >= t4RightLockMs) return true;   // the corner (not inside the 2 s window)
    }
    if (count >= 4) crossStraight();       // over a crossing: keep both sides equal
    else            front_pid();
  }
  return false;
}

// After the last right turn: follow the line and stop at the FIRST reading with at least
// t4FinishSensors sensors on the line (the finish line across the path).
// front_pid() reads the sensors again, so the check is made after both readings.
// Returns false if no finish line within t4FinishMaxMs.
bool followToFinishLine() {
  unsigned long t0 = millis();
  motors(lmotf, rmotf, rmotb, lmotb);      // forward
  last_error = 0;
  while (millis() - t0 < t4FinishMaxMs) {
    readsensors();
    if (count >= t4FinishSensors) return true;
    front_pid();
    if (count >= t4FinishSensors) return true;
  }
  return false;
}

void task4() {
  char l1[32], l2[32];
  const int target = junctionFor(colour);
  snprintf(l1, sizeof(l1), "T4 %s -> J%d", colourName(colour), target);
  if (target == 0) { t4Stop(); oled(l1, "STOP: no colour"); return; }

  error = 0; last_error = 0; integral = 0;
  onJunction = false;                      // the first junction must count
  crossHits = 0;

  // 1. along the white line, counting junctions; straight over the ones before the target
  for (int j = 1; j <= target; j++) {
    snprintf(l2, sizeof(l2), "to junction %d", j);
    oled(l1, l2);
    if (!followToJunction(j == 1 ? 0 : crossLockMs)) {
      t4Stop();
      snprintf(l2, sizeof(l2), "STOP: no junction %d", j);
      oled(l1, l2);
      return;
    }
  }

  // 2. at the target junction: creep, turn left onto the coloured line, centre
  oled(l1, "turning left");
  if (!t4Turn(true, true, t4CreepMs)) { t4Stop(); oled(l1, "STOP: turn timeout"); return; }

  // 3. follow the coloured line into the box, stop when the front ToF reads below t4StopCm
  oled(l1, "colour line");
  bool atWall = followColourLineToWall();
  t4Stop();
  delay(200);

  // 4. release the ball (on a ToF timeout it is most likely in the box anyway, so carry on)
  if (atWall) snprintf(l2, sizeof(l2), "box %.1fcm: release", t4LastCm);
  else        snprintf(l2, sizeof(l2), "box timeout: release");
  oled(l1, l2);
  releaseBall();

  // 5. reverse out of the box for t4BackOffMs
  oled(l1, "backing off");
  backOutOfBox();

  // 6. 180 on the coloured line (task 1 spin logic), centre
  oled(l1, "180 turn");
  if (!t4UTurn()) { t4Stop(); oled(l1, "STOP: 180 timeout"); return; }

  // 7. follow the coloured line forward to the cross with the white line. Nothing counts for
  //    crossLockMs (the cross is ~30 cm away), so nothing near the box can count as it.
  oled(l1, "back to the cross");
  onJunction = false;
  crossHits = 0;
  if (!followToJunction(crossLockMs)) { t4Stop(); oled(l1, "STOP: no cross"); return; }

  // 8. facing back towards the white line now, so south is a LEFT turn: creep, spin left, centre
  oled(l1, "turning left");
  if (!t4Turn(true, true, t4CreepMs)) { t4Stop(); oled(l1, "STOP: turn timeout"); return; }

  // 9. no counting: follow the white line over any crossings until the line ends right after a
  //    crossing line. That is the last corner (task 1's line-end logic, as in the L0 return).
  //    Nothing in the first t4RightLockMs after the left turn counts as the corner.
  oled(l1, "to the last corner");
  if (!t4FollowToCorner(t4CornerMaxMs)) { t4Stop(); oled(l1, "STOP: no corner"); return; }

  // 10. task 1 right turn with nothing ahead ('r'): skip phase 1, shorter creep (already past it)
  oled(l1, "right at the corner");
  if (!t4Turn(false, false, t4FinalCreepMs)) { t4Stop(); oled(l1, "STOP: turn timeout"); return; }

  // 11. follow the line, stop at the first reading with more than 5 sensors on the line
  oled(l1, "to the finish line");
  bool finish = followToFinishLine();
  t4Stop();
  oled(l1, finish ? "DONE: finish line" : "STOP: no finish line");
}

// =====================================================================
//  TASK 4 - end of the block to copy
// =====================================================================

}  // namespace t4



// #####################################################################
// #####################################################################
// ##
// ##  RUN ORDER - start screen and hand-over between the tasks (new code)
// ##
// #####################################################################
// #####################################################################
namespace order {

enum Start : uint8_t { FROM_T1 = 0, FROM_T23 = 1, FROM_T4 = 2 };
const char* const START_NAME[3]  = {"1", "2+3", "4"};
const char* const START_CHAIN[3] = {"1 > 2+3 > 4", "2+3 > 4", "4 only"};
uint8_t startAt   = FROM_T1;
bool    task23Ran = false;

// ---------------------------------------------------------------------
//  Task 2+3's ToFs, set up at start-up
// ---------------------------------------------------------------------
// Every VL53L0X wakes at 0x29, the colour sensor's address, so task 2+3's own tofSetup() can't
// run once task 1 has the colour sensor on the bus. Its sensors are set up here instead, right
// after task 1's initTofs(), while the colour sensor is still off the bus:
//   FRONT / LEFT / RIGHT: task 1 has just set them up, at the addresses task 2+3 uses too
//     (0x32 / 0x30 / 0x31), so task 2+3's sensor objects become copies of task 1's.
//   LL / RR: woken and addressed by task 2+3's initOneTof() (0x33 / 0x34), then put on standby.
//     Tasks 1 and 4 keep them off (XSHUT LOW); on standby they don't range and aren't at 0x29.
// A sensor that fails here shows as FAILED, and task 2+3 then stops at its start, as its own
// setup() did ("ToF SETUP FAILED").
void setupTask23Tofs() {
  const int t1Index[t23::TOF_COUNT] = {-1, t1::TOF_LEFT, t1::TOF_FRONT, t1::TOF_RIGHT, -1};
  for (int i = 0; i < t23::TOF_COUNT; i++) {
    const int j = t1Index[i];
    if (j >= 0) {                                    // FRONT / LEFT / RIGHT: from task 1
      t23::tofOk[i] = t1::tofType[j] == t1::TOF_L0X             // task 2+3 reads VL53L0X only
                   && t1::tofXshut[j] == t23::TOF_XSHUT[i] && t1::tofAddr[j] == t23::TOF_ADDR[i];
      if (t23::tofOk[i]) t23::tof[i] = t1::tofL0[j];
      Serial.printf("ToF %s: %s (task 1 set-up)\n", t23::TOF_NAME[i], t23::tofOk[i] ? "OK" : "FAILED");
    } else {                                         // LL / RR: task 2+3's initOneTof()
      t23::tofOk[i] = t23::initOneTof(t23::tof[i], t23::TOF_XSHUT[i], t23::TOF_ADDR[i], t23::TOF_NAME[i]);
      if (t23::tofOk[i]) t23::tof[i].stopContinuous();          // standby until task 2+3
      else               digitalWrite(t23::TOF_XSHUT[i], LOW);  // failed: keep it off 0x29
    }
  }
}

// Each task's ToF mode, as its own set-up leaves it:
//   task 2+3      : all five ranging back to back (startContinuous())
//   tasks 1 and 4 : FRONT / LEFT / RIGHT timed, 5 ms (startContinuous(5)); LL / RR off
static void tofsForTask23() {
  for (int i = 0; i < t23::TOF_COUNT; i++) {
    if (!t23::tofOk[i]) continue;
    if (i != t23::T_LL && i != t23::T_RR) t23::tof[i].stopContinuous();   // was in task 1's mode
    t23::tof[i].startContinuous();
  }
}
static void tofsForTask4() {
  for (int j = 0; j < 3; j++)
    if (t1::tofType[j] == t1::TOF_L0X) { t1::tofL0[j].stopContinuous(); t1::tofL0[j].startContinuous(5); }
  if (t23::tofOk[t23::T_LL]) t23::tof[t23::T_LL].stopContinuous();
  if (t23::tofOk[t23::T_RR]) t23::tof[t23::T_RR].stopContinuous();
}

// ---------------------------------------------------------------------
//  Start screen (after task 1's colour screen): red = next, green = ok
// ---------------------------------------------------------------------
// Same buttons and handling as task 1's colour screen.
uint8_t chooseStart() {
  uint8_t s = FROM_T1;
  while (digitalRead(t1::greenb)) {
    if (!digitalRead(t1::redb)) {
      s = (s + 1) % 3;
      while (!digitalRead(t1::redb)) delay(10);
      delay(30);
    }
    t1::display.clearDisplay();
    t1::display.setTextSize(1);
    t1::display.setCursor(0, 0);
    t1::display.println("Start at task:");
    t1::display.setTextSize(2);
    t1::display.println(START_NAME[s]);
    t1::display.setTextSize(1);
    t1::display.println(START_CHAIN[s]);
    // Not starting at task 1 with SENSOR: no ball reading, so task 4 has no colour
    t1::display.println(s != FROM_T1 && t1::manualColour == 'S' ? "SENSOR: T4 no colour"
                                                               : (const char*)t1::colourLine);
    t1::display.println("red = next");
    t1::display.println("green = ok");
    t1::display.display();
    delay(50);
  }
  while (!digitalRead(t1::greenb)) delay(10);
  delay(200);
  return s;
}

// ---------------------------------------------------------------------
//  Task 2+3
// ---------------------------------------------------------------------
// Task 2+3's setup() - without Serial.begin / Wire.begin (already running) and tofSetup()
// (done at start-up, above) - then the run as if B2 had been pressed, until it stops.
// Returns true if it stopped at its white line.
bool runTask23() {
  task23Ran = true;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcDetach(t23::lmotspd);                  // free the PWM pins from task 1's analogWrite(),
  ledcDetach(t23::rmotspd);                  // so task 2+3's motorsSetup() can attach them
#endif
  pinMode(t23::PIN_BTN_START, INPUT_PULLUP);
  t23::motorsSetup();
  t23::lineSetup();
  Wire.setClock(400000);                     // task 2+3 runs the I2C bus at 400 kHz
  t23::oledSetup();
  t23::oledClear();
  t23::oledLine(0, "RDC TASK 2 + 3");
  t23::oledLine(2, "Starting sensors...");
  t23::oledShow();

  bool ok = true;
  for (int i = 0; i < t23::TOF_COUNT; i++) ok = ok && t23::tofOk[i];
  if (!ok) {                                 // as task 2+3's setup(): stop here
    Serial.println("ToF setup failed - check wiring / XSHUT pins / 0x29 conflicts");
    t23::oledClear();
    t23::oledLine(0, "ToF SETUP FAILED");
    for (int i = 0; i < t23::TOF_COUNT; i++)
      t23::oledLine(1 + i, "%-5s %s", t23::TOF_NAME[i], t23::tofOk[i] ? "ok" : "FAILED");
    t23::oledLine(7, "Check wiring / XSHUT");
    t23::oledShow();
    return false;
  }
  tofsForTask23();

  Serial.println("TASK 2+3");
  t23::startRun();                           // what B2 did
  while (t23::mode == t23::Mode::RUN) t23::loop();
  // Stopped at the white line: the line check ran last, with enough readings in a row
  return t23::runPhase == 2 && t23::lineHits >= t23::LINE_STOP_CONFIRM;
}

// ---------------------------------------------------------------------
//  Task 4
// ---------------------------------------------------------------------
// After task 2+3: back to the hardware set-up tasks 1 and 4 use (task 4's setup() did the same).
// Then colour = ballColour, as the task-4 file says, and task4().
void runTask4() {
  if (task23Ran) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcDetach(t1::lmotspd);                 // free the PWM pins from task 2+3's LEDC set-up,
    ledcDetach(t1::rmotspd);                 // so task 4's analogWrite() can attach them
#endif
    Wire.setClock(100000);                   // tasks 1 and 4 run the I2C bus at 100 kHz
    tofsForTask4();
  }
  t4::colour = t1::ballColour;
  Serial.printf("TASK 4: colour %c\n", t4::colour);
  t4::task4();
  t4::t4Stop();                              // as task 4's loop() after task4()
}

// The whole run, from the task picked on the start screen
void runAll() {
  if (startAt == FROM_T1) t1::loop();        // task 1: its loop() runs task1() once
  if (startAt <= FROM_T23 && !runTask23()) {
    Serial.println("RUN STOPPED in task 2+3");
    return;
  }
  runTask4();
  Serial.println("RUN DONE");
}

}  // namespace order


// #####################################################################
//  setup() / loop()
// #####################################################################
void setup() {
  t1::setupHardware();                       // task 1 setup() part 1: pins, I2C, OLED, ToFs
  order::setupTask23Tofs();                  // task 2+3's LL / RR (colour sensor still off the bus)
  t1::setupColour();                         // task 1 setup() part 2: colour sensor, servos, colour screen
  order::startAt = order::chooseStart();     // start screen
  Serial.printf("START at task %s: %s\n", order::START_NAME[order::startAt],
                order::START_CHAIN[order::startAt]);
  if (order::startAt == order::FROM_T1) {
    t1::setupStart();                        // task 1 setup() part 3: start screen, START line, R0
  } else {
    // Task 1 skipped, so no grab: ballColour = the colour from the colour screen, as task 1's
    // grabBall() sets it when nothing was read (SENSOR -> 'N').
    t1::ballColour = (t1::manualColour != 'S') ? t1::manualColour : 'N';
    t1::oled("Starting in 1 s", order::START_CHAIN[order::startAt]);   // as task 4's menu
    delay(1000);
  }
}

void loop() {
  static bool ran = false;
  if (!ran) {
    ran = true;
    order::runAll();                         // once; then the robot stays stopped
  }
  delay(10);
}
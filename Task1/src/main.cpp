// RDC subtask 1: grid search, ball pick-up and colour, exit at END.
// Legged robot, ESP32-S3, TB6612FNG, 8-sensor IR bar, VL53L0X/VL53L1X ToFs, TCS34725, SSD1306.

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <VL53L0X.h>
#include <VL53L1X.h>
#include <Adafruit_TCS34725.h>
#include <ESP32Servo.h>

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
const int claw_open   = 25;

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
const float         ballStopCm    = 7.5;        // search stops when the averaged front reading is below this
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
void setup() {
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
  char tofLine[24];
  snprintf(tofLine, sizeof(tofLine), "F:%s L:%s R:%s", tofName(TOF_FRONT), tofName(TOF_LEFT), tofName(TOF_RIGHT));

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
  char colourLine[24];
  snprintf(colourLine, sizeof(colourLine), "colour %s", manualColour == 'S' ? "SENSOR" : colourName(manualColour));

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
    //
  }

  onJunction = true;            // on R0 facing N: task1 starts here
}

void loop() {
  if (!task1Done) task1();
}
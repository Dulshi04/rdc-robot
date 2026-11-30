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
//  To put it in the main file: copy only the "TASK 4" block near the bottom (everything above
//  it is already in the main file, with the same values), then before calling task4():
//      colour = ballColour;
// =====================================================================

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <VL53L0X.h>
#include <VL53L1X.h>
#include <ESP32Servo.h>

// =====================================================================
//  COPIED FROM THE MAIN FILE (same pins and tuning values) - already in main, don't copy
// =====================================================================

// Push buttons (INPUT_PULLUP, pressed = LOW)
const int redb   = 21;
const int greenb = 18;

// Motor driver
const int lmotf   = 15;
const int lmotb   = 14;
const int rmotf   = 11;
const int rmotb   = 12;
const int lmotspd = 13;
const int rmotspd = 10;
//
// 8-channel IR line sensor array (left -> right)
const int sensor_count = 8;
const int IR_sensors[sensor_count] = {39, 40, 41, 42, 47, 46, 19, 20};

// ToF sensors: index 0 = front, 1 = left, 2 = right
enum TofModel : uint8_t { TOF_NONE = 0, TOF_L0X = 1, TOF_L1X = 2 };
const uint8_t TOF_FRONT = 0, TOF_LEFT = 1, TOF_RIGHT = 2;
const uint8_t tofXshut[3] = {1, 2, 3};
const uint8_t tofAddr[3]  = {0x32, 0x30, 0x31};
const uint8_t unusedXshut[2] = {8, 9};
TofModel tofType[3] = {TOF_NONE, TOF_NONE, TOF_NONE};
const int tofMaxMM = 2000;                 // readings above this are treated as "nothing there"

// I2C bus (OLED, ToFs)
const int i2c_sda = 4;
const int i2c_scl = 5;

// Claw servos: held up / closed during the test, as they are after the pickup
const int arm_pin     = 16;
const int claw_pin    = 17;
const int arm_lower   = 155;
const int arm_upper   = 50;
const int claw_closed = 0;
const int claw_open   = 25;
const int buzzer      = 38;

int baseSpeed = 150;

float kp = 0.6;
float ki = 0.0;
float kd = 20;

const int  minSpeed   = 90;
const int  maxSpeed   = 250;
const int  creepSpeed = 180;
const int  turnSpeed  = 150;
const uint8_t leftTurnStopMask  = 0b00111100;   // left turn:  sensors 2-5
const uint8_t rightTurnStopMask = 0b00001110;   // right turn: sensors 4-6
const unsigned long turnLeaveMinMs = 350;
const int  alignSpeed = 150;
const unsigned long alignTimeout = 4000;

const float weights[sensor_count] = {-1500, -650, -125, -50, 50, 125, 650, 1500};
const unsigned long turnTimeout = 8000;
const unsigned long crossLockMs = 3000;    // after a junction, nothing new counts for this long
const int crossConfirm = 3;                // readings in a row with >= 4 sensors on the line = junction
const unsigned long m0LostMs    = 300;     // no line under the bar for this long, right after a crossing line = line end

bool onJunction = false;

Servo servo_arm;
Servo servo_claw;
VL53L0X tofL0[3];
VL53L1X tofL1[3];
Adafruit_SSD1306 display(128, 64, &Wire, -1);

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

void oled(const char *line1, const char *line2) {
  display.clearDisplay();
  display.setCursor(0, 0);
  display.println(line1);
  display.println(line2);
  display.display();
}

const char* colourName(char c) {
  switch (c) {
    case 'R': return "RED";
    case 'G': return "GREEN";
    case 'B': return "BLUE";
    default:  return "NONE";
  }
}

// ---------------------------- ToF set-up ----------------------------
void holdAllTofsOff() {
  for (uint8_t i = 0; i < 3; i++) { pinMode(tofXshut[i], OUTPUT); digitalWrite(tofXshut[i], LOW); }
  for (uint8_t i = 0; i < 2; i++) { pinMode(unusedXshut[i], OUTPUT); digitalWrite(unusedXshut[i], LOW); }
  delay(25);
}

TofModel detectTofAt29() {
  Wire.beginTransmission(0x29);                 // VL53L1X: 16-bit model ID at 0x010F = 0xEACC
  Wire.write(0x01);
  Wire.write(0x0F);
  if (Wire.endTransmission(false) == 0 && Wire.requestFrom((uint8_t)0x29, (uint8_t)2) == 2) {
    uint16_t id16 = ((uint16_t)Wire.read() << 8) | Wire.read();
    if (id16 == 0xEACC) return TOF_L1X;
  }
  Wire.beginTransmission(0x29);                 // VL53L0X: 8-bit model ID at 0xC0 = 0xEE
  Wire.write(0xC0);
  if (Wire.endTransmission(false) == 0 && Wire.requestFrom((uint8_t)0x29, (uint8_t)1) == 1) {
    if (Wire.read() == 0xEE) return TOF_L0X;
  }
  return TOF_NONE;
}

void initTofs() {
  for (uint8_t i = 0; i < 3; i++) {
    tofType[i] = TOF_NONE;
    digitalWrite(tofXshut[i], HIGH);
    delay(25);

    TofModel m = detectTofAt29();
    if (m == TOF_L0X) {
      tofL0[i].setBus(&Wire);
      tofL0[i].setTimeout(100);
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

// colour sensor answering at 0x29? (the main file uses TCS34725_ADDRESS, which is 0x29)
bool tcsPresent() {
  Wire.beginTransmission(0x29);
  return Wire.endTransmission() == 0;
}

// 400 = no reading / nothing in range
float readTofCm(uint8_t i) {
  uint16_t mm;
  if (tofType[i] == TOF_L0X) {
    mm = tofL0[i].readRangeContinuousMillimeters();
    if (tofL0[i].timeoutOccurred()) return 400;
  } else if (tofType[i] == TOF_L1X) {
    mm = tofL1[i].read();
    if (tofL1[i].timeoutOccurred() || tofL1[i].ranging_data.range_status != VL53L1X::RangeValid) return 400;
  } else {
    return 400;                                 // sensor missing
  }
  if (mm > tofMaxMM) return 400;
  return mm / 10.0;
}

// ---------------------------- line following ----------------------------
uint16_t out;
int count = 0;
float weighted = 0;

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
  lspeed = baseSpeed + correction;
  rspeed = baseSpeed - correction;
  lspeed = constrain(lspeed, minSpeed, maxSpeed);
  rspeed = constrain(rspeed, minSpeed, maxSpeed);
  analogWrite(lmotspd, lspeed);
  analogWrite(rmotspd, rspeed);
  delay(30);
}

// true ONCE per junction (rising edge), re-arms on a plain line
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

// bring the wheel axis onto the junction before turning
void creepForward(unsigned long ms) {
  motors(lmotf, rmotf, rmotb, lmotb);
  analogWrite(lmotspd, creepSpeed);
  analogWrite(rmotspd, creepSpeed);
  delay(ms);
  motorsOff();
  delay(50);
}

// while the sensors are on a junction we are passing, hold both wheels equal
void crossStraight() {
  analogWrite(lmotspd, baseSpeed);
  analogWrite(rmotspd, baseSpeed);
  delay(30);
}

// phase 1: leave the old line; phase 2: spin until a sensor in the stop mask sees the new line
bool spinToLine(bool left, bool lineAhead, unsigned long blindMs = 0) {
  if (left) motors(lmotb, rmotf, rmotb, lmotf);
  else      motors(lmotf, rmotb, rmotf, lmotb);
  analogWrite(lmotspd, turnSpeed);
  analogWrite(rmotspd, turnSpeed);

  unsigned long t0 = millis();
  bool ok = true;

  const uint8_t stopMask  = left ? leftTurnStopMask : rightTurnStopMask;
  const uint8_t leaveMask = (left ? 0b11111100 : 0b00111111) | stopMask;
  while (lineAhead && ((readsensors() & leaveMask) || millis() - t0 < turnLeaveMinMs)) {   // phase 1
    if (millis() - t0 > turnTimeout) { ok = false; break; }
  }
  unsigned long tb = millis();
  while (ok && millis() - tb < blindMs) {
    if (millis() - t0 > turnTimeout) { ok = false; break; }
    delay(5);
  }
  while (ok && !(readsensors() & stopMask)) {                                               // phase 2
    if (millis() - t0 > turnTimeout) { ok = false; break; }
  }

  motorsOff();
  delay(100);
  motors(lmotf, rmotf, rmotb, lmotb);
  return ok;
}

// after a turn, pivot until the middle two sensors are on the line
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

// ---------------------------- test menu ----------------------------
const char          t4Colours[]      = {'R', 'B', 'G'};   // red press cycles these
const unsigned long debounceMs       = 30;

char tofLine[24];                              // "F:L0 L:L1 R:--", filled in setup()

void showMenu() {
  char line[24];
  display.clearDisplay();
  display.setCursor(0, 0);
  display.println(tofLine);
  display.println("");
  snprintf(line, sizeof(line), "Colour: %s", colourName(colour));
  display.println(line);
  snprintf(line, sizeof(line), "Creep : %lu ms", t4CreepMs);
  display.println(line);
  display.println("");
  display.println("red   = colour");
  display.println("green = START");
  display.display();
}

bool pressed(int pin) { return digitalRead(pin) == LOW; }

// Pick the colour with red; returns when green is pressed (and released).
void t4Menu() {
  while (pressed(greenb) || pressed(redb)) delay(10);   // wait until both buttons are released
  delay(debounceMs);
  showMenu();
  while (true) {
    if (pressed(redb)) {                                 // red: next colour
      delay(debounceMs);
      if (pressed(redb)) {
        int i = 0;
        while (i < 3 && t4Colours[i] != colour) i++;     // where are we in the list? (not found -> RED next)
        colour = t4Colours[(i + 1) % 3];
        showMenu();
        while (pressed(redb)) delay(10);                 // one step per press
        delay(debounceMs);
      }
    }
    if (pressed(greenb)) {                               // green: start
      delay(debounceMs);
      if (pressed(greenb)) {
        char l1[24];
        snprintf(l1, sizeof(l1), "T4 %s", colourName(colour));
        oled("Release green", l1);
        while (pressed(greenb)) delay(10);
        oled("Starting in 1 s", l1);
        delay(1000);                                     // let the hand clear
        return;
      }
    }
    delay(10);
  }
}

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

  holdAllTofsOff();                        // all five XSHUT pins LOW before addressing

  Wire.begin(i2c_sda, i2c_scl, 100000);
  Wire.setTimeOut(50);
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    display.begin(SSD1306_SWITCHCAPVCC, 0x3D);
  }
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  // all ToFs are off, so anything at 0x29 is the colour sensor: it must be off the bus for now
  while (tcsPresent()) {
    oled("Colour sensor found", "Unplug it for now");
    delay(200);
  }

  oled("Addressing ToFs...", "");
  initTofs();
  snprintf(tofLine, sizeof(tofLine), "F:%s L:%s R:%s", tofName(TOF_FRONT), tofName(TOF_LEFT), tofName(TOF_RIGHT));

  // servos set up as in the main file: arm up, claw closed (as after the pickup)
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  servo_arm.setPeriodHertz(50);
  servo_claw.setPeriodHertz(50);
  servo_arm.attach(arm_pin, 500, 2400);
  servo_claw.attach(claw_pin, 500, 2400);
  servo_arm.write(arm_upper);
  servo_claw.write(claw_closed);
  delay(100);
}

void loop() {
  t4Menu();                                // pick the colour with red, green to start
  task4();
  t4Stop();
  // the result stays on the OLED (task4() wrote 2 lines); add a hint under it
  display.println("");
  display.println("button: back to menu");
  display.display();
  while (!pressed(greenb) && !pressed(redb)) delay(20);
}
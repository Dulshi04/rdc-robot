//this is the main file for the robot code. It includes all the necessary libraries and defines the pin configurations, tuning values, and function prototypes. The code is structured to handle various tasks such as motor control, sensor readings, color detection, and task execution.
//
// CHANGED (this version) - search for "CHANGED" to see every edit:
//   - task1 rewritten for the real grid: serpentine search + a fixed exit route for each ball spot.
//     After the grab the robot reverses onto the last cross and turns there (no 180 spin on the line)
//   - ball stop distance separated from the wall stop distance, and only checked where a ball can be
//   - I2C started on the pins defined below (4/5), servos attached to arm_pin / claw_pin
//   - white_led removed (GPIO 47 is an IR sensor)
//   - return_end() stops the motors and no longer does a line-seeking "left turn" at END

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <VL53L0X.h>
#include <Adafruit_TCS34725.h>
#include <ESP32Servo.h>   // instead of <Servo.h>

// Function prototypes (needed in .cpp files: these are used before they are defined)
void motorsOff();
void motors(int pin1, int pin2, int pin3, int pin4);
float readTofCm(VL53L0X &s, bool ok);
char detectColor();
bool junctionEdge();                 // CHANGED: added so the file also builds as .cpp
void creepForward(unsigned long ms);
void turnLeft();
void turnRight();
bool frontBlocked();
void return_end();
void oled(const char *line1, const char *line2);
// =====================================================================

//  PIN DEFINITIONS  (edit these - defaults are copied from xb_optimized)

// Color sensor (TCS34725)
#define LED_PIN 8            // sensor LED pin (active LOW, as in your original)

#define MIN_CLEAR 200        // below this = nothing in front of the sensor
#define MARGIN    1.15        // winner must beat both others by 15%
#define WB_R 1.173             // white-balance gains, see tuning notes
#define WB_G 1.0
#define WB_B 1.124

int task = 1;
bool task1Done = false;   // set true at the end of return_end()
// =====================================================================

// Push buttons (INPUT_PULLUP, pressed = LOW)
const int redb   = 18;     // next mode
const int greenb = 21;     // select / back to menu

// Motor driver
const int lmotf   = 15;
const int lmotb   = 14;
const int rmotf   = 11;
const int rmotb   = 12;
const int lmotspd = 10;    // left  PWM
const int rmotspd = 13;    // right PWM

// 8-channel IR line sensor array (left -> right)
const int sensor_count = 8;
const int IR_sensors[sensor_count] = {39, 40, 41, 42, 47, 46, 19, 20};

// Front ToF sensor (VL53L0X) - XSHUT pin and the I2C address it gets
const int     tofF_xshut = 3;
const uint8_t tofF_addr  = 0x32;
bool tofF_ok = false;

// Side ToF sensors (VL53L0X) - XSHUT pins and the I2C addresses they get
const int     tofL_xshut = 1;
const int     tofR_xshut = 2;
const uint8_t tofL_addr  = 0x30;
const uint8_t tofR_addr  = 0x31;
bool tofL_ok = false;
bool tofR_ok = false;


// I2C bus (OLED, TCS34725, both VL53L0X)
const int i2c_sda = 4;
const int i2c_scl = 5;

// Claw servos (moved off 4/5, which are now the I2C bus)
const int arm_pin  = 17;
const int claw_pin = 16;   // was 18 (clashed with the red button)
// Misc outputs
const int buzzer    = 43;
// CHANGED: white_led (GPIO 47) removed - GPIO 47 is IR sensor 5 in IR_sensors[]

// =====================================================================
//  TUNING VALUES
// =====================================================================

int baseSpeed = 110  ;                         // base motor speed (0-255)

// Claw angles (from ball_gripping1)
const int arm_lower   = 155;
const int arm_upper   = 30;
const int claw_closed = 0;
const int claw_open   = 25;

// Line follower (from xb_optimized)
float kp = 0.06;      // was 30 (error is now scaled to about ±15, not ±1500)
float ki = 0.0;
float kd = 20;     // was 50

const int  minSpeed   = 60;      // slowest the inner wheel may go (raise if motors stall)
const int  maxSpeed   = 200;     // fastest the outer wheel may go
const int  creepSpeed = 100;     // speed while checking a junction
const int  turnSpeed  = 150;     // spin speed for L / R / U turns
const unsigned long creepMs = 120;   // forward push to bring the wheel axis onto the junction
const unsigned long gapMs   = 250;   // drive straight this long over a line gap before deciding

const int           wideMin   = 3;     // sensors (of 4) needed on one side to count as a junction bar
const unsigned long barMaxMs  = 800;   // safety limit while rolling through a junction bar
const uint8_t aheadMask = 0b00111100;  // sensors 3-6: any of them on = line continues straight

const float weights[sensor_count] = {-1500, -650, -125, -50, 50, 125, 650, 1500};
const unsigned long turnTimeout = 3000;     // ms, safety limit for any junction turn (replaces the gyro limit)
const int turnPause = 1000;                 // ms pause after R / U turns (as in xb_optimized)

// Wall follower (from xb_optimized)
float wKp = 5;
float wKi = 0.0;
float wKd = 0.0;
const int   wall_thresh  = 35;              // cm, a wall closer than this counts as "wall present"
const float wall_target  = 14.5;            // cm, distance kept from a single wall
const float left_offset  = 6;               // cm, left sensor mounting offset
const int   tofMaxMM     = 2000;            // readings above this are treated as "no wall"
const int front_thresh = 20;             // cm, a wall closer than this counts as "front wall present"
// Colour detection (thresholds from xb_optimized)
const uint16_t colourClearMin = 15000;      // clear channel above this = object present
const long     colourRedDiff  = 10000;      // (R - G) above this = RED

// CHANGED: grid task tuning
const float         ballStopCm  = 20;     // TUNE: front ToF reading (cm) when the ball sits where the claw closes (20 = old front_thresh)
const unsigned long backTimeout = 2500;   // ms, safety limit while reversing to the last cross after the grab
const unsigned long exitTimeout = 8000;   // ms, safety limit for the final drive to END

char ballColour = 'N';          // 6: survives after task1() returns, needed in subtask 4
bool onJunction = false;        // 7: edge-detection flag
// CHANGED: lastRow / row / column / inside / forward removed - the route tables below replace them

// =====================================================================
//  OBJECTS AND STATE
// =====================================================================

Servo servo_arm;
Servo servo_claw;
VL53L0X tofLeft;
VL53L0X tofRight;
VL53L0X tofFront;
Adafruit_SSD1306 display(128, 64, &Wire);
Adafruit_TCS34725 tcs = Adafruit_TCS34725(TCS34725_INTEGRATIONTIME_600MS, TCS34725_GAIN_16X);


uint16_t out;


int count = 0;float weighted = 0;

uint16_t readsensors() {
  out = 0;
  weighted = 0;
  count = 0;
  for (int i = 0; i < sensor_count; i++) {
    out <<= 1;
    if (!digitalRead(IR_sensors[i])){
      out |= 1;
      weighted += weights[i];
      count++;

  }}
  delay(5);
  return out;   // real binary stored in bits
}

void clawOperation() {
  servo_arm.write(arm_upper);
  servo_claw.write(claw_closed);
  for (int i = claw_closed; i <= claw_open; i++)  { servo_claw.write(i); delay(20); }   // open claw
  for (int i = arm_upper;   i <= arm_lower; i++)  { servo_arm.write(i);  delay(20); }   // lower arm
  delay(500);
  for (int i = claw_open;   i >= claw_closed; i--) { servo_claw.write(i); delay(20); }  // grip
  for (int i = arm_lower;   i >= arm_upper;   i--) { servo_arm.write(i);  delay(20); }  // raise arm
}


//------------------------------------------------------------------TASK1----------------------------------------------------

float error = 0;
float last_error = 0;
float integral = 0;
float derivative = 0;
float correction = 0;
int lspeed = 0;
int rspeed = 0;
void front_pid(){
  readsensors();
  if(count >0){
  error = weighted/count;}
  else{error = last_error;}
  integral += error;
  derivative = error - last_error;
  correction = kp*error + ki*integral + kd*derivative;
  last_error = error;
  lspeed = baseSpeed + correction;
  rspeed = baseSpeed - correction;
  lspeed = constrain(lspeed,40,120);
  rspeed = constrain(rspeed,40,120);

  analogWrite(lmotspd, lspeed);
  analogWrite(rmotspd, rspeed);
  delay(30);}


// 7: true ONCE per junction (rising edge), with hysteresis so it re-arms on a plain line
bool junctionEdge() {
  if (count >= 4) {
    if (!onJunction) { onJunction = true; return true; }
  } else if (count <= 2) {
    onJunction = false;
  }
  return false;
}

// 11: bring the wheel axis onto the junction before turning
void creepForward(unsigned long ms) {
  motors(lmotf, rmotf, rmotb, lmotb);
  analogWrite(lmotspd, creepSpeed);
  analogWrite(rmotspd, creepSpeed);
  delay(ms);
  motorsOff();
  delay(50);
}

// 10: spin until the centre sensors leave the current line, then stop on the next one.
// = 90° on a cross, 180° on a plain line. Uses turnTimeout.
bool spinToLine(bool left) {
  if (left) motors(lmotb, rmotf, rmotb, lmotf);
  else      motors(lmotf, rmotb, rmotf, lmotb);
  analogWrite(lmotspd, turnSpeed);
  analogWrite(rmotspd, turnSpeed);

  unsigned long t0 = millis();
  bool ok = true;

  // CHANGED: phase 1 waits for sensors 3-6 to clear (was only the middle two). If the robot
  // starts a little off-centre, the old check ended phase 1 at once and phase 2 then
  // "found" the same line after a few degrees, so the turn did nothing.
  while (readsensors() & aheadMask) {                  // phase 1: leave the line
    if (millis() - t0 > turnTimeout) { ok = false; break; }
  }
  while (ok && !(readsensors() & 0b00011000)) {        // phase 2: find the next line
    if (millis() - t0 > turnTimeout) { ok = false; break; }
  }

  motorsOff();
  delay(100);
  motors(lmotf, rmotf, rmotb, lmotb);                  // forward again
  return ok;
}

void turnLeft()    { spinToLine(true);  }
void turnRight()   { spinToLine(false); }

bool frontBlocked() { return readTofCm(tofFront, tofF_ok) < front_thresh; }

void grabBall() {
  motorsOff();
  delay(100);
  clawOperation();
  ballColour = detectColor();                          // 6
  if (ballColour == 'N') { delay(100); ballColour = detectColor(); }   // one retry
}

// =====================================================================
//  CHANGED: SUBTASK 1 GRID NAVIGATION (replaces the old task1 / return1-3)
//
//   END
//    |
//  --+------+------+--   row 2    (L,2)   (M,2)*  (R,2)*
//    |      |      |
//    +------+------+     row 1    (L,1)*  (M,1)*  (R,1)*
//    |      |      |
//  --+------+------+--   row 0    (L,0)*  (M,0)*  (R,0)
//                  |
//                START            * = possible ball spot
//
//  The ball stand stays on its cross after the grab, so no route drives
//  through the ball's cross.
//
//  Search, starting on (R,0) facing north. Every leg ends on a possible
//  ball spot, so the front ToF is checked on every leg (and only there):
//    leg 0  (R,0)->(R,1) N   then straight
//    leg 1  (R,1)->(R,2) N   then left
//    leg 2  (R,2)->(M,2) W   then left
//    leg 3  (M,2)->(M,1) S   then straight
//    leg 4  (M,1)->(M,0) S   then right
//    leg 5  (M,0)->(L,0) W   then right
//    leg 6  (L,0)->(L,1) N   then straight on to END
//
//  Ball seen on leg k: grab, then reverse until the IR bar is back over the
//  cross we came from (still facing the ball). returnRoute[k][0] is the turn
//  there; the rest is one letter per following cross:
//  S = straight on, L / R = creep + turn. After the last letter,
//  return_end() follows the line north through (L,2) to END.
//  (Reversing instead of a 180 spin on the line: a spin near the last cross
//  can stop on that cross's side branch, and it swings the chassis near the stand.)
// =====================================================================

const char searchActs[] = "SLLSRRS";        // action at the end of legs 0..6

const char* const returnRoute[7] = {
  "LSR",     // ball (R,1): back onto (R,0) facing N, L; (M,0) S; (L,0) R
  "LSR",     // ball (R,2): back onto (R,1) facing N, L; (M,1) S; (L,1) R
  "LRSR",    // ball (M,2): back onto (R,2) facing W, L; (R,1) R; (M,1) S; (L,1) R
  "RR",      // ball (M,1): back onto (M,2) facing S, R; (L,2) R
  "RR",      // ball (M,0): back onto (M,1) facing S, R; (L,1) R
  "RLR",     // ball (L,0): back onto (M,0) facing W, R; (M,1) L; (L,1) R
  "RLSLR",   // ball (L,1): back onto (L,0) facing N, R; (M,0) L; (M,1) S; (M,2) L; (L,2) R
};

// While the sensors are still on a cross we are passing, hold both wheels
// equal so the side branch doesn't pull the PID off the line.
void crossStraight() {
  analogWrite(lmotspd, baseSpeed);
  analogWrite(rmotspd, baseSpeed);
  delay(30);
}

// Follow the line to the next cross. With checkBall, also stop if the ball
// is in front. Returns true = stopped for the ball, false = reached a cross.
bool followLeg(bool checkBall) {
  while (true) {
    readsensors();
    if (junctionEdge()) return false;
    if (checkBall && readTofCm(tofFront, tofF_ok) < ballStopCm) return true;
    if (count >= 4) {
      crossStraight();
    } else {
      front_pid();
      if (junctionEdge()) return false;    // front_pid() read the sensors again: check that too
    }
  }
}

// On reaching a cross: 'S' = keep going, 'L' / 'R' = creep onto the cross and turn.
void atCross(char a) {
  if (a != 'L' && a != 'R') return;        // 'S': junctionEdge() re-arms once past the cross
  creepForward(creepMs);
  if (a == 'L') turnLeft(); else turnRight();
  onJunction = true;                       // don't count the cross we are leaving
  last_error = 0;                          // start clean on the new line (no derivative kick)
}

// After the grab: reverse straight until the IR bar has passed back over the
// cross we came from. The robot then sits exactly as it does when it reaches a
// cross going forward, so atCross() (creep + turn) works unchanged.
void backToLastCross() {
  motors(lmotb, rmotb, lmotf, rmotf);      // both wheels backward
  analogWrite(lmotspd, creepSpeed);
  analogWrite(rmotspd, creepSpeed);
  bool seen = false;
  int clear = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < backTimeout) {
    readsensors();
    if (count >= 4) { seen = true; clear = 0; }
    else if (seen && ++clear >= 3) break;  // 3 readings off the crossing line = past it
  }
  motorsOff();
  delay(50);
}

// Final run: follow the END line north until the wall, then stop.
void return_end() {
  unsigned long t0 = millis();
  while (!frontBlocked() && millis() - t0 < exitTimeout) {
    readsensors();
    if (count >= 4) crossStraight();
    else            front_pid();
  }
  motorsOff();
  analogWrite(lmotspd, 0);
  analogWrite(rmotspd, 0);
  delay(100);
  // CHANGED: the old turnLeft() is gone. spinToLine() stops on the next line it sees,
  // and at END the only line is the one behind the robot, so it turned ~180°, then kept
  // driving at turnSpeed because nothing stopped the motors. Do the turn into subtask 2
  // in the subtask-2 code (timed or wall-based turn).
  task++;
  task1Done = true;   // signal to loop() that task1() is finished
  char msg[20];
  snprintf(msg, sizeof(msg), "Ball colour: %c", ballColour);
  oled("Task 1 done", msg);   // CHANGED: show the result
}

void task1() {
  for (int leg = 0; leg < 7; leg++) {
    if (followLeg(true)) {                 // ball on the cross at the end of this leg
      grabBall();                          // stop, grip, read colour into ballColour
      backToLastCross();
      const char *a = returnRoute[leg];
      atCross(*a);                         // first turn, on the cross we backed onto
      for (a++; *a; a++) {
        followLeg(false);
        atCross(*a);
      }
      return_end();
      return;
    }
    atCross(searchActs[leg]);
  }
  return_end();                            // ball never seen: still leave through END
}

bool startTof(VL53L0X &s, int xshutPin, uint8_t newAddr) {
  pinMode(xshutPin, INPUT);          // release XSHUT -> sensor wakes up at 0x29
  delay(10);
  s.setAddress(newAddr);
  delay(10);
  if (!s.init()) return false;
  delay(10);
  s.setSignalRateLimit(0.25);
  s.setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 14);
  s.setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 10);
  s.setTimeout(50);
  s.setMeasurementTimingBudget(20000);
  s.startContinuous(5);
  return true;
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

float readTofCm(VL53L0X &s, bool ok) {
  if (!ok) return 400;
  uint16_t mm = s.readRangeContinuousMillimeters();
  if (s.timeoutOccurred() || mm > tofMaxMM) return 400;
  return mm / 10.0;
}

 char detectColor() {

  digitalWrite(LED_PIN, HIGH);         // LED OFF
  delay(300);
  uint16_t r, g, b, c;
  tcs.getRawData(&r, &g, &b, &c);
  digitalWrite(LED_PIN, LOW);
  delay(100);

  //if(b<70){r=1;g=1;}

  if (c < MIN_CLEAR) return 'N';
  float fr = r * WB_R, fg = g * WB_G, fb = b * WB_B;
  if (fr > fg * MARGIN && fr > fb * MARGIN) {
    if(r>450){return 'R';}
    else{return 'B';}}
  if (fg > fr * MARGIN && fg > fb * MARGIN) return 'G';
  //if (fb > fr * MARGIN && fb > fg * MARGIN) return "BLUE";

  return 'N';
}

// CHANGED: show a short message on the OLED (used to see where setup stops)
void oled(const char *line1, const char *line2) {
  display.clearDisplay();
  display.setCursor(0, 0);
  display.println(line1);
  display.println(line2);
  display.display();
}

void setup(){

  Serial.begin(9600);
  Wire.begin(i2c_sda, i2c_scl);   // CHANGED: was Wire.begin(), which uses GPIO 8/9 on the ESP32-S3
  Wire.setClock(400000);

  pinMode(greenb, INPUT_PULLUP);
  pinMode(redb,   INPUT_PULLUP);

  pinMode(lmotf, OUTPUT);  pinMode(lmotb, OUTPUT);
  pinMode(rmotf, OUTPUT);  pinMode(rmotb, OUTPUT);
  pinMode(lmotspd, OUTPUT); pinMode(rmotspd, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  // pinMode(buzzer, OUTPUT);     // CHANGED: off - GPIO 43 is the serial TX pin (configurations.pdf has the buzzer on 38)
  for (int i = 0; i < sensor_count; i++) pinMode(IR_sensors[i], INPUT);

  pinMode(tofL_xshut, OUTPUT); digitalWrite(tofL_xshut, LOW);
  pinMode(tofR_xshut, OUTPUT); digitalWrite(tofR_xshut, LOW);
  pinMode(tofF_xshut, OUTPUT); digitalWrite(tofF_xshut, LOW);

  // CHANGED: clear the screen and show each setup step
  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  oled("Setup: ToF sensors", "");

  tofL_ok = startTof(tofLeft,  tofL_xshut, tofL_addr);
  tofR_ok = startTof(tofRight, tofR_xshut, tofR_addr);
  tofF_ok = startTof(tofFront, tofF_xshut, tofF_addr);

  oled("Setup: colour sensor", "");
  if (!tcs.begin()) {
    Serial.println(F("No TCS34725 found!"));
    oled("No TCS34725!", "Check colour sensor");
    while (1);
  }

  oled("Setup: servos", "");
  servo_arm.attach(arm_pin);      // CHANGED: was attach(6)
  servo_claw.attach(claw_pin);    // CHANGED: was attach(5) - GPIO 5 is the I2C clock
  servo_arm.write(arm_upper); //155 ball level
  servo_claw.write(claw_closed);
  delay(100);
  digitalWrite(LED_PIN, HIGH);         // LED OFF
  delay(300);
  uint16_t r, g, b, c;
  tcs.getRawData(&r, &g, &b, &c);
  digitalWrite(LED_PIN, LOW);
  delay(100);

  // ---- wait for the start switch (pressed = LOW), then let the hand clear ----
  // CHANGED: shows ToF status and both button pins live (1 = released, 0 = pressed)
  char tofLine[24];
  snprintf(tofLine, sizeof(tofLine), "ToF L%d R%d F%d", tofL_ok, tofR_ok, tofF_ok);
  while (digitalRead(greenb)) {
    char btnLine[24];
    snprintf(btnLine, sizeof(btnLine), "pin%d=%d  pin%d=%d", greenb, digitalRead(greenb), redb, digitalRead(redb));
    display.clearDisplay();
    display.setCursor(0, 0);
    display.println(tofLine);
    display.println("Press green to start");
    display.println(btnLine);
    display.display();
    delay(50);
  }
  oled("Starting in 1 s", tofLine);
  delay(1000);

  // ---- reset line-follower state ----
  error = 0; last_error = 0; integral = 0;
  onJunction = false;            // must start false so the first cross counts as an edge

  // ---- hard-coded run: start line -> first cross (bottom row) ----
  oled("Driving to first cross", tofLine);
  motors(lmotf, rmotf, rmotb, lmotb);          // forward direction
  unsigned long t0 = millis();
  while (true) {
    readsensors();
    if (junctionEdge()) break;                 // reached the first cross
    if (millis() - t0 > 8000) {                // safety: never found it
      motorsOff();
      analogWrite(lmotspd, 0);
      analogWrite(rmotspd, 0);
      oled("Stopped:", "no cross in 8 s");
      while (true);
    }
    front_pid();
  }

  // ---- hand over to task1: robot is on (R,0) facing north ----
  oled("Task 1 running", tofLine);
  onJunction = true;             // already counted; re-arms once count <= 2 past the cross
}

void loop() {
  if (!task1Done) task1();
}
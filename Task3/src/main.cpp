// RDC Subtask #3 - wall following; at the second left wall: reverse, turn left until
// FRONT sees nothing (2000), walk into the corridor, then task-2 wall following until
// a white line.
// Single file for PlatformIO: src/main.cpp. Settings are in section 1.
// 5 x VL53L0X: LL (45 deg), LEFT, FRONT, RIGHT, RR (45 deg).
//
// Button 2 (GPIO 21): start run / stop run. Place the robot inside the corridor and
// press B2 - it starts wall following at once (same logic as the task-2 code).
//
// Steering (HOLD_RIGHT = true): while the right wall is there, steer on RIGHT only -
// hold it at RIGHT_TARGET_MM, the reading when the robot is centred in the 30 cm
// corridor. LEFT, LL / RR and the side guard are not used for steering then.
// If the right wall is missing, the normal task-2 modes below take over.
//
// Wall following: a wall is there if LEFT / RIGHT reads below WALL_THRESH_MM (25 cm).
// Both walls: centred when LEFT == RIGHT (no correction within +/-5 mm); one wall:
// hold that sensor at 130 mm; LEFT / RIGHT are kept above 125 mm. No side walls:
// centre on LL / RR instead (LL - 110 == RR, only after the walk-in); if they see
// nothing either, walk straight.
//
// Run sequence:
//   1. Wall following, holding RIGHT (above). LEFT is watched for wall -> gap ->
//      wall again (LEFT below / above WALL_THRESH_MM, confirmed over a few readings).
//      LL / RR are not used (no LLRR mode: no side walls -> walk straight).
//   2. At the second left wall: stop, reverse until FRONT >= BACK_TO_FRONT_MM (230).
//   3. Turn left on the spot until FRONT >= TURN_FRONT_MM (2000 = nothing seen).
//      LL / RR not used.
//   4. Walk straight forward until LEFT and RIGHT both read < WALK_WALL_MM
//      (= WALL_THRESH_MM, 250) - inside the corridor. Then ENTRY_BUFFER_MS (3 s)
//      with all wall-following errors zeroed: the robot walks straight on.
//   5. Wall following as in the task-2 code (LEFT == RIGHT, LLRR mode with
//      LL - 110 == RR, FRONT <= FRONT_HALT_MM (70) -> stop) until the line array
//      sees a white line (LINE_STOP_MIN_BITS..LINE_STOP_MAX_BITS sensors = 2-3)
//      -> stop.
//
// OLED (SSD1306 128x64, I2C bus 0): live readings in IDLE, mode during a run.
// Serial (115200): IDLE prints raw readings every 0.5 s; RUN prints one line per step.

#include <Arduino.h>
#include <stdio.h>
#include <stdarg.h>
#include <math.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <VL53L0X.h>

#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif
#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 2
#endif

// #####################################################################
// ##  1. SETTINGS - edit these
// #####################################################################

// =====================================================================
//  Pins  (from configurations.pdf)
// =====================================================================
constexpr int PIN_SDA = 4;          // I2C bus 0
constexpr int PIN_SCL = 5;

// ToF sensors (VL53L0X). All start at 0x29; each is woken by its XSHUT pin in turn
// and given the address below.
//   LEFT / RIGHT : side sensors pointing straight out
//   LL / RR      : at the front of the left / right side, turned 45 deg forward
//   FRONT        : points straight ahead
constexpr int TOF_COUNT = 5;
constexpr const char* TOF_NAME[TOF_COUNT]  = {"LL",   "LEFT", "FRONT", "RIGHT", "RR"};
constexpr uint8_t     TOF_XSHUT[TOF_COUNT] = {8,      2,      1,       3,       9};
constexpr uint8_t     TOF_ADDR[TOF_COUNT]  = {0x33,   0x30,   0x32,    0x31,    0x34};

// Position of each sensor in the table above
constexpr int T_LL = 0, T_LEFT = 1, T_FRONT = 2, T_RIGHT = 3, T_RR = 4;

// TB6612FNG (STBY hardwired to 3.3 V). Forward pin HIGH + backward pin LOW
// = that side walks forward.
constexpr int lmotf   = 15;   // left motor forward
constexpr int lmotb   = 14;   // left motor backward
constexpr int rmotf   = 11;   // right motor forward
constexpr int rmotb   = 12;   // right motor backward
constexpr int lmotspd = 13;   // left motor speed (PWM)
constexpr int rmotspd = 10;   // right motor speed (PWM)

// 8-bit IR line sensor (Raykha) - pins and order as in the task-2 code.
// A sensor reads LOW on the white line (bit = 1).
constexpr int IR_COUNT = 8;
constexpr int IR_SENSORS[IR_COUNT] = {39, 40, 41, 42, 47, 46, 19, 20};

constexpr int PIN_BTN_START = 21;   // Button 2: start / stop (INPUT_PULLUP, pressed = LOW)
// OLED on I2C bus 0 (shared with the ToF sensors): SSD1306 128x64 at 0x3C.
constexpr uint8_t  OLED_ADDR      = 0x3C;
constexpr int      OLED_W         = 128;
constexpr int      OLED_H         = 64;
constexpr int      OLED_RUN_EVERY = 6;     // update the run screen every N steps (0 = off)

// =====================================================================
//  Geometry (mm)
//
//              FRONT
//      LL \     |     / RR    <- front of each side, turned 45 deg forward
//          |         |
//    LEFT -|         |- RIGHT <- pointing straight out
//          |         |
// =====================================================================
constexpr float CORRIDOR_MM    = 300;   // rulebook: 30 cm between walls
constexpr float SENSOR_GAP_MM  = 98.5;  // LEFT to RIGHT sensor face, measured (9.85 cm)

// Centring with LEFT / RIGHT only (raw readings):
//   two walls : steer until LEFT == RIGHT   (error = (LEFT - RIGHT) / 2)
//   one wall  : keep that side sensor SIDE_TARGET_MM from its wall
//               = 300/2 - 98.5/2 = 100.75 mm (~10 cm)
constexpr float SIDE_TARGET_MM = CORRIDOR_MM / 2 - SENSOR_GAP_MM / 2;

// Steer on RIGHT only: while the right wall is there, hold RIGHT at RIGHT_TARGET_MM.
constexpr bool  HOLD_RIGHT      = true;            // false = task-2 steering (LEFT == RIGHT)
constexpr float RIGHT_TARGET_MM = SIDE_TARGET_MM;  // centred: 300/2 - 98.5/2 = 100.75 mm
// CHECK IT: stand the robot centred and straight in the corridor, read RIGHT on the
// IDLE screen and put that number here (e.g. = 118;). VL53L0X often read 10-30 mm
// high, so the formula alone can leave the robot off-centre.

// Two-wall mode only: make a wall look this much closer than it is (mm), so the
// robot keeps further from it. It settles half this far off the centre line,
// towards the other wall (10 mm -> 5 mm).
constexpr float WALL_CLOSER_LEFT_MM  = 0;
constexpr float WALL_CLOSER_RIGHT_MM = 10;

// =====================================================================
//  Wall check (LEFT / RIGHT)
// =====================================================================
constexpr float WALL_THRESH_MM  = 250;  // LEFT/RIGHT reading above this = wall absent
                                        // on that side (gap / end of the walls)
constexpr int   REACCEPT        = 2;    // a wall that went absent counts as there again
                                        // after this many readings below the threshold

// Second left wall: LEFT sees a wall, then a gap, then a wall again -> the moment
// the second wall is confirmed, reverse + turn (below). Each step is ~60 ms.
constexpr int   STOP_WALL_CONFIRM  = 2;      // LEFT < WALL_THRESH_MM this many readings in
                                             // a row = wall (1st and 2nd wall)
constexpr int   STOP_GAP_CONFIRM   = 5;      // LEFT >= WALL_THRESH_MM this many readings in
                                             // a row = gap (so one bad reading isn't a gap)

// No side walls (LEFT and RIGHT both above WALL_THRESH_MM): centre on LL / RR
// instead, with the same steering, until LL - LL_OFFSET_MM == RR.
// Only in the wall following after the walk-in (step 5). Before that (steps 1-4)
// LL / RR are not used: no side walls -> walk straight.
constexpr float LL_OFFSET_MM    = 110;   // LL - RR when centred
constexpr float DIAG_THRESH_MM  = 500;  // LL / RR above this = nothing there -> walk
                                        // straight (BLIND) instead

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
constexpr int      TURN_PWM          = 150;    // spinning speed (task 2)
constexpr float    TURN_FRONT_MM     = 2000;   // FRONT at or above this (mm)
constexpr int      TURN_CONFIRM      = 2;      // ...for this many readings in a row
constexpr uint32_t TURN_MIN_MS       = 500;   // spin at least this long before checking
                                               // (~66 deg at the task-2 rate of 90 deg in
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

// Wall following after the walk-in (as task 2): FRONT reading at or below this ->
// stop the run (motors off, back to IDLE; B2 = run again).
constexpr float    FRONT_HALT_MM      = 70;

// Wall following after the walk-in ends at a white line: the line array has
// LINE_STOP_MIN_BITS..LINE_STOP_MAX_BITS sensors on the line for LINE_STOP_CONFIRM
// readings in a row -> stop (motors off, back to IDLE). A line straight across the
// path can light all 8 at once - set LINE_STOP_MAX_BITS = 8 to stop on that too.
constexpr int      LINE_STOP_MIN_BITS = 2;
constexpr int      LINE_STOP_MAX_BITS = 3;
constexpr int      LINE_STOP_CONFIRM  = 2;

// =====================================================================
//  Steering
//    e = mm off target (+ve = robot too far right)
//    u = steering, -U_MAX..+U_MAX (+ve = turn left):
//        left motor = BASE_PWM * (1 - u), right motor = BASE_PWM * (1 + u)
// =====================================================================
constexpr float KP       = 0.010f;    // u per mm off target
constexpr float KD       = 0.6f;      // u per mm/step of drift
constexpr float D_SMOOTH = 0.92f;     // drift smoothing (higher = smoother, slower)
constexpr float U_MAX    = 0.7f;      // steering limit: 0.7 = left 45 / right 255 PWM

// Dead band: within +/- CENTER_BAND_MM of the target the robot doesn't correct.
constexpr float CENTER_BAND_MM = 5;

// Side guard: LEFT and RIGHT must stay above SIDE_MIN_MM. If one of them drops
// below it, the robot steers away from that wall (KP_SIDE_GUARD per mm below).
// With one wall, the robot holds that sensor at SIDE_MIN_MM + CENTER_BAND_MM
// (if that is more than SIDE_TARGET_MM), so the two rules don't fight.
constexpr float SIDE_MIN_MM    = 125;
constexpr float KP_SIDE_GUARD  = 0.02f;   // 10 mm below -> u 0.2

// BLIND (no walls at all, not even for LL / RR): walk straight.
// If your robot drifts sideways when walking with no walls, set this to the
// steering that makes it go straight (+ve = turn left).
constexpr float STRAIGHT_TRIM = 0.0f;

// =====================================================================
//  Motors / timing
// =====================================================================
constexpr int BASE_PWM = 150;          // 0-255. Keep BASE_PWM*(1+U_MAX) <= 255
static_assert(BASE_PWM * (1 + U_MAX) <= 255.5f, "BASE_PWM * (1 + U_MAX) must be <= 255");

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


// #####################################################################
// ##  3. HARDWARE, OLED, setup() and loop()
// #####################################################################
// All five sensors, in the order of the table in section 1 (LL, LEFT, FRONT, RIGHT, RR).
static VL53L0X tof[TOF_COUNT];

// Which table entry feeds each controller input (S_LEFT, S_LL, S_RR, S_RIGHT).
static const int SIDE_TOF[S_COUNT] = {T_LEFT, T_LL, T_RR, T_RIGHT};

static WallFollower wf(WFParams{
    WALL_THRESH_MM, REACCEPT,
    SIDE_TARGET_MM,
    KP, KD, D_SMOOTH, U_MAX,
    STRAIGHT_TRIM,
    WALL_CLOSER_LEFT_MM, WALL_CLOSER_RIGHT_MM,
    CENTER_BAND_MM,
    SIDE_MIN_MM, KP_SIDE_GUARD,
    DIAG_THRESH_MM, LL_OFFSET_MM,
    HOLD_RIGHT, RIGHT_TARGET_MM});

static LeftWall2Stop leftStop;

enum class Mode { IDLE, RUN };
static Mode mode = Mode::IDLE;
static uint32_t stepNo = 0;
static int runPhase = 1;        // 1 = before the turn (hold RIGHT), 2 = after the walk-in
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

// One side: speed -255..255, +ve = forward.
static void driveOne(int fwdPin, int bwdPin, int pwmPin, int ch, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0)      { digitalWrite(fwdPin, HIGH); digitalWrite(bwdPin, LOW);  }
  else if (speed < 0) { digitalWrite(fwdPin, LOW);  digitalWrite(bwdPin, HIGH); }
  else                { digitalWrite(fwdPin, LOW);  digitalWrite(bwdPin, LOW);  }   // coast
  pwmWrite(pwmPin, ch, abs(speed));
}

// left / right: -255..255, +ve = forward.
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

// ---------------------------------------------------------------------
//  Line sensor - read the same way as in the task-2 code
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

// ---------------------------------------------------------------------
//  At the second left wall: reverse, turn, walk into the corridor
// ---------------------------------------------------------------------
// During a move: Button 2 pressed? Then stop the motors and wait for release.
static bool stopPressed() {
  if (digitalRead(PIN_BTN_START) != LOW) return false;
  setMotors(0, 0);
  while (digitalRead(PIN_BTN_START) == LOW) delay(5);
  return true;
}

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
//  Logging and screens
// ---------------------------------------------------------------------
static void logStep(const Ranges& r, const WFOutput& o) {
  char bits[IR_COUNT + 1];
  lineBits(lastLine, bits);
  static const char* MODE[] = {"BOTH", "LEFT", "RIGHT", "LLRR", "BLIND"};
  // walls: L / R = that wall there, - = absent (LEFT / RIGHT > WALL_THRESH_MM)
  Serial.printf("%4lu LL=%4.0f LEFT=%4.0f FRONT=%4.0f RIGHT=%4.0f RR=%4.0f | walls=%c%c | %-5s"
                " e=%6.1f%s P=%6.3f D=%6.3f G=%6.3f%s u=%6.3f | %s %s%s\n",
                (unsigned long)stepNo, r.raw[T_LL], r.raw[T_LEFT], r.raw[T_FRONT], r.raw[T_RIGHT], r.raw[T_RR],
                o.wallL ? 'L' : '-', o.wallR ? 'R' : '-',
                MODE[o.mode], o.e, o.inBand ? " band" : "",
                o.p, o.d, o.g, o.guardL ? " L<min" : o.guardR ? " R<min" : "", o.u,
                runPhase == 1 ? "left" : "line", runPhase == 1 ? leftStop.name() : bits,
                inBuffer ? " BUFFER" : "");
}

// What the robot is doing right now, for the run screen.
static const char* actionText(const WFOutput& o) {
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
  if (runPhase == 1) {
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
  oledLine(7, "LL-RR now %+5.0f", r.raw[T_LL] - r.raw[T_RR]);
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
  oledLine(0, "WALL FOLLOW");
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

void loop() {
  if (mode == Mode::IDLE) {
    if (buttonPressed(PIN_BTN_START)) {
      stepNo = 0;
      oledClear();
      oledLine(0, "RUN");
      oledLine(2, "Wall following");
      oledShow();
      delay(500);                       // hand clear of the robot
      wf.reset();
      wf.setHoldRight(HOLD_RIGHT);
      wf.setUseDiag(false);             // no LL / RR before the walk-in
      leftStop.reset();                 // wait for the 1st left wall from here
      runPhase = 1;
      inBuffer = false;
      mode = Mode::RUN;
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
  // Entry buffer: for ENTRY_BUFFER_MS after the walk-in, all errors are zeroed.
  // The controller still runs (so it knows which walls are there), but its output
  // is replaced by "walk straight", and the D part is restarted every step so
  // wall following starts fresh when the buffer ends.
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

  if (runPhase == 1) {                          // before the turn: watch the left wall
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
      wf.reset();                               // fresh start in the new corridor
      wf.setHoldRight(HOLD_RIGHT_AFTER_TURN);
      wf.setUseDiag(true);                      // task-2 wall following, LLRR mode included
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
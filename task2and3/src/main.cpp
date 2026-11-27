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

void loop() {
  if (mode == Mode::IDLE) {
    if (buttonPressed(PIN_BTN_START)) {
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
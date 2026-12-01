# RDC Robot

**A legged robot for the In24 EN2533 Robot Design and Competition (ENTC).**

The robot runs on an ESP32-S3 and walks on two motor-driven legs. One program runs all four subtasks back to back:

1. find a coloured ball in a line grid, read its colour, and grab it
2. get through a curved corridor that may have gaps in its walls
3. push a box out of a straight corridor, turn left, and walk to the exit line
4. drop the ball in the box that matches its colour, then walk to the finish line

<p align="center">
  <img src="docs/images/robot.jpg" width="480" alt="The robot">
</p>

<!-- Optional: a short clip of a run. Convert it to a GIF and add it here.
<p align="center"><img src="docs/images/run.gif" width="480" alt="Full run"></p>
-->

---

## Subtasks

| # | What the robot does | Main sensors |
|---|---|---|
| 1 | Searches the grid on a fixed path, grabs the ball, reads its colour, and leaves at END | IR line array, FRONT ToF, colour sensor, gripper |
| 2 | Turns into the curved corridor and follows the walls through any gaps | LEFT / RIGHT ToF, LL / RR ToF, FRONT ToF |
| 3 | Follows the right wall, pushes the box, turns left at the second left wall, then follows the walls to a white line | RIGHT / LEFT / FRONT ToF, IR line array |
| 4 | Counts junctions to the matching colour line, drops the ball in the box, turns round, and walks to the finish line | IR line array, FRONT ToF, gripper |

<p align="center">
  <img src="docs/images/arena.png" width="480" alt="Competition arena">
</p>

The full task rules and arena sizes are in [`docs/Arena_Guidelines.pdf`](docs/Arena_Guidelines.pdf).

---

## Repository layout

```
rdc-robot/
├── README.md
├── docs/
│   ├── Arena_Guidelines.pdf   competition arena and task rules
│   ├── configurations.pdf     pin configuration
│   └── images/                photos used in this README
├── Merge/          final code: all four tasks in one program (flash this one)
├── Task1/          task 1 on its own
├── Task2/          task 2 on its own
├── Task3/          task 3 on its own
├── Task4/          task 4 on its own
└── task2and3/      tasks 2 and 3 together
```

Each folder is a PlatformIO project with a single `src/main.cpp`. The single-task folders hold the versions each task was developed and tested in.

`Merge/src/main.cpp` puts each task's code, unchanged, in its own namespace (`t1`, `t23`, `t4`). The new code is at the bottom of the file, in namespace `order`: the start screen and the hand-over from one task to the next.

---

## Hardware

| Part | Detail |
|---|---|
| Controller | ESP32-S3-DevKitC-1 (Arduino framework) |
| Drive | Legged robot. Two DC gear motors drive the legs. Pivoting in place works better than steering with a speed difference. |
| Motor driver | TB6612FNG (STBY tied to 3.3 V) |
| Line sensor | 8-channel IR array (Raykha), digital outputs |
| Distance sensors | 5 × VL53L0X time-of-flight (ToF): LL, LEFT, FRONT, RIGHT, RR |
| Colour sensor | TCS34725, mounted at the claw |
| Gripper | 2 servos: arm (lift) and claw (grip) |
| User interface | SSD1306 128×64 OLED, red and green buttons |
| Wiring | Everything soldered on one protoboard |
| Feedback | No wheel encoders and no gyro. Turns end on a sensor event or after a set time. |
| Width | 165 mm at the widest point |

### Leg bearings

The first leg joints wobbled. We fixed this by putting a 693ZZ ball bearing (3 mm bore, 8 mm outer diameter, 4 mm wide) in each gap between the joint rods. The legs now move smoothly, without the wobble.

<p align="center">
  <img src="docs/images/bearing_placement_guide.png" width="600" alt="Where the 693ZZ bearings go in the leg joints">
</p>

### Sensor layout

```
                 FRONT
                   ↑
        LL ↖               ↗ RR      45° forward, top front of each side
           ┌───────────────┐
   LEFT ←  │               │  → RIGHT  straight out sideways
           │               │
           └───────────────┘
        [ 8-channel IR array ]       faces the floor, sensor 0 = leftmost
```

| Sensor | Used for |
|---|---|
| FRONT | Task 1: ball detection. Task 2: wall ahead on entry, end of the corridor. Task 3: reverse and turn. Task 4: stop in the colour box. |
| LEFT / RIGHT | Tasks 2 and 3: wall present or not, centring, one-wall following. Task 3: finding the second left wall. |
| LL / RR | Tasks 2 and 3: centring where there are no side walls |
| IR array | Line following, junctions, turns, squaring up, the end-of-task-3 line, the finish line |
| TCS34725 | Ball colour after the grab |

### Pin map (ESP32-S3)

The full pin plan is in [`docs/configurations.pdf`](docs/configurations.pdf). The table below lists the pins the final code uses.

| Function | GPIO |
|---|---|
| I²C SDA / SCL (OLED, colour sensor, all ToFs) | 4 / 5 |
| ToF XSHUT: FRONT, LEFT, RIGHT, LL, RR | 1, 2, 3, 8, 9 |
| Left motor: forward / back / PWM | 15 / 14 / 13 |
| Right motor: forward / back / PWM | 11 / 12 / 10 |
| Arm servo / claw servo | 16 / 17 |
| Red button / green button (INPUT_PULLUP, pressed = LOW) | 21 / 18 |
| Buzzer (held LOW, not used) | 38 |
| IR sensors 0–7, left to right | 39, 40, 41, 42, 47, 46, 19, 20 |

Motor direction: forward pin HIGH and back pin LOW drives that side forward. To turn left on the spot, run the left side back and the right side forward.

### I²C addresses

| Device | Address |
|---|---|
| ToF LEFT / RIGHT / FRONT / LL / RR | 0x30 / 0x31 / 0x32 / 0x33 / 0x34 |
| OLED | 0x3C (0x3D also tried) |
| TCS34725 | 0x29 (fixed) |

> **Why the colour sensor is unplugged at start-up.** Every VL53L0X powers up at 0x29, which is also the colour sensor's address. The code wakes one ToF at a time and moves it to its own address. This only works while the colour sensor is off the bus, so the OLED tells you when to unplug it and when to plug it back in.

---

## Build and upload

You need [VS Code](https://code.visualstudio.com/) with the [PlatformIO](https://platformio.org/) extension.

```bash
cd Merge
pio run -t upload              # build and flash
pio device monitor -b 115200   # serial log
```

Libraries (in `lib_deps` in `platformio.ini`):

| Library | Used for |
|---|---|
| `adafruit/Adafruit SSD1306`, `adafruit/Adafruit GFX Library` | OLED |
| `pololu/VL53L0X` | ToF sensors |
| `pololu/VL53L1X` | Task 1 also accepts a VL53L1X for FRONT / LEFT / RIGHT |
| `adafruit/Adafruit TCS34725` | Colour sensor |
| `madhephaestus/ESP32Servo` | Arm and claw servos |

---

## Running the robot

### Start-up

1. Unplug or switch off the colour sensor, then power on. If it is still connected, the OLED shows *"Unplug it for now"*.
2. The ToFs get their addresses. When the OLED asks, plug the colour sensor back in. Green skips it.
3. **Colour screen** (red = next, green = OK):
   - `SENSOR`: task 1 reads the ball's colour. Use this in a real run.
   - `RED` / `GREEN` / `BLUE`: task 4 uses this colour whatever the sensor reads. Use this for testing.
4. **Start screen** (red = next, green = OK):

   | Choice | Runs |
   |---|---|
   | `1` | task 1 → task 2+3 → task 4 |
   | `2+3` | task 2+3 → task 4 |
   | `4` | task 4 only |

5. If you start at task 1, the next screen sets the creep time. Red adds 50 ms, cycling from 1000 to 1800 ms. Green starts the run. If you start at 2+3 or 4, the run begins 1 s after you release green.

### Where to place the robot

| Start at | Placement |
|---|---|
| 1 | Beside the START line, facing across it. It walks onto the line, turns right, and follows it to R0. |
| 2+3 | Where task 1 stops: just past the end of the exit line, facing along it. It backs onto the line to begin the corridor entry. |
| 4 | On the white line before the first coloured junction, facing along it. |

If you start at 2+3 or 4 with `SENSOR`, there is no ball reading, so task 4 stops with *"no colour"*. Pick a colour on the colour screen for these tests.

### During and after a run

- The tasks follow each other with no button press in between.
- Task 4 starts only if task 2+3 ends at its white line. Any other stop ends the run there: the red button, the FRONT stop, a timeout, or a failed corridor entry.
- During task 2+3 the red button stops the robot.
- After the run the robot stays stopped. Press **EN** (reset) to start a new run.

### Test switches

These are in `Merge/src/main.cpp`, namespace `t23`, section 1:

- `#define WALL_FOLLOW_TEST 1` skips the corridor entry. Place the robot inside the task 2 corridor.
- `START_AT_TASK3 = true` skips task 2. Place the robot inside the task 3 corridor.

Set them back to `0` / `false` for a full run.

---

## How it works

### Shared conventions

- **IR array:** each sensor reads LOW on the white line, stored as bit = 1. Sensor 0 is the highest bit. The middle two sensors are `0b00011000`.
- **ToF:** VL53L0X with a 20 ms timing budget. Task 2+3 takes the median of 3 readings per sensor, about 60 ms per control step.
- **Steering in tasks 2 and 3:** `u` runs from −U_MAX to +U_MAX, and positive means turn left. Left motor = `BASE_PWM × (1 − u)`, right motor = `BASE_PWM × (1 + u)`.

### Task 1: grid and ball pickup

```
 END
  |
  L2 ---- M2 ---- R2      row 2
  |       |       |
  L1 ---- M1 ---- R1      row 1
  |       |       |
  L0 ---- M0 ---- R0      row 0
                  |
                START
```

Crosses are 25 cm apart and lines are 3 cm wide. The ball can be on any cross except R0 and L2. Its base stays on the cross after the grab, so no return route goes through that cross.

**Search.** The robot walks R0 → R1 → R2 → M2 → M1 → M0 → L0 → L1. FRONT watches for the ball on every leg.

**Line following.** A PID controller works on the weighted position of the line under the array. If the line is lost, the robot keeps turning the way it last saw the line.

**Crosses.** A cross is 4 or more sensors on the line for 3 readings in a row. After a cross, no new one counts for 2 s.

**Turning at a cross.**
1. Walk forward for the creep time so the turning point is on the cross.
2. Spin until the new line is under the array. If a line also carries on straight ahead, first wait until the old line has left the array.
3. Pivot until the middle two sensors are on the line.

**Ball pickup.**
1. Stop when the average FRONT reading drops below 8.5 cm.
2. Back off to 15 cm, centre on the line, then walk in to 7.5 cm.
3. Open the claw, lower the arm, close the claw, lift the arm.
4. Read the colour. If it reads nothing, grab again, up to 3 grabs in all.

**Colour.** The TCS34725 reading is scaled per channel. A channel wins if it beats both others by 15%.

**Return.** The robot backs onto the previous cross and follows a fixed route for that ball position. A ball at L0 has its own route that doesn't count crosses: north to the top T, left, then west until a crossing reaches both ends of the array (L2), then right.

If a leg takes much longer than expected, the robot assumes it missed a cross. From there it plans each move itself, preferring the fewest turns and then the fewest crosses.

**Exit.** The robot follows the line out of the grid until it ends (no line for 600 ms).

<details>
<summary>Task 1 parameters</summary>

| Setting | Value |
|---|---|
| Line PID KP / KI / KD | 0.6 / 0 / 20 |
| Line sensor weights (left → right) | −1500, −650, −125, −50, 50, 125, 650, 1500 |
| Base / min / max PWM | 150 / 90 / 250 |
| Cross: confirm / lockout | 3 readings / 2000 ms (3000 ms on the M0 → L0 leg) |
| Creep (`creepMs`) | 1750 ms default, 1000–1800 ms on the start screen; 400 ms at M0 and L0 |
| Spin speed / minimum spin / timeout | 150 PWM / 350 ms / 8000 ms |
| Turn stop masks: left / right | `0b00111100` (sensors 2–5) / `0b00001110` (sensors 4–6) |
| Centring speed / timeout | 150 PWM / 4000 ms |
| Ball: stop / back off / grab | 8.5 cm (average of 5) / 15 cm / 7.5 cm |
| Servo angles: arm down / up | 155 / 50 |
| Servo angles: claw closed / open | 0 / 55 |
| Colour sensor | 600 ms integration, 16× gain, clear ≥ 200, gains R 1.173 / G 1.0 / B 1.124 |
| Missed cross: first / each extra | 7000 ms / 5000 ms |

</details>

### Task 2: curved corridor

**Entry from task 1.**
1. Back up to the line, then 2 s more.
2. Turn left on the spot for a set time (about 90°).
3. Back onto a line and square up on it. Each side moves until its end of the array is on the line, over 5 passes. This removes the error from the timed turn.
4. Walk forward until both LEFT and RIGHT see a wall. On the way, LEFT (moving average) sets a small target heading that stops the robot drifting.
5. If FRONT sees a wall during this walk, the robot backs off and spins towards the open side.

**Wall following.** A wall counts as present when its side sensor reads under 250 mm. The robot picks a mode from the walls it can see:

| Mode | When | Holds |
|---|---|---|
| BOTH | both side walls | LEFT = RIGHT, with the right wall treated as 10 mm closer, so the robot runs 5 mm left of centre |
| LEFT | right wall missing | LEFT at 130 mm |
| RIGHT | left wall missing | RIGHT at 130 mm |
| LLRR | no side walls, but LL and RR both see something | LL − 110 = RR |
| BLIND | nothing seen | walks straight |

A PD controller turns the error into steering. There is a ±5 mm dead band. A side guard steers away if LEFT or RIGHT drops below 125 mm. The D term restarts after each mode change, so switching modes doesn't jerk the robot.

**End of task 2.** When FRONT reads under 70 mm, wall following stops. The robot walks straight until LEFT and RIGHT both read under 250 mm. Task 3 then starts without stopping.

### Task 3: straight corridor and box

1. Follow the walls, holding RIGHT at its centred reading. FRONT is not used here, so the robot pushes the box ahead of it. Meanwhile LEFT is watched for wall → gap → wall.
2. At the second left wall, reverse until FRONT reads 160 mm or more.
3. Turn left on the spot until FRONT sees nothing (after at least 500 ms).
4. Walk straight until LEFT and RIGHT both read under 250 mm, then 3 s more straight on.
5. Follow the walls as in task 2, with LLRR mode on. Stop when 2–3 IR sensors see a line for 2 readings in a row. Task 4 starts from there.

If FRONT reads 70 mm or less in step 5, the run stops.

<details>
<summary>Task 2 and 3 parameters</summary>

| Setting | Value |
|---|---|
| `BASE_PWM` / PWM | 150 / 20 kHz, 8-bit |
| `KP` / `KD` | 0.010 / 0.6 |
| `D_SMOOTH` / `U_MAX` | 0.92 / 0.7 |
| `CENTER_BAND_MM` | 5 |
| `WALL_THRESH_MM` / `REACCEPT` | 250 / 2 readings |
| `SIDE_MIN_MM` / `KP_SIDE_GUARD` | 125 / 0.02 |
| `WALL_CLOSER_LEFT_MM` / `WALL_CLOSER_RIGHT_MM` | 0 / 10 |
| `LL_OFFSET_MM` / `DIAG_THRESH_MM` | 110 / 500 |
| `STRAIGHT_TRIM` | 0.0 |
| `ENTRY_TURN_MS` / `ENTRY_BACK_AFTER_LINE_MS` | 4750 / 2000 |
| `ENTRY_WALL_MM` / `CORRIDOR_THRESH_MM` | 300 / 800 |
| `ENTRY_ALIGN_PASSES` | 5 |
| `T2_END_FRONT_MM` | 70 |
| `RIGHT_TARGET_MM` | 100.75 (= 300 / 2 − 98.5 / 2) |
| `STOP_WALL_CONFIRM` / `STOP_GAP_CONFIRM` | 2 / 5 readings |
| `BACK_TO_FRONT_MM` | 160 |
| `TURN_FRONT_MM` / `TURN_MIN_MS` | 2000 / 500 |
| `ENTRY_BUFFER_MS` | 3000 |
| `FRONT_HALT_MM` | 70 |
| Line stop | 2–3 sensors, 2 readings in a row |

</details>

### Task 4: colour sorting

1. Follow the white line and count junctions: red = 1st, blue = 2nd, green = 3rd. Walk straight over the ones before the target.
2. At the target junction, creep and turn left onto the coloured line.
3. Follow the coloured line until FRONT reads under 20 cm for 3 readings in a row.
4. Lower the arm, open the claw, lift the arm, close the claw.
5. Reverse for 2 s, then turn 180°. The robot spins away from the side the line is on, then pivots until a middle sensor is on the line.
6. Follow the coloured line back to the junction and turn left onto the white line.
7. Follow the white line without counting until it ends just after a crossing line. That is the last corner. Nothing counts as the corner in the first 2 s.
8. Turn right, then follow the line to the finish. The finish is the first reading with 6 or more sensors on the line.

<details>
<summary>Task 4 parameters</summary>

| Setting | Value |
|---|---|
| Junction for red / blue / green | 1 / 2 / 3 |
| `crossLockMs` (task 4's own) | 3000 |
| `t4CreepMs` / `t4FinalCreepMs` | 800 / 400 |
| `t4StopCm` / `t4StopConfirm` | 20 cm / 3 readings |
| `t4ArmDrop` | 170 |
| `t4BackOffMs` | 2000 |
| `t4UTurnBlindMs` / `t4UTurnMaxMs` | 1000 / 15000 |
| `t4RightLockMs` | 2000 |
| `t4FinishSensors` | 6 |

</details>

### Hand-over between tasks

Tasks 1 and 4 drive the motors with `analogWrite()` and run I²C at 100 kHz. Task 2+3 uses LEDC PWM at 20 kHz and runs I²C at 400 kHz. At each hand-over, `order` frees the PWM pins, sets the I²C speed, and switches the ToFs to the mode the next task expects. LL and RR stay on standby outside task 2+3.

---

## Tuning for a new arena or surface

These depend on the floor, battery level, or sensor mounting. Check them first:

- `creepMs`: how far to walk before turning at a cross. You can change it on the start screen.
- `ENTRY_TURN_MS` and `TURN90_MS`: the time for a 90° turn on the spot.
- `STRAIGHT_TRIM`: makes the robot walk straight on open floor.
- `RIGHT_TARGET_MM`: replace the calculated 100.75 with the RIGHT reading when the robot is centred in the corridor.
- `LL_OFFSET_MM`: the LL − RR difference when the robot is centred.
- `ballStopCm` / `grabCm`: ball approach distances.
- `t4StopCm`, `t4ArmDrop`, `t4FinalCreepMs`: the colour box and the last corner.
- Servo angles, if the gripper is adjusted.

---

## Known issues

- The colour code only recognises blue as a "dim red". There is no separate blue check yet.
- `RIGHT_TARGET_MM` still uses the calculated value. VL53L0X sensors often read 10–30 mm high, so a measured value may centre the robot better.
- Task 2+3 reads VL53L0X sensors only. If FRONT, LEFT or RIGHT is a VL53L1X, task 1 still works, but task 2+3 stops with *"ToF SETUP FAILED"*.
- The robot can't start a new run without a reset.

---

## Team

- Nesith Hettiarachchi
- Thisara Hettige
- Minindu Pitiduwa
- Dulshi Ranaweera
# mlib: 19109M's library

**LemLib drives. mlib decides.** LemLib knows where the robot is and moves it. mlib answers the questions LemLib
doesn't: is the robot close enough to move on, can we trust this sensor, is there still time, what is in the robot?

It has no PROS or LemLib code inside, only math and logic. That is on purpose: every part can be tested on a
computer before it ever runs on the robot (`sh tests/run.sh`).

Units: inches, degrees, seconds (or ms where the name says so). Heading 0 = away from the driver, clockwise, like LemLib.

## The parts

### `motion.hpp`: when is a move done?
- **`DriveExit`**: LemLib waits for the robot to settle, which costs time after every move. This ends a drive once the
  robot is close **and** slow. Close alone isn't enough: a fast robot would slide past. If it's pushing against
  something within 3 in of the target, it's done too.
- **`TurnExit`**: the same for turns.
- Used in: `rollTo` and `turnedTo` in `src/autos.cpp`.

### `path.hpp`: drive exactly the planned curve
- **`planLeg`**: makes the curve from where the robot **really** is to the next stop, so a small error doesn't add up.
- **`PathFollower`**: gives each side its power 100 times a second: full power, then brake in time, and steer back onto
  the curve. It also slows down for tight curves: all omni wheels slide sideways when they're taken fast
  (`grip`: measure it on the robot). LemLib picks its own curves, which is fine in the open, but the 188 run passes goals by half an inch.
- Used in: `driveLeg` in `src/autos.cpp`. `tests/skills_sim.cpp` drives the whole run with it on 200 slightly
  different robots. **Tune with T3 numbers only for LemLib moves; this one has its own (`DriveLimits`).**

### `geometry.hpp`: where are we really?
- **`fromTouching`**: the robot just scored on a goal, and we know where the goal is, so we know where the robot is.
  That removes odometry drift in the middle of an auto.
- **`wallFix`**: the same idea from a distance sensor and a wall, only when it points nearly square at the wall.
- **`missBy`**: how far the held piece is from the goal's middle. Too far = turn a little before letting go.
- **`gapToBar`**: how far the front is from a toggle, only if it points at the toggle.
- Used in: `pointReset` and `wallResetBlend` in `src/robot.cpp`, `aimError` in `src/autos.cpp`, `toggleWall` in `toggle.hpp`.

### `sensors.hpp`: can we trust it?
- **`backedUp`**: two IMUs are averaged. If one is unplugged, the other takes over.
- **`Steady`**: something has to be seen for a set time without a break, so one bad reading can't trigger it.
- Used in: `DualImu` in `src/robot.cpp`, the toggles in `src/autos.cpp`.

### `timing.hpp`: is there time?
- **`fits`**: only try a missed grab again if the rest of the auto still fits in the 15 seconds.
- **`longestWait`**: how long to wait at a toggle at most: the spare time, shared between the toggles that are left.
- Used in: `runFast` in `src/autos.cpp`.

### `stackreader.hpp`: what's in the robot?
- **`StackReader`**: turns the colors going past the intake optical into the stack, for the brain and the controller.
- Used in: `stackTask` in `src/robot.cpp`.

### `colorsort.hpp`: which way up?
- **`ColorSort`**: hold one button and it flips a pin or cup until the end you want goes in first, then stops it when it's in.
  FEED -> READ (5 equal readings) -> FLIP (wrong end: motor backward) or TAKE_IN (right end) -> HOLD. STUCK if it doesn't work.
- A flip ends when the RIGHT color shows, not when the optical goes blank: it's blank in the middle of every flip.
- While the motor is still turning round, readings don't count: that is the piece rolling on, not the flip.
- **`readEnd`**: what the optical sees: yellow, red, blue, the clear or the solid half of a cup, unclear, or nothing.
- A flip can't be done before `PIN_FLIP_MIN_MS` / `CUP_FLIP_MIN_MS`; a color seen earlier doesn't count.
- **`SortNumbers`**: every time, speed and color. The robot's are in `include/config.hpp` (`SORT`).
- Used in: `src/colorsort.cpp`, which reads the sensors and turns the motor.

### `arm.hpp`: how high and how far the claw is

- **`ArmShape`**: height and reach of the claw for every 4-bar angle, and the lift height that keeps it level.
- **`GoalHeights`**, **`poseFor`**: where the claw has to be for the next piece on a goal, and which 4-bar stop and lift height get it there.

### `mechanism.hpp`: move it without breaking or dropping anything
- **`softEnds`**: the lift slows down for the last inches. **`ramp`**: gentle driving while the lift is up.
- **`BarRules`**: what the 4-bar may not do at the same time as something else.
- **`ArmPlan`**: the right order for the 4-bar: the claw stands up or lies down only at the low stop, turners flat, then up without stopping.
- **`FourBar`**: goes to an angle and stops pushing there; backs off if it's stuck.
- **`MotorClaw`**: in until the sensor sees the piece, out to let go, and it notices a drop.
- **`IntakeWatch`**: a piece that went in and never arrived, or a jam.
- Used in: `src/robot.cpp`; the controller buzzes differently for each problem.

### `toggle.hpp`: turn it or pull it?
- **`toggleWall`**: which of the 4 walls' toggles the front is at. The position may be some inches off: it only has to pick the right wall.
- **`toggleMove`**: the team's table. The wall and the upper face's color say turn, pull or leave it.
- **`ToggleJob`**: reads it, moves ONE face (turn: turners until the opticals see our color, then back off; pull: puller down, back up once, fold it), reads again. Never moves twice without a new reading. Does nothing if the two opticals disagree.
- **`ToggleWatch`**: starts it by itself in driver control when the robot stands at a toggle that needs a move.
- Used in: `src/robot.cpp` (driver control and autos), the screens.

### `recorder.hpp`: what really happened?
- **`Recorder`**: the black box. 50 times a second it notes where the robot is, and when each step arrived and finished.
- Used in: `src/blackbox.cpp`, which sends every auto to the laptop (`python3 tools/wireless.py`, over Bluetooth),
  and saves it to the SD card if there is one.
- Open the file in `tools/replay.html`: the path, where time was lost, and how steady several runs are.

### `identify.hpp`: what can this robot really do?
- **`DriveFit`**: finds top speed, strength and delay from driving hard back and forth. It adds up instead of dividing
  small steps, so sensor noise hardly matters.
- **`GripFit`**: finds how hard a curve can be before the wheels slide, from a circle that gets faster and faster.
- Used in: `measureTest` (T4) in `src/autos.cpp`. The numbers go into `include/measured.hpp`, and then the robot, the
  simulator and the planner all use the same robot.

### `nudge.hpp`: it missed by a bit, fix it
- **`nudged`**: a fix said the way you see it: deeper, to the right, turned. At most 3 in and 10 degrees.
- **`findNudge`**: a fix for L3 also counts for B3, turned over.
- Used in: `runPlanned` in `src/autos.cpp`. The fixes are in `include/nudges.hpp`; the replay page can write them.

## The loop: measure, plan, simulate, drive, fix
1. **Measure** once: run T4, copy its numbers into `include/measured.hpp`, `python3 tools/auto.py tune all`.
2. **Plan**: `python3 tools/auto.py new L7 "Corner first" "preload goal2, corner goal2, center goal2"`. It finds the path,
   tunes it, turns it over for the other side (B7), and puts both in the picker.
3. **Simulate**: it drives 200 slightly different robots (battery, one strong side, grip, start spot). At least 190 have to be clean.
4. **Drive** it 3 times. The page (`python3 tools/wireless.py`) shows every run on top of each other.
5. **Fix**: all three miss the same way? "Fix a miss" on the page, then "Upload my fixes". They miss differently? Something is loose.

## Adding a part
1. Write down the question it answers in one sentence.
2. Put it in the file that fits. No `pros::` and no `lemlib::` in here: pass numbers in, get an answer out.
3. Add tests to `tests/mlib_test.cpp`: normal, on the edge, and something going wrong (a sensor unplugged).
4. `sh tests/run.sh`, then `make`, then try it on the robot and write the result in the notebook.

#pragma once

// Every port, measurement and tuning number for the rebuild, in one place.
//
// "PLANNED" = the design target we picked. Build to it, then measure the real robot and fix
// the number if it came out different.
// "MEASURE" = can only be read off the built robot. Fill it in; don't guess.

#include <cstdint>
#include "lemlib/chassis/trackingWheel.hpp"

namespace cfg {

// ============================================================================
// Ports (all 21 used: 9 motors, 88 W + radio + 11 sensors)
// Change these to match how the robot is wired. A minus sign reverses a motor or sensor.
// ============================================================================

// Drive: 4 x 11 W, 450 rpm, 3.25" omnis
constexpr std::int8_t LEFT_FRONT = -1;
constexpr std::int8_t LEFT_BACK = -2;
constexpr std::int8_t RIGHT_FRONT = 3;
constexpr std::int8_t RIGHT_BACK = 4;

// Lift ("cascade" in the code): 2 x 11 W, green carts, geared 2:1 for speed. Intake: 11 W, blue cart; it also turns the sorter
// and both toggle turners, so the turners spin whenever the intake runs.
constexpr std::int8_t CASCADE_A = 5;
constexpr std::int8_t CASCADE_B = -6;
constexpr std::int8_t INTAKE_MOTOR = 7;
constexpr std::int8_t CLAW_MOTOR = 8;       // 5.5 W, + = in (rollers pull, narrow), - = open wide. Port 8: the old 3rd lift motor's
constexpr std::int8_t FOUR_BAR_MOTOR = 20;  // 5.5 W on the lift, geared 4:1

constexpr std::uint8_t OPTICAL_LEFT = 9;   // toggle optical next to the LEFT toggle turner (looking from behind toward the intake)

// Sensors
constexpr std::uint8_t IMU_A = 10;
constexpr std::uint8_t IMU_B = 11;
constexpr std::int8_t TRACK_VERTICAL = 12;   // rotation sensor, wheel rolls forward/back
constexpr std::int8_t TRACK_HORIZONTAL = 13; // rotation sensor, wheel rolls left/right
constexpr std::uint8_t DIST_LEFT = 14;       // wall distance sensors
constexpr std::uint8_t DIST_RIGHT = 15;
constexpr std::uint8_t INTAKE_OPTICAL = 16; // optical on the LEFT funnel: the color sort, and whether a piece is there
constexpr std::uint8_t CLAW_DIST = 17;
constexpr std::uint8_t OPTICAL_RIGHT = 18; // toggle optical next to the RIGHT toggle turner
constexpr std::int8_t CASCADE_ROT = 19;
// port 21: radio

// 3-wire ports on the brain
constexpr char WEDGE_PISTON = 'A';        // front wedge: 2 pistons, 1 solenoid
constexpr char ARM_FLIP_PISTON = 'B';     // tilts the claw: in = it reaches down, out = the piece stands up
constexpr char INTAKE_RAISE_PISTON = 'C'; // lifts the intake; the color sort also pops it up while flipping a cup
// E and F are free. The toggle puller has no piston: the lift's height puts it out and folds it
constexpr char CASCADE_BOTTOM_SWITCH = 'G'; // limit switch pressed when the cascade is all the way down: re-zeroes the height
constexpr char MATCHLOAD_SWITCH = 'H'; // limit switch on the matchload aligner: pressed when it touches the loader
constexpr char SEAT_SWITCH = 'D'; // color sort: limit switch a lone pin presses when it is all the way in (a cup folds it flat)

// ============================================================================
// Drive + odometry
// ============================================================================

// 4 x 3.25" omnis (2 per side), all omni, 450 rpm: about 77 in/s top speed
constexpr float TRACK_WIDTH = 11;      // PLANNED: 13" overall (26 holes), wheels outside a single rail: middle of left wheels to middle of right wheels, in
constexpr float DRIVE_RPM = 450;
constexpr float HORIZONTAL_DRIFT = 2;  // LemLib: 2 for an all-omni drive

constexpr float TRACK_WHEEL_DIAMETER = lemlib::Omniwheel::NEW_2; // 2" omnis (2.125 real size), spring-loaded down
// Offsets from the robot's turning center, inches.
// Vertical wheel: + = right of center. Horizontal wheel: + = in front of center.
// Both wheels go as close to the turning center as they fit (less error when turning).
constexpr float VERTICAL_OFFSET = 0.28;  // from the CAD: 0.28" right of center (and 1.86" behind it, which doesn't matter for the math)
constexpr float HORIZONTAL_OFFSET = 1.84; // from the CAD: 1.84" in front of center (and 1.12" left of it)

// If one IMU always reads a little more or less than the other over 10 turns, fix it here
// (1.0 = no change). Measure: spin 10 full turns by hand, scale = 3600 / reading.
constexpr double IMU_A_SCALE = 1.0;
constexpr double IMU_B_SCALE = 1.0;

// ============================================================================
// Wall distance sensors (for position resets)
// Where each sensor sits, from the turning center: x = + right, y = + forward, inches.
// ============================================================================

// Side sensors level with the turning center, back sensor on the center line.
constexpr float DIST_LEFT_X = -7.5, DIST_LEFT_Y = 0;   // PLANNED
constexpr float DIST_RIGHT_X = 7.5, DIST_RIGHT_Y = 0;  // PLANNED
constexpr float WALL_RESET_MAX_ANGLE = 8; // only reset if the sensor points within this many degrees of square to the wall
constexpr float WALL_RESET_MAX_JUMP = 8;  // ignore a reading that moves the robot more than this (it saw a goal, not the wall)
constexpr int WALL_RESET_MAX_MM = 2000;   // past this the sensor isn't reliable
// Position resets during autos (all PLANNED: tune on the robot)
constexpr float POINT_RESET_MAX_JUMP = 3.0;  // goal / stack resets: ignore one that moves the robot more than this, in
constexpr int LIVE_RESET_MS = 40;            // live wall resets while driving: how often
constexpr float LIVE_RESET_BLEND = 0.2;      // live wall resets: move this fraction of the way each time (no jumps)
constexpr float LIVE_RESET_MAX_JUMP = 2.0;   // live wall resets: ignore a reading further off than this, in

// ============================================================================
// Lift: about 49.5" at the top, up in about 0.5 s. Still being designed
// ============================================================================

constexpr double CASCADE_TRAVEL = 0;         // MEASURE: how far the claw rises from all the way down to all the way up, in (keep the whole robot under 50")
constexpr double LIFT_SLOW_IN = 3.5;         // slow down for this last part, at the top and at the bottom
constexpr int LIFT_SLOW_POWER = 45;          // PLANNED: power there (0-127)
constexpr int LIFT_NOT_MEASURED_POWER = 50;  // until the lift is measured it can't know where the ends are: never faster than this
constexpr double LIFT_UP_IN = 10;            // PLANNED: higher than this = drive gently
constexpr int LIFT_UP_DRIVE_STEP = 3;        // PLANNED: then the drive power changes at most this much every 10 ms (3 = 0.4 s to full)
constexpr double CASCADE_IN_PER_DEG = 0;     // MEASURE: inches the claw rises per cascade rotation-sensor degree
                                             // (raise to the top, CASCADE_TRAVEL / degrees shown on the screen)
constexpr double CLAW_HEIGHT_DOWN = 0;       // MEASURE: floor to the bottom of the closed claw, cascade all the way down, in
constexpr double CASCADE_KP = 25;            // power per inch of error
constexpr int CASCADE_MIN_POWER = 20;        // enough to move it at all
constexpr double CASCADE_TOLERANCE = 0.3;    // inches: close enough, hold
constexpr int CASCADE_HOLD_POWER = 8;        // gentle push up while holding (gravity)
// Score by feel: while lowering, the string holds the cascade's weight, so the cascade motors draw
// current. When the stack lands on the goal the string goes slack and the current drops (the spool
// keeps turning, so the rotation sensor can't tell). Then: open the claw, cascade to the bottom.
constexpr int LANDED_CURRENT_MA = 0;         // MEASURE: lower a stack in the air and read "cascade mA" on the check
                                             // screen, then rest it on a goal and read it again; put a number in between
constexpr int LANDED_MS = 80;                // below that for this long = landed
constexpr double LANDED_MIN_IN = 2;          // ignore it this close to the bottom (that's the hardstop, not a goal)
constexpr char SLACK_SWITCH = 0;             // optional: 3-wire port of a limit switch the tight string holds (none free now)
                                             // pressed; it opens when the string goes slack. 0 = none
// ============================================================================
// 4-bar on the lift (its times and powers: mlib/mechanism.hpp, FourBar)
// ============================================================================

constexpr double FOUR_BAR_RATIO = 4;         // motor turns for one turn of the bar
constexpr double FOUR_BAR_DEG = 141;         // from one hard stop to the other. Starts the program at 0
constexpr double FOUR_BAR_STOP_GAP = 2;      // PLANNED: aims this many degrees short of the hard stops
constexpr int FOUR_BAR_MA = 1500;            // current limit

// ============================================================================
// Claw
// ============================================================================

constexpr int CLAW_MS = 400;                 // PLANNED: longest wait for it to close / open (its times: mlib/mechanism.hpp, MotorClaw)
constexpr int CLAW_PIN_MM = 0;               // MEASURE: claw distance sensor reading with a pin in the claw (+ a few mm)

// Match loading. Main way: dropped into the claw from the back, then close and lift.
constexpr int LOAD_SETTLE_MS = 100;          // after the sensor sees the load: time for it to drop all the way in
constexpr int LOAD_TIMEOUT_MS = 3000;        // give up waiting for a load after this
constexpr double LOAD_LIFT = 2;              // inches to lift right after closing (clears the loader)

// Driver matchloading: the claw closes by itself when the aligner switch is pressed AND the claw sensor sees
// the load, both for LOAD_SETTLE_MS (needs CLAW_PIN_MM). Only with the claw this low:
constexpr double AUTO_CLOSE_BELOW_IN = 1;    // PLANNED: inches above all the way down

// Skills routes (S1: 128, S2: 138). Planned calm: about 74% speed, a pause to settle before each release.
constexpr int SKILLS_SPEED = 95;              // PLANNED: drive speed for the calm skills routes (0-127)
constexpr double SCORE_CLEAR_IN = 1.0;        // PLANNED: lift the held piece this far above the stack before backing on
constexpr double HELD_PIECE_BELOW_CLAW_IN = 0; // MEASURE: how far the bottom of a held piece hangs below the bottom of the claw, in
constexpr double WALL_STACK_GRAB_IN = 0;      // MEASURE: claw height (bottom of the claw above the floor) that grabs the top cup + pin of a wall stack, in
// The planned runs (S183, S188): tuned in tests/skills_sim.cpp, so change these only together with that test
constexpr int SKILLS_INTAKE_MS = 200;         // PLANNED: at a stack, how long until the intake has a hold of it
constexpr int SKILLS_PIN_MS = 300;            // PLANNED: the same for a loose cluster pin (S183)
constexpr int SKILLS_FINISH_INTAKE_MS = 130;  // PLANNED: then it drives off, and this long after that the stack is in the claw (sooner if the claw sees it)
constexpr int SKILLS_LOAD_MS = 400;           // PLANNED: how long to wait for a load while CLAW_PIN_MM isn't measured
constexpr int SKILLS_LOAD_MAX_MS = 1500;      // PLANNED: with the sensor: give up on a load after this
constexpr int SKILLS_TOGGLE_MAX_MS = 2000;    // PLANNED: longest time for one toggle (read, turn, back off, read again)
constexpr float SKILLS_END_S = 59.5;          // don't start another stack if it can't be on the goal (and parked) before this
constexpr float ROBOT_HALF_WIDTH = 6.5, ROBOT_HALF_LENGTH = 7.25; // PLANNED: 26 x 29 holes
// The routes were planned with the OLD robot (size, claw at the back, claw reach, start with a zip tie). They refuse to run
// until the final CAD numbers are in and they are planned again. Then: true
constexpr bool ROUTES_FIT_ROBOT = false;
constexpr int AWP_SPEED = 127;                // PLANNED: drive speed for the 15 s autos (0-127)
// Drive settings (PID). Starting numbers: run T3 on the real robot and put its report's numbers here
constexpr float LATERAL_KP = 10, LATERAL_KD = 30; // driving
constexpr float ANGULAR_KP = 2, ANGULAR_KD = 10;  // turning
constexpr float TUNE_PAST_IN = 0.5, TUNE_PAST_DEG = 2; // T3 only accepts settings that go past the target less than this

// Not missing: second try at a grab (needs CLAW_PIN_MM), and the aim check before letting go
constexpr float RETRY_OUT_IN = 3.5;           // PLANNED: pull forward this far, then back in
constexpr float RETRY_DEEPER_IN = 0.4;        // PLANNED: and this much deeper than the first time
constexpr float RETRY_S = 1.1;                // PLANNED: how long a second try takes
constexpr float AUTO_LATEST_S = 14.7;         // second tries and waiting at a toggle only go on if everything still fits before this
constexpr float AIM_OK_IN = 1.0;              // PLANNED: closer to the goal's middle than this = just score

// How close (in) counts as "there" for the fast runner: it moves on right away instead of settling
constexpr float FAST_PASS_IN = 1.0;           // PLANNED: waypoints and backing off
constexpr float FAST_TOUCH_IN = 0.7;          // PLANNED: goals and stacks
constexpr float FAST_TURN_DEG = 4;            // PLANNED: turns before a short move
constexpr float FAST_TURN_ROLL_DEG = 8;       // PLANNED: turns before a long drive (it straightens itself out on the way)
constexpr float FAST_LONG_IN = 10;            // that's a long drive
constexpr float FAST_END_SPEED = 15;          // PLANNED, in/s: goals, stacks and the toggle only count as reached once it's this slow
constexpr float FAST_TURN_END_SPEED = 90;     // PLANNED, deg/s: same for turns before a short move
constexpr float FAST_TURN_ROLL_SPEED = 200;   // PLANNED, deg/s: same for turns before a long drive
constexpr float FAST_CLOSE_IN = 2;            // PLANNED: start closing the claw this far before the stack (until CLAW_PIN_MM is measured)
constexpr int FAST_GRAB_MS = 120;             // PLANNED: from when the claw starts closing (while rolling in) to when it holds the stack
constexpr float FAST_CLEAR_OK_IN = 0.6;        // of SCORE_CLEAR_IN: this much below the full height still clears, so it can start lowering
constexpr int FAST_DROP_MS = 200;             // PLANNED: lower for at most this long, then open the claw even if no landing was felt
constexpr int FAST_RELEASE_MS = 30;           // PLANNED: after the claw starts opening, before driving off
constexpr int SCORE_SETTLE_MS = 150;          // PLANNED: pause on the goal before lowering, so the stack stops swinging

// ============================================================================
// Toggle optical: which color the toggle shows. Starting values: check them on a real toggle
// (the check screen shows the hue) and fix if needed.
// ============================================================================

constexpr double RED_HUE_MAX = 30;           // red: hue below this ...
constexpr double RED_HUE_MIN = 330;          // ... or above this
constexpr double BLUE_HUE_MIN = 190, BLUE_HUE_MAX = 250;
constexpr int TOGGLE_MIN_PROXIMITY = 100;    // 0-255: closer than this counts as "sees a toggle"

// ============================================================================
// Intake optical: what color of piece is in front of it. Starting values: hold a red, blue and yellow pin and a
// cup in the intake, read h / s / p on the check screen, and fix these if needed. Red and blue use the hues above.
// ============================================================================

constexpr int PIECE_MIN_PROXIMITY = 120;     // 0-255: closer than this counts as a piece
constexpr bool FIRST_IN_IS_TOP = true;      // the pin goes into the intake first, and it's the top of the stack
constexpr double YELLOW_HUE_MIN = 40, YELLOW_HUE_MAX = 90;
constexpr double CUP_SATURATION_MAX = 0.25;  // 0-1: less colorful than this = the gray half of a cup

// ============================================================================
// Toggles (which move: mlib/toggle.hpp). The turners have no motor of their own: running the intake turns them.
// ============================================================================

constexpr double TOGGLE_FACE_DEG = 0;        // MEASURE: how far the intake motor turns to bring the next face up. Until then it never turns a toggle
constexpr double PULLER_LIFT_IN = 0;         // MEASURE: lift height where the puller holds the toggle (about 1.5 to 3). Until then it never pulls
constexpr double PULL_BACK_IN = 0;           // MEASURE: how far to back up to pull ONE face
constexpr double PULLER_FOLD_IN = 0;         // PLANNED: lift height where the puller is folded again (0 = all the way down)
constexpr int TOGGLE_INTAKE_POWER = 127;     // -127..127: make it negative if the toggle needs the intake run backwards
constexpr float TOGGLE_HALF_BAR_IN = 13;     // the toggle bar reaches this far to each side of the middle of its wall
constexpr float TOGGLE_REACH_IN = 3.5;       // PLANNED: how close the robot's front must be to the wall to count as "at the toggle"
constexpr float TOGGLE_SPARE_IN = 6;         // PLANNED: ... and how far off the tracked position may be
constexpr float TOGGLE_MIN_WAIT_S = 0.3;     // PLANNED: auto: give it at least this long, even when running late

// ============================================================================
// Pre-auto check
// ============================================================================

constexpr int BATTERY_MIN_PERCENT = 80;
constexpr double IMU_MAX_DISAGREE = 2;       // degrees between the two IMUs before the check turns red

} // namespace cfg

#pragma once

// Every port, measurement and tuning number for the rebuild, in one place.
//
// "PLANNED" = the design target we picked. Build to it, then measure the real robot and fix
// the number if it came out different.
// "MEASURE" = can only be read off the built robot. Fill it in; don't guess.

#include <cstdint>
#include "lemlib/chassis/trackingWheel.hpp"
#include "mlib/arm.hpp"
#include "mlib/colorsort.hpp"

namespace cfg {

// ============================================================================
// Ports (all 21 used: 9 motors, 88 W + radio + 11 sensors)
// Change these to match how the robot is wired. A minus sign reverses a motor or sensor.
// ============================================================================

// Drive: 4 x 11 W, blue carts, 450 rpm at the wheels, 2.75" omnis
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
constexpr std::int8_t FOUR_BAR_MOTOR = 20;  // 5.5 W on the lift, geared 3:1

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
constexpr char WEDGE_PISTON = 'A';        // front wedge: 1 piston, 1 solenoid
constexpr char ARM_FLIP_PISTON = 'B';     // tilts the claw: in = it reaches down, out = the piece stands up
constexpr char INTAKE_RAISE_PISTON = 'C'; // lifts the intake; the color sort raises it for the last try on a cup, and when a piece is stuck
constexpr char PULLER_PISTON = 'E';       // toggle puller: air on = drops, air off = rubber bands fold it
// F is free
constexpr char CASCADE_BOTTOM_SWITCH = 'G'; // limit switch pressed when the cascade is all the way down: re-zeroes the height
constexpr char MATCHLOAD_SWITCH = 'H'; // limit switch on the matchload aligner: pressed when it touches the loader
constexpr char TURNER_SWITCH = 'D'; // pressed = the toggle turners stand flat (needed before the 4-bar goes past 50 deg)

// ============================================================================
// Drive + odometry
// ============================================================================

// 4 x 2.75" omnis (2 per side), all omni, 450 rpm: about 65 in/s top speed
constexpr float TRACK_WIDTH = 10.24;   // from the CAD (Dec 31): middle of left wheels to middle of right wheels, in
constexpr float DRIVE_WHEEL = lemlib::Omniwheel::NEW_275;
constexpr float DRIVE_RPM = 450;
constexpr float HORIZONTAL_DRIFT = 2;  // LemLib: 2 for an all-omni drive

constexpr float TRACK_WHEEL_DIAMETER = lemlib::Omniwheel::NEW_2; // 2" omnis (2.125 real size), spring-loaded down
// Offsets from the robot's turning center, inches.
// Vertical wheel: + = right of center. Horizontal wheel: + = in front of center.
// Both wheels go as close to the turning center as they fit (less error when turning).
constexpr float VERTICAL_OFFSET = 0.27;  // from the CAD: 0.27" right of center (and 1.86" behind it, which doesn't matter for the math)
constexpr float HORIZONTAL_OFFSET = 1.84; // from the CAD: 1.84" in front of center (and 1.12" left of it)

// If one IMU always reads a little more or less than the other over 10 turns, fix it here
// (1.0 = no change). Measure: spin 10 full turns by hand, scale = 3600 / reading.
constexpr double IMU_A_SCALE = 1.0;
constexpr double IMU_B_SCALE = 1.0;

// ============================================================================
// Wall distance sensors (for position resets)
// Where each sensor sits, from the turning center: x = + right, y = + forward, inches.
// ============================================================================

// ON HOLD (Jan 1): the CAD had the optical and distance sensors facing the wrong way, the team checks them again.
// false = the wall sensors never change the position. Put in the new spots first, then true
constexpr bool WALL_SENSORS_OK = false;
// false = the auto toggle starts OFF in driver control (Up still turns it on, to test it). true once we know which face
// the toggle opticals really see (the code needs the UPPER one)
constexpr bool TOGGLE_SENSORS_OK = false;
constexpr float DIST_LEFT_X = -5.7, DIST_LEFT_Y = 1.8;   // ON HOLD, old CAD: the lens
constexpr float DIST_RIGHT_X = 5.7, DIST_RIGHT_Y = 1.8;
constexpr float WALL_RESET_MAX_ANGLE = 8; // only reset if the sensor points within this many degrees of square to the wall
constexpr float WALL_RESET_MAX_JUMP = 8;  // ignore a reading that moves the robot more than this (it saw a goal, not the wall)
constexpr int WALL_RESET_MAX_MM = 2000;   // past this the sensor isn't reliable
// Position resets during autos (all PLANNED: tune on the robot)
constexpr float POINT_RESET_MAX_JUMP = 3.0;  // goal / stack resets: ignore one that moves the robot more than this, in
constexpr int LIVE_RESET_MS = 40;            // live wall resets while driving: how often
constexpr float LIVE_RESET_BLEND = 0.2;      // live wall resets: move this fraction of the way each time (no jumps)
constexpr float LIVE_RESET_MAX_JUMP = 2.0;   // live wall resets: ignore a reading further off than this, in

// ============================================================================
// Lift: up in about 0.5 s. Still being designed. The WHOLE robot, 4-bar and claw at their highest: 49.5 to 49.75" (limit 50")
// ============================================================================

constexpr double CASCADE_TRAVEL = 25.6;      // from the CAD: how far the claw rises from all the way down to all the way up, in (whole robot then 49.0)
constexpr double LIFT_SLOW_IN = 3;           // slow down for this last part, at the top and at the bottom
constexpr int LIFT_DOWN_POWER = 51;          // going down at most this fast to start with (40%)
constexpr int LIFT_SLOW_POWER = 45;          // PLANNED: power there (0-127)
constexpr int LIFT_NOT_MEASURED_POWER = 50;  // until the lift is measured it can't know where the ends are: never faster than this
constexpr double LIFT_UP_IN = CASCADE_TRAVEL / 2; // higher than this = drive gently. At the top it tips forward at 0.44 g braking, 0.50 g speeding up (battery place not final: check again)
constexpr double LIFT_UP_ACCEL = 115;        // from the CAD: then at most this much speeding up or braking, in/s^2
constexpr double DRIVE_TOP_SPEED = 65;       // in/s, 450 rpm on 2.75" wheels
constexpr int LIFT_UP_DRIVE_STEP = static_cast<int>(LIFT_UP_ACCEL * 0.01 / DRIVE_TOP_SPEED * 127); // drive power per 10 ms (rounded down)
constexpr double CASCADE_IN_PER_DEG = 0;     // MEASURE: inches the claw rises per cascade rotation-sensor degree
                                             // (raise to the top, CASCADE_TRAVEL / degrees shown on the screen). Calculated: 10.1" per turn = 0.0281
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
// 4-bar on the lift
// ============================================================================

constexpr double FOUR_BAR_RATIO = 3;         // motor turns for one turn of the bar
// From the CAD (v28k). 0 = where it starts, tucked in: only for the start and for taking a piece from the robot, never score there
constexpr double FOUR_BAR_LOW_MIN_DEG = 19.3; // low stop: field, loader, low goals. No metal stop there, the motor holds it. NEVER lower with the claw stood up
constexpr double FOUR_BAR_LOW_DEG = 19.8;    // so it aims a little above that (0.07" at the claw)
constexpr double FOUR_BAR_HIGH_DEG = 129.9;  // high stop: two screws (one turn of both = 0.10" at the claw). It pushes on them softly and sets its angle there
constexpr double FOUR_BAR_CLOSE_DEG = 0.3;   // PLANNED: this close = there (0.3 deg = 0.04" at the claw)
constexpr int FOUR_BAR_PRESS_POWER = 30;     // PLANNED: how softly it pushes on the screws
// Where the claw's middle is: height above the floor = one of these + the lift, reach = behind the turning center
inline constexpr mlib::ArmShape ARM {.LEVEL_DEG = 74.6, .BAR_IN = 8, .LEVEL_HEIGHT = 9.75, .LEVEL_REACH = 11.42};
// Claw middle to let go of a piece on an empty goal (try one of each on a real goal). A pin drops the last inch into its seat
inline constexpr mlib::GoalHeights ON_ALLIANCE {.PIN = 4.9, .CUP = 6.6}, ON_SHORT {.PIN = 7.45, .CUP = 9.15}, ON_TALL {.PIN = 10.45, .CUP = 12.1};
constexpr double SCORE_UP_IN = 2;            // after letting go: lift this much, then drive off
// Turning center to the middle of the piece
constexpr double GOAL_REACH_IN = 7.97;                       // a goal that touches the goal aligner, 4-bar low or high
constexpr double STACK_REACH_MIN_IN = 8.0, STACK_REACH_MAX_IN = 8.8; // cups and stacks on the field, 4-bar low
constexpr double PIN_REACH_MAX_IN = 8.6;                     // a lone pin on the field
constexpr double LOADER_REACH_IN = 8.8, LOADER_REACH_MAX_IN = 9.0;   // tube raised 8.6" or more. Closer hits
constexpr double WALL_REACH_IN = 10.7, WALL_BAR_MIN_DEG = 39, WALL_BAR_MAX_DEG = 50; // wall stack, lift down. NO AUTO ON THIS YET: the claw changes
constexpr double FOUR_BAR_STOP_GAP = 1;      // PLANNED: aims this many degrees short of the hard stop at 0
constexpr double FOUR_BAR_IN_DEG = 3;        // up to here it counts as "in" (24" limit with the puller down: only tucked at 0; at 7 with a piece it is 24.0)
// What must not happen at the same time (from the CAD, mlib::BarRules)
constexpr double FOUR_BAR_SPIN_FROM = 30, FOUR_BAR_SPIN_TO = 110; // between these: intake motor off (the turners spin too)
constexpr double FOUR_BAR_STOP_TO = 20;      // and past this it never stops before FOUR_BAR_SPIN_TO
// On the way through: the turners have to stand flat (switch D). Corner forward the robot is over 24" from 51 to 98 deg; flat it is 23.1" at most
constexpr int PARK_POWER = 35;               // PLANNED: intake power (0-127) while it looks for the flat spot
constexpr int PARK_MAX_MS = 1500;            // PLANNED: not flat by then: it doesn't go, and the driver is told
constexpr double STAND_FROM_DEG = 100;       // above this only with the claw stood up
constexpr int STAND_MS = 400;                // MEASURE: how long the piston takes to stand it up or lay it down (400 is a guess)
constexpr int STAND_ROLL_MS = 300;           // stood up with a piece: the claw's wheels pull it in this much longer
constexpr double HIGH_OPEN_LIFT_IN = 12;     // 4-bar high: only let go with the lift at least this high (lower: hits the loader aligner; 0 to 12" was not checked)
constexpr double STAND_LIFT_IN = 2;          // the lift has to be at least this high while the claw stands up or lies down (at 1.9 it still hits the lift stop). Stood up it can go all the way down
// The claw opens all the way (22 deg, see CLAW_OPEN_MS) only stood up with the 4-bar at 19.3 or more, up high too (checked in the
// CAD up to 129.9). Lying down: at most 3 deg with the 4-bar under this, at most 7 deg from here to 19.3
constexpr double CLAW_ROOM_DEG = 9;
constexpr int CLAW_OPEN_IN_MS = 30;          // MEASURE: opens this long for the 3 deg. A guess
constexpr int CLAW_OPEN_LYING_MS = 70;       // MEASURE: and this long for the 7 deg. A guess
constexpr int DOWN_TAP_MS = 300;             // Down let go sooner than this = a tap (4-bar), longer = held (picks autos in practice)
constexpr int FOUR_BAR_STALL_MS = 250;       // stalled this long: back off
constexpr int FOUR_BAR_MA = 1500;            // current limit

// ============================================================================
// Claw
// ============================================================================

constexpr int CLAW_MS = 400;                 // PLANNED: longest wait for it to close / open
constexpr int CLAW_CLOSE_MS = 250;           // PLANNED: closing takes at least this long
// NO HARD STOP YET: at 24 deg the gap is 0.03", at about 25 the wheel shafts hit the metal end link. So it aims for 22, by time
constexpr int CLAW_OPEN_MS = 230;            // MEASURE: opens this long for the 22 deg. A guess: start lower on the robot
constexpr int CLAW_OPEN_MA = 500;            // MEASURE: current limit while opening, so it can't push hard into the link. A guess
constexpr int CLAW_MA = 2500;                // current limit for everything else (the motor's normal one)
constexpr int CLAW_ROLL_MAX_MS = 5000;       // PLANNED: the rollers give up after this without a piece
constexpr int CLAW_DROP_MS = 100;            // it had a piece and the sensor reads empty this long = dropped
constexpr int CLAW_PIN_MM = 0;               // MEASURE: claw distance sensor reading with a pin in the claw (+ a few mm). The CAD's readings are ON HOLD: it faced the wrong way there

// Match loading. Main way: dropped into the claw from the back, then close and lift.
constexpr int LOAD_SETTLE_MS = 100;          // after the sensor sees the load: time for it to drop all the way in
constexpr int LOAD_TIMEOUT_MS = 3000;        // give up waiting for a load after this
constexpr double LOAD_LIFT = 2;              // inches to lift after a pickup
constexpr double LOAD_OUT_IN = 5;            // loader and wall stacks: drive out this far first, THEN lift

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
constexpr float ROBOT_FRONT_IN = 10.1;        // from the CAD (NOT FINAL): turning center to the front (11.7 with a turner corner forward). 17.67" long, 17.70" wide, 17.63" tall folded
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

// turn: it stops when both opticals see our color. These only stop it if they never do (2 motor turns = 1 turn of the turner; turns per toggle face: not measured)
constexpr double TOGGLE_TURN_MAX_DEG = 540;  // PLANNED: motor degrees
constexpr int TOGGLE_TURN_MAX_MS = 800;      // PLANNED
constexpr double TOGGLE_BACK_IN = 1.5;       // PLANNED: back off this far to read it again
constexpr int TOGGLE_READ_MS = 100;          // PLANNED: both opticals have to agree this long
// The puller is being redesigned: it gets its own piston on 3-wire E. Back up at 10 to 25 in/s
// pull: the puller drops, back up once, it folds, read again
constexpr double PULL_BACK_IN = 0;           // MEASURE (comes with the CAD): how far to back up to pull ONE face. Until then it never pulls
constexpr int PULLER_DROP_MS = 250;          // PLANNED: until it's down
constexpr int PULLER_FOLD_MS = 250;          // PLANNED: until it's folded
constexpr int TOGGLE_DRIVE_POWER = 35;       // PLANNED, 0-127: backing up, about 18 in/s (the old puller liked 10 to 25)
constexpr int TOGGLE_INTAKE_POWER = 127;     // -127..127: make it negative if the toggle needs the intake run backwards
constexpr float TOGGLE_HALF_BAR_IN = 13;     // the toggle bar reaches this far to each side of the middle of its wall
constexpr float TOGGLE_REACH_IN = 3.5;       // PLANNED: how close the robot's front must be to the wall to count as "at the toggle"
constexpr float TOGGLE_SPARE_IN = 6;         // PLANNED: ... and how far off the tracked position may be
constexpr float TOGGLE_MIN_WAIT_S = 0.3;     // PLANNED: auto: give it at least this long, even when running late

// ============================================================================
// Pre-auto check
// ============================================================================

constexpr int BATTERY_MIN_PERCENT = 80;
constexpr double AIR_ML = 1090;              // calculated: free air in two full tanks (100 psi) until they are at 60 psi
constexpr double AIR_ML_PER_MOVE = 18.5;     // the most one piston move uses (wedge; claw tilt and intake lift 16.5)
constexpr int AIR_WARN_MOVES = static_cast<int>(0.8 * AIR_ML / AIR_ML_PER_MOVE); // warn the driver after this many
constexpr double IMU_MAX_DISAGREE = 2;       // degrees between the two IMUs before the check turns red

// ============================================================================
// Color sort (how it works: mlib/colorsort.hpp). All starting values from the simulation of the old intake: tune them in
// this order: optical colors, then one pin and one cup each way round, slowly first.
// ============================================================================

constexpr bool SORT_PINS = true, SORT_CUPS = true;    // false = those go in the way they come
constexpr bool SORT_CUP_SOLID_TOP = true;             // solid half on top, clear half down: the pin under it still shows
inline constexpr mlib::SortNumbers SORT {
	.MIN_PROXIMITY = 80,
	.COLOR_SATURATION = 0.3f,                         // this or more = a pin, less = a cup
	.YELLOW_MIN = 35, .YELLOW_MAX = 90,               // hues
	.RED_MAX = 28, .RED_MIN = 330,
	.BLUE_MIN = 180, .BLUE_MAX = 260,
	.CLEAR_BRIGHTNESS = 0.25f,                        // a cup half this bright or more = the clear one
	.FEED_MV = 12000, .SLOW_MV = 12000, .FLIP_MV = 12000, .TAKE_IN_MV = 12000, // full power (600 rpm) all the time
	.ZERO_RPM = 40, .ZERO_MAX_MS = 150,               // it stops before it turns round
	.READ_MS = 50, .GONE_MS = 40, .IGNORE_MS = 250, .UNCLEAR_MS = 300,
	// ON HOLD with the optical's place: IGNORE_MS, the FLIP times, PIN_DEG and CUP_DEG
	.PIN_FLIP_MIN_MS = 110, .PIN_FLIP_MAX_MS = 560,   // from the CAD: how long it runs back for a flip
	.CUP_FLIP_MIN_MS = 290, .CUP_FLIP_MAX_MS = 930, .CUP_RAISE_MS = 250,
	.TAKE_IN_MAX_MS = 2000, .LOST_MS = 1000, .MAX_FLIPS = 3,
	.PIN_DEG = 300, .CUP_DEG = 700,                   // motor degrees after the piece has passed the optical
	.JAM_MA = 2200, .JAM_RPM = 40, .JAM_MS = 250, .JAM_IGNORE_MS = 250,
};

} // namespace cfg

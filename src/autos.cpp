#include "autos.hpp"

#include <cmath>
#include "robot.hpp"
#include "field.hpp"
#include "config.hpp"
#include "ui.hpp"

using namespace cfg;

// ============================================================================
// Helpers (red-side coordinates). Blue starts on the opposite side: the red field turned 180°.
// ============================================================================

std::atomic<int> selectedAuto {0};
std::atomic<bool> isRed {true};

float mx(float x) { return isRed ? x : -x; }
float my(float y) { return isRed ? y : -y; }
float mh(float heading) { return isRed ? heading : heading + 180; }


void goTo(float x, float y, int timeout, bool forwards, float maxSpeed) {
	chassis.moveToPoint(mx(x), my(y), timeout, {.forwards = forwards, .maxSpeed = maxSpeed});
}

void turnTo(float heading, int timeout) { chassis.turnToHeading(mh(heading), timeout); }

void face(float x, float y, int timeout, bool forwards) {
	chassis.turnToPoint(mx(x), my(y), timeout, {.forwards = forwards});
}

void waitMove() { chassis.waitUntilDone(); }

// ============================================================================
// The autos. Start from 0: the team adds them one at a time.
// ============================================================================

namespace {

void doNothing() {}

/** Test: drive 24" forward, then back. Shows how far odometry thinks it went. */
void driveTest() {
	chassis.setPose(0, 0, 0);
	chassis.moveToPoint(0, 24, 2000);
	waitMove();
	ui::report("after 24\" fwd: y %.2f", chassis.getPose().y);
	chassis.moveToPoint(0, 0, 2000, {.forwards = false});
	waitMove();
	ui::report("back to 0: y %.2f", chassis.getPose().y);
}

/** Test: turn 90° and back. */
void turnTest() {
	chassis.setPose(0, 0, 0);
	chassis.turnToHeading(90, 1000);
	waitMove();
	ui::report("turn to 90: %.2f", chassis.getPose().theta);
	chassis.turnToHeading(0, 1000);
	waitMove();
	ui::report("turn to 0: %.2f", chassis.getPose().theta);
}

// ============================================================================
// Skills routes, made by the path planner (docs/skills_128_route.py, _138_, _148_).
// Red-side field inches; the robot's heading at the end of each move. Each step:
//   'S' back onto a red goal and score   'T' back onto the tall goal and score
//   'W' back onto a wall stack and grab (top cup + pin)   'G' back onto a floor stack and grab
//   'I' drive forward into a stack with the intake, hand it to the claw
//   'L' back into the loader and load    'M' move and stop    'C' drive through without stopping
//   'H' stop and run the intake until the toggle has flipped
//   'K' drive through while the intake runs (flips the bottom toggle)    'P' stop: parked
// Position resets: live wall resets the whole time, a wall reset at the loader, and a reset from
// the goal / stack after every score and pickup (it's at a known spot then).
// ============================================================================

struct Step {
		float x, y, heading;
		char act;
		bool forwards;   // drive forwards (true) or backwards
		bool turnFirst;  // turn in place toward the point first (the move turns too much to curve)
		int goal;        // 'S' / 'T': 0 = Red Goal 2, 1 = Red Goal 3, 2 = tall goal, 3 = left short goal, 4 = bottom-right short goal
		int timeout;     // ms
		float tx, ty, reach; // the goal / stack it touches, and how far it is from the robot's center (+ behind, - in front)
		bool straight = false; // drive a straight line instead of a curve
};

const Step SKILLS_128[] = {
	{-54.2f, -14.5f, 324.6f, 'S', false, false, 0, 1346, -47.60f, -23.80f, 11.35f}, // Back onto Red Goal 2: PRELOAD (1st, bare)
	{-58.0f, -9.2f, 324.6f, 'M', true, false, -1, 1028, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-61.6f, 15.8f, 136.0f, 'W', false, true, -1, 1684, -69.50f, 24.00f, 11.35f}, // Back up onto the wall stack by the short goal
	{-56.5f, -16.8f, 308.3f, 'S', false, true, 0, 1954, -47.60f, -23.80f, 11.35f}, // Back onto Red Goal 2: wall stack by the short goal
	{-61.6f, -12.8f, 308.3f, 'M', true, false, -1, 1026, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-61.7f, -15.7f, 43.3f, 'W', false, false, -1, 1000, -69.50f, -24.00f, 11.35f}, // Back onto the wall stack beside Red Goal 2
	{-38.6f, -16.8f, 52.1f, 'S', true, false, 0, 1609, -47.60f, -23.80f, 11.35f}, // Back onto Red Goal 2: wall stack by Red Goal 2
	{-26.9f, -12.9f, 344.4f, 'G', true, false, -1, 1231, -23.80f, -23.80f, 11.35f}, // Curve back onto line stack 1
	{-38.1f, -30.0f, 123.1f, 'S', false, false, 0, 1515, -47.60f, -23.80f, 11.35f}, // Back onto Red Goal 2: line stack 1
	{-32.7f, -33.5f, 123.1f, 'M', true, false, -1, 1025, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-40.7f, -38.6f, 37.7f, 'G', false, false, -1, 1132, -47.60f, -47.60f, 11.35f}, // Back down onto line stack 2 (corner)
	{-44.3f, -34.7f, 163.0f, 'S', false, false, 0, 1000, -47.60f, -23.80f, 11.35f}, // Back up onto Red Goal 2: line stack 2
	{-42.4f, -40.9f, 163.0f, 'M', true, false, -1, 1026, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1608, 0.00f, 0.00f, 0.00f}, // Onto the loader: LOAD 1 (bare pin)
	{-34.6f, -51.0f, 252.7f, 'S', false, true, 1, 1618, -23.80f, -47.60f, 11.35f}, // Turn, back onto Red Goal 3: load 1 (1st, bare)
	{-40.8f, -52.9f, 252.7f, 'M', true, false, -1, 1026, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-40.5f, -52.8f, 330.0f, 'M', false, false, -1, 1000, 0.00f, 0.00f, 0.00f}, // Forward, down beside Red Goal 3
	{-29.8f, -59.7f, 329.3f, 'W', false, false, -1, 1243, -24.00f, -69.50f, 11.35f}, // Back down onto the wall stack under Red Goal 3
	{-33.6f, -53.4f, 239.4f, 'S', true, false, 1, 1057, -23.80f, -47.60f, 11.35f}, // Back up onto Red Goal 3: wall stack under it
	{-39.2f, -56.7f, 239.4f, 'M', true, false, -1, 1027, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1411, 0.00f, 0.00f, 0.00f}, // Back onto the loader: LOAD 2 (cup + pin)
	{-35.1f, -49.1f, 262.6f, 'S', false, true, 1, 1628, -23.80f, -47.60f, 11.35f}, // Turn, back onto Red Goal 3: load 2
	{-41.5f, -49.9f, 262.6f, 'M', true, false, -1, 1025, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1417, 0.00f, 0.00f, 0.00f}, // Back onto the loader: LOAD 3 (cup + pin)
	{-35.1f, -49.1f, 262.6f, 'S', false, true, 1, 1628, -23.80f, -47.60f, 11.35f}, // Turn, back onto Red Goal 3: load 3
	{-41.5f, -49.9f, 262.6f, 'M', true, false, -1, 1025, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1417, 0.00f, 0.00f, 0.00f}, // Back onto the loader: LOAD 4 (cup + pin)
	{-35.1f, -49.1f, 262.6f, 'S', false, true, 1, 1628, -23.80f, -47.60f, 11.35f}, // Turn, back onto Red Goal 3: load 4
	{-41.5f, -49.9f, 262.6f, 'M', true, false, -1, 1025, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1417, 0.00f, 0.00f, 0.00f}, // Back onto the loader: LOAD 5 (cup + pin)
	{-35.1f, -49.1f, 262.6f, 'S', false, true, 1, 1628, -23.80f, -47.60f, 11.35f}, // Turn, back onto Red Goal 3: load 5
	{-41.5f, -49.9f, 262.6f, 'M', true, false, -1, 1025, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1417, 0.00f, 0.00f, 0.00f}, // Back onto the loader: LOAD 6 (cup + pin)
	{-43.6f, -34.4f, 159.6f, 'S', false, true, 0, 1778, -47.60f, -23.80f, 11.35f}, // Turn, back up onto Red Goal 2: load 6
	{-41.3f, -40.5f, 159.6f, 'M', true, false, -1, 1028, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-21.2f, -36.8f, 117.5f, 'C', true, false, -1, 1516, 0.00f, 0.00f, 0.00f}, // Over the top of Red Goal 3
	{2.0f, -57.0f, 180.0f, 'K', true, false, -1, 1876, 0.00f, 0.00f, 0.00f}, // Intake runs while driving past: bottom toggle flips red
	{-6.0f, -14.0f, 0.0f, 'P', true, true, -1, 2330, 0.00f, 0.00f, 0.00f}, // Into the middle square: PARK
};

const Step SKILLS_138[] = {
	{-54.2f, -14.5f, 324.6f, 'S', false, false, 0, 1346, -47.60f, -23.80f, 11.35f}, // Back onto Red Goal 2: PRELOAD (1st, bare)
	{-58.0f, -9.2f, 324.6f, 'M', true, false, -1, 1028, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-61.6f, 15.8f, 136.0f, 'W', false, true, -1, 1684, -69.50f, 24.00f, 11.35f}, // Back up onto the wall stack by the short goal
	{-56.5f, -16.8f, 308.3f, 'S', false, true, 0, 1954, -47.60f, -23.80f, 11.35f}, // Back onto Red Goal 2: wall stack by the short goal
	{-61.6f, -12.8f, 308.3f, 'M', true, false, -1, 1026, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-61.7f, -15.7f, 43.3f, 'W', false, false, -1, 1000, -69.50f, -24.00f, 11.35f}, // Back onto the wall stack beside Red Goal 2
	{-38.6f, -16.8f, 52.1f, 'S', true, false, 0, 1609, -47.60f, -23.80f, 11.35f}, // Back onto Red Goal 2: wall stack by Red Goal 2
	{-26.9f, -12.9f, 344.4f, 'G', true, false, -1, 1231, -23.80f, -23.80f, 11.35f}, // Curve back onto line stack 1
	{-38.1f, -30.0f, 123.1f, 'S', false, false, 0, 1515, -47.60f, -23.80f, 11.35f}, // Back onto Red Goal 2: line stack 1
	{-32.7f, -33.5f, 123.1f, 'M', true, false, -1, 1025, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-40.7f, -38.6f, 37.7f, 'G', false, false, -1, 1132, -47.60f, -47.60f, 11.35f}, // Back down onto line stack 2 (corner)
	{-44.3f, -34.7f, 163.0f, 'S', false, false, 0, 1000, -47.60f, -23.80f, 11.35f}, // Back up onto Red Goal 2: line stack 2
	{-42.4f, -40.9f, 163.0f, 'M', true, false, -1, 1026, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1608, 0.00f, 0.00f, 0.00f}, // Onto the loader: LOAD 1 (bare pin)
	{-34.6f, -51.0f, 252.5f, 'S', false, true, 1, 1618, -23.80f, -47.60f, 11.35f}, // Turn, back onto Red Goal 3: load 1 (1st, bare)
	{-40.8f, -53.0f, 252.5f, 'M', true, false, -1, 1028, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-41.0f, -52.8f, 322.4f, 'M', true, false, -1, 1000, 0.00f, 0.00f, 0.00f}, // Forward, down beside Red Goal 3
	{-29.8f, -59.7f, 329.3f, 'W', false, false, -1, 1260, -24.00f, -69.50f, 11.35f}, // Back down onto the wall stack under Red Goal 3
	{-33.6f, -53.4f, 239.4f, 'S', true, false, 1, 1057, -23.80f, -47.60f, 11.35f}, // Back up onto Red Goal 3: wall stack under it
	{-39.2f, -56.7f, 239.4f, 'M', true, false, -1, 1027, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1411, 0.00f, 0.00f, 0.00f}, // Back onto the loader: LOAD 2 (cup + pin)
	{-35.1f, -49.1f, 262.6f, 'S', false, true, 1, 1628, -23.80f, -47.60f, 11.35f}, // Turn, back onto Red Goal 3: load 2
	{-41.5f, -49.9f, 262.6f, 'M', true, false, -1, 1025, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1417, 0.00f, 0.00f, 0.00f}, // Back onto the loader: LOAD 3 (cup + pin)
	{-35.1f, -49.1f, 262.6f, 'S', false, true, 1, 1628, -23.80f, -47.60f, 11.35f}, // Turn, back onto Red Goal 3: load 3
	{-41.5f, -49.9f, 262.6f, 'M', true, false, -1, 1025, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1417, 0.00f, 0.00f, 0.00f}, // Back onto the loader: LOAD 4 (cup + pin)
	{-35.1f, -49.1f, 262.6f, 'S', false, true, 1, 1628, -23.80f, -47.60f, 11.35f}, // Turn, back onto Red Goal 3: load 4
	{-41.5f, -49.9f, 262.6f, 'M', true, false, -1, 1025, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1417, 0.00f, 0.00f, 0.00f}, // Back onto the loader: LOAD 5 (cup + pin)
	{-35.1f, -49.1f, 262.6f, 'S', false, true, 1, 1628, -23.80f, -47.60f, 11.35f}, // Turn, back onto Red Goal 3: load 5
	{-41.5f, -49.9f, 262.6f, 'M', true, false, -1, 1025, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1417, 0.00f, 0.00f, 0.00f}, // Back onto the loader: LOAD 6 (cup + pin)
	{-47.9f, -35.1f, 181.3f, 'S', false, true, 0, 1695, -47.60f, -23.80f, 11.35f}, // Turn, back up onto Red Goal 2: load 6
	{-48.0f, -41.6f, 181.3f, 'M', true, false, -1, 1027, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1484, 0.00f, 0.00f, 0.00f}, // Back onto the loader: LOAD 7 (bare pin)
	{-2.5f, -58.1f, 90.0f, 'K', true, false, -1, 2690, 0.00f, 0.00f, 0.00f}, // Intake runs while driving past: bottom toggle flips red
	{0.9f, -12.3f, 175.6f, 'T', false, false, 2, 2407, 0.00f, 0.00f, 12.35f}, // Up onto the TALL goal: load 7 (1st, bare), ends PARKED in the middle
};

// Worlds AWP (15 s auto), the team's order, claw only: 7 halves on 3 goals with 2+ each (Goal 2: 3,
// left short: 2, bottom-right short: 2; each short goal starts with a pin). The left toggle flips while
// driving past it, the bottom one last. Never past the Autonomous Line, ends off the wall. Planned at
// full speed: all scored and toggled at about 14.5 s.
const Step AWP_WORLDS[] = {
	{-56.5f, -16.8f, 308.3f, 'S', false, false, 0, 700, -47.60f, -23.80f, 11.35f, true}, // Back onto Red Goal 2: PRELOAD
	{-59.7f, -15.6f, 271.3f, 'M', true, false, -1, 700, 0.00f, 0.00f, 0.00f, false}, // Past the left toggle: the intake flips the LEFT TOGGLE red
	{-61.2f, 16.3f, 132.8f, 'W', false, false, -1, 1393, -69.50f, 24.00f, 11.35f, false}, // Back onto the wall stack by the left short goal
	{-57.5f, 18.3f, 241.1f, 'S', false, true, 3, 700, -47.60f, 23.80f, 11.35f, true}, // Back onto the LEFT SHORT GOAL: wall stack
	{-56.7f, -32.8f, 150.5f, 'M', true, false, -1, 1931, 0.00f, 0.00f, 0.00f, false}, // Around
	{-59.8f, -29.9f, 121.4f, 'W', false, false, -1, 700, -69.50f, -24.00f, 11.35f, false}, // Back onto the wall stack beside Red Goal 2
	{-57.8f, -28.9f, 243.4f, 'S', false, true, 0, 700, -47.60f, -23.80f, 11.35f, true}, // Back onto Red Goal 2: wall stack
	{-60.0f, -30.0f, 243.4f, 'M', true, false, -1, 700, 0.00f, 0.00f, 0.00f, true}, // Ease off the goal (2.5 in)
	{-55.3f, -39.3f, 317.0f, 'G', false, true, -1, 791, -47.60f, -47.60f, 11.35f, false}, // Back onto the corner stack
	{-46.6f, -35.1f, 174.9f, 'S', false, false, 0, 771, -47.60f, -23.80f, 11.35f, false}, // Back onto Red Goal 2: corner stack
	{-46.4f, -37.6f, 174.9f, 'M', true, false, -1, 700, 0.00f, 0.00f, 0.00f, true}, // Ease off the goal (2.5 in)
	{-33.5f, -29.7f, 238.7f, 'G', false, true, -1, 922, -23.80f, -23.80f, 11.35f, true}, // Back onto the middle stack
	{15.2f, -55.0f, 229.5f, 'S', false, false, 4, 2035, 23.80f, -47.60f, 11.35f, false}, // Back onto the BOTTOM-RIGHT SHORT GOAL: middle stack
	{11.4f, -58.3f, 227.4f, 'H', true, false, -1, 700, 0.00f, 0.00f, 0.00f, true}, // Intake runs: BOTTOM TOGGLE flips red
	{12.5f, -57.3f, 227.4f, 'M', false, false, -1, 700, 0.00f, 0.00f, 0.00f, true}, // Back off the wall
};

const Step SKILLS_148[] = {
	{-54.3f, -14.6f, 323.8f, 'S', false, false, 0, 1348, -47.60f, -23.80f, 11.35f}, // Back onto Red Goal 2: PRELOAD (1st, bare)
	{-58.1f, -9.4f, 323.8f, 'M', true, false, -1, 1025, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-61.6f, 15.8f, 136.0f, 'W', false, true, -1, 1690, -69.50f, 24.00f, 11.35f}, // Back up onto the wall stack by the short goal
	{-56.5f, -16.8f, 308.3f, 'S', false, true, 0, 1954, -47.60f, -23.80f, 11.35f}, // Back onto Red Goal 2: wall stack by the short goal
	{-61.6f, -12.8f, 308.3f, 'M', true, false, -1, 1026, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-61.7f, -15.7f, 43.3f, 'W', false, false, -1, 1000, -69.50f, -24.00f, 11.35f}, // Back onto the wall stack beside Red Goal 2
	{-38.6f, -16.8f, 52.1f, 'S', true, false, 0, 1609, -47.60f, -23.80f, 11.35f}, // Back onto Red Goal 2: wall stack by Red Goal 2
	{-26.9f, -12.9f, 344.4f, 'G', true, false, -1, 1231, -23.80f, -23.80f, 11.35f}, // Curve back onto line stack 1
	{-38.1f, -30.0f, 123.1f, 'S', false, false, 0, 1515, -47.60f, -23.80f, 11.35f}, // Back onto Red Goal 2: line stack 1
	{-32.7f, -33.5f, 123.1f, 'M', true, false, -1, 1025, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-40.7f, -38.6f, 37.7f, 'G', false, false, -1, 1132, -47.60f, -47.60f, 11.35f}, // Back down onto line stack 2 (corner)
	{-44.3f, -34.7f, 163.0f, 'S', false, false, 0, 1000, -47.60f, -23.80f, 11.35f}, // Back up onto Red Goal 2: line stack 2
	{-42.4f, -40.9f, 163.0f, 'M', true, false, -1, 1026, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1608, 0.00f, 0.00f, 0.00f}, // Onto the loader: LOAD 1 (bare pin)
	{-34.6f, -51.0f, 252.5f, 'S', false, true, 1, 1618, -23.80f, -47.60f, 11.35f}, // Turn, back onto Red Goal 3: load 1 (1st, bare)
	{-40.8f, -53.0f, 252.5f, 'M', true, false, -1, 1028, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-40.7f, -53.3f, 322.4f, 'M', false, false, -1, 1000, 0.00f, 0.00f, 0.00f}, // Forward, down beside Red Goal 3
	{-29.8f, -59.7f, 329.3f, 'W', false, false, -1, 1241, -24.00f, -69.50f, 11.35f}, // Back down onto the wall stack under Red Goal 3
	{-33.6f, -53.4f, 239.4f, 'S', true, false, 1, 1057, -23.80f, -47.60f, 11.35f}, // Back up onto Red Goal 3: wall stack under it
	{-39.2f, -56.7f, 239.4f, 'M', true, false, -1, 1027, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1411, 0.00f, 0.00f, 0.00f}, // Back onto the loader: LOAD 2 (cup + pin)
	{-35.1f, -49.1f, 262.6f, 'S', false, true, 1, 1628, -23.80f, -47.60f, 11.35f}, // Turn, back onto Red Goal 3: load 2
	{-41.5f, -49.9f, 262.6f, 'M', true, false, -1, 1025, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1417, 0.00f, 0.00f, 0.00f}, // Back onto the loader: LOAD 3 (cup + pin)
	{-35.1f, -49.1f, 262.6f, 'S', false, true, 1, 1628, -23.80f, -47.60f, 11.35f}, // Turn, back onto Red Goal 3: load 3
	{-41.5f, -49.9f, 262.6f, 'M', true, false, -1, 1025, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1417, 0.00f, 0.00f, 0.00f}, // Back onto the loader: LOAD 4 (cup + pin)
	{-35.1f, -49.1f, 262.6f, 'S', false, true, 1, 1628, -23.80f, -47.60f, 11.35f}, // Turn, back onto Red Goal 3: load 4
	{-41.5f, -49.9f, 262.6f, 'M', true, false, -1, 1025, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1417, 0.00f, 0.00f, 0.00f}, // Back onto the loader: LOAD 5 (cup + pin)
	{-48.0f, -35.1f, 182.0f, 'S', false, true, 0, 1694, -47.60f, -23.80f, 11.35f}, // Turn, back up onto Red Goal 2: load 5
	{-48.2f, -41.6f, 182.0f, 'M', true, false, -1, 1027, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1481, 0.00f, 0.00f, 0.00f}, // Back onto the loader: LOAD 6 (bare pin)
	{4.5f, -55.8f, 60.0f, 'K', true, false, -1, 2938, 0.00f, 0.00f, 0.00f}, // Intake runs while driving past: bottom toggle flips red
	{12.2f, 1.8f, 81.4f, 'T', true, false, 2, 2833, 0.00f, 0.00f, 12.35f}, // Up onto the TALL goal: load 6 (1st, bare)
	{18.6f, 2.8f, 81.4f, 'M', true, false, -1, 1026, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{19.2f, 15.5f, 29.0f, 'I', true, false, -1, 1246, 23.80f, 23.80f, -9.45f}, // Forward: INTAKE the blue side's line stack 1, hand it to the claw
	{9.1f, 8.4f, 47.3f, 'T', false, false, 2, 1233, 0.00f, 0.00f, 12.35f}, // Back straight onto the TALL goal: the blue side's line stack 1
	{13.9f, 12.8f, 47.3f, 'M', true, false, -1, 1027, 0.00f, 0.00f, 0.00f}, // Pull forward off the goal
	{40.9f, 40.9f, 44.8f, 'I', true, false, -1, 2164, 47.60f, 47.60f, -9.45f}, // Forward: INTAKE the blue side's line stack 2, hand it to the claw
	{8.9f, 8.6f, 45.9f, 'T', false, false, 2, 2392, 0.00f, 0.00f, 12.35f}, // Back straight onto the TALL goal: the blue side's line stack 2, PARKED
};

/** Flips the left toggle without stopping: runs the intake only while the robot is right beside it
 * (within TOGGLE_REACH_IN), until that adds up to TOGGLE_INTAKE_MS. Runs in its own task. */
void toggleWhilePassing() {
	int left = TOGGLE_INTAKE_MS;
	std::uint32_t start = pros::millis();
	bool on = false;
	while (left > 0 && pros::millis() - start < 7000) {
		lemlib::Pose p = chassis.getPose();
		float x = mx(p.x), y = my(p.y), t = p.theta * M_PI / 180;
		float edge = ROBOT_HALF_WIDTH * std::abs(std::cos(t)) + ROBOT_HALF_LENGTH * std::abs(std::sin(t));
		bool near = field::WALL + x - edge <= TOGGLE_REACH_IN && std::abs(y) < 16;
		if (near != on) intake(near ? TOGGLE_INTAKE_POWER : 0);
		if (near) left -= 10;
		on = near;
		pros::delay(10);
	}
	intake(0);
	if (left > 0) ui::report("left toggle: only %d of %d ms beside it", TOGGLE_INTAKE_MS - left, TOGGLE_INTAKE_MS);
}

/** Drives a planned route. Lifts while driving onto each goal, settles, then scores by feel. */
void runRoute(const Step* steps, int count, int speed = SKILLS_SPEED, int settleMs = SCORE_SETTLE_MS, int intakeMs = LOAD_TIMEOUT_MS, bool togglePassing = false) {
	int onGoal[5] = {0, 0, 0, 1, 1}; // in a match the short goals start with a pin
	bool held = true;               // the claw has a piece (a missed grab skips the score after it)
	const float goalHeight[5] = {field::ALLIANCE_GOAL_HEIGHT, field::ALLIANCE_GOAL_HEIGHT, field::TALL_GOAL_HEIGHT, field::SHORT_GOAL_HEIGHT, field::SHORT_GOAL_HEIGHT};
	const char* goalName[5] = {"Goal 2", "Goal 3", "tall", "left short", "right short"};
	clearResetStats();
	liveResets(true);
	clawClose(false); // the preload starts in the claw
	if (togglePassing) pros::Task([] { toggleWhilePassing(); }, "toggle passing");
	else if (steps[0].act != 'H') pros::Task([] { toggleHit(); }, "toggle start"); // the wall toggle, right beside the start
	for (int i = 0; i < count; i++) {
		const Step& s = steps[i];
		// get the cascade, claw and intake ready while driving
		if (s.act == 'S' || s.act == 'T') {
			double top = field::stackTop(goalHeight[s.goal], onGoal[s.goal]);
			clawHeightTo(top + SCORE_CLEAR_IN + HELD_PIECE_BELOW_CLAW_IN);
		} else if (s.act == 'G') {
			clawOpen(false);
			cascadeTo(0);
		} else if (s.act == 'W') {
			clawOpen(false);
			clawHeightTo(WALL_STACK_GRAB_IN);
		} else if (s.act == 'I') {
			clawOpen(false);
			cascadeTo(0);
			intake(127);
		} else if (s.act == 'K') {
			pros::Task([] { toggleHit(); }, "toggle pass");
		}
		lemlib::Pose p = chassis.getPose();
		float dist = std::hypot(mx(s.x) - p.x, my(s.y) - p.y);
		if (dist < 0.3f) {
			if (s.act != 'H') {
				chassis.turnToHeading(mh(s.heading), 1200, {.maxSpeed = speed});
				waitMove();
			}
		} else {
			if (s.turnFirst) {
				chassis.turnToPoint(mx(s.x), my(s.y), 1200, {.forwards = s.forwards, .maxSpeed = speed});
				waitMove();
			}
			bool through = s.act == 'C' || s.act == 'K';
			if (s.straight) chassis.moveToPoint(mx(s.x), my(s.y), s.timeout, {.forwards = s.forwards, .maxSpeed = static_cast<float>(speed)});
			else chassis.moveToPose(mx(s.x), my(s.y), mh(s.heading), s.timeout,
			                   {.forwards = s.forwards, .maxSpeed = static_cast<float>(speed), .minSpeed = through ? 40.0f : 0.0f,
			                    .earlyExitRange = through ? 4.0f : 0.0f});
			waitMove();
		}
		if (s.act == 'H') toggleHit();
		// do the action, then reset the position from what it's touching
		if (s.act == 'S' || s.act == 'T') {
			if (!held) continue; // nothing in the claw: don't waste time lowering it
			cascadeWait(1500);
			pros::delay(settleMs);
			held = false;
			bool ok = scoreByFeel(2000);
			onGoal[s.goal]++;
			if (ok) pointReset(mx(s.tx), my(s.ty), s.reach);
			else ui::report("step %d: %s piece %d didn't land", i, goalName[s.goal], onGoal[s.goal]);
		} else if (s.act == 'G' || s.act == 'W') {
			clawClose();
			cascadeTo(LOAD_LIFT);
			held = CLAW_PIN_MM == 0 || clawHasPin();
			if (held) pointReset(mx(s.tx), my(s.ty), s.reach);
			else ui::report("step %d: grab missed", i);
		} else if (s.act == 'I') {
			bool got = loadFromIntake(intakeMs);
			held = got;
			if (got) pointReset(mx(s.tx), my(s.ty), s.reach);
			else ui::report("step %d: intake missed", i);
		} else if (s.act == 'L') {
			held = loadFromBack();
			if (!held) ui::report("step %d: no load came", i);
			wallReset(); // backed into the loader: square to the walls
		}
	}
	liveResets(false);
	ResetStats r = resetStats();
	ui::report("on goals: Goal 2 %d, Goal 3 %d, tall %d, shorts %d + %d", onGoal[0], onGoal[1], onGoal[2], onGoal[3], onGoal[4]);
	ui::report("resets: wall %d, goal/stack %d, live %d, biggest %.1f in", r.wall, r.point, r.live, r.biggest);
}

[[maybe_unused]] void skills128() { runRoute(SKILLS_128, sizeof(SKILLS_128) / sizeof(Step)); }
[[maybe_unused]] void skills138() { runRoute(SKILLS_138, sizeof(SKILLS_138) / sizeof(Step)); }
[[maybe_unused]] void skills148() { runRoute(SKILLS_148, sizeof(SKILLS_148) / sizeof(Step)); }
void awpWorlds() { runRoute(AWP_WORLDS, sizeof(AWP_WORLDS) / sizeof(Step), AWP_SPEED, AWP_SETTLE_MS, AWP_INTAKE_MS, true); }

} // namespace

const AutoEntry AUTOS[] = {
	{"0: Do nothing", doNothing, 0, 0, 0},
	{"T1: Drive test 24\"", driveTest, 0, 0, 0},
	{"T2: Turn test 90", turnTest, 0, 0, 0},
	// S1-S3 (skills 128 / 138 / 148) are OUT of the picker: their routes drive through Goal 2, Goal 3 and
	// the tall goal (the planner ignored the goal being scored on). Re-plan them before putting them back.
	{"A1: Worlds AWP", awpWorlds, -60.0f, -14.0f, 308.4f},
};
const int AUTO_COUNT = sizeof(AUTOS) / sizeof(AUTOS[0]);

void runSelectedAuto() {
	const AutoEntry& a = AUTOS[selectedAuto];
	chassis.setPose(mx(a.startX), my(a.startY), mh(a.startHeading));
	a.run();
}

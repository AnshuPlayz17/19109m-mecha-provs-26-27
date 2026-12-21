#include "autos.hpp"

#include <cmath>
#include "robot.hpp"
#include "field.hpp"
#include "config.hpp"
#include "ui.hpp"

using namespace cfg;

// ============================================================================
// Helpers (red-side coordinates, mirrored on blue)
// ============================================================================

std::atomic<int> selectedAuto {0};
std::atomic<bool> isRed {true};

float mx(float x) { return isRed ? x : -x; }
float mh(float heading) { return isRed ? heading : -heading; }


void goTo(float x, float y, int timeout, bool forwards, float maxSpeed) {
	chassis.moveToPoint(mx(x), y, timeout, {.forwards = forwards, .maxSpeed = maxSpeed});
}

void turnTo(float heading, int timeout) { chassis.turnToHeading(mh(heading), timeout); }

void face(float x, float y, int timeout, bool forwards) {
	chassis.turnToPoint(mx(x), y, timeout, {.forwards = forwards});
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
// Skills routes, made by the path planner (docs/skills_128_route.py, docs/skills_138_route.py).
// Red-side field inches; the robot's heading at the end of each move. Each step:
//   'S' back onto a red goal and score   'T' back onto the tall goal and score
//   'W' back onto a wall stack and grab (top cup + pin)   'G' back onto a floor stack and grab
//   'L' back into the loader and load    'M' move and stop    'C' drive through without stopping
//   'K' drive through while the intake runs (flips the bottom toggle)    'P' stop: parked
// ============================================================================

struct Step {
		float x, y, heading;
		char act;
		bool forwards;   // drive forwards (true) or backwards
		bool turnFirst;  // turn in place toward the point first (the move turns too much to curve)
		int goal;        // 'S' / 'T': 0 = Red Goal 2, 1 = Red Goal 3, 2 = tall goal
		int timeout;     // ms
};

const Step SKILLS_128[] = {
	{-54.2f, -14.5f, 324.6f, 'S', false, false, 0, 1346}, // Back onto Red Goal 2: PRELOAD (1st, bare)
	{-58.0f, -9.2f, 324.6f, 'M', true, false, -1, 1028}, // Pull forward off the goal
	{-61.6f, 15.8f, 136.0f, 'W', false, true, -1, 1684}, // Back up onto the wall stack by the short goal
	{-56.5f, -16.8f, 308.3f, 'S', false, true, 0, 1954}, // Back onto Red Goal 2: wall stack by the short goal
	{-61.6f, -12.8f, 308.3f, 'M', true, false, -1, 1026}, // Pull forward off the goal
	{-61.7f, -15.7f, 43.3f, 'W', false, false, -1, 1000}, // Back onto the wall stack beside Red Goal 2
	{-38.6f, -16.8f, 52.1f, 'S', true, false, 0, 1609}, // Back onto Red Goal 2: wall stack by Red Goal 2
	{-26.9f, -12.9f, 344.4f, 'G', true, false, -1, 1231}, // Curve back onto line stack 1
	{-38.1f, -30.0f, 123.1f, 'S', false, false, 0, 1515}, // Back onto Red Goal 2: line stack 1
	{-32.7f, -33.5f, 123.1f, 'M', true, false, -1, 1025}, // Pull forward off the goal
	{-40.7f, -38.6f, 37.7f, 'G', false, false, -1, 1132}, // Back down onto line stack 2 (corner)
	{-44.3f, -34.7f, 163.0f, 'S', false, false, 0, 1000}, // Back up onto Red Goal 2: line stack 2
	{-42.4f, -40.9f, 163.0f, 'M', true, false, -1, 1026}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1608}, // Onto the loader: LOAD 1 (bare pin)
	{-34.6f, -51.0f, 252.7f, 'S', false, true, 1, 1618}, // Turn, back onto Red Goal 3: load 1 (1st, bare)
	{-40.8f, -52.9f, 252.7f, 'M', true, false, -1, 1026}, // Pull forward off the goal
	{-40.5f, -52.8f, 330.0f, 'M', false, false, -1, 1000}, // Forward, down beside Red Goal 3
	{-29.8f, -59.7f, 329.3f, 'W', false, false, -1, 1243}, // Back down onto the wall stack under Red Goal 3
	{-33.6f, -53.4f, 239.4f, 'S', true, false, 1, 1057}, // Back up onto Red Goal 3: wall stack under it
	{-39.2f, -56.7f, 239.4f, 'M', true, false, -1, 1027}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1411}, // Back onto the loader: LOAD 2 (cup + pin)
	{-35.1f, -49.1f, 262.6f, 'S', false, true, 1, 1628}, // Turn, back onto Red Goal 3: load 2
	{-41.5f, -49.9f, 262.6f, 'M', true, false, -1, 1025}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1417}, // Back onto the loader: LOAD 3 (cup + pin)
	{-35.1f, -49.1f, 262.6f, 'S', false, true, 1, 1628}, // Turn, back onto Red Goal 3: load 3
	{-41.5f, -49.9f, 262.6f, 'M', true, false, -1, 1025}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1417}, // Back onto the loader: LOAD 4 (cup + pin)
	{-35.1f, -49.1f, 262.6f, 'S', false, true, 1, 1628}, // Turn, back onto Red Goal 3: load 4
	{-41.5f, -49.9f, 262.6f, 'M', true, false, -1, 1025}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1417}, // Back onto the loader: LOAD 5 (cup + pin)
	{-35.1f, -49.1f, 262.6f, 'S', false, true, 1, 1628}, // Turn, back onto Red Goal 3: load 5
	{-41.5f, -49.9f, 262.6f, 'M', true, false, -1, 1025}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1417}, // Back onto the loader: LOAD 6 (cup + pin)
	{-43.6f, -34.4f, 159.6f, 'S', false, true, 0, 1778}, // Turn, back up onto Red Goal 2: load 6
	{-41.3f, -40.5f, 159.6f, 'M', true, false, -1, 1028}, // Pull forward off the goal
	{-21.2f, -36.8f, 117.5f, 'C', true, false, -1, 1516}, // Over the top of Red Goal 3
	{2.0f, -57.0f, 180.0f, 'K', true, false, -1, 1876}, // Intake runs while driving past: bottom toggle flips red
	{-6.0f, -14.0f, 0.0f, 'P', true, true, -1, 2330}, // Into the middle square: PARK
};

const Step SKILLS_138[] = {
	{-54.2f, -14.5f, 324.6f, 'S', false, false, 0, 1346}, // Back onto Red Goal 2: PRELOAD (1st, bare)
	{-58.0f, -9.2f, 324.6f, 'M', true, false, -1, 1028}, // Pull forward off the goal
	{-61.6f, 15.8f, 136.0f, 'W', false, true, -1, 1684}, // Back up onto the wall stack by the short goal
	{-56.5f, -16.8f, 308.3f, 'S', false, true, 0, 1954}, // Back onto Red Goal 2: wall stack by the short goal
	{-61.6f, -12.8f, 308.3f, 'M', true, false, -1, 1026}, // Pull forward off the goal
	{-61.7f, -15.7f, 43.3f, 'W', false, false, -1, 1000}, // Back onto the wall stack beside Red Goal 2
	{-38.6f, -16.8f, 52.1f, 'S', true, false, 0, 1609}, // Back onto Red Goal 2: wall stack by Red Goal 2
	{-26.9f, -12.9f, 344.4f, 'G', true, false, -1, 1231}, // Curve back onto line stack 1
	{-38.1f, -30.0f, 123.1f, 'S', false, false, 0, 1515}, // Back onto Red Goal 2: line stack 1
	{-32.7f, -33.5f, 123.1f, 'M', true, false, -1, 1025}, // Pull forward off the goal
	{-40.7f, -38.6f, 37.7f, 'G', false, false, -1, 1132}, // Back down onto line stack 2 (corner)
	{-44.3f, -34.7f, 163.0f, 'S', false, false, 0, 1000}, // Back up onto Red Goal 2: line stack 2
	{-42.4f, -40.9f, 163.0f, 'M', true, false, -1, 1026}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1608}, // Onto the loader: LOAD 1 (bare pin)
	{-34.6f, -51.0f, 252.5f, 'S', false, true, 1, 1618}, // Turn, back onto Red Goal 3: load 1 (1st, bare)
	{-40.8f, -53.0f, 252.5f, 'M', true, false, -1, 1028}, // Pull forward off the goal
	{-41.0f, -52.8f, 322.4f, 'M', true, false, -1, 1000}, // Forward, down beside Red Goal 3
	{-29.8f, -59.7f, 329.3f, 'W', false, false, -1, 1260}, // Back down onto the wall stack under Red Goal 3
	{-33.6f, -53.4f, 239.4f, 'S', true, false, 1, 1057}, // Back up onto Red Goal 3: wall stack under it
	{-39.2f, -56.7f, 239.4f, 'M', true, false, -1, 1027}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1411}, // Back onto the loader: LOAD 2 (cup + pin)
	{-35.1f, -49.1f, 262.6f, 'S', false, true, 1, 1628}, // Turn, back onto Red Goal 3: load 2
	{-41.5f, -49.9f, 262.6f, 'M', true, false, -1, 1025}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1417}, // Back onto the loader: LOAD 3 (cup + pin)
	{-35.1f, -49.1f, 262.6f, 'S', false, true, 1, 1628}, // Turn, back onto Red Goal 3: load 3
	{-41.5f, -49.9f, 262.6f, 'M', true, false, -1, 1025}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1417}, // Back onto the loader: LOAD 4 (cup + pin)
	{-35.1f, -49.1f, 262.6f, 'S', false, true, 1, 1628}, // Turn, back onto Red Goal 3: load 4
	{-41.5f, -49.9f, 262.6f, 'M', true, false, -1, 1025}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1417}, // Back onto the loader: LOAD 5 (cup + pin)
	{-35.1f, -49.1f, 262.6f, 'S', false, true, 1, 1628}, // Turn, back onto Red Goal 3: load 5
	{-41.5f, -49.9f, 262.6f, 'M', true, false, -1, 1025}, // Pull forward off the goal
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 1417}, // Back onto the loader: LOAD 6 (cup + pin)
	{-45.0f, -34.9f, 167.0f, 'S', false, true, 0, 1740}, // Turn, back up onto Red Goal 2: load 6
	{-43.5f, -41.2f, 167.0f, 'M', true, false, -1, 1026}, // Pull forward off the goal
	{-18.7f, -37.8f, 121.8f, 'C', true, false, -1, 1676}, // Over the top of Red Goal 3
	{2.0f, -57.0f, 180.0f, 'K', true, false, -1, 1787}, // Intake runs while driving past: bottom toggle flips red
	{-5.9f, -60.2f, 191.5f, 'C', true, false, -1, 1099}, // Back along the wall, under Red Goal 3
	{-56.5f, -59.2f, 90.0f, 'L', false, true, -1, 2570}, // Back onto the loader: LOAD 7 (bare pin)
	{-9.0f, -8.5f, 226.5f, 'T', false, true, 2, 3231}, // Across, back onto the TALL goal: load 7 (1st, bare), ends PARKED in the middle
};

/** Drives a planned route. Lifts while driving onto each goal, settles, then scores by feel. */
void runRoute(const Step* steps, int count) {
	int onGoal[3] = {0, 0, 0};
	const float goalHeight[3] = {field::ALLIANCE_GOAL_HEIGHT, field::ALLIANCE_GOAL_HEIGHT, field::TALL_GOAL_HEIGHT};
	const char* goalName[3] = {"Goal 2", "Goal 3", "tall"};
	clawClose(false); // the preload starts in the claw
	pros::Task([] { toggleHit(); }, "toggle start"); // the wall toggle, right beside the start
	for (int i = 0; i < count; i++) {
		const Step& s = steps[i];
		// get the cascade and claw ready while driving
		if (s.act == 'S' || s.act == 'T') {
			double top = field::stackTop(goalHeight[s.goal], onGoal[s.goal]);
			clawHeightTo(top + SCORE_CLEAR_IN + HELD_PIECE_BELOW_CLAW_IN);
		} else if (s.act == 'G') {
			clawOpen(false);
			cascadeTo(0);
		} else if (s.act == 'W') {
			clawOpen(false);
			clawHeightTo(WALL_STACK_GRAB_IN);
		} else if (s.act == 'K') {
			pros::Task([] { toggleHit(); }, "toggle pass");
		}
		lemlib::Pose p = chassis.getPose();
		float dist = std::hypot(mx(s.x) - p.x, s.y - p.y);
		if (dist < 0.3f) {
			chassis.turnToHeading(mh(s.heading), 1200, {.maxSpeed = SKILLS_SPEED});
			waitMove();
		} else {
			if (s.turnFirst) {
				chassis.turnToPoint(mx(s.x), s.y, 1200, {.forwards = s.forwards, .maxSpeed = SKILLS_SPEED});
				waitMove();
			}
			bool through = s.act == 'C' || s.act == 'K';
			chassis.moveToPose(mx(s.x), s.y, mh(s.heading), s.timeout,
			                   {.forwards = s.forwards, .maxSpeed = SKILLS_SPEED, .minSpeed = through ? 40.0f : 0.0f,
			                    .earlyExitRange = through ? 4.0f : 0.0f});
			waitMove();
		}
		// do the action
		if (s.act == 'S' || s.act == 'T') {
			cascadeWait(1500);
			pros::delay(SCORE_SETTLE_MS);
			bool ok = scoreByFeel(2000);
			onGoal[s.goal]++;
			if (!ok) ui::report("step %d: %s piece %d didn't land", i, goalName[s.goal], onGoal[s.goal]);
		} else if (s.act == 'G' || s.act == 'W') {
			clawClose();
			cascadeTo(LOAD_LIFT);
		} else if (s.act == 'L') {
			if (!loadFromBack()) ui::report("step %d: no load came", i);
		}
	}
	ui::report("scored: Goal 2 %d, Goal 3 %d, tall %d", onGoal[0], onGoal[1], onGoal[2]);
}

void skills128() { runRoute(SKILLS_128, sizeof(SKILLS_128) / sizeof(Step)); }
void skills138() { runRoute(SKILLS_138, sizeof(SKILLS_138) / sizeof(Step)); }

} // namespace

const AutoEntry AUTOS[] = {
	{"0: Do nothing", doNothing, 0, 0, 0},
	{"T1: Drive test 24\"", driveTest, 0, 0, 0},
	{"T2: Turn test 90", turnTest, 0, 0, 0},
	{"S1: Skills 128", skills128, -60, 0, 0},
	{"S2: Skills 138", skills138, -60, 0, 0},
};
const int AUTO_COUNT = sizeof(AUTOS) / sizeof(AUTOS[0]);

void runSelectedAuto() {
	const AutoEntry& a = AUTOS[selectedAuto];
	chassis.setPose(mx(a.startX), a.startY, mh(a.startHeading));
	a.run();
}

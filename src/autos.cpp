#include "autos.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include "blackbox.hpp"
#include "robot.hpp"
#include "field.hpp"
#include "config.hpp"
#include "measured.hpp"
#include "nudges.hpp"
#include "routes/all.hpp"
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

bool tuneStop = false; // A was pressed

struct TrialResult {
		float time = 9, past = 99, off = 99; // s until it's there and slow, how far it went past, how far off it stopped
};

/** One tuning move, ended the way the fast autos end theirs. A 90 degree turn, or 24" straight; `out` = there, else back. */
TrialResult tuneTrial(bool turn, bool out) {
	if (tuneStop) return {};
	const float size = turn ? 90 : 24;
	auto at = [&] { return turn ? chassis.getPose().theta : chassis.getPose().y; };
	float goal = out ? size : 0, dir = out ? 1 : -1, within = turn ? FAST_TURN_DEG : FAST_TOUCH_IN;
	TrialResult r;
	r.past = 0;
	std::uint32_t start = pros::millis();
	if (turn) chassis.turnToHeading(goal, 1500);
	else chassis.moveToPoint(0, goal, 2000, {.forwards = out});
	float last = at(), speed = 999;
	while (chassis.isInMotion()) {
		pros::delay(10);
		if (!pros::competition::is_connected() && controller.get_digital(pros::E_CONTROLLER_DIGITAL_A)) {
			tuneStop = true;
			chassis.cancelMotion();
			return {};
		}
		float now = at();
		speed = speed > 900 ? std::abs(now - last) * 100 : 0.5f * speed + 0.5f * std::abs(now - last) * 100;
		last = now;
		r.past = std::max(r.past, dir * (now - goal));
		if (std::abs(goal - now) <= within && speed <= (turn ? FAST_TURN_END_SPEED : FAST_END_SPEED)) {
			r.time = (pros::millis() - start) / 1000.0f;
			break;
		}
	}
	chassis.cancelMotion();
	for (int ms = 0; ms < 250; ms += 10) { // let it stop: what it slides now counts too
		pros::delay(10);
		r.past = std::max(r.past, dir * (at() - goal));
	}
	r.off = std::abs(at() - goal);
	return r;
}

/** Tries drive settings on the real robot: more and more damping (kD) for each strength (kP), and keeps the
 * fastest that never goes past the target by more than a little, both ways. Then checks it 3 times. */
void tuneOne(bool turn) {
	const float okPast = turn ? TUNE_PAST_DEG : TUNE_PAST_IN, okOff = turn ? FAST_TURN_DEG : 1.0f;
	auto use = [&](float p, float d) { turn ? setTurnGains(p, d) : setDriveGains(p, d); };
	auto both = [&] { // there and back, the worse of the two
		TrialResult a = tuneTrial(turn, true), b = tuneTrial(turn, false);
		return TrialResult {(a.time + b.time) / 2, std::max(a.past, b.past), std::max(a.off, b.off)};
	};
	const float startP = turn ? ANGULAR_KP : LATERAL_KP, startD = turn ? ANGULAR_KD : LATERAL_KD;
	const float turnP[] = {2, 3, 4}, driveP[] = {8, 11, 14}, ratio[] = {3, 5, 7, 10, 14};
	float bestP = startP, bestD = startD, bestTime = 9;
	for (int k = 0; k < 3; k++) {
		float p = turn ? turnP[k] : driveP[k];
		for (float q : ratio) {
			use(p, p * q);
			TrialResult r = both();
			if (r.past > okPast || r.off > okOff || r.time > 5) continue; // needs more damping
			if (r.time < bestTime) bestTime = r.time, bestP = p, bestD = p * q;
			break; // more damping would only be slower
		}
	}
	const char* name = turn ? "turn" : "drive";
	if (tuneStop) {
		use(startP, startD);
		ui::report("%s: stopped, kept kP %.1f kD %.0f", name, startP, startD);
		return;
	}
	if (bestTime > 5) {
		use(startP, startD);
		ui::report("%s: nothing was good enough, kept kP %.1f kD %.0f", name, startP, startD);
		return;
	}
	use(bestP, bestD);
	TrialResult worst {0, 0, 0};
	for (int i = 0; i < 3; i++) {
		TrialResult r = both();
		if (tuneStop) break;
		worst = {std::max(worst.time, r.time), std::max(worst.past, r.past), std::max(worst.off, r.off)};
	}
	if (tuneStop) {
		use(startP, startD);
		ui::report("%s: stopped, kept kP %.1f kD %.0f", name, startP, startD);
		return;
	}
	ui::report("%s: kP %.1f kD %.0f, %.2f s, past %.1f, off %.1f %s", name, bestP, bestD, worst.time, worst.past, worst.off,
	           worst.past > okPast * 1.5f || worst.off > okOff ? "NOT STEADY, run again" : "steady");
}

/** T3: finds the drive settings. Needs 3 ft free in front and room to spin. In use until the robot is
 * switched off; send the report so they can go into config.hpp. Press A to stop. */
void tuneTest() {
	tuneStop = false;
	chassis.setPose(0, 0, 0);
	tuneOne(true);
	if (tuneStop) return;
	chassis.turnToHeading(0, 1000);
	chassis.waitUntilDone();
	chassis.setPose(0, 0, chassis.getPose().theta);
	tuneOne(false);
}

/** T4: the robot measures its own speed, strength, delay and grip. Needs 7 x 7 ft free, start in the middle, clean wheels, full battery.
 * Copy the numbers from the report into include/measured.hpp. Press A to stop. */
void measureTest() {
	static mlib::DriveFit left, right;
	left = right = mlib::DriveFit();
	mlib::GripFit grip;
	const float half = cfg::TRACK_WIDTH / 2;
	bool stop = false;
	lemlib::Pose last = chassis.getPose();
	float ahead = 0, side = 0, turned = 0, rolled = 0, spun = 0; // of the last 10 ms, and all of it
	std::uint32_t tick = pros::millis();
	auto move = [&](float l, float r) { // 10 ms
		chassis.tank(static_cast<int>(l * 127), static_cast<int>(r * 127), true);
		pros::Task::delay_until(&tick, 10);
		lemlib::Pose p = chassis.getPose();
		double mid = (p.theta + last.theta) / 2 * mlib::RAD;
		float dx = p.x - last.x, dy = p.y - last.y;
		ahead = static_cast<float>(dx * std::sin(mid) + dy * std::cos(mid)), side = static_cast<float>(dx * std::cos(mid) - dy * std::sin(mid)), turned = p.theta - last.theta;
		rolled += ahead, spun += turned * static_cast<float>(mlib::RAD) * half;
		last = p;
		stop = stop || (!pros::competition::is_connected() && controller.get_digital(pros::E_CONTROLLER_DIGITAL_A));
	};
	// 1: hard forwards and backwards, twice
	left.add(0, 0), right.add(0, 0);
	for (int i = 0; i < 260 && !stop; i++) {
		int at = i % 130;
		float power = at < 45 ? 1 : at < 65 ? -0.6f : at < 110 ? -1 : 0.6f;
		if (at >= 128) power = 0;
		move(power, power);
		left.add(power, rolled + spun), right.add(power, rolled - spun);
	}
	for (int i = 0; i < 60 && !stop; i++) move(0, 0);
	// 2: a circle, faster and faster, until it slides
	for (int i = 0; i < 400 && !stop && !grip.slides(); i++) {
		float power = 0.18f + 0.82f * i / 400;
		move(power, power * 0.4f);
		if (i > 40) grip.add(ahead, side, turned);
	}
	chassis.tank(0, 0, true);
	if (stop) return ui::report("stopped with A");
	auto l = left.fit(), r = right.fit();
	if (!l.ok || !r.ok) return ui::report("speed: didn't work (off by %.1f / %.1f in). Clean the wheels, try again", l.error, r.error);
	ui::report("TOP %.0f  ACCEL %.0f", (l.top + r.top) / 2, (l.accel + r.accel) / 2);
	ui::report("LAG %.3f  SLIDE %.0f%s", (l.lag + r.lag) / 2, grip.grip(), grip.slides() ? "" : " or more (it never slid)");
	ui::report("left side is %+.0f%% stronger", 100 * (l.top / r.top - 1));
	ui::report("put these in include/measured.hpp");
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
		float planned = 0; // s into the auto when this step should be done (0 = not planned)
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

// AWP for events that qualify to Worlds (15 s auto; Worlds itself may ask for more), claw only: 7 halves on
// 3 goals with 2+ each (Goal 2: 3, bottom-right short: 2, left short: 2; each short goal starts with a pin).
// Starts with its front square to the left toggle and flips it first. A zip tie low on the front left corner
// touches the wall past the toggle's end (rule SG1: touch the field perimeter, but not the toggle).
// Partner: starts in the other quadrant and gets off the wall (docs/awp-route.html). At both toggles ('H') the front is
// square to the wall, so the front opticals look straight at the toggle and can tell when it's our color.
// Comes off the bottom-right short goal between it and Goal 3, toward the middle, and ends in the open. Every
// score is a straight back-up. Never past the Autonomous Line. Run by runFast. Order search:
// docs/awp_order_search.cpp. Planned: all scored at 13.1 s.
const Step AWP_QUALIFIER[] = {
	{-63.5f, -9.0f, 270.0f, 'H', true, false, -1, 700, 0.00f, 0.00f, 0.00f, true, 0.37f}, // Already at it, intake runs: LEFT TOGGLE flips red
	{-57.4f, -11.3f, 320.3f, 'M', false, false, -1, 700, 0.00f, 0.00f, 0.00f, false, 0.92f}, // Back off the toggle, turning toward Goal 2
	{-54.6f, -14.9f, 322.0f, 'S', false, false, 0, 700, -47.60f, -23.80f, 11.35f, true, 1.47f}, // Back onto Red Goal 2: PRELOAD
	{-57.1f, -10.6f, 347.1f, 'M', true, false, -1, 700, 0.00f, 0.00f, 0.00f, false, 1.90f}, // Roll off the goal
	{-60.4f, -17.2f, 53.4f, 'W', false, false, -1, 707, -69.50f, -24.00f, 11.35f, false, 2.58f}, // Back onto the wall stack beside Goal 2
	{-57.7f, -18.6f, 297.2f, 'S', false, true, 0, 700, -47.60f, -23.80f, 11.35f, true, 3.60f}, // Back onto Red Goal 2: wall stack
	{-59.9f, -17.5f, 297.2f, 'M', true, false, -1, 700, 0.00f, 0.00f, 0.00f, true, 3.86f}, // Ease off the goal (2.5 in)
	{-54.3f, -38.4f, 324.1f, 'G', false, true, -1, 1107, -47.60f, -47.60f, 11.35f, false, 5.02f}, // Back onto the corner stack
	{-52.2f, -34.2f, 204.1f, 'S', false, true, 0, 700, -47.60f, -23.80f, 11.35f, true, 6.12f}, // Back onto Red Goal 2: corner stack
	{-54.5f, -37.3f, 235.8f, 'M', true, false, -1, 700, 0.00f, 0.00f, 0.00f, false, 6.54f}, // Roll off the goal
	{-30.6f, -60.3f, 324.2f, 'W', false, false, -1, 1427, -24.00f, -69.50f, 11.35f, false, 7.77f}, // Back onto the wall stack under Goal 3
	{12.8f, -50.4f, 255.8f, 'S', false, true, 4, 1747, 23.80f, -47.60f, 11.35f, true, 9.47f}, // Back onto the BOTTOM-RIGHT SHORT GOAL: wall stack
	{-0.8f, -63.8f, 180.0f, 'H', true, false, -1, 1034, 0.00f, 0.00f, 0.00f, false, 10.52f}, // Off the goal toward the middle, square into the toggle, intake runs: BOTTOM TOGGLE flips red
	{-18.6f, -33.9f, 152.9f, 'G', false, false, -1, 1474, -23.80f, -23.80f, 11.35f, false, 11.66f}, // Back onto the middle stack
	{-42.5f, 13.7f, 153.4f, 'S', false, false, 3, 1989, -47.60f, 23.80f, 11.35f, true, 13.14f}, // Back onto the LEFT SHORT GOAL: middle stack
	{-40.7f, 9.9f, 153.3f, 'M', true, false, -1, 700, 0.00f, 0.00f, 0.00f, true, 13.48f}, // Back off the goal toward the middle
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

/** Drives a planned route. Lifts while driving onto each goal, settles, then scores by feel. */
void runRoute(const Step* steps, int count, int speed = SKILLS_SPEED, int settleMs = SCORE_SETTLE_MS, int intakeMs = LOAD_TIMEOUT_MS) {
	int onGoal[5] = {0, 0, 0, 1, 1}; // in a match the short goals start with a pin
	bool held = true;               // the claw has a piece (a missed grab skips the score after it)
	const float goalHeight[5] = {field::ALLIANCE_GOAL_HEIGHT, field::ALLIANCE_GOAL_HEIGHT, field::TALL_GOAL_HEIGHT, field::SHORT_GOAL_HEIGHT, field::SHORT_GOAL_HEIGHT};
	const char* goalName[5] = {"Goal 2", "Goal 3", "tall", "left short", "right short"};
	clearResetStats();
	liveResets(true);
	clawClose(false); // the preload starts in the claw
	if (steps[0].act != 'H') pros::Task([] { toggleHit(); }, "toggle start"); // the wall toggle, right beside the start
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

/** How far the front of the robot is from the left (or bottom) toggle, red side; 99 if its middle isn't pointing at it. */
float toggleGap(bool leftToggle) {
	lemlib::Pose p = chassis.getPose();
	return mlib::gapToBar({mx(p.x), my(p.y), mh(p.theta)}, leftToggle ? 270 : 180, field::WALL, ROBOT_HALF_LENGTH, TOGGLE_HALF_BAR_IN);
}

std::atomic<bool> toggleDone {false}; // the opticals saw our color on the toggle
std::atomic<int> toggleRun {0}; // counts up to end the toggle task that's running

/** Whether the toggle in front shows our color: at least one optical sees it and neither sees the other alliance's. */
bool toggleShowsOurs() {
	ToggleColor theirs = isRed ? ToggleColor::BLUE : ToggleColor::RED;
	return (toggleIsOurs(Side::ONE) || toggleIsOurs(Side::TWO)) && toggleColor(Side::ONE) != theirs && toggleColor(Side::TWO) != theirs;
}

/** Flips a toggle in the background: runs the intake while the robot's front is at it (within TOGGLE_REACH_IN)
 * until the opticals see our color on it for TOGGLE_SEEN_MS. Only looks while at the toggle, so nothing else
 * in our color can end it early. */
void toggleBeside(bool leftToggle) {
	int run = ++toggleRun;
	toggleDone = false;
	pros::Task([run, leftToggle] {
		mlib::Steady seen(TOGGLE_SEEN_MS);
		while (!seen.done() && run == toggleRun) {
			bool near = toggleGap(leftToggle) <= TOGGLE_REACH_IN;
			intake(near ? TOGGLE_INTAKE_POWER : 0);
			seen.step(near && toggleShowsOurs(), 10);
			pros::delay(10);
		}
		if (run == toggleRun) {
			toggleDone = true;
			intake(0);
		}
	}, "toggle");
}

/** Waits until the robot is within `within` inches of (x, y), or it is pushing against something right
 * there, then ends the move so the next one starts at once (no settling). It also has to be slower than
 * `maxSpeed` (in/s), so it can't slide on past. `near` runs every 10 ms. */
template <typename Near> void rollTo(float x, float y, float within, float maxSpeed, Near near) {
	lemlib::Pose from = chassis.getPose();
	mlib::DriveExit exit(x, y, within, maxSpeed, from.x, from.y);
	while (chassis.isInMotion()) {
		pros::delay(10);
		lemlib::Pose p = chassis.getPose();
		bool done = exit.step(p.x, p.y);
		near(exit.distance());
		if (done) break;
	}
	chassis.cancelMotion();
}

/** Waits until a turn is nearly at `heading` and slow enough, then ends it. Before a long drive that's
 * earlier, because the drive straightens itself out. */
void turnedTo(float heading, bool beforeLongDrive = false) {
	float within = beforeLongDrive ? FAST_TURN_ROLL_DEG : FAST_TURN_DEG, maxSpeed = beforeLongDrive ? FAST_TURN_ROLL_SPEED : FAST_TURN_END_SPEED;
	mlib::TurnExit exit(heading, within, maxSpeed, chassis.getPose().theta);
	while (chassis.isInMotion()) {
		pros::delay(10);
		if (exit.step(chassis.getPose().theta)) break;
	}
	chassis.cancelMotion();
}

/** The claw missed: opens, pulls forward a little and backs in again, slightly deeper. True if it has it now. */
template <typename AnyStep> bool grabAgain(const AnyStep& s, int speed) {
	float h = mh(s.heading) * M_PI / 180, x = mx(s.x), y = my(s.y);
	clawOpen(false);
	x += RETRY_OUT_IN * std::sin(h), y += RETRY_OUT_IN * std::cos(h);
	clawHeightTo(s.act == 'W' ? WALL_STACK_GRAB_IN : CLAW_HEIGHT_DOWN);
	chassis.moveToPoint(x, y, 600, {.forwards = true, .maxSpeed = static_cast<float>(speed)});
	rollTo(x, y, FAST_TOUCH_IN, FAST_END_SPEED, [](float) {});
	x -= (RETRY_OUT_IN + RETRY_DEEPER_IN) * std::sin(h), y -= (RETRY_OUT_IN + RETRY_DEEPER_IN) * std::cos(h);
	chassis.moveToPoint(x, y, 700, {.forwards = false, .maxSpeed = static_cast<float>(speed)});
	rollTo(x, y, FAST_TOUCH_IN, FAST_END_SPEED, [](float) {});
	clawClose(true);
	return clawHasPin();
}

/** How far (in) the held piece is from the middle of the goal, going by the odometry. */
float aimError(const Step& s) {
	lemlib::Pose p = chassis.getPose();
	return mlib::missBy({p.x, p.y, p.theta}, s.reach, mx(s.tx), my(s.ty));
}

/** Fast runner for the 15 s autos: nothing settles and nothing waits unless the next move needs it. The
 * step timeouts are only a safety net for a robot that got stuck. Claw only (no 'I' or 'L' steps). */
void runFast(const Step* steps, int count, int speed) {
	std::uint32_t start = pros::millis();
	int onGoal[5] = {0, 0, 0, 1, 1}; // the short goals start with a pin
	const float goalHeight[5] = {field::ALLIANCE_GOAL_HEIGHT, field::ALLIANCE_GOAL_HEIGHT, field::TALL_GOAL_HEIGHT, field::SHORT_GOAL_HEIGHT, field::SHORT_GOAL_HEIGHT};
	bool held = true;
	float scoreHeight = 0; // the claw height the next score needs
	std::uint32_t closedAt = 0; // when the claw started closing
	float end = 0; // when the plan has everything done
	for (int i = 0; i < count; i++) if (steps[i].act == 'H' || (steps[i].act == 'S' && end < steps[i].planned)) end = steps[i].planned;
	auto seconds = [&] { return (pros::millis() - start) / 1000.0f; };
	char times[64] = ""; // when each piece went on, for the report
	int timesLen = 0;
	clearResetStats();
	liveResets(true);
	clawClose(false); // the preload
	// the intake starts on its own as soon as the front is at the next toggle
	auto nextToggle = [&](int from) {
		for (int i = from; i < count; i++) if (steps[i].act == 'H') return toggleBeside(steps[i].x < steps[i].y);
	};
	nextToggle(0);
	for (int i = 0; i < count; i++) blackbox::plan(i, steps[i].act, steps[i].x, steps[i].y, steps[i].heading, steps[i].planned);
	for (int i = 0; i < count; i++) {
		const Step& s = steps[i];
		blackbox::onStep(i);
		bool score = s.act == 'S' || s.act == 'T', grab = s.act == 'G' || s.act == 'W';
		if (score && held) { // goes up while the robot turns and drives
			scoreHeight = field::stackTop(goalHeight[s.goal], onGoal[s.goal]) + SCORE_CLEAR_IN + HELD_PIECE_BELOW_CLAW_IN;
			clawHeightTo(scoreHeight);
		}
		if (grab) {
			clawOpen(false);
			clawHeightTo(s.act == 'W' ? WALL_STACK_GRAB_IN : CLAW_HEIGHT_DOWN);
		}
		// drive
		float x = mx(s.x), y = my(s.y);
		lemlib::Pose p = chassis.getPose();
		if (std::hypot(x - p.x, y - p.y) < 0.3f) {
			chassis.turnToHeading(mh(s.heading), s.timeout, {.maxSpeed = speed});
			turnedTo(mh(s.heading));
		} else {
			if (s.turnFirst) {
				chassis.turnToPoint(x, y, 1000, {.forwards = s.forwards, .maxSpeed = speed});
				turnedTo(std::atan2(x - p.x, y - p.y) * 180 / M_PI + (s.forwards ? 0 : 180), std::hypot(x - p.x, y - p.y) > FAST_LONG_IN);
			}
			bool through = s.act == 'C';
			if (s.straight) chassis.moveToPoint(x, y, s.timeout, {.forwards = s.forwards, .maxSpeed = static_cast<float>(speed)});
			else chassis.moveToPose(x, y, mh(s.heading), s.timeout, {.forwards = s.forwards, .maxSpeed = static_cast<float>(speed), .minSpeed = through ? 40.0f : 0.0f});
			rollTo(x, y, s.act == 'H' ? 0.3f : score || grab || s.straight ? FAST_TOUCH_IN : through ? 4 : FAST_PASS_IN, score || grab || s.act == 'H' ? FAST_END_SPEED : 999, [&](float d) {
				// close as it rolls onto the stack: when the sensor sees it, or by distance until that's measured
				if (grab && !clawClosed() && (clawHasPin() || d < (CLAW_PIN_MM > 0 ? FAST_TOUCH_IN + 0.3f : FAST_CLOSE_IN))) {
					clawClose(false);
					closedAt = pros::millis();
				}
			});
		}
		blackbox::arrived(i);
		// act
		if (score && held) {
			if (aimError(s) > AIM_OK_IN) { // off to the side: point the claw at the goal before letting go
				float before = aimError(s);
				chassis.turnToPoint(mx(s.tx), my(s.ty), 300, {.forwards = false, .maxSpeed = speed});
				chassis.waitUntilDone();
				ui::report("step %d: aim %.1f in off, now %.1f", i, before, aimError(s));
			}
			// needed: lowering before it's above the stack would knock the stack over. No wait if it's already up
			for (int ms = 0; ms < 1000 && clawHeight() < scoreHeight - FAST_CLEAR_OK_IN; ms += 10) pros::delay(10);
			if (scoreFast(FAST_DROP_MS, FAST_RELEASE_MS)) pointReset(mx(s.tx), my(s.ty), s.reach);
			onGoal[s.goal]++;
			held = false;
		} else if (grab) {
			if (!clawClosed()) {
				clawClose(false);
				closedAt = pros::millis();
			}
			// needed: driving off with the claw still open leaves the stack. Closing while rolling in counts
			while (pros::millis() - closedAt < static_cast<std::uint32_t>(FAST_GRAB_MS)) pros::delay(5);
			for (int ms = 0; CLAW_PIN_MM > 0 && !clawHasPin() && ms < 100; ms += 10) pros::delay(10); // only if it doesn't see it yet
			held = CLAW_PIN_MM == 0 || clawHasPin();
			if (!held && s.planned > 0 && mlib::fits(seconds(), RETRY_S, end - s.planned, AUTO_LATEST_S)) {
				held = grabAgain(s, speed);
				ui::report("step %d: missed, second try %s at %.1f s", i, held ? "worked" : "missed too", seconds());
			}
			cascadeTo(LOAD_LIFT);
			if (held) pointReset(mx(s.tx), my(s.ty), s.reach);
			else ui::report("step %d: grab missed", i);
		} else if (s.act == 'H') {
			std::uint32_t t = pros::millis();
			chassis.tank(25, 25); // keep a light push into the toggle
			// needed: until the opticals see our color. If they never do, it gives up in time to still finish the
			// rest (the spare time is shared between the toggles that are left)
			int toggles = 0;
			for (int k = i; k < count; k++) toggles += steps[k].act == 'H';
			float wait = mlib::longestWait(seconds(), end - s.planned, AUTO_LATEST_S, toggles, TOGGLE_MIN_WAIT_S);
			std::uint32_t most = static_cast<std::uint32_t>(wait * 1000);
			while (!toggleDone && pros::millis() - t < most) pros::delay(10);
			chassis.tank(0, 0);
			const char* which = s.x < s.y ? "left" : "bottom";
			if (toggleDone) ui::report("%s toggle ours at %.2f s", which, seconds());
			else ui::report("%s toggle: color NOT seen in %.1f s, hue %.0f / %.0f, near %d / %d", which, most / 1000.0, toggleHue(Side::ONE),
			                toggleHue(Side::TWO), static_cast<int>(optical1.get_proximity()), static_cast<int>(optical2.get_proximity()));
			nextToggle(i + 1);
		}
		if (score && timesLen < static_cast<int>(sizeof times) - 8) timesLen += std::snprintf(times + timesLen, sizeof times - timesLen, " %.1f", (pros::millis() - start) / 1000.0);
		blackbox::finished(i);
	}
	blackbox::onStep(-1);
	toggleRun++; // end the toggle task
	intake(0);
	liveResets(false);
	ui::report("pieces on at%s s", times);
	ResetStats r = resetStats();
	ui::report("Goal 2 %d, shorts %d + %d | resets: goal/stack %d, live %d, biggest %.1f in", onGoal[0], onGoal[3], onGoal[4], r.point, r.live, r.biggest);
}

// ============================================================================
// The planned runs (skills and match autos, include/routes/): drives the planner's own curves (mlib's PathFollower), because they pass goals by half an inch
// ============================================================================

mlib::Path legParts[3]; // not made while running: the field can stop the auto at any moment

/** Where the robot is, turned to the red side. */
mlib::Spot redSpot() {
	lemlib::Pose p = chassis.getPose();
	return {mx(p.x), my(p.y), isRed ? p.theta : p.theta - 180};
}

/** Off the field only: A stops the run. */
bool stopPressed() { return !pros::competition::is_connected() && controller.get_digital(pros::E_CONTROLLER_DIGITAL_A); }

/** Drives one leg. `near` runs every 10 ms with the inches left on the last part (99 before that). False if it was stopped with A. */
template <typename Near> bool driveLeg(const PlanStep& from, const PlanStep& s, int i, const PlannedRun& run, Near near) {
	const mlib::DriveLimits limits = measured::limits(run);
	int parts = mlib::planLeg(redSpot(), {s.x, s.y, s.heading}, from.leaves(), s.arrives(), s.leg, limits.half, legParts);
	for (int k = 0; k < parts; k++) {
		mlib::PathFollower follower(legParts[k], limits);
		std::uint32_t begin = pros::millis(), tick = begin;
		std::uint32_t most = 1000 + static_cast<std::uint32_t>(legParts[k].length() * 40); // only for a robot that's stuck
		while (true) {
			auto power = follower.step(redSpot());
			if (power.done) break;
			chassis.tank(static_cast<int>(std::lround(power.left * 127)), static_cast<int>(std::lround(power.right * 127)), true);
			near(k == parts - 1 ? follower.toGo() : 99.0f);
			if (stopPressed()) {
				chassis.tank(0, 0, true);
				return false;
			}
			if (pros::millis() - begin > most) {
				ui::report("step %d: stuck, %.1f in short", i + 1, follower.toGo());
				break;
			}
			pros::Task::delay_until(&tick, 10);
		}
		chassis.tank(0, 0, true);
	}
	return true;
}

/** Runs a planned route. Missed pieces are skipped, and in skills it stays parked if time runs out. */
void runPlanned(const PlannedRun& run) {
	if (!ROUTES_FIT_ROBOT) { // the robot changed: the old routes would drive it into things
		ui::report("NOT RUN: planned for the old robot. Plan it again first");
		return;
	}
	static PlanStep steps[mlib::Recorder::MAX_STEPS]; // the plan, with the fixes from the real robot (include/nudges.hpp)
	const int count = std::min(run.count, mlib::Recorder::MAX_STEPS);
	int fixes = 0;
	for (int i = 0; i < count; i++) {
		steps[i] = run.steps[i];
		mlib::Nudge n = mlib::findNudge(NUDGES, run.name, i + 1);
		if (i == 0 || (n.deeper == 0 && n.right == 0 && n.turn == 0)) continue;
		mlib::Spot at = mlib::nudged({steps[i].x, steps[i].y, steps[i].heading}, steps[i].arrives(), n);
		steps[i].x = at.x, steps[i].y = at.y, steps[i].heading = at.heading;
		fixes++;
	}
	if (fixes) ui::report("%d fixes from nudges.hpp", fixes);
	const float latest = run.match ? AUTO_LATEST_S : SKILLS_END_S; // everything has to be done by then
	const int atStart[5] = {0, 0, run.match, run.match, run.match}; // in a match every neutral goal starts with a pin
	const float goalHeight[5] = {field::ALLIANCE_GOAL_HEIGHT, field::ALLIANCE_GOAL_HEIGHT, field::TALL_GOAL_HEIGHT, field::SHORT_GOAL_HEIGHT, field::SHORT_GOAL_HEIGHT};
	const float lift = SCORE_CLEAR_IN + HELD_PIECE_BELOW_CLAW_IN;
	int onGoal[5] = {0, 0, run.match, run.match, run.match};
	// can the cascade reach every piece? If not, the robot would drive a stack into the ones already on the goal
	float highest = 0;
	for (int i = 0; i < count; i++) if (steps[i].act == 'S') highest = std::max(highest, field::stackTop(goalHeight[steps[i].goal], onGoal[steps[i].goal]++) + lift);
	if (CASCADE_IN_PER_DEG != 0 && highest - CLAW_HEIGHT_DOWN > CASCADE_TRAVEL) {
		ui::report("NOT RUN: needs the claw at %.1f in, it reaches %.1f in", highest, CLAW_HEIGHT_DOWN + CASCADE_TRAVEL);
		return;
	}
	int planned[5];
	for (int g = 0; g < 5; g++) planned[g] = onGoal[g], onGoal[g] = atStart[g];

	std::uint32_t start = pros::millis();
	auto seconds = [&] { return (pros::millis() - start) / 1000.0f; };
	bool held = true;
	std::uint32_t closedAt = 0;
	auto closeClaw = [&] {
		if (clawClosed()) return;
		clawClose(false);
		closedAt = pros::millis();
	};
	auto waitClosed = [&] { while (pros::millis() - closedAt < static_cast<std::uint32_t>(FAST_GRAB_MS)) pros::delay(5); };
	// a stack goes from the intake into the claw while the robot already drives off
	bool loading = false;
	std::uint32_t loadingSince = 0;
	double liftTo = 0; // where the cascade goes once the claw has it
	auto finishLoading = [&] {
		if (!loading) return;
		if (!clawClosed()) {
			if (clawHasPin() || pros::millis() - loadingSince >= static_cast<std::uint32_t>(SKILLS_FINISH_INTAKE_MS * (CLAW_PIN_MM > 0 ? 2 : 1))) closeClaw();
		} else if (pros::millis() - closedAt >= static_cast<std::uint32_t>(FAST_GRAB_MS)) {
			loading = false;
			intake(0);
			held = CLAW_PIN_MM == 0 || clawHasPin();
			if (held) clawHeightTo(liftTo);
			else ui::report("stack missed at %.1f s", seconds());
		}
	};
	clearResetStats();
	liveResets(true);
	clawClose(false); // the preload
	for (int i = 0; i < count; i++) blackbox::plan(i, steps[i].act, steps[i].x, steps[i].y, steps[i].heading, steps[i].planned);
	bool stopped = false;
	for (int i = 0; i < count && !stopped; i++) {
		const PlanStep& s = steps[i];
		bool intakes = s.act == 'I' || s.act == 'C'; // a stack / a cluster pin, with the intake
		bool pickup = s.act == 'G' || s.act == 'W' || intakes || s.act == 'L';
		// on the tall goal it is parked: only leave if there's time to get back
		if (pickup && i > 0 && i + 1 < count && steps[i - 1].goal == 2 && steps[i + 1].goal == 2 &&
		    seconds() + (steps[i + 1].planned - steps[i - 1].planned) > latest) {
			ui::report("step %d: no time at %.1f s, stays parked", i + 1, seconds());
			break;
		}
		blackbox::onStep(i);
		// get everything ready while driving
		float height = 0;
		if (s.act == 'S' && (held || loading)) {
			height = field::stackTop(goalHeight[s.goal], onGoal[s.goal]) + lift;
			liftTo = height;
			if (!loading) clawHeightTo(height);
		} else if (pickup) {
			clawOpen(false);
			if (s.act == 'W') clawHeightTo(WALL_STACK_GRAB_IN);
			else cascadeTo(0);
			if (intakes) intake(127);
		} else if (s.act == 'M') {
			cascadeTo(0);
		} else if (s.act == 'H') {
			toggleBeside(s.x < s.y);
		}
		if (i > 0) stopped = !driveLeg(steps[i - 1], s, i, run, [&](float toGo) {
			finishLoading();
			// the claw starts closing as it rolls onto the stack: when the sensor sees it, or by distance until that's measured
			if ((s.act == 'G' || s.act == 'W') && (clawHasPin() || toGo < (CLAW_PIN_MM > 0 ? 0.6f : FAST_CLOSE_IN))) closeClaw();
		});
		if (stopped) break;
		blackbox::arrived(i);
		while (loading) { // only if it got here before the claw has the stack
			finishLoading();
			pros::delay(5);
		}
		std::uint32_t there = pros::millis();
		auto waited = [&](int ms) { return pros::millis() - there >= static_cast<std::uint32_t>(ms); };
		// act
		if (s.act == 'S' && held) {
			for (int ms = 0; ms < 1500 && clawHeight() < height - FAST_CLEAR_OK_IN; ms += 10) pros::delay(10); // needed: too low knocks the stack over
			if (scoreFast(FAST_DROP_MS, FAST_RELEASE_MS)) pointReset(mx(s.tx), my(s.ty), s.reach);
			onGoal[s.goal]++;
			held = false;
		} else if (pickup) {
			// needed: the claw has to be down to get anything (normally it already is)
			while ((s.act == 'L' || intakes) && !cascadeAtBottom() && cascadeInches() > 1 && !waited(1000)) pros::delay(5);
			if (s.act == 'L') {
				while (!waited(CLAW_PIN_MM > 0 ? SKILLS_LOAD_MAX_MS : SKILLS_LOAD_MS) && !clawHasPin()) pros::delay(5);
				if (clawHasPin()) pros::delay(LOAD_SETTLE_MS); // it has to drop all the way in
			} else if (intakes) { // just until the intake has a hold of it; the rest happens on the way
				while (!waited(s.act == 'C' ? SKILLS_PIN_MS : SKILLS_INTAKE_MS) && !clawHasPin()) pros::delay(5);
				if (s.act == 'I') pointReset(mx(s.tx), my(s.ty), s.reach); // a cluster pin can roll, so it's no place to reset on
				loading = true;
				loadingSince = pros::millis();
				blackbox::finished(i);
				continue;
			}
			closeClaw();
			waitClosed();
			held = CLAW_PIN_MM == 0 || clawHasPin();
			// a second try only if everything still fits in the minute
			if (!held && s.act != 'L' && mlib::fits(seconds(), RETRY_S, steps[run.must - 1].planned - s.planned, latest)) held = grabAgain(s, AWP_SPEED);
			cascadeTo(LOAD_LIFT);
			if (!held) ui::report("step %d: %s missed at %.1f s", i + 1, s.act == 'L' ? "load" : "stack", seconds());
			if (s.act == 'L') wallReset(); // standing still and square to the walls
			else if (held) pointReset(mx(s.tx), my(s.ty), s.reach);
		} else if (s.act == 'H') {
			chassis.tank(25, 25, true); // a light push into the toggle
			// needed: until the opticals see our color. If they never do, it gives up in time to still finish the rest
			int toggles = 0;
			for (int k = i; k < run.must; k++) toggles += steps[k].act == 'H';
			int most = std::min(SKILLS_TOGGLE_MAX_MS, static_cast<int>(1000 * mlib::longestWait(seconds(), steps[run.must - 1].planned - s.planned, latest, std::max(1, toggles), TOGGLE_MIN_WAIT_S)));
			while (!toggleDone && !waited(most)) pros::delay(10);
			chassis.tank(0, 0, true);
			if (!toggleDone) ui::report("%s toggle: color NOT seen", s.x < s.y ? "left" : "bottom");
			toggleRun++; // the toggle task stops, the intake is free again
			pros::delay(15);
			intake(0);
		}
		blackbox::finished(i);
	}
	blackbox::onStep(-1);
	toggleRun++;
	intake(0);
	chassis.tank(0, 0, true);
	liveResets(false);
	if (stopped) ui::report("stopped with A at %.1f s", seconds());
	ui::report("on: G2 %d/%d, G3 %d/%d, tall %d/%d, left short %d/%d, right short %d/%d", onGoal[0], planned[0], onGoal[1], planned[1], onGoal[2], planned[2], onGoal[3], planned[3], onGoal[4], planned[4]);
	ResetStats r = resetStats();
	ui::report("resets: wall %d, goal/stack %d, live %d, biggest %.1f in", r.wall, r.point, r.live, r.biggest);
}

template <const PlannedRun& RUN> void planned() { runPlanned(RUN); }

[[maybe_unused]] void skills128() { runRoute(SKILLS_128, sizeof(SKILLS_128) / sizeof(Step)); }
[[maybe_unused]] void skills138() { runRoute(SKILLS_138, sizeof(SKILLS_138) / sizeof(Step)); }
[[maybe_unused]] void skills148() { runRoute(SKILLS_148, sizeof(SKILLS_148) / sizeof(Step)); }
// the old A1 (LemLib moves, same order as the new one), kept in case the new one has a problem
[[maybe_unused]] void awpQualifier() { runFast(AWP_QUALIFIER, sizeof(AWP_QUALIFIER) / sizeof(Step), AWP_SPEED); }

} // namespace

const AutoEntry AUTOS[] = {
	{"0: Do nothing", doNothing, 0, 0, 0},
	{"T1: Drive test 24\"", driveTest, 0, 0, 0},
	{"T2: Turn test 90", turnTest, 0, 0, 0},
	{"T3: Tune drive", tuneTest, 0, 0, 0},
	{"T4: Measure robot", measureTest, 0, 0, 0},
	// S1-S3 (skills 128 / 138 / 148) are OUT of the picker: their routes drive through Goal 2, Goal 3 and
	// the tall goal (the planner ignored the goal being scored on). Re-plan them before putting them back.
#define IN_PICKER(name, label) {label, planned<RUN_##name>, STEPS_##name[0].x, STEPS_##name[0].y, STEPS_##name[0].heading},
	FOR_EACH_RUN(IN_PICKER) // the planned runs: docs/planner/runs.txt
};
const int AUTO_COUNT = sizeof(AUTOS) / sizeof(AUTOS[0]);

void runSelectedAuto() {
	const AutoEntry& a = AUTOS[selectedAuto];
	chassis.setPose(mx(a.startX), my(a.startY), mh(a.startHeading));
	a.run();
}

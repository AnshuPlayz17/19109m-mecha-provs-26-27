#pragma once

#include <algorithm>
#include <cmath>
#include <utility>

// The lift, the 4-bar, the motor claw, and noticing a dropped or stuck piece. No PROS in here: sensors in, power out.
// Every number is a starting value (PLANNED): nothing here has run on the real robot.
namespace mlib {

/** Lift power near its ends: at most `slow` in the last `zone` inches before the end it is moving to. */
inline int softEnds(int power, double height, double travel, double zone, int slow) {
	double left = power > 0 ? travel - height : height;
	return left < zone ? std::clamp(power, -slow, slow) : power;
}

/** Moves `now` toward `want` by at most `step` (limits speeding up and braking, so a tall robot doesn't tip). */
inline int ramp(int now, int want, int step) { return now + std::clamp(want - now, -step, step); }

/** Told to move but it doesn't, for `most` ms in a row. */
class StallGuard {
	public:
		bool update(bool pushing, double rpm, double slowRpm, int most, int ms) {
			stuck = pushing && std::abs(rpm) < slowRpm ? stuck + ms : 0;
			return stuck >= most;
		}
		void reset() { stuck = 0; }

	private:
		int stuck = 0;
};

/** What the 4-bar may not do at the same time as something else (the robot would hit itself or be over 24 in). */
struct BarRules {
	double SPIN_FROM = 30, SPIN_TO = 110; // between these angles the intake motor has to be off
	double IN_DEG = 3;                    // up to here it's tucked in
	double STAND_LIFT_IN = 2;             // while the claw stands up or lies down: the lift at least this high

	double STOP_TO = 20;                  // past this it never stops before SPIN_TO
	double HIGH_OPEN_LIFT_IN = 12;        // 4-bar high: the claw only opens with the lift at least this high
	double STAND_MIN_DEG = 19.3;          // claw stood up: the 4-bar never lower than this (the low stop)

	enum Block { OK, PULLER_DOWN, STOPS_HALFWAY, CLAW_WIDE, LIFT_TOO_LOW };

	/** Whether going from one angle to the other passes the part where the intake has to be off. */
	bool passes(double from, double to) const { return std::max(from, to) > SPIN_FROM && std::min(from, to) < SPIN_TO; }
	/** May the claw stand up or lie down now? Lower, its frame hits the lift stop on the way. Unknown (NAN) = no. */
	bool tiltOk(double lift) const { return lift >= STAND_LIFT_IN; }
	/** Going to `goal` the claw has to stand up or lie down: it stands everywhere but tucked in. */
	bool tilts(double goal, bool stands) const { return stands != (goal >= STAND_MIN_DEG); }
	/** Claw stood up: may the lift go down here? Only with the 4-bar at the low stop or higher. */
	bool standOk(double degrees, double lift) const { return degrees >= STAND_MIN_DEG - 0.5 || lift >= STAND_LIFT_IN; }
	/** May the claw be open? High up only with the lift up, else it hits the loader aligner. */
	bool openOk(double degrees, double lift) const { return degrees < SPIN_TO || lift >= HIGH_OPEN_LIFT_IN; }
	/** May it go from `now` to `goal`? */
	Block mayGo(double now, double goal, bool pullerDown, bool clawWide, bool clawStands, double lift) const {
		if (pullerDown) return PULLER_DOWN;
		if (goal > STOP_TO && goal < SPIN_TO) return STOPS_HALFWAY;
		if (clawWide && now <= SPIN_FROM && goal > SPIN_FROM) return CLAW_WIDE;
		if (clawWide && now > IN_DEG && goal <= IN_DEG) return CLAW_WIDE; // no room for it tucked in
		if (tilts(goal, clawStands)) {
			if (clawWide) return CLAW_WIDE;
			if (!tiltOk(lift)) return LIFT_TOO_LOW;
		}
		return OK;
	}
};

/** Keeps the claw and the turners out of the way of the 4-bar. The claw stands up at the low stop and higher, and lies down only
 * when the 4-bar is tucked in; both happen AT the low stop. Before it swings through the middle the turners are parked flat, then it
 * goes without stopping. Call go(), then update() every loop and do what it says. */
class ArmPlan {
	public:
		double LOW_DEG = 19.8, LOW_MIN_DEG = 19.3;  // the low stop; claw stood up never lower than MIN
		double SPIN_FROM = 30, SPIN_TO = 110;       // the part it swings through (BarRules)
		double NEAR_DEG = 3;
		int STAND_MS = 400, FLAT_MS = 50, PARK_MAX_MS = 1500;
		double STILL_RPM = 20;

		struct In {
			double deg = 0;        // where the 4-bar is
			bool flat = false;     // the turner switch
			double rpm = 0;        // the intake motor's
			bool stands = false;   // the claw's piston
			bool tiltOk = true;    // the lift is high enough to stand it up or lay it down
			bool clawReady = true; // the claw is closed, so it may stand up or lie down
		};
		enum class Fail { NONE, NOT_FLAT, LIFT_LOW, CLAW_OPEN };
		struct Out {
			double bar = 0;       // send the 4-bar here now
			bool stand = false;   // where the claw's piston should be
			bool park = false;    // run the intake slowly
			bool block = false;   // nobody else may run the intake
			Fail fail = Fail::NONE; // for one loop: gave up, and why. It stays where it waited
		};

		void go(double degrees) { goal = degrees, parkMs = waitMs = 0, standUp = degrees >= LOW_MIN_DEG; }
		double target() const { return goal; }

		Out update(const In& in, int ms) {
			Out o;
			o.stand = in.stands;
			standMs = in.stands ? standMs + ms : 0;
			layMs = in.stands ? 0 : layMs + ms;
			if (in.stands) laying = false;
			bool low = in.deg <= SPIN_FROM, middle = !low && in.deg < SPIN_TO;
			if (middle) { // never stop in here
				o.block = true;
				o.bar = goal;
				return o;
			}
			bool there = in.deg >= LOW_MIN_DEG && in.deg <= LOW_DEG + NEAR_DEG; // the only place where the claw may tilt
			bool swing = low ? goal > SPIN_FROM : goal < SPIN_TO;
			if (!swing) {
				ready = false;
				parkMs = flatMs = 0;
				o.bar = goal;
				if (!low) return o;
				if (goal < LOW_MIN_DEG) { // tucking in: the claw lies down first
					if (in.stands) {
						o.bar = LOW_DEG;
						if (there && in.tiltOk && in.clawReady) o.stand = false, laying = true, layMs = 0;
						else if (there && gaveUp(o, in, LOW_DEG, ms)) return o;
					} else if (laying) {
						if (layMs < STAND_MS) o.bar = LOW_DEG;
						else laying = false;
					}
				} else if (standUp && in.stands) {
					standUp = false;
				} else if (standUp && there) { // only once per command, so the driver can still lay it down
					if (in.tiltOk && in.clawReady) o.stand = true;
					else gaveUp(o, in, goal, ms);
				}
				return o;
			}
			o.block = true;
			double hold = low ? LOW_DEG : heldHigh(in.deg);
			o.bar = ready ? goal : hold;
			if (ready) return o;
			if (low && !in.stands && there) {
				if (in.tiltOk && in.clawReady) o.stand = true;
				else if (gaveUp(o, in, hold, ms)) return o;
			}
			flatMs = in.flat && std::abs(in.rpm) <= STILL_RPM ? flatMs + ms : 0;
			if (!in.flat) {
				parkMs += ms;
				if (parkMs > PARK_MAX_MS) return giveUp(o, hold, Fail::NOT_FLAT);
				o.park = true;
			}
			ready = (!low || standMs >= STAND_MS) && flatMs >= FLAT_MS;
			return o;
		}

	private:
		double goal = 0, high = 0;
		bool ready = false, laying = false, standUp = false;
		int standMs = 0, layMs = 0, flatMs = 0, parkMs = 0, waitMs = 0;
		/** Where it was when it was told to come down. */
		double heldHigh(double deg) {
			if (parkMs == 0 && flatMs == 0) high = deg;
			return high;
		}
		Out& giveUp(Out& o, double stay, Fail why) {
			goal = o.bar = stay;
			standUp = false;
			o.park = o.block = false;
			o.fail = why;
			return o;
		}
		/** The claw can't tilt now: lift too low = give up, still closing = wait a moment. */
		bool gaveUp(Out& o, const In& in, double stay, int ms) {
			waitMs += ms;
			if (in.tiltOk && waitMs <= PARK_MAX_MS) return false;
			giveUp(o, stay, in.tiltOk ? Fail::CLAW_OPEN : Fail::LIFT_LOW);
			return true;
		}
};

/** The 4-bar: goes to an angle and lets go of the power there, so it never keeps pushing on a hard stop.
 * Only the high stop is different: it pushes on it softly until it stands still, and onStop() says so: the angle is known there.
 * Stalled on the way: backs off a little and waits for the next command. */
class FourBar {
	public:
		double CLOSE_DEG = 3;    // this close = there
		double KP = 2.5;         // power per degree
		int MIN_POWER = 25, MAX_POWER = 127;
		double STALL_RPM = 10;   // of the motor
		int STALL_MS = 250, BACK_MS = 120, BACK_POWER = 40;
		double STOP_DEG = 1e9, PRESS_NEAR = 4;  // the high stop; this close to it push softly
		int PRESS_POWER = 30, PRESS_MS = 100, PRESS_MAX_MS = 800;

		void go(double degrees) {
			target = degrees;
			moving = true;
			blocked = false;
			backMs = 0;
			pressMs = stillMs = 0;
			guard.reset();
		}
		/** `degrees`: where it is. Returns -127..127, 0 = brake (hold). */
		int update(double degrees, double rpm, int ms) {
			if (!std::isfinite(degrees)) return 0;
			if (backMs > 0) {
				backMs -= ms;
				if (backMs > 0) return -way * BACK_POWER;
			}
			if (!moving) return 0;
			double error = target - degrees;
			if (target >= STOP_DEG && std::abs(error) <= PRESS_NEAR) {
				pressMs += ms;
				stillMs = pressMs > PRESS_MS && std::abs(rpm) < STALL_RPM ? stillMs + ms : 0;
				if (stillMs < PRESS_MS && pressMs < PRESS_MAX_MS) return PRESS_POWER;
				touched = stillMs >= PRESS_MS;
				moving = false;
				return 0;
			}
			if (std::abs(error) <= CLOSE_DEG) {
				moving = false;
				return 0;
			}
			way = error > 0 ? 1 : -1;
			if (guard.update(true, rpm, STALL_RPM, STALL_MS, ms)) {
				moving = false;
				blocked = true;
				backMs = BACK_MS;
				return -way * BACK_POWER;
			}
			return way * std::clamp(static_cast<int>(std::abs(error) * KP), MIN_POWER, MAX_POWER);
		}
		double goal() const { return target; }
		bool there() const { return !moving && !blocked; }
		bool stalled() const { return blocked; }
		/** True once, when it stands against the high stop. */
		bool onStop() { return std::exchange(touched, false); }

	private:
		double target = 0;
		bool moving = false, blocked = false, touched = false;
		int pressMs = 0, stillMs = 0;
		int way = 1, backMs = 0;
		StallGuard guard;
};

/** The motor claw with a ratchet. In = it closes to narrow and the rollers pull a piece in and center it. Out = it lets
 * go and opens wide. The ratchet holds, so the motor is off once it has a piece. */
class MotorClaw {
	public:
		int CLOSE_MS = 250;     // in: at least this long, a stack on the field is already seen while the claw is still wide
		int SETTLE_MS = 80;     // the sensor has to see the piece this long
		int NO_SENSOR_MS = 400; // in, while the sensor isn't measured yet
		int ROLL_MAX_MS = 5000; // rollers give up after this without a piece
		int OPEN_MS = 300;      // out: until it's wide, all the opening since it was closed together (there may be no hard stop)
		int DROP_MS = 100;      // it had a piece and the sensor reads empty this long = dropped

		void in() {
			if (state == IN || (state == HOLD && had)) return;
			state = IN;
			had = false;
			timer = seenMs = 0;
			openedFrom = opened;
		}
		void out() {
			if (state == OUT || state == WIDE) return;
			state = OUT;
			had = false;
		}
		/** Holding a piece: run the wheels in for this much longer. */
		void more(int ms) {
			if (state == HOLD) moreMs = ms;
		}
		/** It was only opened a little (OPEN_MS was short): open only the rest of the way. */
		void widen() {
			if (state == WIDE) state = OUT;
		}
		/** Returns +1 = in, -1 = out, 0 = off. */
		int update(bool sees, bool sensorWorks, int ms) {
			timer += ms;
			drop = false;
			if (state == IN) {
				opened = timer >= CLOSE_MS ? 0 : openedFrom - openedFrom * timer / CLOSE_MS; // let go halfway: it's still partly open
				seenMs = sees ? seenMs + ms : 0;
				bool got = sensorWorks ? seenMs >= SETTLE_MS && timer >= CLOSE_MS : timer >= NO_SENSOR_MS;
				if (!got && timer < ROLL_MAX_MS) return 1;
				state = HOLD;
				had = got && sensorWorks;
				emptyMs = 0;
			} else if (state == OUT) {
				if (opened < OPEN_MS) {
					opened += ms;
					return -1;
				}
				state = WIDE;
			} else if (state == HOLD && moreMs > 0) {
				moreMs -= ms;
				return 1;
			} else if (state == HOLD && sensorWorks) {
				emptyMs = sees ? 0 : emptyMs + ms;
				if (sees) had = true; // e.g. the preload
				if (had && emptyMs >= DROP_MS) had = false, drop = true;
			}
			return 0;
		}
		bool wide() const { return state == WIDE; }
		bool closed() const { return state == IN || state == HOLD; }
		bool rolling() const { return state == IN; }
		bool holding() const { return had; }
		/** True for one update: the piece it was holding is gone and nobody let it go. */
		bool dropped() const { return drop; }

	private:
		enum { IN, HOLD, OUT, WIDE } state = HOLD; // it starts with the preload in it
		bool had = false, drop = false;
		int timer = 0, seenMs = 0, emptyMs = 0, moreMs = 0;
		int opened = 0, openedFrom = 0; // how far open it is, in ms of opening
};

/** Notices a piece that went into the intake and never arrived, and a jam. */
class IntakeWatch {
	public:
		enum Alarm { NONE, LOST, JAM };
		int SEEN_MS = 20;        // the optical sees a piece this long = it's a piece
		int LOST_MS = 1000;      // gone from the optical this long and nobody has it = dropped or stuck
		int JAM_MA = 2200, JAM_MS = 300;
		int JAM_IGNORE_MS = 250; // starting up also takes a lot of current

		/** `pulling`: the motor runs in. When it doesn't (off, or flipping a piece) nothing is counted.
		 * `flipping`: forget the piece, it goes past the optical again. `arrived`: switch D or the claw has it. */
		Alarm update(bool sees, bool arrived, bool pulling, bool flipping, int mA, int ms) {
			if (flipping || arrived) seenMs = goneMs = 0, was = false;
			if (!pulling) {
				runMs = jamMs = 0;
				return NONE;
			}
			runMs += ms;
			jamMs = runMs > JAM_IGNORE_MS && mA >= JAM_MA ? jamMs + ms : 0;
			if (jamMs == 0) jamTold = false;
			if (jamMs >= JAM_MS && !jamTold) {
				jamTold = true;
				return JAM;
			}
			if (arrived || flipping) return NONE;
			if (sees) {
				goneMs = 0;
				seenMs += ms;
				if (seenMs >= SEEN_MS) was = true;
				return NONE;
			}
			seenMs = 0;
			if (!was) return NONE;
			goneMs += ms;
			if (goneMs < LOST_MS) return NONE;
			was = false, goneMs = 0;
			return LOST;
		}

	private:
		bool was = false, jamTold = false;
		int seenMs = 0, goneMs = 0, runMs = 0, jamMs = 0;
};

} // namespace mlib

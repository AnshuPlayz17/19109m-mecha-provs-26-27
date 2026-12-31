#pragma once

#include <cmath>
#include "geometry.hpp"

// Toggles: which wall is the robot at, turn or pull, and one safe try at a time. No PROS in here.
namespace mlib {

/** The upper face of a toggle, seen from inside the field. That's the color it is set to. */
enum class Face { UNCLEAR, YELLOW, RED, BLUE };

/** The four walls, on the REAL field (not flipped for blue). Seen from the audience red is on the left. */
enum class Wall { NONE, RED_STATION, AUDIENCE, BLUE_STATION, FAR };

/** TURN: the lower face comes up. PULL: the hidden outside face comes up. */
enum class ToggleMove { NOTHING, LEAVE, TURN, PULL };

/** What to do with a toggle. The team's table; TRY IT ON A REAL TOGGLE first. */
inline ToggleMove toggleMove(Wall wall, Face face, bool weAreRed) {
	if (wall == Wall::NONE || face == Face::UNCLEAR) return ToggleMove::NOTHING;
	if (face == (weAreRed ? Face::RED : Face::BLUE)) return ToggleMove::LEAVE;
	bool redSide = wall == Wall::RED_STATION || wall == Wall::AUDIENCE;
	bool yellow = face == Face::YELLOW;
	// at our own two walls yellow needs a pull and their color a turn; at the other two it's the other way round
	return (redSide == weAreRed) == yellow ? ToggleMove::PULL : ToggleMove::TURN;
}

/** The toggle the front is at, from the robot's position: NONE if it isn't clearly at one. `reach`: how far the front may
 * be from the wall. `spare`: how far off the position may be. All it has to get right is which of 4 walls, so a position
 * that is some inches off still works. */
inline Wall toggleWall(Spot robot, float wall, float halfLength, float halfBar, float reach, float spare) {
	const Wall walls[4] = {Wall::FAR, Wall::BLUE_STATION, Wall::AUDIENCE, Wall::RED_STATION}; // headings 0, 90, 180, 270
	for (int i = 0; i < 4; i++) {
		float gap = gapToBar(robot, i * 90.0f, wall, halfLength, halfBar + spare);
		if (gap <= reach + spare && gap >= -spare) return walls[i];
	}
	return Wall::NONE;
}

/** Sets one toggle: reads it, moves ONE face (turn or pull), reads again. Never moves twice without a new reading, and does
 * nothing if the two opticals disagree.
 * Turn: the turners run, then it backs off. Pull: lift to the puller height, back up once, lift away so the puller folds. */
class ToggleJob {
	public:
		enum Result { BUSY, OURS, NO_PLACE, CANT_READ, NOT_MEASURED, PULL_NOT_SET, NOT_MOVED, LIFT_STUCK, STOPPED };
		struct Power {
				int turner = 0;    // -1..1
				int drive = 0;     // -127..127, both sides
				double lift = NAN; // the height the lift should go to, NAN = leave it alone
		};
		double FACE_DEG = 0;     // turn: how far the intake motor turns for one face (0 = not measured: never turns)
		double PULL_LIFT_IN = 0; // pull: lift height where the puller holds the toggle (0 = not measured: never pulls)
		double PULL_IN = 0;      // pull: how far to back up for one face (0 = not measured: never pulls)
		double FOLD_LIFT_IN = 0; // pull: lift height where the puller is folded
		double LIFT_CLOSE_IN = 0.3;
		int LIFT_MAX_MS = 1000;
		int PULL_MAX_MS = 1000;
		int READ_MS = 100;       // both opticals have to agree this long
		int READ_MAX_MS = 600;
		int TURN_MAX_MS = 800;   // the turner is stuck: stop trying
		double BACK_IN = 1.5;    // turn: back off this far to read
		int BACK_POWER = 35, BACK_MAX_MS = 500;
		int PUSH_POWER = 25, PUSH_MAX_MS = 700;
		int MAX_MOVES = 2;       // a second one only if the new reading says it's still not ours

		void start(bool weAreRed) {
			red = weAreRed;
			moves = 0;
			last = Face::UNCLEAR;
			result = BUSY;
			go(READ);
		}
		void stop() {
			if (result == BUSY) result = STOPPED;
		}
		bool busy() const { return result == BUSY; }
		Result how() const { return result; }
		/** The puller is out right now: whoever stops the job has to fold it. */
		bool pullerOut() const { return state == LIFT || state == PULL || state == FOLD; }

		/** `motorDeg`: the intake motor. `ahead`: how far it has driven forward, inches (any zero). `lift`: its height. */
		Power update(Wall wall, Face left, Face right, double motorDeg, double ahead, double lift, int ms) {
			if (result != BUSY) return {};
			timer += ms;
			switch (state) {
				case READ: {
					Face face = left == right ? left : Face::UNCLEAR;
					same = face != Face::UNCLEAR && face == last ? same + ms : 0;
					last = face;
					if (same >= READ_MS) decide(toggleMove(wall, face, red), motorDeg, ahead);
					else if (timer >= READ_MAX_MS) result = CANT_READ;
					return {};
				}
				case PUSH: // back up to it for the second try
					if (ahead < touchAt && timer < PUSH_MAX_MS) return {0, PUSH_POWER};
					begin(motorDeg, ahead);
					return {};
				case TURN:
					if (std::abs(motorDeg - turnFrom) < FACE_DEG && timer < TURN_MAX_MS) return {1, PUSH_POWER};
					touchAt = ahead;
					go(BACK);
					return {};
				case BACK:
					if (ahead > touchAt - BACK_IN && timer < BACK_MAX_MS) return {0, -BACK_POWER};
					go(READ);
					return {};
				case LIFT:
					if (std::abs(lift - PULL_LIFT_IN) <= LIFT_CLOSE_IN) go(PULL);
					else if (timer >= LIFT_MAX_MS) failed = true, go(FOLD);
					return {0, 0, state == FOLD ? FOLD_LIFT_IN : PULL_LIFT_IN};
				case PULL:
					if (ahead > touchAt - PULL_IN && timer < PULL_MAX_MS) return {0, -BACK_POWER, PULL_LIFT_IN};
					go(FOLD);
					return {0, 0, FOLD_LIFT_IN};
				case FOLD:
					if (std::abs(lift - FOLD_LIFT_IN) > LIFT_CLOSE_IN) {
						if (timer < LIFT_MAX_MS) return {0, 0, FOLD_LIFT_IN};
						failed = true;
					}
					go(READ);
					if (failed) result = LIFT_STUCK;
					return {0, 0, FOLD_LIFT_IN};
			}
			return {};
		}

	private:
		enum State { READ, PUSH, TURN, BACK, LIFT, PULL, FOLD } state = READ;
		Result result = STOPPED;
		bool red = true, failed = false;
		ToggleMove next = ToggleMove::NOTHING;
		int timer = 0, same = 0, moves = 0;
		double turnFrom = 0, touchAt = 0; // touchAt: where the front is on the toggle
		Face last = Face::UNCLEAR;

		void go(State s) { state = s, timer = same = 0; }
		void begin(double motorDeg, double ahead) {
			moves++;
			failed = false;
			turnFrom = motorDeg;
			touchAt = ahead;
			go(next == ToggleMove::TURN ? TURN : LIFT);
		}
		void decide(ToggleMove move, double motorDeg, double ahead) {
			next = move;
			if (move == ToggleMove::LEAVE) result = OURS;
			else if (move == ToggleMove::NOTHING) result = NO_PLACE;
			else if (move == ToggleMove::TURN && FACE_DEG <= 0) result = NOT_MEASURED;
			else if (move == ToggleMove::PULL && (PULL_LIFT_IN <= 0 || PULL_IN <= 0)) result = PULL_NOT_SET;
			else if (moves >= MAX_MOVES) result = NOT_MOVED;
			else if (moves == 0) begin(motorDeg, ahead); // the driver (or the auto) already drove up to it
			else go(PUSH);
		}
};

/** Driver control: says when to start a toggle by itself. The robot stands at one, both opticals agree and it needs a move.
 * After one that didn't end on our color (or the driver stopped it) it waits until the robot has left that toggle. */
class ToggleWatch {
	public:
		int STILL_MS = 120;     // standing there this long
		double STILL_IN = 0.3;  // moving less than this = standing

		/** Every loop while no job runs. `free`: the lift is down and the intake isn't busy. */
		bool update(Wall wall, ToggleMove move, double ahead, bool free, int ms) {
			if (wall == Wall::NONE) waiting = false;
			bool wants = move == ToggleMove::TURN || move == ToggleMove::PULL;
			if (waiting || !free || !wants || std::abs(ahead - from) > STILL_IN) {
				from = ahead;
				still = 0;
				return false;
			}
			still += ms;
			if (still < STILL_MS) return false;
			still = 0;
			return true;
		}
		void finished(bool ours) { waiting = !ours, still = 0; }

	private:
		double from = 0;
		int still = 0;
		bool waiting = false;
};

} // namespace mlib

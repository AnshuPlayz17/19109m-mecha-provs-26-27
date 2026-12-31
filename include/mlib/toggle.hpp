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

/** Sets one toggle: reads it, turns ONE face, backs off, reads again. Does nothing if the two opticals disagree. */
class ToggleJob {
	public:
		enum Result { BUSY, OURS, NO_PLACE, CANT_READ, NEEDS_PULL, NOT_MEASURED, NOT_TURNED, STOPPED };
		struct Power {
				int turner = 0; // -1..1
				int drive = 0;  // -127..127, both sides
		};
		double FACE_DEG = 0;     // how far the intake motor turns for one face (0 = not measured: never turns)
		int READ_MS = 100;       // both opticals have to agree this long
		int READ_MAX_MS = 600;
		int TURN_MAX_MS = 800;   // the turner is stuck: stop trying
		double BACK_IN = 1.5;    // back off this far to read
		int BACK_POWER = 35, BACK_MAX_MS = 500;
		int PUSH_POWER = 25, PUSH_MAX_MS = 500;
		int MAX_TURNS = 2;       // a second one only if the first didn't do it

		void start(bool weAreRed) {
			red = weAreRed;
			turns = 0;
			last = Face::UNCLEAR;
			result = BUSY;
			go(READ);
		}
		void stop() {
			if (result == BUSY) result = STOPPED;
		}
		bool busy() const { return result == BUSY; }
		Result how() const { return result; }

		/** `motorDeg`: the intake motor. `ahead`: how far it has driven forward, inches (any zero). */
		Power update(Wall wall, Face left, Face right, double motorDeg, double ahead, int ms) {
			if (result != BUSY) return {};
			timer += ms;
			if (state == READ) {
				Face face = left == right ? left : Face::UNCLEAR;
				same = face != Face::UNCLEAR && face == last ? same + ms : 0;
				last = face;
				if (same >= READ_MS) return decide(toggleMove(wall, face, red), motorDeg, ahead);
				if (timer >= READ_MAX_MS) result = CANT_READ;
				return {};
			}
			if (state == PUSH) {
				if (ahead < readAt + BACK_IN && timer < PUSH_MAX_MS) return {0, PUSH_POWER};
				turnFrom = motorDeg;
				go(TURN);
			}
			if (state == TURN) {
				if (std::abs(motorDeg - turnFrom) < FACE_DEG && timer < TURN_MAX_MS) return {1, PUSH_POWER};
				turns++;
				turnedAt = ahead;
				go(BACK);
			}
			if (ahead > turnedAt - BACK_IN && timer < BACK_MAX_MS) return {0, -BACK_POWER};
			readAt = ahead;
			go(READ);
			return {};
		}

	private:
		enum State { READ, PUSH, TURN, BACK } state = READ;
		Result result = STOPPED;
		bool red = true;
		int timer = 0, same = 0, turns = 0;
		double turnFrom = 0, turnedAt = 0, readAt = 0;
		Face last = Face::UNCLEAR;

		void go(State s) { state = s, timer = same = 0; }
		Power decide(ToggleMove move, double motorDeg, double ahead) {
			if (move == ToggleMove::LEAVE) result = OURS;
			else if (move == ToggleMove::NOTHING) result = NO_PLACE;
			else if (move == ToggleMove::PULL) result = NEEDS_PULL; // the puller isn't designed yet
			else if (FACE_DEG <= 0) result = NOT_MEASURED;
			else if (turns >= MAX_TURNS) result = NOT_TURNED;
			else if (turns == 0) turnFrom = motorDeg, go(TURN); // the driver (or the auto) already drove up to it
			else readAt = ahead, go(PUSH);
			return {};
		}
};

} // namespace mlib

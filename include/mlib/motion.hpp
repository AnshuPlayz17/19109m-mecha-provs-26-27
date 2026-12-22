#pragma once

#include <algorithm>
#include <cmath>

// Ends a LemLib move the moment it's good enough, instead of waiting for it to settle.
namespace mlib {

/** For drives. Done when the robot is close AND slow, so it can't slide on past. Also done when it is nearly
 * there and has stopped moving (pushing against something). Give it the position every `stepMs`. */
class DriveExit {
	public:
		DriveExit(float targetX, float targetY, float within, float maxSpeed, float startX, float startY, int stepMs = 10)
			: tx(targetX), ty(targetY), within(within), maxSpeed(maxSpeed), lastX(startX), lastY(startY), perSecond(1000.0f / stepMs),
			  stillSteps(60 / stepMs) {}

		bool step(float x, float y) {
			away = std::hypot(tx - x, ty - y);
			float moved = std::hypot(x - lastX, y - lastY);
			speed = first ? moved * perSecond : 0.5f * speed + 0.5f * moved * perSecond; // smoothed
			first = false;
			still = moved < 0.02f ? still + 1 : 0;
			lastX = x;
			lastY = y;
			return (away <= within && speed <= maxSpeed) || (away < 3 && still >= stillSteps);
		}
		/** Inches left, from the last step. */
		float distance() const { return away; }

	private:
		float tx, ty, within, maxSpeed, lastX, lastY, perSecond;
		int stillSteps;
		float speed = 0, away = 999;
		int still = 0;
		bool first = true;
};

/** For turns. Done when the heading is close and the turn is slow enough. */
class TurnExit {
	public:
		TurnExit(float target, float within, float maxSpeed, float start, int stepMs = 10)
			: target(target), within(within), maxSpeed(maxSpeed), last(start), perSecond(1000.0f / stepMs) {}

		bool step(float heading) {
			float speed = std::abs(heading - last) * perSecond;
			last = heading;
			return std::abs(std::remainder(target - heading, 360.0)) <= within && speed <= maxSpeed;
		}

	private:
		float target, within, maxSpeed, last, perSecond;
};

} // namespace mlib

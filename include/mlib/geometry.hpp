#pragma once

#include <cmath>

// Where things are on the field. Inches and degrees; heading 0 = +Y, clockwise (the same as LemLib).
namespace mlib {

struct Spot {
		float x = 0, y = 0, heading = 0;
};

constexpr double RAD = 3.14159265358979323846 / 180;

/** Any angle, as -180..180. */
inline double wrap(double degrees) { return std::remainder(degrees, 360.0); }

/** The robot is touching a known point (a goal, a stack): where that puts the robot's center.
 * `reach`: how far the point is behind the center (+) or in front of it (-). */
inline Spot fromTouching(float pointX, float pointY, float reach, float heading) {
	double t = heading * RAD;
	return {static_cast<float>(pointX + reach * std::sin(t)), static_cast<float>(pointY + reach * std::cos(t)), heading};
}

/** How far the held piece is from the goal's middle. `reach` as in fromTouching. */
inline float missBy(Spot robot, float reach, float goalX, float goalY) {
	double t = robot.heading * RAD;
	return static_cast<float>(std::hypot(robot.x - reach * std::sin(t) - goalX, robot.y - reach * std::cos(t) - goalY));
}

/** Gap from the robot's front to a wall, only if the middle of the front points at a bar on that wall
 * (centered, `halfBar` to each side). 99 if it doesn't, or if it's turned more than about 37 degrees away.
 * `wallAngle`: 0 far, 90 right, 180 near, 270 left. `wall`: field center to the wall. */
inline float gapToBar(Spot robot, float wallAngle, float wall, float halfLength, float halfBar) {
	double h = robot.heading * RAD, a = wallAngle * RAD;
	double facing = std::cos(h - a); // 1 = straight at the wall
	if (facing < 0.8) return 99;
	double ahead = (wall - (robot.x * std::sin(a) + robot.y * std::cos(a))) / facing; // center to the wall, the way it faces
	double hitX = robot.x + ahead * std::sin(h), hitY = robot.y + ahead * std::cos(h);
	double along = hitX * std::cos(a) - hitY * std::sin(a); // where on the wall it points
	return std::abs(along) < halfBar ? static_cast<float>(ahead - halfLength) : 99;
}

/** What one wall distance sensor says: the robot's true x or y. */
struct WallFix {
		bool x = false, y = false; // which one it found (neither = not square to a wall)
		double value = 0;
};

/** A distance sensor sitting at (`sensorX` right, `sensorY` forward) of the center and pointing `facing` degrees from
 * the front reads `inches` to a wall. Only counts within `maxAngle` of square to the wall. */
inline WallFix wallFix(double heading, float sensorX, float sensorY, float facing, double inches, double wall, double maxAngle) {
	double t = heading * RAD;
	double sx = sensorX * std::cos(t) + sensorY * std::sin(t), sy = -sensorX * std::sin(t) + sensorY * std::cos(t);
	for (int side = 0; side < 4; side++) { // 0 far (+Y), 1 right (+X), 2 near (-Y), 3 left (-X)
		double off = wrap(heading + facing - side * 90.0);
		if (std::abs(off) > maxAngle) continue;
		double along = inches * std::cos(off * RAD);
		double at = side < 2 ? wall - along : along - wall;
		if (side % 2 == 0) return {false, true, at - sy};
		return {true, false, at - sx};
	}
	return {};
}

} // namespace mlib

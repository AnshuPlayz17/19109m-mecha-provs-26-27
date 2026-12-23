#pragma once

#include <algorithm>
#include <cmath>

/** Where the robot may not go in a 15 s match auto. Only the planner and the tests use this, not the robot. */
namespace zone {
enum : int {
	OUR_SIDE = 1,       // stay behind the Autonomous Line (the diagonal through the clusters)
	PARTNER_CORNER = 2, // a partner that only leaves the wall: 18 x 18 in, x 27 to 45, up to y -51.4
	LEFT_HALF = 4,      // the partner works around Goal 3: stay on the Goal 2 side of the other diagonal (7.5 in over is ok: it drives down the line, so the partner stays off the line)
	BOTTOM_HALF = 8,    // the same, turned around
};

/** Inches the robot (13 x 14.5 with the claw sticking out 5.7 at the back) is over the edge of its zone; 0 or less = fine. `c`, `s`: cos and sin of the heading. */
inline double over(int zones, double x, double y, double c, double s) {
	const double R2 = 1.41421;
	double most = -99, tx = x - 12.95 * s, ty = y - 12.95 * c; // the tip of the claw
	bool atMiddle = tx * tx + ty * ty < 9; // scoring on the middle goal: the claw hangs over it, that's not touching the other side
	if (zones & OUR_SIDE) most = std::max({most, (x + y + 6.5 * std::abs(c - s) + 7.25 * std::abs(c + s)) / R2 + 0.5, atMiddle ? -99 : (tx + ty) / R2 + 0.5});
	if (zones & LEFT_HALF) most = std::max({most, (x - y + 6.5 * std::abs(c + s) + 7.25 * std::abs(c - s)) / R2 - 7.5, (tx - ty) / R2 - 7.5});
	if (zones & BOTTOM_HALF) most = std::max({most, (y - x + 6.5 * std::abs(c + s) + 7.25 * std::abs(c - s)) / R2 - 7.5, (ty - tx) / R2 - 7.5});
	if (zones & PARTNER_CORNER) {
		const double L = 27, R = 45, T = -51.4, KEEP = 1.5;
		auto near = [&](double px, double py) { // a point of the robot and the partner's box
			double dx = std::max({L - px, px - R, 0.0}), dy = std::max(py - T, 0.0);
			most = std::max(most, KEEP - std::hypot(dx, dy));
		};
		for (int a = -1; a <= 1; a++) for (int b = -1; b <= 1; b++) near(x + 6.5 * a * c + 7.25 * b * s, y - 6.5 * a * s + 7.25 * b * c);
		near(tx + 2.5 * c, ty - 2.5 * s), near(tx - 2.5 * c, ty + 2.5 * s);
		for (double px : {L, R}) { // the partner's corners and our sides
			double dx = px - x, dy = T - y, side = std::max(std::abs(dx * c - dy * s) - 6.5, 0.0), ahead = std::max(std::abs(dx * s + dy * c) - 7.25, 0.0);
			most = std::max(most, KEEP - std::hypot(side, ahead));
		}
	}
	return most;
}
} // namespace zone

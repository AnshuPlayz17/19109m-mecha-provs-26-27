#pragma once

#include <cmath>

// Where the claw is, and where it has to be to put a piece on a goal. Only math; the numbers are in include/config.hpp.
namespace mlib {

/** The 4-bar: the claw's middle goes round on a circle. Angles from the start (0 = tucked in), inches. */
struct ArmShape {
	double LEVEL_DEG = 74.6;     // the bars are level here
	double BAR_IN = 8;           // how long the bars are
	double LEVEL_HEIGHT = 9.75;  // claw middle above the floor there, lift down
	double LEVEL_REACH = 11.42;  // ... and behind the turning center

	double height(double degrees, double lift) const { return LEVEL_HEIGHT + BAR_IN * std::sin((degrees - LEVEL_DEG) * M_PI / 180) + lift; }
	double reach(double degrees) const { return LEVEL_REACH - BAR_IN * (1 - std::cos((degrees - LEVEL_DEG) * M_PI / 180)); }
	/** The lift height that keeps the claw as high as it is now when the 4-bar goes to `degrees`. Under 0 = not possible. */
	double liftToStay(double now, double lift, double degrees) const { return height(now, lift) - height(degrees, 0); }
};

/** The claw's middle to let go of the first pin and the first cup on a goal. */
struct GoalHeights {
	double PIN = 0, CUP = 0;
	double NEXT = 6.7; // each pin and cup that is already on it

	/** `pieces` already on the goal (pins and cups; a pin goes first). */
	double claw(int pieces) const { return (pieces % 2 == 0 ? PIN : CUP) + NEXT * (pieces / 2); }
};

/** How to get the claw's middle to a height: 4-bar low or high, and the lift. */
struct ArmPose {
	bool high = false;
	double lift = 0;
	bool reaches = false;
};
inline ArmPose poseFor(double claw, const ArmShape& arm, double lowDeg, double highDeg, double travel) {
	double up = arm.height(highDeg, 0);
	ArmPose p;
	p.high = claw >= up;
	p.lift = claw - (p.high ? up : arm.height(lowDeg, 0));
	p.reaches = p.lift >= 0 && p.lift <= travel;
	return p;
}

} // namespace mlib

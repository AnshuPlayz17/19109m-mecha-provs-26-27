#pragma once

#include "mlib/geometry.hpp"
#include "mlib/path.hpp"

/** One stop of a planned skills run (include/skills183.hpp, include/skills188.hpp). No PROS in here, so the tests drive the same routes. */
struct PlanStep {
		char act; // H toggle, S score, G grab a line stack (claw), W grab a wall stack (claw), I intake a stack, C intake a cluster pin, L match load
		float x, y, heading; // where the robot stops
		int goal; // 0 Goal 2, 1 Goal 3, 2 tall, 3 left short, 4 bottom-right short
		float tx, ty, reach; // what it touches there, and how far that is from the robot's middle (+ behind, - in front)
		float planned; // s: when this step should be finished
		mlib::Leg leg; // how to drive here
		/** Which way it leaves / arrives: 1 forwards, -1 backwards. */
		int leaves() const { return act == 'H' || act == 'I' || act == 'C' ? -1 : 1; }
		int arrives() const { return act == 'H' || act == 'I' || act == 'C' ? 1 : -1; }
};

#pragma once

#include "mlib/geometry.hpp"
#include "mlib/path.hpp"

#include "zone.hpp"

/** One stop of a planned run (include/routes/). No PROS in here, so the tests drive the same routes. */
struct PlanStep {
		char act; // H toggle, S score, G grab a line stack (claw), W grab a wall stack (claw), I intake a stack, C intake a cluster pin, L match load, M just drive there (the end)
		float x, y, heading; // where the robot stops
		int goal; // 0 Goal 2, 1 Goal 3, 2 tall, 3 left short, 4 bottom-right short
		float tx, ty, reach; // what it touches there, and how far that is from the robot's middle (+ behind, - in front)
		float planned; // s: when this step should be finished
		mlib::Leg leg; // how to drive here
		/** Which way it leaves / arrives: 1 forwards, -1 backwards. */
		int leaves() const { return act == 'H' || act == 'I' || act == 'C' ? -1 : 1; }
		int arrives() const { return act == 'M' || act == 'H' || act == 'I' || act == 'C' ? 1 : -1; }
};

/** A whole planned run. */
struct PlannedRun {
		const char* name;
		const PlanStep* steps;
		int count;
		float grip;   // in/s^2 sideways: how fast it takes curves
		float cruise; // in/s: never faster than this
		bool match;   // 15 s match auto (the short goals start with a pin), not a 60 s skills run
		int must;     // this many steps have to fit in the time; what's after that is extra
		int zones;    // where it may not go (include/zone.hpp); only for the planner and the tests
};

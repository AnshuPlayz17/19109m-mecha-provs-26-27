#pragma once

#include "../plan_step.hpp"

// The B2 route. MADE BY docs/planner/make_code.py from docs/planner/L2.plan and .legs: change those, not this file.
// 4 on Goal 3 (with the pin the short goals start with). Red side.

inline constexpr PlanStep STEPS_B2[] = {
	{'H', -9.00f, -63.50f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // bottom toggle (start)
	{'S', -15.43f, -55.26f, 132.45f, 1, -23.8f, -47.6f, 11.35f, 1.22f, {0.00f, 0.0f, false, 0.0f, 0.161f, 0.601f}}, // G3 piece 1
	{'W', -17.68f, -60.07f, 33.86f, -1, -24.0f, -69.5f, 11.35f, 2.18f, {2.40f, 130.4f, false, 0.0f, 0.326f, 0.169f}}, // stack B
	{'S', -19.41f, -58.07f, 157.24f, 1, -23.8f, -47.6f, 11.35f, 3.05f, {0.00f, 0.0f, false, 0.0f, 0.378f, 0.358f}}, // G3 piece 2
	{'G', -37.80f, -53.33f, 120.32f, -1, -47.6f, -47.6f, 11.35f, 4.37f, {2.48f, 154.3f, false, 0.0f, 0.104f, 0.700f}}, // stack CS
	{'S', -15.80f, -55.65f, 135.18f, 1, -23.8f, -47.6f, 11.35f, 6.11f, {27.74f, 86.4f, false, 0.0f, 0.303f, 0.483f}}, // G3 piece 3
	{'I', -18.41f, -31.56f, -34.81f, -1, -23.8f, -23.8f, -9.45f, 7.76f, {1.78f, 135.6f, false, 0.0f, 0.460f, 0.126f}}, // stack FS
	{'S', -20.00f, -36.90f, 19.56f, 1, -23.8f, -47.6f, 11.35f, 9.09f, {0.00f, 0.0f, true, -3.5f, 0.700f, 0.381f}}, // G3 piece 4
};
inline constexpr PlannedRun RUN_B2 {"B2", STEPS_B2, sizeof(STEPS_B2) / sizeof(PlanStep), 38, 74, true, 8, zone::OUR_SIDE | zone::BOTTOM_HALF};

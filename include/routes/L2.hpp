#pragma once

#include "../plan_step.hpp"

// The L2 route. MADE BY docs/planner/make_code.py from docs/planner/L2.plan and .legs: change those, not this file.
// 4 on Goal 2 (with the pin the short goals start with). Red side.

inline constexpr PlanStep STEPS_L2[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -55.26f, -15.43f, -42.45f, 0, -47.6f, -23.8f, 11.35f, 1.22f, {0.00f, -165.6f, false, -1.6f, 0.161f, 0.601f}}, // G2 piece 1
	{'W', -60.07f, -17.68f, 56.14f, -1, -69.5f, -24.0f, 11.35f, 2.18f, {2.40f, -40.4f, false, 13.8f, 0.326f, 0.169f}}, // stack C
	{'S', -58.07f, -19.41f, -67.24f, 0, -47.6f, -23.8f, 11.35f, 3.05f, {0.00f, 65.2f, false, 178.0f, 0.378f, 0.358f}}, // G2 piece 2
	{'G', -53.33f, -37.80f, -30.32f, -1, -47.6f, -47.6f, 11.35f, 4.37f, {2.48f, -64.3f, false, 25.5f, 0.104f, 0.700f}}, // stack CS
	{'S', -55.65f, -15.80f, -45.18f, 0, -47.6f, -23.8f, 11.35f, 6.11f, {27.74f, 3.6f, false, 11.0f, 0.303f, 0.483f}}, // G2 piece 3
	{'I', -31.56f, -18.41f, 124.81f, -1, -23.8f, -23.8f, -9.45f, 7.76f, {1.78f, -45.6f, false, 69.7f, 0.460f, 0.126f}}, // stack FS
	{'S', -36.90f, -20.00f, 70.44f, 0, -47.6f, -23.8f, 11.35f, 9.09f, {0.00f, 157.8f, true, 93.5f, 0.700f, 0.381f}}, // G2 piece 4
};
inline constexpr PlannedRun RUN_L2 {"L2", STEPS_L2, sizeof(STEPS_L2) / sizeof(PlanStep), 38, 74, true, 8, zone::OUR_SIDE | zone::LEFT_HALF};

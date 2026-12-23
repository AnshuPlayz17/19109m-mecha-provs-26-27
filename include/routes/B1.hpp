#pragma once

#include "../plan_step.hpp"

// The B1 route. MADE BY docs/planner/make_code.py from docs/planner/L1.plan and .legs: change those, not this file.
// 1 on Goal 3 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_B1[] = {
	{'H', -9.00f, -63.50f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // bottom toggle (start)
	{'S', -13.97f, -53.27f, 120.00f, 1, -23.8f, -47.6f, 11.35f, 1.30f, {1.24f, 161.8f, false, 0.0f, 0.562f, 0.240f}}, // G3 piece 1
	{'M', -10.51f, -55.27f, 120.00f, -1, 0.0f, 0.0f, 0.00f, 1.60f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // move out
};
inline constexpr PlannedRun RUN_B1 {"B1", STEPS_B1, sizeof(STEPS_B1) / sizeof(PlanStep), 45, 74, true, 3, zone::OUR_SIDE | zone::BOTTOM_HALF};

#pragma once

#include "../plan_step.hpp"

// The L1 route. MADE BY docs/planner/make_code.py from docs/planner/L1.plan and .legs: change those, not this file.
// 1 on Goal 2 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_L1[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -53.27f, -13.97f, -30.00f, 0, -47.6f, -23.8f, 11.35f, 1.30f, {1.24f, -71.8f, false, 0.0f, 0.562f, 0.240f}}, // G2 piece 1
	{'M', -55.27f, -10.51f, -30.00f, -1, 0.0f, 0.0f, 0.00f, 1.60f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // move out
};
inline constexpr PlannedRun RUN_L1 {"L1", STEPS_L1, sizeof(STEPS_L1) / sizeof(PlanStep), 45, 74, true, 3, zone::OUR_SIDE | zone::LEFT_HALF};

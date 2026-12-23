#pragma once

#include "../plan_step.hpp"

// The B3 route. MADE BY docs/planner/make_code.py from docs/planner/L3.plan and .legs: change those, not this file.
// 3 on Goal 3 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_B3[] = {
	{'H', -9.00f, -63.50f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // bottom toggle (start)
	{'S', -14.83f, -54.55f, 127.79f, 1, -23.8f, -47.6f, 11.35f, 1.20f, {0.07f, 0.0f, false, 0.0f, 0.272f, 0.182f}}, // G3 piece 1
	{'G', -17.90f, -33.49f, 148.67f, -1, -23.8f, -23.8f, 11.35f, 2.63f, {3.60f, 131.8f, true, 137.8f, 0.141f, 0.649f}}, // stack FS
	{'S', -21.14f, -36.57f, 13.54f, 1, -23.8f, -47.6f, 11.35f, 3.57f, {0.22f, 151.1f, false, 0.0f, 0.396f, 0.286f}}, // G3 piece 2
	{'G', -38.08f, -41.42f, 56.98f, -1, -47.6f, -47.6f, 11.35f, 4.90f, {3.69f, 17.3f, false, 0.0f, 0.151f, 0.515f}}, // stack CS
	{'S', -34.47f, -43.73f, -70.06f, 1, -23.8f, -47.6f, 11.35f, 5.86f, {0.00f, 0.0f, false, 0.0f, 0.305f, 0.214f}}, // G3 piece 3
};
inline constexpr PlannedRun RUN_B3 {"B3", STEPS_B3, sizeof(STEPS_B3) / sizeof(PlanStep), 45, 74, true, 6, zone::OUR_SIDE | zone::BOTTOM_HALF};

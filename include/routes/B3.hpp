#pragma once

#include "../plan_step.hpp"

// The B3 route. MADE BY docs/planner/make_code.py from docs/planner/L3.plan and .legs: change those, not this file.
// 2 on the tall goal, 2 on Goal 3 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_B3[] = {
	{'H', -9.00f, -63.50f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // bottom toggle (start)
	{'S', -14.11f, -53.51f, 121.40f, 1, -23.8f, -47.6f, 11.35f, 1.24f, {0.59f, -180.0f, false, 0.0f, 0.279f, 0.154f}}, // G3 piece 1
	{'G', -17.88f, -33.49f, 148.59f, -1, -23.8f, -23.8f, 11.35f, 2.61f, {2.23f, 122.6f, false, 0.0f, 0.115f, 0.650f}}, // stack FS
	{'S', -7.00f, -10.17f, -145.47f, 2, 0.0f, 0.0f, 12.35f, 3.84f, {0.00f, 0.0f, false, 0.0f, 0.083f, 0.700f}}, // TALL piece 2
	{'I', -39.75f, -42.34f, -123.85f, -1, -47.6f, -47.6f, -9.45f, 5.24f, {11.84f, -139.7f, false, 0.0f, 0.377f, 0.186f}}, // stack CS
	{'S', -33.99f, -42.60f, -63.87f, 1, -23.8f, -47.6f, 11.35f, 6.14f, {3.46f, -75.8f, false, 0.0f, 0.083f, 0.088f}}, // G3 piece 2
};
inline constexpr PlannedRun RUN_B3 {"B3", STEPS_B3, sizeof(STEPS_B3) / sizeof(PlanStep), 45, 74, true, 6, zone::OUR_SIDE | zone::BOTTOM_HALF};

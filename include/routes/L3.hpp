#pragma once

#include "../plan_step.hpp"

// The L3 route. MADE BY docs/planner/make_code.py from docs/planner/L3.plan and .legs: change those, not this file.
// 2 on the tall goal, 2 on Goal 2 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_L3[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -53.51f, -14.11f, -31.40f, 0, -47.6f, -23.8f, 11.35f, 1.24f, {0.59f, -90.0f, false, -75.3f, 0.279f, 0.154f}}, // G2 piece 1
	{'G', -33.49f, -17.88f, -58.59f, -1, -23.8f, -23.8f, 11.35f, 2.61f, {2.23f, -32.6f, false, -173.0f, 0.115f, 0.650f}}, // stack FS
	{'S', -10.17f, -7.00f, -124.53f, 2, 0.0f, 0.0f, 12.35f, 3.84f, {0.00f, -76.2f, false, 139.5f, 0.083f, 0.700f}}, // TALL piece 2
	{'I', -42.34f, -39.75f, -146.15f, -1, -47.6f, -47.6f, -9.45f, 5.24f, {11.84f, -130.3f, false, 76.5f, 0.377f, 0.186f}}, // stack CS
	{'S', -42.60f, -33.99f, 153.87f, 0, -47.6f, -23.8f, 11.35f, 6.14f, {3.46f, 165.8f, false, 101.1f, 0.083f, 0.088f}}, // G2 piece 2
};
inline constexpr PlannedRun RUN_L3 {"L3", STEPS_L3, sizeof(STEPS_L3) / sizeof(PlanStep), 45, 74, true, 6, zone::OUR_SIDE | zone::LEFT_HALF};

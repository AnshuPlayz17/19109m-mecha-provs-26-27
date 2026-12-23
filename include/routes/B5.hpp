#pragma once

#include "../plan_step.hpp"

// The B5 route. MADE BY docs/planner/make_code.py from docs/planner/L5.plan and .legs: change those, not this file.
// 2 on the tall goal, 3 on Goal 3 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_B5[] = {
	{'H', -9.00f, -63.50f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // bottom toggle (start)
	{'S', -14.89f, -54.63f, 128.25f, 1, -23.8f, -47.6f, 11.35f, 1.21f, {0.00f, 0.0f, false, 0.0f, 0.245f, 0.175f}}, // G3 piece 1
	{'G', -4.85f, -34.06f, -154.68f, -1, 0.0f, -23.8f, 11.35f, 2.58f, {2.47f, 128.9f, false, 0.0f, 0.130f, 0.050f}}, // stack MB
	{'S', -3.03f, -11.97f, -165.81f, 2, 0.0f, 0.0f, 12.35f, 3.60f, {0.00f, 0.0f, true, -152.1f, 0.307f, 0.160f}}, // TALL piece 2
	{'G', -13.73f, -18.57f, 62.54f, -1, -23.8f, -23.8f, 11.35f, 4.89f, {2.45f, -163.9f, false, 0.0f, 0.238f, 0.375f}}, // stack FS
	{'S', -23.78f, -36.25f, 0.09f, 1, -23.8f, -47.6f, 11.35f, 5.98f, {0.00f, 0.0f, false, 0.0f, 0.185f, 0.141f}}, // G3 piece 2
	{'G', -37.69f, -42.07f, 60.87f, -1, -47.6f, -47.6f, 11.35f, 7.22f, {2.41f, 4.0f, false, 0.0f, 0.104f, 0.439f}}, // stack CS
	{'S', -34.59f, -44.07f, -71.89f, 1, -23.8f, -47.6f, 11.35f, 8.15f, {0.00f, 0.0f, false, 0.0f, 0.641f, 0.316f}}, // G3 piece 3
};
inline constexpr PlannedRun RUN_B5 {"B5", STEPS_B5, sizeof(STEPS_B5) / sizeof(PlanStep), 45, 74, true, 8, zone::OUR_SIDE | zone::BOTTOM_HALF};

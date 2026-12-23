#pragma once

#include "../plan_step.hpp"

// The L5 route. MADE BY docs/planner/make_code.py from docs/planner/L5.plan and .legs: change those, not this file.
// 2 on the tall goal, 3 on Goal 2 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_L5[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -54.63f, -14.89f, -38.25f, 0, -47.6f, -23.8f, 11.35f, 1.21f, {0.00f, -33.8f, false, 117.2f, 0.245f, 0.175f}}, // G2 piece 1
	{'G', -34.06f, -4.85f, -115.32f, -1, -23.8f, 0.0f, 11.35f, 2.58f, {2.47f, -38.9f, false, -35.7f, 0.130f, 0.050f}}, // stack ML
	{'S', -11.97f, -3.03f, -104.19f, 2, 0.0f, 0.0f, 12.35f, 3.60f, {0.00f, -110.3f, true, -117.9f, 0.307f, 0.160f}}, // TALL piece 2
	{'G', -18.57f, -13.73f, 27.46f, -1, -23.8f, -23.8f, 11.35f, 4.89f, {2.45f, -106.1f, false, -0.5f, 0.238f, 0.375f}}, // stack FS
	{'S', -36.25f, -23.78f, 89.91f, 0, -47.6f, -23.8f, 11.35f, 5.98f, {0.00f, 69.5f, false, 49.9f, 0.185f, 0.141f}}, // G2 piece 2
	{'G', -42.07f, -37.69f, 29.13f, -1, -47.6f, -47.6f, 11.35f, 7.22f, {2.41f, 86.0f, false, 41.3f, 0.104f, 0.439f}}, // stack CS
	{'S', -44.07f, -34.59f, 161.89f, 0, -47.6f, -23.8f, 11.35f, 8.15f, {0.00f, 46.4f, false, 8.0f, 0.641f, 0.316f}}, // G2 piece 3
};
inline constexpr PlannedRun RUN_L5 {"L5", STEPS_L5, sizeof(STEPS_L5) / sizeof(PlanStep), 45, 74, true, 8, zone::OUR_SIDE | zone::LEFT_HALF};

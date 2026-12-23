#pragma once

#include "../plan_step.hpp"

// The A5 route. MADE BY docs/planner/make_code.py from docs/planner/A5.plan and .legs: change those, not this file.
// 2 on the left short goal, 2 on Goal 2 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_A5[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -54.59f, -14.86f, -38.01f, 0, -47.6f, -23.8f, 11.35f, 1.26f, {0.50f, -90.0f, false, -77.7f, 0.361f, 0.232f}}, // G2 piece 1
	{'W', -60.20f, -17.49f, 54.98f, -1, -69.5f, -24.0f, 11.35f, 2.26f, {2.26f, -37.9f, false, 148.8f, 0.169f, 0.665f}}, // stack C
	{'S', -49.21f, -12.57f, -8.17f, 0, -47.6f, -23.8f, 11.35f, 3.82f, {16.89f, 50.1f, false, 146.2f, 0.700f, 0.494f}}, // G2 piece 2
	{'I', -61.56f, 18.87f, -57.12f, -1, -69.5f, 24.0f, -9.45f, 5.18f, {4.64f, -10.1f, false, -36.5f, 0.502f, 0.083f}}, // stack A
	{'S', -58.08f, 19.45f, -112.54f, 3, -47.6f, 23.8f, 11.35f, 6.16f, {0.00f, -73.6f, false, -126.7f, 0.310f, 0.361f}}, // LS piece 2
};
inline constexpr PlannedRun RUN_A5 {"A5", STEPS_A5, sizeof(STEPS_A5) / sizeof(PlanStep), 30, 45, true, 6, zone::OUR_SIDE | zone::LEFT_HALF};

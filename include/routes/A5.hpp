#pragma once

#include "../plan_step.hpp"

// The A5 route. MADE BY docs/planner/make_code.py from docs/planner/A5.plan and .legs: change those, not this file.
// 2 on the left short goal, 2 on Goal 2 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_A5[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -55.57f, -15.72f, -44.58f, 0, -47.6f, -23.8f, 11.35f, 1.24f, {0.18f, -83.2f, false, 51.7f, 0.239f, 0.275f}}, // G2 piece 1
	{'W', -60.47f, -17.13f, 52.75f, -1, -69.5f, -24.0f, 11.35f, 2.20f, {2.55f, -43.0f, false, 75.8f, 0.307f, 0.454f}}, // stack C
	{'S', -57.90f, -19.03f, -65.16f, 0, -47.6f, -23.8f, 11.35f, 3.07f, {0.00f, 66.8f, false, -9.0f, 0.424f, 0.454f}}, // G2 piece 2
	{'W', -61.27f, 16.19f, 133.51f, -1, -69.5f, 24.0f, 11.35f, 5.01f, {1.99f, -63.3f, false, 133.5f, 0.153f, 0.172f}}, // stack A
	{'S', -57.69f, 18.60f, -117.26f, 3, -47.6f, 23.8f, 11.35f, 5.90f, {0.00f, 168.0f, false, -179.5f, 0.178f, 0.527f}}, // LS piece 2
};
inline constexpr PlannedRun RUN_A5 {"A5", STEPS_A5, sizeof(STEPS_A5) / sizeof(PlanStep), 30, 45, true, 6, zone::OUR_SIDE | zone::LEFT_HALF};

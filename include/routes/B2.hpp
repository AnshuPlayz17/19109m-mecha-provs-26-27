#pragma once

#include "../plan_step.hpp"

// The B2 route. MADE BY docs/planner/make_code.py from docs/planner/L2.plan and .legs: change those, not this file.
// 4 on Goal 3 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_B2[] = {
	{'H', -9.00f, -63.50f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // bottom toggle (start)
	{'S', -15.07f, -54.85f, 129.69f, 1, -23.8f, -47.6f, 11.35f, 1.20f, {0.00f, 0.0f, false, 0.0f, 0.127f, 0.660f}}, // G3 piece 1
	{'W', -17.68f, -60.07f, 33.82f, -1, -24.0f, -69.5f, 11.35f, 2.17f, {2.83f, 131.1f, false, 0.0f, 0.372f, 0.233f}}, // stack B
	{'S', -19.56f, -58.13f, 158.08f, 1, -23.8f, -47.6f, 11.35f, 3.01f, {0.00f, 0.0f, false, 0.0f, 0.677f, 0.327f}}, // G3 piece 2
	{'G', -37.79f, -53.30f, 120.17f, -1, -47.6f, -47.6f, 11.35f, 4.35f, {2.12f, 155.9f, false, 0.0f, 0.075f, 0.606f}}, // stack CS
	{'S', -16.00f, -55.85f, 136.62f, 1, -23.8f, -47.6f, 11.35f, 6.07f, {28.87f, 89.9f, false, 0.0f, 0.259f, 0.270f}}, // G3 piece 3
	{'I', -18.21f, -31.42f, -36.28f, -1, -23.8f, -23.8f, -9.45f, 7.70f, {1.78f, 133.3f, false, 0.0f, 0.375f, 0.250f}}, // stack FS
	{'S', -18.50f, -37.56f, 27.81f, 1, -23.8f, -47.6f, 11.35f, 9.03f, {0.85f, -39.4f, true, 5.2f, 0.227f, 0.499f}}, // G3 piece 4
};
inline constexpr PlannedRun RUN_B2 {"B2", STEPS_B2, sizeof(STEPS_B2) / sizeof(PlanStep), 45, 74, true, 8, zone::OUR_SIDE | zone::BOTTOM_HALF};

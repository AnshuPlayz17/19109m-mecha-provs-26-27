#pragma once

#include "../plan_step.hpp"

// The L2 route. MADE BY docs/planner/make_code.py from docs/planner/L2.plan and .legs: change those, not this file.
// 4 on Goal 2 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_L2[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -54.85f, -15.07f, -39.69f, 0, -47.6f, -23.8f, 11.35f, 1.20f, {0.00f, -86.5f, false, -19.7f, 0.127f, 0.660f}}, // G2 piece 1
	{'W', -60.07f, -17.68f, 56.18f, -1, -69.5f, -24.0f, 11.35f, 2.17f, {2.83f, -41.1f, false, 7.8f, 0.372f, 0.233f}}, // stack C
	{'S', -58.13f, -19.56f, -68.08f, 0, -47.6f, -23.8f, 11.35f, 3.01f, {0.00f, 142.3f, false, 159.9f, 0.677f, 0.327f}}, // G2 piece 2
	{'G', -53.30f, -37.79f, -30.17f, -1, -47.6f, -47.6f, 11.35f, 4.35f, {2.12f, -65.9f, false, 55.5f, 0.075f, 0.606f}}, // stack CS
	{'S', -55.85f, -16.00f, -46.62f, 0, -47.6f, -23.8f, 11.35f, 6.07f, {28.87f, 0.1f, false, -4.4f, 0.259f, 0.270f}}, // G2 piece 3
	{'I', -31.42f, -18.21f, 126.28f, -1, -23.8f, -23.8f, -9.45f, 7.70f, {1.78f, -43.3f, false, 79.4f, 0.375f, 0.250f}}, // stack FS
	{'S', -37.56f, -18.50f, 62.19f, 0, -47.6f, -23.8f, 11.35f, 9.03f, {0.85f, 129.4f, true, 84.8f, 0.227f, 0.499f}}, // G2 piece 4
};
inline constexpr PlannedRun RUN_L2 {"L2", STEPS_L2, sizeof(STEPS_L2) / sizeof(PlanStep), 45, 74, true, 8, zone::OUR_SIDE | zone::LEFT_HALF};

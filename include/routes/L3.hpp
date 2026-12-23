#pragma once

#include "../plan_step.hpp"

// The L3 route. MADE BY docs/planner/make_code.py from docs/planner/L3.plan and .legs: change those, not this file.
// 3 on Goal 2 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_L3[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -54.55f, -14.83f, -37.79f, 0, -47.6f, -23.8f, 11.35f, 1.20f, {0.07f, -77.7f, false, -49.5f, 0.272f, 0.182f}}, // G2 piece 1
	{'G', -33.49f, -17.90f, -58.67f, -1, -23.8f, -23.8f, 11.35f, 2.63f, {3.60f, -41.8f, true, -47.8f, 0.141f, 0.649f}}, // stack FS
	{'S', -36.57f, -21.14f, 76.46f, 0, -47.6f, -23.8f, 11.35f, 3.57f, {0.22f, -61.1f, false, 43.7f, 0.396f, 0.286f}}, // G2 piece 2
	{'G', -41.42f, -38.08f, 33.02f, -1, -47.6f, -47.6f, 11.35f, 4.90f, {3.69f, 72.7f, false, 50.5f, 0.151f, 0.515f}}, // stack CS
	{'S', -43.73f, -34.47f, 160.06f, 0, -47.6f, -23.8f, 11.35f, 5.86f, {0.00f, 28.5f, false, -67.0f, 0.305f, 0.214f}}, // G2 piece 3
};
inline constexpr PlannedRun RUN_L3 {"L3", STEPS_L3, sizeof(STEPS_L3) / sizeof(PlanStep), 45, 74, true, 6, zone::OUR_SIDE | zone::LEFT_HALF};

#pragma once

#include "../plan_step.hpp"

// The B5 route. MADE BY docs/planner/make_code.py from docs/planner/L5.plan and .legs: change those, not this file.
// 2 on the tall goal, 3 on Goal 3 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_B5[] = {
	{'H', -9.00f, -63.50f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // bottom toggle (start)
	{'S', -15.22f, -55.03f, 130.92f, 1, -23.8f, -47.6f, 11.35f, 1.21f, {0.00f, 0.0f, false, 0.0f, 0.253f, 0.451f}}, // G3 piece 1
	{'G', -5.05f, -33.96f, -153.56f, -1, 0.0f, -23.8f, 11.35f, 2.60f, {2.60f, 131.1f, false, 0.0f, 0.082f, 0.490f}}, // stack MB
	{'S', -3.91f, -11.71f, -161.54f, 2, 0.0f, 0.0f, 12.35f, 3.68f, {0.00f, 0.0f, false, 0.0f, 0.262f, 0.169f}}, // TALL piece 2
	{'I', -14.43f, -22.55f, -97.63f, -1, -23.8f, -23.8f, -9.45f, 4.73f, {0.10f, 0.0f, false, 0.0f, 0.103f, 0.488f}}, // stack FS
	{'S', -18.27f, -37.69f, 29.14f, 1, -23.8f, -47.6f, 11.35f, 5.96f, {0.00f, 0.0f, false, 0.0f, 0.230f, 0.137f}}, // G3 piece 2
	{'I', -39.14f, -43.40f, -116.42f, -1, -47.6f, -47.6f, -9.45f, 7.50f, {1.58f, 30.6f, false, 0.0f, 0.234f, 0.329f}}, // stack CS
	{'S', -34.58f, -44.04f, -71.74f, 1, -23.8f, -47.6f, 11.35f, 8.61f, {0.00f, 0.0f, false, 0.0f, 0.092f, 0.389f}}, // G3 piece 3
};
inline constexpr PlannedRun RUN_B5 {"B5", STEPS_B5, sizeof(STEPS_B5) / sizeof(PlanStep), 45, 74, true, 8, zone::OUR_SIDE | zone::BOTTOM_HALF};

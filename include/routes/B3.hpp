#pragma once

#include "../plan_step.hpp"

// The B3 route. MADE BY docs/planner/make_code.py from docs/planner/L3.plan and .legs: change those, not this file.
// 3 on Goal 3 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_B3[] = {
	{'H', -9.00f, -63.50f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // bottom toggle (start)
	{'S', -14.39f, -53.94f, 123.97f, 1, -23.8f, -47.6f, 11.35f, 1.25f, {0.00f, 0.0f, false, 0.0f, 0.457f, 0.215f}}, // G3 piece 1
	{'G', -17.70f, -33.37f, 147.51f, -1, -23.8f, -23.8f, 11.35f, 2.73f, {5.63f, 130.7f, false, 0.0f, 0.160f, 0.499f}}, // stack FS
	{'S', -20.14f, -36.86f, 18.84f, 1, -23.8f, -47.6f, 11.35f, 3.70f, {0.00f, 0.0f, false, 0.0f, 0.409f, 0.248f}}, // G3 piece 2
	{'I', -39.72f, -42.38f, -123.52f, -1, -47.6f, -47.6f, -9.45f, 5.24f, {1.37f, 24.6f, false, 0.0f, 0.244f, 0.463f}}, // stack CS
	{'S', -33.23f, -41.28f, -56.15f, 1, -23.8f, -47.6f, 11.35f, 6.35f, {1.12f, -120.9f, false, 0.0f, 0.097f, 0.337f}}, // G3 piece 3
};
inline constexpr PlannedRun RUN_B3 {"B3", STEPS_B3, sizeof(STEPS_B3) / sizeof(PlanStep), 45, 74, true, 6, zone::OUR_SIDE | zone::BOTTOM_HALF};

#pragma once

#include "../plan_step.hpp"

// The L3 route. MADE BY docs/planner/make_code.py from docs/planner/L3.plan and .legs: change those, not this file.
// 3 on Goal 2 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_L3[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -53.94f, -14.39f, -33.97f, 0, -47.6f, -23.8f, 11.35f, 1.25f, {0.00f, -91.1f, false, 12.9f, 0.457f, 0.215f}}, // G2 piece 1
	{'G', -33.37f, -17.70f, -57.51f, -1, -23.8f, -23.8f, 11.35f, 2.73f, {5.63f, -40.7f, false, -47.2f, 0.160f, 0.499f}}, // stack FS
	{'S', -36.86f, -20.14f, 71.16f, 0, -47.6f, -23.8f, 11.35f, 3.70f, {0.00f, 20.0f, false, 118.0f, 0.409f, 0.248f}}, // G2 piece 2
	{'I', -42.38f, -39.72f, -146.48f, -1, -47.6f, -47.6f, -9.45f, 5.24f, {1.37f, 65.4f, false, -84.8f, 0.244f, 0.463f}}, // stack CS
	{'S', -41.28f, -33.23f, 146.15f, 0, -47.6f, -23.8f, 11.35f, 6.35f, {1.12f, -149.1f, false, 178.5f, 0.097f, 0.337f}}, // G2 piece 3
};
inline constexpr PlannedRun RUN_L3 {"L3", STEPS_L3, sizeof(STEPS_L3) / sizeof(PlanStep), 45, 74, true, 6, zone::OUR_SIDE | zone::LEFT_HALF};

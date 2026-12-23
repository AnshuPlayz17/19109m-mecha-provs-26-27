#pragma once

#include "../plan_step.hpp"

// The L2 route. MADE BY docs/planner/make_code.py from docs/planner/L2.plan and .legs: change those, not this file.
// 4 on Goal 2 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_L2[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -55.41f, -15.56f, -43.47f, 0, -47.6f, -23.8f, 11.35f, 1.18f, {0.00f, -89.2f, false, -19.7f, 0.265f, 0.206f}}, // G2 piece 1
	{'W', -60.36f, -17.27f, 53.65f, -1, -69.5f, -24.0f, 11.35f, 2.13f, {2.52f, -41.3f, false, 88.1f, 0.505f, 0.352f}}, // stack C
	{'S', -57.90f, -19.03f, -65.13f, 0, -47.6f, -23.8f, 11.35f, 3.01f, {0.26f, 48.7f, false, -102.3f, 0.458f, 0.366f}}, // G2 piece 2
	{'G', -53.48f, -37.89f, -31.21f, -1, -47.6f, -47.6f, 11.35f, 4.44f, {2.38f, -60.6f, true, -23.9f, 0.161f, 0.512f}}, // stack CS
	{'S', -49.52f, -34.99f, -170.25f, 0, -47.6f, -23.8f, 11.35f, 5.40f, {0.00f, -36.7f, false, 118.8f, 0.559f, 0.350f}}, // G2 piece 3
	{'G', -33.25f, -30.09f, -123.67f, -1, -23.8f, -23.8f, 11.35f, 6.73f, {5.39f, -164.8f, false, -39.7f, 0.206f, 0.219f}}, // stack FS
	{'S', -37.14f, -28.21f, 112.89f, 0, -47.6f, -23.8f, 11.35f, 7.81f, {0.00f, -114.2f, false, 74.8f, 0.507f, 0.444f}}, // G2 piece 4
};
inline constexpr PlannedRun RUN_L2 {"L2", STEPS_L2, sizeof(STEPS_L2) / sizeof(PlanStep), 45, 74, true, 8, zone::OUR_SIDE | zone::LEFT_HALF};

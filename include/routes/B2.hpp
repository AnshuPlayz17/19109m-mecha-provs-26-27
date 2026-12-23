#pragma once

#include "../plan_step.hpp"

// The B2 route. MADE BY docs/planner/make_code.py from docs/planner/L2.plan and .legs: change those, not this file.
// 4 on Goal 3 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_B2[] = {
	{'H', -9.00f, -63.50f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // bottom toggle (start)
	{'S', -15.56f, -55.41f, 133.47f, 1, -23.8f, -47.6f, 11.35f, 1.18f, {0.00f, 0.0f, false, 0.0f, 0.265f, 0.206f}}, // G3 piece 1
	{'W', -17.27f, -60.36f, 36.35f, -1, -24.0f, -69.5f, 11.35f, 2.13f, {2.52f, 131.3f, false, 0.0f, 0.505f, 0.352f}}, // stack B
	{'S', -19.03f, -57.90f, 155.13f, 1, -23.8f, -47.6f, 11.35f, 3.01f, {0.26f, 41.3f, false, 0.0f, 0.458f, 0.366f}}, // G3 piece 2
	{'G', -37.89f, -53.48f, 121.21f, -1, -47.6f, -47.6f, 11.35f, 4.44f, {2.38f, 150.6f, true, 113.9f, 0.161f, 0.512f}}, // stack CS
	{'S', -34.99f, -49.52f, -99.75f, 1, -23.8f, -47.6f, 11.35f, 5.40f, {0.00f, 0.0f, false, 0.0f, 0.559f, 0.350f}}, // G3 piece 3
	{'G', -30.09f, -33.25f, -146.33f, -1, -23.8f, -23.8f, 11.35f, 6.73f, {5.39f, -105.2f, false, 0.0f, 0.206f, 0.219f}}, // stack FS
	{'S', -28.21f, -37.14f, -22.89f, 1, -23.8f, -47.6f, 11.35f, 7.81f, {0.00f, 0.0f, false, 0.0f, 0.507f, 0.444f}}, // G3 piece 4
};
inline constexpr PlannedRun RUN_B2 {"B2", STEPS_B2, sizeof(STEPS_B2) / sizeof(PlanStep), 45, 74, true, 8, zone::OUR_SIDE | zone::BOTTOM_HALF};

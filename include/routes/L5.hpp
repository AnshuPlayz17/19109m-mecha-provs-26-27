#pragma once

#include "../plan_step.hpp"

// The L5 route. MADE BY docs/planner/make_code.py from docs/planner/L5.plan and .legs: change those, not this file.
// 2 on the tall goal, 3 on Goal 2 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_L5[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -55.03f, -15.22f, -40.92f, 0, -47.6f, -23.8f, 11.35f, 1.21f, {0.00f, -63.7f, false, 13.5f, 0.253f, 0.451f}}, // G2 piece 1
	{'G', -33.96f, -5.05f, -116.44f, -1, -23.8f, 0.0f, 11.35f, 2.60f, {2.60f, -41.1f, false, -66.3f, 0.082f, 0.490f}}, // stack ML
	{'S', -11.71f, -3.91f, -108.46f, 2, 0.0f, 0.0f, 12.35f, 3.68f, {0.00f, -165.0f, false, -69.6f, 0.262f, 0.169f}}, // TALL piece 2
	{'I', -22.55f, -14.43f, -172.37f, -1, -23.8f, -23.8f, -9.45f, 4.73f, {0.10f, -132.2f, false, 55.9f, 0.103f, 0.488f}}, // stack FS
	{'S', -37.69f, -18.27f, 60.86f, 0, -47.6f, -23.8f, 11.35f, 5.96f, {0.00f, -170.7f, false, 27.6f, 0.230f, 0.137f}}, // G2 piece 2
	{'I', -43.40f, -39.14f, -153.58f, -1, -47.6f, -47.6f, -9.45f, 7.50f, {1.58f, 59.4f, false, -168.3f, 0.234f, 0.329f}}, // stack CS
	{'S', -44.04f, -34.58f, 161.74f, 0, -47.6f, -23.8f, 11.35f, 8.61f, {0.00f, -167.0f, false, 171.4f, 0.092f, 0.389f}}, // G2 piece 3
};
inline constexpr PlannedRun RUN_L5 {"L5", STEPS_L5, sizeof(STEPS_L5) / sizeof(PlanStep), 45, 74, true, 8, zone::OUR_SIDE | zone::LEFT_HALF};

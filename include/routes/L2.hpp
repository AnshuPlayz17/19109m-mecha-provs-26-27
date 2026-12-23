#pragma once

#include "../plan_step.hpp"

// The L2 route. MADE BY docs/planner/make_code.py from docs/planner/L2.plan and .legs: change those, not this file.
// 2 on the tall goal, 3 on Goal 2 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_L2[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -54.72f, -14.96f, -38.88f, 0, -47.6f, -23.8f, 11.35f, 1.19f, {0.00f, -85.7f, false, -68.6f, 0.209f, 0.451f}}, // G2 piece 1
	{'W', -60.07f, -17.68f, 56.16f, -1, -69.5f, -24.0f, 11.35f, 2.17f, {2.77f, -40.2f, false, 17.1f, 0.180f, 0.700f}}, // stack C
	{'S', -52.12f, -13.39f, -23.45f, 0, -47.6f, -23.8f, 11.35f, 3.46f, {11.55f, 31.0f, false, -49.5f, 0.544f, 0.382f}}, // G2 piece 2
	{'G', -33.54f, -17.97f, -59.07f, -1, -23.8f, -23.8f, 11.35f, 4.80f, {2.84f, -26.7f, false, -5.7f, 0.128f, 0.668f}}, // stack FS
	{'S', -10.15f, -7.03f, -124.70f, 2, 0.0f, 0.0f, 12.35f, 6.01f, {0.00f, 5.9f, false, -130.4f, 0.158f, 0.347f}}, // TALL piece 2
	{'I', -42.16f, -39.88f, -144.82f, -1, -47.6f, -47.6f, -9.45f, 7.40f, {4.00f, -127.8f, false, -54.1f, 0.454f, 0.069f}}, // stack CS
	{'S', -40.56f, -32.70f, 141.64f, 0, -47.6f, -23.8f, 11.35f, 8.51f, {1.37f, -134.6f, false, -114.9f, 0.301f, 0.415f}}, // G2 piece 3
};
inline constexpr PlannedRun RUN_L2 {"L2", STEPS_L2, sizeof(STEPS_L2) / sizeof(PlanStep), 45, 74, true, 8, zone::OUR_SIDE | zone::LEFT_HALF};

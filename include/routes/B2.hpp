#pragma once

#include "../plan_step.hpp"

// The B2 route. MADE BY docs/planner/make_code.py from docs/planner/L2.plan and .legs: change those, not this file.
// 2 on the tall goal, 3 on Goal 3 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_B2[] = {
	{'H', -9.00f, -63.50f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // bottom toggle (start)
	{'S', -14.96f, -54.72f, 128.88f, 1, -23.8f, -47.6f, 11.35f, 1.19f, {0.00f, 0.0f, false, 0.0f, 0.209f, 0.451f}}, // G3 piece 1
	{'W', -17.68f, -60.07f, 33.84f, -1, -24.0f, -69.5f, 11.35f, 2.17f, {2.77f, 130.2f, false, 0.0f, 0.180f, 0.700f}}, // stack B
	{'S', -13.39f, -52.12f, 113.45f, 1, -23.8f, -47.6f, 11.35f, 3.46f, {11.55f, 59.0f, false, 0.0f, 0.544f, 0.382f}}, // G3 piece 2
	{'G', -17.97f, -33.54f, 149.07f, -1, -23.8f, -23.8f, 11.35f, 4.80f, {2.84f, 116.7f, false, 0.0f, 0.128f, 0.668f}}, // stack FS
	{'S', -7.03f, -10.15f, -145.30f, 2, 0.0f, 0.0f, 12.35f, 6.01f, {0.00f, 0.0f, false, 0.0f, 0.158f, 0.347f}}, // TALL piece 2
	{'I', -39.88f, -42.16f, -125.18f, -1, -47.6f, -47.6f, -9.45f, 7.40f, {4.00f, -142.2f, false, 0.0f, 0.454f, 0.069f}}, // stack CS
	{'S', -32.70f, -40.56f, -51.64f, 1, -23.8f, -47.6f, 11.35f, 8.51f, {1.37f, -135.4f, false, 0.0f, 0.301f, 0.415f}}, // G3 piece 3
};
inline constexpr PlannedRun RUN_B2 {"B2", STEPS_B2, sizeof(STEPS_B2) / sizeof(PlanStep), 45, 74, true, 8, zone::OUR_SIDE | zone::BOTTOM_HALF};

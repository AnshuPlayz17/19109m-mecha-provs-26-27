#pragma once

#include "../plan_step.hpp"

// The B4 route. MADE BY docs/planner/make_code.py from docs/planner/L4.plan and .legs: change those, not this file.
// 2 on the tall goal, 2 on the bottom-right short goal, 3 on Goal 3 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_B4[] = {
	{'H', -9.00f, -63.50f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // bottom toggle (start)
	{'S', -15.18f, -54.98f, 130.59f, 1, -23.8f, -47.6f, 11.35f, 1.20f, {0.00f, 0.0f, false, 0.0f, 0.287f, 0.347f}}, // G3 piece 1
	{'W', -17.68f, -60.07f, 33.82f, -1, -24.0f, -69.5f, 11.35f, 2.16f, {2.27f, 131.3f, false, 0.0f, 0.398f, 0.151f}}, // stack B
	{'S', -12.70f, -49.96f, 102.00f, 1, -23.8f, -47.6f, 11.35f, 3.48f, {14.18f, 41.8f, false, 0.0f, 0.570f, 0.374f}}, // G3 piece 2
	{'I', 19.54f, -61.17f, 151.81f, -1, 24.0f, -69.5f, -9.45f, 4.82f, {7.03f, 103.2f, false, 0.0f, 0.348f, 0.144f}}, // stack D
	{'S', 19.53f, -58.12f, -157.90f, 4, 23.8f, -47.6f, 11.35f, 5.80f, {0.30f, 146.1f, true, 174.8f, 0.223f, 0.255f}}, // BR piece 2
	{'G', -15.16f, -31.15f, 130.39f, -1, -23.8f, -23.8f, 11.35f, 7.56f, {3.94f, -169.6f, false, 0.0f, 0.145f, 0.181f}}, // stack FS
	{'S', -6.93f, -10.23f, -145.89f, 2, 0.0f, 0.0f, 12.35f, 8.77f, {0.33f, 129.7f, false, 0.0f, 0.198f, 0.090f}}, // TALL piece 2
	{'I', -40.08f, -41.87f, -127.32f, -1, -47.6f, -47.6f, -9.45f, 10.16f, {12.45f, -138.1f, false, 0.0f, 0.493f, 0.231f}}, // stack CS
	{'S', -33.12f, -41.12f, -55.20f, 1, -23.8f, -47.6f, 11.35f, 11.27f, {1.84f, -111.2f, false, 0.0f, 0.136f, 0.265f}}, // G3 piece 3
};
inline constexpr PlannedRun RUN_B4 {"B4", STEPS_B4, sizeof(STEPS_B4) / sizeof(PlanStep), 45, 74, true, 10, zone::OUR_SIDE | zone::BOTTOM_HALF};

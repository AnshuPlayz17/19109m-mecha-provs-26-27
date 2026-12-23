#pragma once

#include "../plan_step.hpp"

// The L4 route. MADE BY docs/planner/make_code.py from docs/planner/L4.plan and .legs: change those, not this file.
// 2 on the tall goal, 2 on the left short goal, 3 on Goal 2 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_L4[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -54.98f, -15.18f, -40.59f, 0, -47.6f, -23.8f, 11.35f, 1.20f, {0.00f, -113.0f, false, -17.7f, 0.287f, 0.347f}}, // G2 piece 1
	{'W', -60.07f, -17.68f, 56.18f, -1, -69.5f, -24.0f, 11.35f, 2.16f, {2.27f, -41.3f, false, -142.9f, 0.398f, 0.151f}}, // stack C
	{'S', -49.96f, -12.70f, -12.00f, 0, -47.6f, -23.8f, 11.35f, 3.48f, {14.18f, 48.2f, false, 4.9f, 0.570f, 0.374f}}, // G2 piece 2
	{'I', -61.17f, 19.54f, -61.81f, -1, -69.5f, 24.0f, -9.45f, 4.82f, {7.03f, -13.2f, false, -30.1f, 0.348f, 0.144f}}, // stack A
	{'S', -58.12f, 19.53f, -112.10f, 3, -47.6f, 23.8f, 11.35f, 5.80f, {0.30f, -56.1f, true, -84.8f, 0.223f, 0.255f}}, // LS piece 2
	{'G', -31.15f, -15.16f, -40.39f, -1, -23.8f, -23.8f, 11.35f, 7.56f, {3.94f, -100.4f, false, 81.0f, 0.145f, 0.181f}}, // stack FS
	{'S', -10.23f, -6.93f, -124.11f, 2, 0.0f, 0.0f, 12.35f, 8.77f, {0.33f, -39.7f, false, -46.0f, 0.198f, 0.090f}}, // TALL piece 2
	{'I', -41.87f, -40.08f, -142.68f, -1, -47.6f, -47.6f, -9.45f, 10.16f, {12.45f, -131.9f, false, 6.2f, 0.493f, 0.231f}}, // stack CS
	{'S', -41.12f, -33.12f, 145.20f, 0, -47.6f, -23.8f, 11.35f, 11.27f, {1.84f, -158.8f, false, 3.3f, 0.136f, 0.265f}}, // G2 piece 3
};
inline constexpr PlannedRun RUN_L4 {"L4", STEPS_L4, sizeof(STEPS_L4) / sizeof(PlanStep), 45, 74, true, 10, zone::OUR_SIDE | zone::LEFT_HALF};

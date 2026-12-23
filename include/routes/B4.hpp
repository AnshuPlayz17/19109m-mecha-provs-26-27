#pragma once

#include "../plan_step.hpp"

// The B4 route. MADE BY docs/planner/make_code.py from docs/planner/L4.plan and .legs: change those, not this file.
// 4 on the bottom-right short goal, 2 on Goal 3 (with the pin the short goals start with). Red side.

inline constexpr PlanStep STEPS_B4[] = {
	{'H', -9.00f, -63.50f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // bottom toggle (start)
	{'S', -15.60f, -55.45f, 133.74f, 1, -23.8f, -47.6f, 11.35f, 1.23f, {0.00f, 0.0f, false, 0.0f, 0.148f, 0.660f}}, // G3 piece 1
	{'G', -38.72f, -54.67f, 128.52f, -1, -47.6f, -47.6f, 11.35f, 2.93f, {6.09f, 119.8f, false, 0.0f, 0.116f, 0.296f}}, // stack CS
	{'S', -34.35f, -51.79f, -111.65f, 1, -23.8f, -47.6f, 11.35f, 3.87f, {0.00f, 0.0f, false, 0.0f, 0.509f, 0.236f}}, // G3 piece 2
	{'W', -29.90f, -59.80f, -31.32f, -1, -24.0f, -69.5f, 11.35f, 4.96f, {2.98f, -112.4f, false, 0.0f, 0.164f, 0.474f}}, // stack B
	{'S', 12.48f, -46.82f, -86.05f, 4, 23.8f, -47.6f, 11.35f, 6.68f, {0.00f, 0.0f, false, 0.0f, 0.094f, 0.213f}}, // BR piece 2
	{'I', -16.76f, -30.11f, -48.13f, -1, -23.8f, -23.8f, -9.45f, 7.99f, {4.77f, -74.4f, false, 0.0f, 0.198f, 0.603f}}, // stack FS
	{'S', 12.46f, -47.05f, -87.22f, 4, 23.8f, -47.6f, 11.35f, 9.28f, {0.36f, -48.1f, false, 0.0f, 0.145f, 0.104f}}, // BR piece 3
	{'W', 16.65f, -60.85f, -40.36f, -1, 24.0f, -69.5f, 11.35f, 10.50f, {2.41f, -88.0f, false, 0.0f, 0.122f, 0.177f}}, // stack D
	{'S', 18.96f, -57.87f, -154.78f, 4, 23.8f, -47.6f, 11.35f, 11.66f, {0.00f, 0.0f, false, 0.0f, 0.210f, 0.190f}}, // BR piece 4
};
inline constexpr PlannedRun RUN_B4 {"B4", STEPS_B4, sizeof(STEPS_B4) / sizeof(PlanStep), 38, 74, true, 10, zone::OUR_SIDE | zone::BOTTOM_HALF};

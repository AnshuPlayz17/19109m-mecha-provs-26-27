#pragma once

#include "../plan_step.hpp"

// The L4 route. MADE BY docs/planner/make_code.py from docs/planner/L4.plan and .legs: change those, not this file.
// 4 on the left short goal, 2 on Goal 2 (with the pin the short goals start with). Red side.

inline constexpr PlanStep STEPS_L4[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -55.45f, -15.60f, -43.74f, 0, -47.6f, -23.8f, 11.35f, 1.23f, {0.00f, -104.4f, false, -123.5f, 0.148f, 0.660f}}, // G2 piece 1
	{'G', -54.67f, -38.72f, -38.52f, -1, -47.6f, -47.6f, 11.35f, 2.93f, {6.09f, -29.8f, false, 87.0f, 0.116f, 0.296f}}, // stack CS
	{'S', -51.79f, -34.35f, -158.35f, 0, -47.6f, -23.8f, 11.35f, 3.87f, {0.00f, -6.1f, false, -106.7f, 0.509f, 0.236f}}, // G2 piece 2
	{'W', -59.80f, -29.90f, 121.32f, -1, -69.5f, -24.0f, 11.35f, 4.96f, {2.98f, -157.6f, false, -155.6f, 0.164f, 0.474f}}, // stack C
	{'S', -46.82f, 12.48f, 176.05f, 3, -47.6f, 23.8f, 11.35f, 6.68f, {0.00f, 171.1f, false, -118.7f, 0.094f, 0.213f}}, // LS piece 2
	{'I', -30.11f, -16.76f, 138.13f, -1, -23.8f, -23.8f, -9.45f, 7.99f, {4.77f, 164.4f, false, 57.5f, 0.198f, 0.603f}}, // stack FS
	{'S', -47.05f, 12.46f, 177.22f, 3, -47.6f, 23.8f, 11.35f, 9.28f, {0.36f, 138.1f, false, -4.8f, 0.145f, 0.104f}}, // LS piece 3
	{'W', -60.85f, 16.65f, 130.36f, -1, -69.5f, 24.0f, 11.35f, 10.50f, {2.41f, 178.0f, false, -47.1f, 0.122f, 0.177f}}, // stack A
	{'S', -57.87f, 18.96f, -115.22f, 3, -47.6f, 23.8f, 11.35f, 11.66f, {0.00f, 162.2f, false, 154.7f, 0.210f, 0.190f}}, // LS piece 4
};
inline constexpr PlannedRun RUN_L4 {"L4", STEPS_L4, sizeof(STEPS_L4) / sizeof(PlanStep), 38, 74, true, 10, zone::OUR_SIDE | zone::LEFT_HALF};

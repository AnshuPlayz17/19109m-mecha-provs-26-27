#pragma once

#include "../plan_step.hpp"

// The L3 route. MADE BY docs/planner/make_code.py from docs/planner/L3.plan and .legs: change those, not this file.
// 3 on Goal 2 (with the pin the short goals start with). Red side.

inline constexpr PlanStep STEPS_L3[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -55.70f, -15.85f, -45.51f, 0, -47.6f, -23.8f, 11.35f, 1.23f, {0.10f, -85.7f, false, -33.3f, 0.219f, 0.225f}}, // G2 piece 1
	{'G', -53.86f, -38.13f, -33.47f, -1, -47.6f, -47.6f, 11.35f, 2.87f, {6.57f, -30.5f, true, -27.0f, 0.180f, 0.505f}}, // stack CS
	{'S', -54.30f, -14.64f, -36.17f, 0, -47.6f, -23.8f, 11.35f, 4.69f, {28.71f, 24.2f, false, 153.6f, 0.546f, 0.383f}}, // G2 piece 2
	{'I', -32.38f, -19.83f, 114.82f, -1, -23.8f, -23.8f, -9.45f, 6.32f, {1.23f, -35.9f, false, -14.5f, 0.445f, 0.513f}}, // stack FS
	{'S', -37.05f, -19.61f, 68.35f, 0, -47.6f, -23.8f, 11.35f, 7.43f, {0.41f, 113.6f, false, 76.6f, 0.617f, 0.446f}}, // G2 piece 3
};
inline constexpr PlannedRun RUN_L3 {"L3", STEPS_L3, sizeof(STEPS_L3) / sizeof(PlanStep), 38, 74, true, 6, zone::OUR_SIDE | zone::LEFT_HALF};

#pragma once

#include "../plan_step.hpp"

// The B3 route. MADE BY docs/planner/make_code.py from docs/planner/L3.plan and .legs: change those, not this file.
// 3 on Goal 3 (with the pin the short goals start with). Red side.

inline constexpr PlanStep STEPS_B3[] = {
	{'H', -9.00f, -63.50f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // bottom toggle (start)
	{'S', -15.85f, -55.70f, 135.51f, 1, -23.8f, -47.6f, 11.35f, 1.23f, {0.10f, 0.0f, false, 0.0f, 0.219f, 0.225f}}, // G3 piece 1
	{'G', -38.13f, -53.86f, 123.47f, -1, -47.6f, -47.6f, 11.35f, 2.87f, {6.57f, 120.5f, true, 117.0f, 0.180f, 0.505f}}, // stack CS
	{'S', -14.64f, -54.30f, 126.17f, 1, -23.8f, -47.6f, 11.35f, 4.69f, {28.71f, 65.8f, false, 0.0f, 0.546f, 0.383f}}, // G3 piece 2
	{'I', -19.83f, -32.38f, -24.82f, -1, -23.8f, -23.8f, -9.45f, 6.32f, {1.23f, 125.9f, false, 0.0f, 0.445f, 0.513f}}, // stack FS
	{'S', -19.61f, -37.05f, 21.65f, 1, -23.8f, -47.6f, 11.35f, 7.43f, {0.41f, -23.6f, false, 0.0f, 0.617f, 0.446f}}, // G3 piece 3
};
inline constexpr PlannedRun RUN_B3 {"B3", STEPS_B3, sizeof(STEPS_B3) / sizeof(PlanStep), 38, 74, true, 6, zone::OUR_SIDE | zone::BOTTOM_HALF};

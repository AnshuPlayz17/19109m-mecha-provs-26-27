#pragma once

#include "../plan_step.hpp"

// The B4 route. MADE BY docs/planner/make_code.py from docs/planner/L4.plan and .legs: change those, not this file.
// 2 on the bottom-right short goal, 4 on Goal 3 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_B4[] = {
	{'H', -9.00f, -63.50f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // bottom toggle (start)
	{'S', -15.85f, -55.70f, 135.50f, 1, -23.8f, -47.6f, 11.35f, 1.24f, {0.00f, 0.0f, false, 0.0f, 0.177f, 0.623f}}, // G3 piece 1
	{'W', -17.89f, -59.93f, 32.56f, -1, -24.0f, -69.5f, 11.35f, 2.27f, {2.92f, 123.9f, false, 0.0f, 0.502f, 0.571f}}, // stack B
	{'S', -19.13f, -57.94f, 155.69f, 1, -23.8f, -47.6f, 11.35f, 3.20f, {0.15f, 0.0f, false, 0.0f, 0.325f, 0.181f}}, // G3 piece 2
	{'W', 16.75f, -60.77f, -39.72f, -1, 24.0f, -69.5f, 11.35f, 5.12f, {2.20f, 154.3f, false, 0.0f, 0.109f, 0.218f}}, // stack D
	{'S', 19.47f, -58.09f, -157.56f, 4, 23.8f, -47.6f, 11.35f, 5.98f, {0.00f, 0.0f, false, 0.0f, 0.528f, 0.327f}}, // BR piece 2
	{'G', -15.05f, -31.03f, 129.57f, -1, -23.8f, -23.8f, 11.35f, 7.74f, {2.74f, -154.9f, false, 0.0f, 0.086f, 0.370f}}, // stack FS
	{'S', -20.00f, -36.90f, 19.53f, 1, -23.8f, -47.6f, 11.35f, 8.69f, {0.33f, 128.9f, false, 0.0f, 0.197f, 0.307f}}, // G3 piece 3
	{'G', -37.84f, -41.81f, 59.30f, -1, -47.6f, -47.6f, 11.35f, 10.09f, {6.08f, 27.6f, false, 0.0f, 0.207f, 0.453f}}, // stack CS
	{'S', -34.54f, -43.92f, -71.10f, 1, -23.8f, -47.6f, 11.35f, 11.17f, {0.00f, 0.0f, false, 0.0f, 0.341f, 0.341f}}, // G3 piece 4
};
inline constexpr PlannedRun RUN_B4 {"B4", STEPS_B4, sizeof(STEPS_B4) / sizeof(PlanStep), 45, 74, true, 10, zone::OUR_SIDE | zone::BOTTOM_HALF};

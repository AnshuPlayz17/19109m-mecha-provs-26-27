#pragma once

#include "../plan_step.hpp"

// The B5 route. MADE BY docs/planner/make_code.py from docs/planner/L5.plan and .legs: change those, not this file.
// 2 on the bottom-right short goal, 4 on Goal 3 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_B5[] = {
	{'H', -9.00f, -63.50f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // bottom toggle (start)
	{'S', -15.37f, -55.20f, 132.04f, 1, -23.8f, -47.6f, 11.35f, 1.20f, {0.00f, 0.0f, false, 0.0f, 0.206f, 0.490f}}, // G3 piece 1
	{'W', -17.46f, -60.22f, 35.16f, -1, -24.0f, -69.5f, 11.35f, 2.19f, {2.30f, 123.9f, false, 0.0f, 0.342f, 0.185f}}, // stack B
	{'S', -12.97f, -51.00f, 107.43f, 1, -23.8f, -47.6f, 11.35f, 3.53f, {12.08f, 51.3f, false, 0.0f, 0.266f, 0.398f}}, // G3 piece 2
	{'I', 19.42f, -61.23f, 151.01f, -1, 24.0f, -69.5f, -9.45f, 4.86f, {1.86f, 103.7f, false, 0.0f, 0.691f, 0.092f}}, // stack D
	{'S', 19.49f, -58.10f, -157.71f, 4, 23.8f, -47.6f, 11.35f, 5.84f, {0.40f, 151.0f, true, 151.0f, 0.050f, 0.264f}}, // BR piece 2
	{'G', -15.33f, -31.36f, 131.76f, -1, -23.8f, -23.8f, 11.35f, 7.61f, {2.73f, -163.9f, false, 0.0f, 0.093f, 0.579f}}, // stack FS
	{'S', -21.08f, -36.58f, 13.88f, 1, -23.8f, -47.6f, 11.35f, 8.58f, {0.24f, 131.6f, false, 0.0f, 0.422f, 0.297f}}, // G3 piece 3
	{'I', -39.62f, -42.53f, -122.44f, -1, -47.6f, -47.6f, -9.45f, 10.04f, {1.58f, 14.8f, false, 0.0f, 0.293f, 0.684f}}, // stack CS
	{'S', -33.51f, -41.73f, -58.85f, 1, -23.8f, -47.6f, 11.35f, 11.37f, {1.69f, -116.1f, true, -101.0f, 0.647f, 0.166f}}, // G3 piece 4
};
inline constexpr PlannedRun RUN_B5 {"B5", STEPS_B5, sizeof(STEPS_B5) / sizeof(PlanStep), 45, 74, true, 10, zone::OUR_SIDE | zone::BOTTOM_HALF};

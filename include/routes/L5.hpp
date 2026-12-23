#pragma once

#include "../plan_step.hpp"

// The L5 route. MADE BY docs/planner/make_code.py from docs/planner/L5.plan and .legs: change those, not this file.
// 2 on the left short goal, 4 on Goal 2 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_L5[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -55.20f, -15.37f, -42.04f, 0, -47.6f, -23.8f, 11.35f, 1.20f, {0.00f, -109.1f, false, 76.9f, 0.206f, 0.490f}}, // G2 piece 1
	{'W', -60.22f, -17.46f, 54.84f, -1, -69.5f, -24.0f, 11.35f, 2.19f, {2.30f, -33.9f, false, -3.7f, 0.342f, 0.185f}}, // stack C
	{'S', -51.00f, -12.97f, -17.43f, 0, -47.6f, -23.8f, 11.35f, 3.53f, {12.08f, 38.7f, false, -32.3f, 0.266f, 0.398f}}, // G2 piece 2
	{'I', -61.23f, 19.42f, -61.01f, -1, -69.5f, 24.0f, -9.45f, 4.86f, {1.86f, -13.7f, false, -28.0f, 0.691f, 0.092f}}, // stack A
	{'S', -58.10f, 19.49f, -112.29f, 3, -47.6f, 23.8f, 11.35f, 5.84f, {0.40f, -61.0f, true, -61.0f, 0.050f, 0.264f}}, // LS piece 2
	{'G', -31.36f, -15.33f, -41.76f, -1, -23.8f, -23.8f, 11.35f, 7.61f, {2.73f, -106.1f, false, -48.5f, 0.093f, 0.579f}}, // stack FS
	{'S', -36.58f, -21.08f, 76.12f, 0, -47.6f, -23.8f, 11.35f, 8.58f, {0.24f, -41.6f, false, 106.3f, 0.422f, 0.297f}}, // G2 piece 3
	{'I', -42.53f, -39.62f, -147.56f, -1, -47.6f, -47.6f, -9.45f, 10.04f, {1.58f, 75.2f, false, 172.6f, 0.293f, 0.684f}}, // stack CS
	{'S', -41.73f, -33.51f, 148.85f, 0, -47.6f, -23.8f, 11.35f, 11.37f, {1.69f, -153.9f, true, -169.0f, 0.647f, 0.166f}}, // G2 piece 4
};
inline constexpr PlannedRun RUN_L5 {"L5", STEPS_L5, sizeof(STEPS_L5) / sizeof(PlanStep), 45, 74, true, 10, zone::OUR_SIDE | zone::LEFT_HALF};

#pragma once

#include "../plan_step.hpp"

// The A2 route. MADE BY docs/planner/make_code.py from docs/planner/A2.plan and .legs: change those, not this file.
// 3 on the left short goal, 2 on the bottom-right short goal, 3 on Goal 2 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_A2[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -54.17f, -14.54f, -35.36f, 0, -47.6f, -23.8f, 11.35f, 1.21f, {0.28f, -90.1f, false, -69.9f, 0.500f, 0.069f}}, // G2 piece 1
	{'W', -60.44f, -17.17f, 53.00f, -1, -69.5f, -24.0f, 11.35f, 2.23f, {2.93f, -31.1f, false, -55.8f, 0.308f, 0.367f}}, // stack C
	{'S', -57.94f, -19.11f, -65.59f, 0, -47.6f, -23.8f, 11.35f, 3.14f, {0.00f, 74.5f, false, -118.3f, 0.370f, 0.549f}}, // G2 piece 2
	{'G', -53.45f, -37.87f, -31.00f, -1, -47.6f, -47.6f, 11.35f, 4.52f, {3.36f, -56.0f, false, -41.2f, 0.159f, 0.700f}}, // stack CS
	{'S', -51.21f, -34.56f, -161.48f, 0, -47.6f, -23.8f, 11.35f, 5.51f, {0.00f, -86.5f, false, -75.5f, 0.441f, 0.107f}}, // G2 piece 3
	{'W', -31.43f, -60.92f, -40.86f, -1, -24.0f, -69.5f, 11.35f, 7.22f, {2.70f, -160.0f, false, -6.0f, 0.168f, 0.505f}}, // stack B
	{'S', 14.88f, -54.61f, -128.16f, 4, 23.8f, -47.6f, 11.35f, 8.80f, {0.00f, -26.5f, false, 111.6f, 0.129f, 0.277f}}, // BR piece 2
	{'H', 6.91f, -63.90f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 9.80f, {8.30f, -140.0f, false, -107.2f, 0.197f, 0.269f}}, // bottom toggle
	{'G', -16.01f, -32.05f, 136.63f, -1, -23.8f, -23.8f, 11.35f, 11.02f, {0.00f, -172.7f, false, -25.6f, 0.315f, 0.065f}}, // stack FS
	{'S', -43.07f, 13.39f, 156.47f, 3, -47.6f, 23.8f, 11.35f, 12.53f, {0.00f, 108.8f, false, 72.7f, 0.404f, 0.231f}}, // LS piece 2
	{'W', -60.28f, 17.38f, 125.67f, -1, -69.5f, 24.0f, 11.35f, 13.73f, {3.68f, 155.4f, false, -179.5f, 0.167f, 0.498f}}, // stack A
	{'S', -58.09f, 19.47f, -112.41f, 3, -47.6f, 23.8f, 11.35f, 14.68f, {0.00f, 100.4f, false, -122.7f, 0.355f, 0.190f}}, // LS piece 3
};
inline constexpr PlannedRun RUN_A2 {"A2", STEPS_A2, sizeof(STEPS_A2) / sizeof(PlanStep), 55, 74, true, 11, zone::OUR_SIDE | zone::PARTNER_CORNER};

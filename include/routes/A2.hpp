#pragma once

#include "../plan_step.hpp"

// The A2 route. MADE BY docs/planner/make_code.py from docs/planner/A2.plan and .legs: change those, not this file.
// 3 on the left short goal, 2 on the bottom-right short goal, 3 on Goal 2 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_A2[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -55.18f, -15.35f, -41.88f, 0, -47.6f, -23.8f, 11.35f, 1.19f, {0.00f, -73.8f, false, 54.4f, 0.255f, 0.373f}}, // G2 piece 1
	{'W', -60.05f, -17.72f, 56.39f, -1, -69.5f, -24.0f, 11.35f, 2.13f, {2.51f, -40.5f, false, -113.9f, 0.135f, 0.700f}}, // stack C
	{'S', -58.26f, -19.91f, -69.94f, 0, -47.6f, -23.8f, 11.35f, 2.99f, {0.00f, 95.1f, false, -94.5f, 0.613f, 0.204f}}, // G2 piece 2
	{'G', -53.46f, -37.88f, -31.10f, -1, -47.6f, -47.6f, 11.35f, 4.34f, {2.31f, -61.7f, false, 87.3f, 0.106f, 0.700f}}, // stack CS
	{'S', -46.60f, -35.11f, 174.94f, 0, -47.6f, -23.8f, 11.35f, 5.45f, {0.33f, -29.4f, false, 112.2f, 0.700f, 0.430f}}, // G2 piece 3
	{'I', -28.54f, -61.21f, 151.28f, -1, -24.0f, -69.5f, -9.45f, 6.73f, {0.00f, 169.9f, false, -48.3f, 0.311f, 0.395f}}, // stack B
	{'S', 13.01f, -51.13f, -108.10f, 4, 23.8f, -47.6f, 11.35f, 8.52f, {0.00f, 111.9f, false, -89.1f, 0.076f, 0.617f}}, // BR piece 2
	{'H', -2.20f, -63.90f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 9.76f, {0.00f, -117.2f, false, 68.9f, 0.617f, 0.058f}}, // bottom toggle
	{'G', -16.77f, -32.71f, 141.72f, -1, -23.8f, -23.8f, 11.35f, 10.89f, {0.00f, 179.6f, false, -142.4f, 0.223f, 0.307f}}, // stack FS
	{'S', -45.57f, 12.63f, 169.68f, 3, -47.6f, 23.8f, 11.35f, 12.45f, {0.28f, 141.2f, true, 141.7f, 0.269f, 0.236f}}, // LS piece 2
	{'W', -60.28f, 17.38f, 125.67f, -1, -69.5f, 24.0f, 11.35f, 13.73f, {3.68f, 155.4f, false, -179.5f, 0.167f, 0.498f}}, // stack A
	{'S', -58.09f, 19.47f, -112.41f, 3, -47.6f, 23.8f, 11.35f, 14.68f, {0.00f, 100.4f, false, -122.7f, 0.355f, 0.190f}}, // LS piece 3
};
inline constexpr PlannedRun RUN_A2 {"A2", STEPS_A2, sizeof(STEPS_A2) / sizeof(PlanStep), 55, 74, true, 11, zone::OUR_SIDE | zone::PARTNER_CORNER};

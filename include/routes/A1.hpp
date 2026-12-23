#pragma once

#include "../plan_step.hpp"

// The A1 route. MADE BY docs/planner/make_code.py from docs/planner/A1.plan and .legs: change those, not this file.
// 2 on the left short goal, 2 on the bottom-right short goal, 3 on Goal 2 (with the pin the short goals start with). Red side.

inline constexpr PlanStep STEPS_A1[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -54.56f, -14.84f, -37.84f, 0, -47.6f, -23.8f, 11.35f, 1.23f, {0.00f, -54.1f, false, -4.2f, 0.215f, 0.212f}}, // G2 piece 1
	{'I', -61.27f, -19.36f, -119.40f, -1, -69.5f, -24.0f, -9.45f, 2.70f, {1.70f, -42.0f, true, -101.9f, 0.595f, 0.305f}}, // stack C
	{'S', -46.16f, 12.54f, 172.69f, 3, -47.6f, 23.8f, 11.35f, 4.18f, {13.59f, -152.9f, false, -156.6f, 0.435f, 0.408f}}, // LS piece 2
	{'I', -30.98f, -17.66f, 130.53f, -1, -23.8f, -23.8f, -9.45f, 5.45f, {10.38f, 159.4f, false, -31.4f, 0.634f, 0.054f}}, // stack FS
	{'S', -37.86f, -17.97f, 59.09f, 0, -47.6f, -23.8f, 11.35f, 6.35f, {0.00f, 129.6f, false, -106.3f, 0.620f, 0.387f}}, // G2 piece 2
	{'I', -28.12f, -8.41f, 27.19f, -1, -23.8f, 0.0f, -9.45f, 7.19f, {6.91f, 50.0f, false, -107.2f, 0.128f, 0.259f}}, // stack ML
	{'S', -36.73f, -20.54f, 73.30f, 0, -47.6f, -23.8f, 11.35f, 8.30f, {0.67f, 27.6f, false, -117.3f, 0.287f, 0.193f}}, // G2 piece 3
	{'I', -8.92f, -20.68f, 109.31f, -1, 0.0f, -23.8f, -9.45f, 9.45f, {9.89f, 87.4f, false, 103.9f, 0.374f, 0.248f}}, // stack MB
	{'H', 9.00f, -63.90f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 11.12f, {0.21f, 110.4f, false, 165.2f, 0.180f, 0.060f}}, // bottom toggle
	{'S', 15.72f, -55.57f, -134.62f, 4, 23.8f, -47.6f, 11.35f, 11.95f, {0.00f, -180.0f, false, -87.7f, 0.240f, 0.172f}}, // BR piece 2
};
inline constexpr PlannedRun RUN_A1 {"A1", STEPS_A1, sizeof(STEPS_A1) / sizeof(PlanStep), 55, 74, true, 11, zone::OUR_SIDE | zone::PARTNER_CORNER};

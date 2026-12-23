#pragma once

#include "../plan_step.hpp"

// The A2 route. MADE BY docs/planner/make_code.py from docs/planner/A2.plan and .legs: change those, not this file.
// 3 on the left short goal, 2 on the bottom-right short goal, 3 on Goal 2 (with the pin the short goals start with). Red side.

inline constexpr PlanStep STEPS_A2[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -54.82f, -15.04f, -39.50f, 0, -47.6f, -23.8f, 11.35f, 1.20f, {0.13f, -71.4f, false, 25.5f, 0.273f, 0.099f}}, // G2 piece 1
	{'W', -60.05f, -17.72f, 56.41f, -1, -69.5f, -24.0f, 11.35f, 2.17f, {3.16f, -40.7f, false, -109.9f, 0.334f, 0.408f}}, // stack C
	{'S', -58.25f, -19.88f, -69.80f, 0, -47.6f, -23.8f, 11.35f, 3.05f, {0.19f, 54.1f, false, -96.6f, 0.544f, 0.411f}}, // G2 piece 2
	{'G', -53.56f, -37.94f, -31.69f, -1, -47.6f, -47.6f, 11.35f, 4.41f, {2.88f, -60.1f, false, 26.6f, 0.134f, 0.700f}}, // stack CS
	{'S', -46.49f, -35.10f, 174.39f, 0, -47.6f, -23.8f, 11.35f, 5.52f, {0.00f, -46.1f, false, 114.4f, 0.700f, 0.407f}}, // G2 piece 3
	{'I', -28.75f, -61.33f, 149.83f, -1, -24.0f, -69.5f, -9.45f, 6.77f, {0.00f, 64.5f, false, -62.2f, 0.327f, 0.331f}}, // stack B
	{'S', 12.89f, -50.73f, -106.02f, 4, 23.8f, -47.6f, 11.35f, 8.56f, {0.20f, 171.1f, false, -34.9f, 0.050f, 0.700f}}, // BR piece 2
	{'H', -5.14f, -63.90f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 9.84f, {0.89f, -105.6f, false, 35.9f, 0.402f, 0.099f}}, // bottom toggle
	{'G', -18.14f, -33.64f, 150.11f, -1, -23.8f, -23.8f, 11.35f, 10.93f, {0.00f, 130.3f, false, 164.1f, 0.268f, 0.304f}}, // stack FS
	{'S', -39.68f, 15.67f, 135.76f, 3, -47.6f, 23.8f, 11.35f, 12.49f, {0.00f, 150.1f, true, 149.8f, 0.700f, 0.117f}}, // LS piece 2
	{'I', -30.48f, 6.69f, 135.06f, -1, -23.8f, 0.0f, -9.45f, 13.27f, {5.85f, 133.1f, false, 111.2f, 0.460f, 0.384f}}, // stack ML
	{'S', -39.24f, 16.12f, 132.56f, 3, -47.6f, 23.8f, 11.35f, 14.47f, {2.82f, 142.5f, false, 153.0f, 0.551f, 0.434f}}, // LS piece 3
};
inline constexpr PlannedRun RUN_A2 {"A2", STEPS_A2, sizeof(STEPS_A2) / sizeof(PlanStep), 55, 74, true, 11, zone::OUR_SIDE | zone::PARTNER_CORNER};

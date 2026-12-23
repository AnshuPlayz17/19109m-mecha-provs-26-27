#pragma once

#include "../plan_step.hpp"

// The L4 route. MADE BY docs/planner/make_code.py from docs/planner/L4.plan and .legs: change those, not this file.
// 2 on the left short goal, 4 on Goal 2 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_L4[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -55.70f, -15.85f, -45.50f, 0, -47.6f, -23.8f, 11.35f, 1.24f, {0.00f, 45.1f, false, -62.0f, 0.177f, 0.623f}}, // G2 piece 1
	{'W', -59.93f, -17.89f, 57.44f, -1, -69.5f, -24.0f, 11.35f, 2.27f, {2.92f, -33.9f, false, 24.9f, 0.502f, 0.571f}}, // stack C
	{'S', -57.94f, -19.13f, -65.69f, 0, -47.6f, -23.8f, 11.35f, 3.20f, {0.15f, -56.7f, false, -64.4f, 0.325f, 0.181f}}, // G2 piece 2
	{'W', -60.77f, 16.75f, 129.72f, -1, -69.5f, 24.0f, 11.35f, 5.12f, {2.20f, -64.3f, false, -173.0f, 0.109f, 0.218f}}, // stack A
	{'S', -58.09f, 19.47f, -112.44f, 3, -47.6f, 23.8f, 11.35f, 5.98f, {0.00f, 149.9f, false, -165.7f, 0.528f, 0.327f}}, // LS piece 2
	{'G', -31.03f, -15.05f, -39.57f, -1, -23.8f, -23.8f, 11.35f, 7.74f, {2.74f, -115.1f, false, 78.3f, 0.086f, 0.370f}}, // stack FS
	{'S', -36.90f, -20.00f, 70.47f, 0, -47.6f, -23.8f, 11.35f, 8.69f, {0.33f, -38.9f, false, 148.9f, 0.197f, 0.307f}}, // G2 piece 3
	{'G', -41.81f, -37.84f, 30.70f, -1, -47.6f, -47.6f, 11.35f, 10.09f, {6.08f, 62.4f, false, 76.8f, 0.207f, 0.453f}}, // stack CS
	{'S', -43.92f, -34.54f, 161.10f, 0, -47.6f, -23.8f, 11.35f, 11.17f, {0.00f, 34.6f, false, -173.0f, 0.341f, 0.341f}}, // G2 piece 4
};
inline constexpr PlannedRun RUN_L4 {"L4", STEPS_L4, sizeof(STEPS_L4) / sizeof(PlanStep), 45, 74, true, 10, zone::OUR_SIDE | zone::LEFT_HALF};

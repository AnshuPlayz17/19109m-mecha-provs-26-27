#pragma once

#include "../plan_step.hpp"

// The B6 route. MADE BY docs/planner/make_code.py from docs/planner/L6.plan and .legs: change those, not this file.
// 2 on the tall goal, 4 on Goal 3 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_B6[] = {
	{'H', -9.00f, -63.50f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // bottom toggle (start)
	{'S', -15.29f, -55.11f, 131.40f, 1, -23.8f, -47.6f, 11.35f, 1.20f, {0.00f, 0.0f, false, 0.0f, 0.197f, 0.596f}}, // G3 piece 1
	{'W', -17.45f, -60.23f, 35.26f, -1, -24.0f, -69.5f, 11.35f, 2.19f, {3.39f, 131.0f, false, 0.0f, 0.420f, 0.491f}}, // stack B
	{'S', -19.18f, -57.97f, 155.99f, 1, -23.8f, -47.6f, 11.35f, 3.08f, {0.00f, 0.0f, false, 0.0f, 0.272f, 0.315f}}, // G3 piece 2
	{'G', -4.51f, -34.22f, -156.61f, -1, 0.0f, -23.8f, 11.35f, 4.63f, {2.49f, 150.7f, false, 0.0f, 0.050f, 0.623f}}, // stack MB
	{'S', -3.64f, -11.80f, -162.88f, 2, 0.0f, 0.0f, 12.35f, 5.69f, {0.02f, 0.0f, false, 0.0f, 0.283f, 0.169f}}, // TALL piece 2
	{'I', -14.35f, -24.01f, -88.73f, -1, -23.8f, -23.8f, -9.45f, 6.78f, {2.02f, -158.0f, false, 0.0f, 0.244f, 0.130f}}, // stack FS
	{'S', -18.88f, -37.37f, 25.70f, 1, -23.8f, -47.6f, 11.35f, 7.96f, {0.00f, 0.0f, false, 0.0f, 0.239f, 0.152f}}, // G3 piece 3
	{'I', -39.54f, -42.66f, -121.51f, -1, -47.6f, -47.6f, -9.45f, 9.52f, {1.68f, 29.2f, false, 0.0f, 0.252f, 0.335f}}, // stack CS
	{'S', -34.55f, -43.95f, -71.24f, 1, -23.8f, -47.6f, 11.35f, 10.85f, {0.09f, 0.0f, false, 0.0f, 0.672f, 0.489f}}, // G3 piece 4
};
inline constexpr PlannedRun RUN_B6 {"B6", STEPS_B6, sizeof(STEPS_B6) / sizeof(PlanStep), 45, 74, true, 10, zone::OUR_SIDE | zone::BOTTOM_HALF};

#pragma once

#include "../plan_step.hpp"

// The L6 route. MADE BY docs/planner/make_code.py from docs/planner/L6.plan and .legs: change those, not this file.
// 2 on the tall goal, 4 on Goal 2 (with the pin the neutral goals start with). Red side.

inline constexpr PlanStep STEPS_L6[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -55.11f, -15.29f, -41.40f, 0, -47.6f, -23.8f, 11.35f, 1.20f, {0.00f, -80.4f, false, 138.0f, 0.197f, 0.596f}}, // G2 piece 1
	{'W', -60.23f, -17.45f, 54.74f, -1, -69.5f, -24.0f, 11.35f, 2.19f, {3.39f, -41.0f, false, -4.6f, 0.420f, 0.491f}}, // stack C
	{'S', -57.97f, -19.18f, -65.99f, 0, -47.6f, -23.8f, 11.35f, 3.08f, {0.00f, 162.6f, false, -113.8f, 0.272f, 0.315f}}, // G2 piece 2
	{'G', -34.22f, -4.51f, -113.39f, -1, -23.8f, 0.0f, 11.35f, 4.63f, {2.49f, -60.7f, false, 43.4f, 0.050f, 0.623f}}, // stack ML
	{'S', -11.80f, -3.64f, -107.12f, 2, 0.0f, 0.0f, 12.35f, 5.69f, {0.02f, -107.8f, false, -137.4f, 0.283f, 0.169f}}, // TALL piece 2
	{'I', -24.01f, -14.35f, 178.73f, -1, -23.8f, -23.8f, -9.45f, 6.78f, {2.02f, -112.0f, false, 7.7f, 0.244f, 0.130f}}, // stack FS
	{'S', -37.37f, -18.88f, 64.30f, 0, -47.6f, -23.8f, 11.35f, 7.96f, {0.00f, -167.0f, false, 24.8f, 0.239f, 0.152f}}, // G2 piece 3
	{'I', -42.66f, -39.54f, -148.49f, -1, -47.6f, -47.6f, -9.45f, 9.52f, {1.68f, 60.8f, false, 176.4f, 0.252f, 0.335f}}, // stack CS
	{'S', -43.95f, -34.55f, 161.24f, 0, -47.6f, -23.8f, 11.35f, 10.85f, {0.09f, -160.7f, false, -172.9f, 0.672f, 0.489f}}, // G2 piece 4
};
inline constexpr PlannedRun RUN_L6 {"L6", STEPS_L6, sizeof(STEPS_L6) / sizeof(PlanStep), 45, 74, true, 10, zone::OUR_SIDE | zone::LEFT_HALF};

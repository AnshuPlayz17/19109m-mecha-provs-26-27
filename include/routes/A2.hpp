#pragma once

#include "../plan_step.hpp"

// The A2 route. MADE BY docs/planner/make_code.py from docs/planner/A2.plan and .legs: change those, not this file.
// 3 on the left short goal, 2 on the bottom-right short goal, 3 on Goal 2 (with the pin the short goals start with). Red side.

inline constexpr PlanStep STEPS_A2[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -55.25f, -15.42f, -42.39f, 0, -47.6f, -23.8f, 11.35f, 1.18f, {0.00f, -48.7f, false, 167.9f, 0.362f, 0.187f}}, // G2 piece 1
	{'W', -60.45f, -17.14f, 52.84f, -1, -69.5f, -24.0f, 11.35f, 2.30f, {1.87f, -44.9f, false, -18.9f, 0.301f, 0.675f}}, // stack C
	{'S', -58.06f, -19.39f, -67.14f, 0, -47.6f, -23.8f, 11.35f, 3.20f, {0.00f, 144.1f, false, -163.0f, 0.524f, 0.221f}}, // G2 piece 2
	{'G', -54.00f, -38.23f, -34.32f, -1, -47.6f, -47.6f, 11.35f, 4.59f, {2.54f, -62.8f, false, -2.1f, 0.073f, 0.257f}}, // stack CS
	{'S', -47.55f, -35.15f, 179.73f, 0, -47.6f, -23.8f, 11.35f, 5.66f, {0.23f, -36.0f, false, -170.2f, 0.445f, 0.476f}}, // G2 piece 3
	{'I', -29.02f, -61.50f, 147.89f, -1, -24.0f, -69.5f, -9.45f, 7.05f, {10.46f, 142.5f, false, 53.5f, 0.441f, 0.147f}}, // stack B
	{'S', 13.28f, -51.87f, -112.08f, 4, 23.8f, -47.6f, 11.35f, 8.88f, {0.00f, 126.2f, false, 140.7f, 0.092f, 0.526f}}, // BR piece 2
	{'H', -3.67f, -63.90f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 10.14f, {2.55f, -114.1f, false, 85.6f, 0.473f, 0.121f}}, // bottom toggle
	{'G', -15.22f, -31.23f, 130.86f, -1, -23.8f, -23.8f, 11.35f, 11.26f, {7.36f, 168.2f, false, -169.7f, 0.388f, 0.072f}}, // stack FS
	{'S', -48.08f, 12.46f, -177.56f, 3, -47.6f, 23.8f, 11.35f, 12.91f, {0.03f, 164.1f, false, 141.2f, 0.548f, 0.157f}}, // LS piece 2
	{'W', -60.46f, 17.14f, 127.21f, -1, -69.5f, 24.0f, 11.35f, 14.14f, {3.06f, -178.2f, false, -173.3f, 0.226f, 0.494f}}, // stack A
	{'S', -58.33f, 20.09f, -109.06f, 3, -47.6f, 23.8f, 11.35f, 15.09f, {0.00f, 162.1f, false, -53.8f, 0.233f, 0.271f}}, // LS piece 3
};
inline constexpr PlannedRun RUN_A2 {"A2", STEPS_A2, sizeof(STEPS_A2) / sizeof(PlanStep), 55, 74, true, 11, zone::OUR_SIDE | zone::PARTNER_CORNER};

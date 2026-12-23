#pragma once

#include "mlib/geometry.hpp"
#include "mlib/path.hpp"

// The 188 skills route. MADE BY docs/planner/make_code.py from docs/planner/skills188.plan: change the plan, not this file.
// 5 on Goal 2, 6 on Goal 3, 2 on the bottom-right short goal, 5 on the tall goal, park. Red side.
// No PROS in here, so tests/skills188_sim.cpp drives the same route on a computer.

struct PlanStep {
		char act; // H toggle, S score, G grab a line stack (claw), W grab a wall stack (claw), I intake a stack, L match load
		float x, y, heading; // where the robot stops
		int goal; // 0 Goal 2, 1 Goal 3, 2 tall, 3 left short, 4 bottom-right short
		float tx, ty, reach; // what it touches there, and how far that is from the robot's middle (+ behind, - in front)
		float planned; // s: when this step should be finished
		mlib::Leg leg; // how to drive here
		/** Which way it leaves / arrives: 1 forwards, -1 backwards. */
		int leaves() const { return act == 'H' || act == 'I' ? -1 : 1; }
		int arrives() const { return act == 'H' || act == 'I' ? 1 : -1; }
};

inline constexpr PlanStep SKILLS_188[] = {
	{'H', -63.50f, -9.00f, -90.00f, -1, 0.0f, 0.0f, 0.00f, 0.37f, {0.00f, 0.0f, false, 0.0f, 0.300f, 0.300f}}, // left toggle (start)
	{'S', -55.31f, -15.47f, -42.82f, 0, -47.6f, -23.8f, 11.35f, 1.20f, {3.09f, -49.0f, false, 0.0f, 0.446f, 0.559f}}, // G2 piece 1
	{'W', -60.00f, -17.79f, 56.82f, -1, -69.5f, -24.0f, 11.35f, 2.32f, {5.46f, -18.6f, false, 0.0f, 0.227f, 0.501f}}, // stack C
	{'S', -57.82f, -18.87f, -64.25f, 0, -47.6f, -23.8f, 11.35f, 3.32f, {0.42f, 56.8f, true, -63.1f, 0.197f, 0.231f}}, // G2 piece 2
	{'G', -52.99f, -37.61f, -28.35f, -1, -47.6f, -47.6f, 11.35f, 4.68f, {4.48f, -40.1f, false, 0.0f, 0.091f, 0.700f}}, // stack CS
	{'S', -51.71f, -34.38f, -158.77f, 0, -47.6f, -23.8f, 11.35f, 5.75f, {0.00f, 0.0f, true, -152.7f, 0.281f, 0.183f}}, // G2 piece 3
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 8.11f, {1.81f, -157.9f, true, -51.5f, 0.295f, 0.249f}}, // load 1: BARE PIN
	{'S', -35.05f, -49.12f, -97.69f, 1, -23.8f, -47.6f, 11.35f, 9.75f, {0.00f, 0.0f, true, -164.9f, 0.209f, 0.092f}}, // G3 piece 1
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 11.90f, {5.61f, -74.4f, false, 0.0f, 0.212f, 0.615f}}, // load 2: BARE PIN
	{'S', 14.34f, -53.88f, -123.57f, 4, 23.8f, -47.6f, 11.35f, 14.36f, {0.00f, 0.0f, true, -113.1f, 0.050f, 0.161f}}, // BR piece 1
	{'H', 7.36f, -63.90f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 15.40f, {0.75f, -123.6f, false, 0.0f, 0.248f, 0.498f}}, // bottom toggle
	{'W', 17.09f, -60.49f, -37.48f, -1, 24.0f, -69.5f, 11.35f, 16.34f, {0.00f, 0.0f, false, 0.0f, 0.672f, 0.499f}}, // stack D
	{'S', 18.57f, -57.67f, -152.57f, 4, 23.8f, -47.6f, 11.35f, 17.36f, {0.00f, 0.0f, true, -151.9f, 0.233f, 0.192f}}, // BR piece 2
	{'I', -19.25f, -61.33f, -149.85f, -1, -24.0f, -69.5f, -9.45f, 19.07f, {1.22f, -149.5f, false, 0.0f, 0.323f, 0.636f}}, // stack B
	{'S', -20.08f, -58.32f, 160.89f, 1, -23.8f, -47.6f, 11.35f, 19.72f, {0.00f, 167.7f, false, 0.0f, 0.309f, 0.168f}}, // G3 piece 2
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 21.88f, {2.56f, 160.2f, true, 121.8f, 0.148f, 0.158f}}, // load 3: stack
	{'S', -50.50f, -34.77f, -165.19f, 0, -47.6f, -23.8f, 11.35f, 23.40f, {0.00f, 0.0f, true, 152.6f, 0.113f, 0.566f}}, // G2 piece 4
	{'G', -33.67f, -29.41f, -119.62f, -1, -23.8f, -23.8f, 11.35f, 24.71f, {3.87f, -153.9f, false, 0.0f, 0.154f, 0.644f}}, // stack FS
	{'S', -29.10f, -37.56f, -27.84f, 1, -23.8f, -47.6f, 11.35f, 25.88f, {0.00f, 0.0f, true, -49.9f, 0.258f, 0.250f}}, // G3 piece 3
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 28.00f, {4.11f, -25.9f, false, 0.0f, 0.186f, 0.128f}}, // load 4: stack
	{'S', -35.07f, -48.92f, -96.70f, 1, -23.8f, -47.6f, 11.35f, 29.64f, {0.00f, 0.0f, true, -165.6f, 0.255f, 0.178f}}, // G3 piece 4
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 31.78f, {8.03f, -57.9f, false, 0.0f, 0.182f, 0.592f}}, // load 5: stack
	{'S', -34.99f, -49.52f, -99.72f, 1, -23.8f, -47.6f, 11.35f, 33.42f, {0.00f, 0.0f, true, -152.8f, 0.226f, 0.110f}}, // G3 piece 5
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 35.58f, {8.87f, -66.1f, false, 0.0f, 0.573f, 0.210f}}, // load 6: stack
	{'S', -34.87f, -50.10f, -102.74f, 1, -23.8f, -47.6f, 11.35f, 37.21f, {0.00f, 0.0f, true, -150.7f, 0.105f, 0.596f}}, // G3 piece 6
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 39.35f, {11.96f, -81.1f, false, 0.0f, 0.269f, 0.645f}}, // load 7: BARE PIN
	{'S', -9.91f, -7.37f, -126.66f, 2, 0.0f, 0.0f, 12.35f, 41.60f, {0.00f, 0.0f, true, 129.3f, 0.088f, 0.700f}}, // TALL piece 1
	{'I', -61.60f, 18.81f, -56.72f, -1, -69.5f, 24.0f, -9.45f, 43.52f, {0.47f, -126.7f, false, 0.0f, 0.310f, 0.301f}}, // stack A
	{'S', -46.22f, -12.53f, 6.98f, 0, -47.6f, -23.8f, 11.35f, 44.82f, {1.68f, -45.9f, false, 0.0f, 0.224f, 0.118f}}, // G2 piece 5
	{'I', 15.99f, 18.48f, 55.70f, -1, 23.8f, 23.8f, -9.45f, 46.92f, {0.00f, 0.0f, false, 0.0f, 0.349f, 0.067f}}, // stack FS2
	{'S', 8.45f, 9.00f, 43.21f, 2, 0.0f, 0.0f, 12.35f, 47.75f, {0.97f, 50.2f, false, 0.0f, 0.261f, 0.168f}}, // TALL piece 2
	{'I', 41.16f, 40.69f, 42.99f, -1, 47.6f, 47.6f, -9.45f, 49.33f, {0.00f, 41.7f, false, 0.0f, 0.289f, 0.167f}}, // stack CS2
	{'S', 9.96f, 7.30f, 53.77f, 2, 0.0f, 0.0f, 12.35f, 50.72f, {1.27f, 43.0f, false, 0.0f, 0.231f, 0.110f}}, // TALL piece 3
	{'I', 61.58f, -18.84f, 123.09f, -1, 69.5f, -24.0f, -9.45f, 52.63f, {1.95f, 61.6f, false, 0.0f, 0.272f, 0.235f}}, // stack X0
	{'S', 11.64f, -4.13f, 109.53f, 2, 0.0f, 0.0f, 12.35f, 54.15f, {0.00f, 0.0f, false, 0.0f, 0.286f, 0.305f}}, // TALL piece 4
	{'I', 61.52f, 18.93f, 57.58f, -1, 69.5f, 24.0f, -9.45f, 56.02f, {6.22f, 85.3f, false, 0.0f, 0.290f, 0.175f}}, // stack R2
	{'S', 11.19f, 5.22f, 65.00f, 2, 0.0f, 0.0f, 12.35f, 57.55f, {2.90f, 59.6f, false, 0.0f, 0.363f, 0.204f}}, // TALL piece 5
};
inline constexpr int SKILLS_188_COUNT = sizeof(SKILLS_188) / sizeof(PlanStep);

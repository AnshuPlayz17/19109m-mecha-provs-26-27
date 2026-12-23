#pragma once

#include "mlib/geometry.hpp"
#include "mlib/path.hpp"

// The 188 skills route. MADE BY docs/planner/make_code.py from docs/planner/skills188.plan: change the plan, not this file.
// 5 on Goal 2, 5 on Goal 3, 3 on the bottom-right short goal, 5 on the tall goal, park. Red side.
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
	{'S', -54.78f, -15.01f, -39.23f, 0, -47.6f, -23.8f, 11.35f, 1.19f, {0.00f, -65.2f, false, -101.6f, 0.285f, 0.302f}}, // G2 piece 1
	{'W', -61.26f, -16.19f, 46.55f, -1, -69.5f, -24.0f, 11.35f, 2.30f, {5.70f, -16.4f, false, 94.8f, 0.251f, 0.514f}}, // stack C
	{'S', -57.70f, -18.62f, -62.85f, 0, -47.6f, -23.8f, 11.35f, 3.23f, {0.00f, 43.8f, false, -77.6f, 0.177f, 0.500f}}, // G2 piece 2
	{'I', -61.10f, 19.68f, -62.79f, -1, -69.5f, 24.0f, -9.45f, 5.10f, {1.58f, -62.5f, false, -24.6f, 0.137f, 0.377f}}, // stack A
	{'S', -39.76f, -15.60f, 43.72f, 0, -47.6f, -23.8f, 11.35f, 6.77f, {0.00f, -44.3f, false, 68.4f, 0.700f, 0.097f}}, // G2 piece 3
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 9.69f, {8.93f, 38.6f, false, 44.6f, 0.138f, 0.569f}}, // load 1: BARE PIN
	{'S', -34.30f, -51.90f, -112.28f, 1, -23.8f, -47.6f, 11.35f, 11.42f, {0.00f, 82.0f, true, -156.8f, 0.063f, 0.630f}}, // G3 piece 1
	{'I', -39.34f, -52.19f, -60.97f, -1, -47.6f, -47.6f, -9.45f, 12.08f, {2.76f, -102.0f, false, -36.9f, 0.157f, 0.341f}}, // stack CS
	{'S', -34.24f, -52.06f, -113.11f, 1, -23.8f, -47.6f, 11.35f, 12.98f, {0.00f, -64.6f, true, -83.7f, 0.628f, 0.587f}}, // G3 piece 2
	{'W', -30.80f, -60.41f, -36.80f, -1, -24.0f, -69.5f, 11.35f, 14.26f, {3.37f, -102.9f, true, -65.1f, 0.125f, 0.050f}}, // stack B
	{'S', -30.10f, -57.04f, -146.27f, 1, -23.8f, -47.6f, 11.35f, 15.32f, {1.45f, -148.2f, false, -160.0f, 0.349f, 0.050f}}, // G3 piece 3
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 17.34f, {2.39f, -152.0f, false, 42.7f, 0.194f, 0.313f}}, // load 2: stack
	{'S', -52.59f, -33.99f, -153.90f, 0, -47.6f, -23.8f, 11.35f, 18.72f, {0.00f, 97.5f, false, 14.5f, 0.145f, 0.289f}}, // G2 piece 4
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 20.74f, {27.10f, 152.5f, false, -96.1f, 0.273f, 0.456f}}, // load 3: stack
	{'S', -35.15f, -47.70f, -90.51f, 1, -23.8f, -47.6f, 11.35f, 22.30f, {0.00f, 95.2f, false, -82.7f, 0.169f, 0.519f}}, // G3 piece 4
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 24.45f, {4.59f, -81.1f, false, 0.8f, 0.382f, 0.261f}}, // load 4: stack
	{'S', -51.46f, -34.48f, -160.14f, 0, -47.6f, -23.8f, 11.35f, 25.84f, {0.00f, 118.0f, false, 159.7f, 0.146f, 0.516f}}, // G2 piece 5
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 27.89f, {27.31f, 165.3f, false, 144.1f, 0.675f, 0.552f}}, // load 5: stack
	{'S', -35.09f, -48.73f, -95.74f, 1, -23.8f, -47.6f, 11.35f, 29.46f, {0.07f, 87.6f, false, -83.1f, 0.113f, 0.543f}}, // G3 piece 5
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 31.57f, {3.91f, -90.8f, false, -72.8f, 0.413f, 0.173f}}, // load 6: BARE PIN
	{'S', 14.53f, -54.15f, -125.23f, 4, 23.8f, -47.6f, 11.35f, 34.05f, {0.00f, 121.4f, false, -108.9f, 0.193f, 0.474f}}, // BR piece 1
	{'H', 8.57f, -63.90f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 35.11f, {0.00f, -117.8f, false, -157.1f, 0.381f, 0.573f}}, // bottom toggle
	{'W', 16.32f, -61.14f, -42.56f, -1, 24.0f, -69.5f, 11.35f, 36.09f, {0.97f, -167.2f, false, 120.1f, 0.692f, 0.543f}}, // stack D
	{'S', 19.26f, -58.00f, -156.44f, 4, 23.8f, -47.6f, 11.35f, 37.02f, {0.18f, -39.3f, false, -130.4f, 0.111f, 0.679f}}, // BR piece 2
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 39.80f, {3.10f, -157.3f, false, -58.0f, 0.101f, 0.508f}}, // load 7: BARE PIN
	{'S', -4.30f, -11.58f, -159.61f, 2, 0.0f, 0.0f, 12.35f, 42.25f, {0.00f, 91.5f, true, 176.8f, 0.163f, 0.434f}}, // TALL piece 1
	{'I', -14.39f, -24.71f, -84.47f, -1, -23.8f, -23.8f, -9.45f, 43.35f, {5.09f, -154.6f, false, -117.0f, 0.177f, 0.240f}}, // stack FS
	{'S', 15.36f, -40.01f, -48.05f, 4, 23.8f, -47.6f, 11.35f, 44.62f, {3.48f, -73.5f, false, 35.0f, 0.218f, 0.249f}}, // BR piece 3
	{'I', 18.61f, 15.90f, 33.31f, -1, 23.8f, 23.8f, -9.45f, 46.34f, {7.51f, -16.7f, false, 98.6f, 0.270f, 0.050f}}, // stack FS2
	{'S', 9.11f, 8.34f, 47.54f, 2, 0.0f, 0.0f, 12.35f, 47.42f, {0.43f, 39.8f, false, 9.5f, 0.683f, 0.407f}}, // TALL piece 2
	{'I', 40.13f, 41.82f, 52.28f, -1, 47.6f, 47.6f, -9.45f, 48.84f, {11.47f, 40.4f, false, 27.3f, 0.458f, 0.225f}}, // stack CS2
	{'S', 0.72f, 12.33f, 3.34f, 2, 0.0f, 0.0f, 12.35f, 50.43f, {18.84f, 57.0f, false, -12.9f, 0.310f, 0.126f}}, // TALL piece 3
	{'I', -19.19f, 61.37f, -30.61f, -1, -24.0f, 69.5f, -9.45f, 51.99f, {13.99f, -15.4f, false, -141.8f, 0.396f, 0.054f}}, // stack T
	{'S', 0.15f, 12.35f, 0.68f, 2, 0.0f, 0.0f, 12.35f, 53.51f, {13.78f, -30.0f, false, 5.0f, 0.565f, 0.138f}}, // TALL piece 4
	{'I', 19.06f, 61.44f, 31.52f, -1, 24.0f, 69.5f, -9.45f, 55.03f, {0.45f, -0.2f, false, -75.2f, 0.280f, 0.160f}}, // stack T2
	{'S', 2.52f, 12.09f, 11.80f, 2, 0.0f, 0.0f, 12.35f, 56.76f, {43.20f, 6.9f, false, 10.2f, 0.425f, 0.349f}}, // TALL piece 5
};
inline constexpr int SKILLS_188_COUNT = sizeof(SKILLS_188) / sizeof(PlanStep);

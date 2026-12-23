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
	{'S', -54.32f, -14.66f, -36.32f, 0, -47.6f, -23.8f, 11.35f, 1.21f, {6.13f, -59.6f, false, -47.0f, 0.187f, 0.241f}}, // G2 piece 1
	{'W', -61.25f, -16.21f, 46.63f, -1, -69.5f, -24.0f, 11.35f, 2.26f, {4.79f, -31.9f, false, 47.4f, 0.367f, 0.380f}}, // stack C
	{'S', -57.36f, -18.01f, -59.31f, 0, -47.6f, -23.8f, 11.35f, 3.33f, {0.00f, 67.4f, true, -67.7f, 0.425f, 0.258f}}, // G2 piece 2
	{'I', -61.07f, 19.73f, -63.14f, -1, -69.5f, 24.0f, -9.45f, 5.03f, {0.00f, -56.5f, false, -139.0f, 0.531f, 0.700f}}, // stack A
	{'S', -38.61f, -16.87f, 52.34f, 0, -47.6f, -23.8f, 11.35f, 6.59f, {0.00f, -145.8f, false, 3.1f, 0.700f, 0.104f}}, // G2 piece 3
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 9.16f, {7.47f, 51.1f, false, -3.3f, 0.211f, 0.610f}}, // load 1: BARE PIN
	{'S', -34.04f, -52.49f, -115.50f, 1, -23.8f, -47.6f, 11.35f, 10.93f, {0.26f, 100.2f, false, -48.4f, 0.247f, 0.195f}}, // G3 piece 1
	{'I', -39.61f, -52.65f, -57.69f, -1, -47.6f, -47.6f, -9.45f, 11.60f, {1.96f, -106.7f, false, -83.4f, 0.651f, 0.210f}}, // stack CS
	{'S', -34.12f, -52.32f, -114.57f, 1, -23.8f, -47.6f, 11.35f, 12.50f, {1.35f, -57.7f, false, -39.8f, 0.180f, 0.379f}}, // G3 piece 2
	{'W', -31.28f, -60.79f, -39.89f, -1, -24.0f, -69.5f, 11.35f, 13.73f, {8.45f, -109.4f, false, 80.8f, 0.271f, 0.418f}}, // stack B
	{'S', -32.83f, -54.48f, -127.32f, 1, -23.8f, -47.6f, 11.35f, 15.15f, {5.66f, -63.4f, true, -139.7f, 0.229f, 0.418f}}, // G3 piece 3
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 17.15f, {6.79f, -153.5f, false, 121.0f, 0.278f, 0.196f}}, // load 2: stack
	{'S', -52.76f, -33.91f, -152.94f, 0, -47.6f, -23.8f, 11.35f, 18.46f, {0.00f, 98.3f, false, 76.1f, 0.229f, 0.449f}}, // G2 piece 4
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 20.39f, {27.75f, 157.5f, false, -148.2f, 0.190f, 0.428f}}, // load 3: stack
	{'S', -35.15f, -47.32f, -88.57f, 1, -23.8f, -47.6f, 11.35f, 21.79f, {0.00f, 33.1f, false, -89.0f, 0.177f, 0.690f}}, // G3 piece 4
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 23.72f, {3.72f, -88.1f, false, 31.8f, 0.171f, 0.682f}}, // load 4: stack
	{'S', -52.66f, -33.96f, -153.55f, 0, -47.6f, -23.8f, 11.35f, 25.01f, {0.00f, 63.0f, false, 139.7f, 0.145f, 0.700f}}, // G2 piece 5
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 26.96f, {27.90f, 156.8f, false, 39.3f, 0.175f, 0.504f}}, // load 5: stack
	{'S', -35.12f, -46.80f, -85.97f, 1, -23.8f, -47.6f, 11.35f, 28.37f, {0.01f, -41.7f, false, -71.9f, 0.202f, 0.700f}}, // G3 piece 5
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 30.28f, {3.26f, -86.3f, false, -14.0f, 0.200f, 0.700f}}, // load 6: BARE PIN
	{'S', 14.68f, -54.36f, -126.53f, 4, 23.8f, -47.6f, 11.35f, 32.78f, {0.00f, 37.1f, true, -112.5f, 0.124f, 0.257f}}, // BR piece 1
	{'H', 9.00f, -63.90f, -180.00f, -1, 0.0f, 0.0f, 0.00f, 33.78f, {1.96f, -129.9f, false, -58.8f, 0.421f, 0.393f}}, // bottom toggle
	{'W', 17.76f, -60.02f, -33.32f, -1, 24.0f, -69.5f, 11.35f, 34.69f, {1.49f, -167.9f, false, 71.7f, 0.615f, 0.448f}}, // stack D
	{'S', 19.72f, -58.19f, -158.93f, 4, 23.8f, -47.6f, 11.35f, 35.63f, {0.00f, 56.4f, false, -113.5f, 0.388f, 0.428f}}, // BR piece 2
	{'L', -56.50f, -59.20f, 90.00f, -1, 0.0f, 0.0f, 0.00f, 38.30f, {2.43f, -161.9f, false, -105.6f, 0.096f, 0.490f}}, // load 7: BARE PIN
	{'S', -4.20f, -11.61f, -160.13f, 2, 0.0f, 0.0f, 12.35f, 40.68f, {0.00f, 114.7f, true, 158.2f, 0.166f, 0.427f}}, // TALL piece 1
	{'I', -14.52f, -22.02f, -100.88f, -1, -23.8f, -23.8f, -9.45f, 41.60f, {7.65f, -147.5f, false, -72.7f, 0.098f, 0.361f}}, // stack FS
	{'S', 16.24f, -39.13f, -41.74f, 4, 23.8f, -47.6f, 11.35f, 42.92f, {10.70f, -68.3f, false, -2.3f, 0.287f, 0.251f}}, // BR piece 3
	{'I', 18.94f, 15.69f, 30.93f, -1, 23.8f, 23.8f, -9.45f, 44.57f, {11.49f, -17.9f, false, 83.8f, 0.346f, 0.050f}}, // stack FS2
	{'S', 10.18f, 6.99f, 55.53f, 2, 0.0f, 0.0f, 12.35f, 45.65f, {0.02f, 38.9f, false, 24.2f, 0.418f, 0.131f}}, // TALL piece 2
	{'I', 39.95f, 42.05f, 54.00f, -1, 47.6f, 47.6f, -9.45f, 47.10f, {1.36f, 53.2f, false, 14.2f, 0.346f, 0.355f}}, // stack CS2
	{'S', 2.67f, 12.06f, 12.48f, 2, 0.0f, 0.0f, 12.35f, 48.62f, {27.62f, 61.5f, false, 44.5f, 0.689f, 0.050f}}, // TALL piece 3
	{'I', -18.93f, 61.53f, -32.45f, -1, -24.0f, 69.5f, -9.45f, 50.26f, {15.07f, -18.8f, false, 178.8f, 0.251f, 0.089f}}, // stack T
	{'S', 1.05f, 12.31f, 4.89f, 2, 0.0f, 0.0f, 12.35f, 51.79f, {13.76f, -31.9f, false, 3.8f, 0.596f, 0.153f}}, // TALL piece 4
	{'I', 18.96f, 61.50f, 32.20f, -1, 24.0f, 69.5f, -9.45f, 53.30f, {0.00f, 8.5f, false, -18.9f, 0.194f, 0.509f}}, // stack T2
	{'S', -4.71f, 11.42f, -22.41f, 2, 0.0f, 0.0f, 12.35f, 55.03f, {4.27f, 32.2f, false, 2.9f, 0.284f, 0.171f}}, // TALL piece 5
};
inline constexpr int SKILLS_188_COUNT = sizeof(SKILLS_188) / sizeof(PlanStep);

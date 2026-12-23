// Skills planner, step 3: changes the curves a little until the SIMULATED robot (tests/skills188_sim.cpp) keeps its distance
// from everything, also with a weak battery or one strong side. Prints the changed curves; make_code.py uses them.
// g++ -std=c++20 -O3 -pthread smooth.cpp -o smooth && ./smooth 60 > skills188.legs && python3 make_code.py
#define NO_MAIN
#include "../../tests/skills188_sim.cpp"
#include <chrono>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>
int main(int, char** v) {
	const int N = SKILLS_188_COUNT;
	double secs = atof(v[1]);
	auto t0 = std::chrono::steady_clock::now();
	auto el = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
	std::mutex m;
	std::vector<PlanStep> best(SKILLS_188, SKILLS_188 + N);
	double bestCost = 1e9;
	auto run = [&](int seed) {
		std::mt19937 r(seed);
		std::normal_distribution<float> g(0, 1);
		std::vector<PlanStep> q(SKILLS_188, SKILLS_188 + N);
		auto cost = [&] {
			route = q.data();
			double c = 0;
			for (float p : {0.95f, 1.0f, 1.05f}) {
				Result a = drive(p, p == 1 ? 0.03f : 0, 0, false);
				c += a.time + a.hits + 0.3 * a.pinCount() + 6 * std::max(0.0f, a.sweep - 1.9f) + 6 * std::max(0.0f, 0.6f - a.close) + 6 * std::max(0.0f, 0.25f - a.wall) + 2 * std::max(0.0f, a.endOff - 0.4f) + std::max(0.0f, a.endTurn - 3) * 0.3;
			}
			return c;
		};
		double c = cost();
		while (el() < secs) {
			int i = 1 + r() % (N - 1);
			PlanStep old = q[i];
			mlib::Leg& l = q[i].leg;
			switch (r() % 5) {
				case 0: l.ease = std::max(0.0f, l.ease + g(r)); if (l.ease > 0.2f && old.leg.ease <= 0.2f) l.easeTo = q[i - 1].heading; break;
				case 1: l.easeTo += g(r) * 6; break;
				case 2: l.face += g(r) * 5; break;
				case 3: l.k1 = std::clamp(l.k1 + g(r) * 0.05f, 0.05f, 0.7f); break;
				default: l.k2 = std::clamp(l.k2 + g(r) * 0.05f, 0.05f, 0.7f);
			}
			double n = cost();
			if (n < c) c = n; else q[i] = old;
			if (r() % 100 == 0) { // share the best one
				std::lock_guard<std::mutex> lock(m);
				if (c < bestCost) bestCost = c, best = q; else c = bestCost, q = best;
			}
		}
		std::lock_guard<std::mutex> lock(m);
		if (c < bestCost) bestCost = c, best = q;
	};
	std::vector<std::thread> t;
	for (int k = 0; k < 4; k++) t.emplace_back(run, k + 1);
	for (auto& x : t) x.join();
	for (int i = 0; i < N; i++) { auto& l = best[i].leg; printf("%d %.2f %.1f %d %.1f %.3f %.3f\n", i, l.ease, l.easeTo, l.spin, l.face, l.k1, l.k2); }
	fprintf(stderr, "cost %.2f\n", bestCost / 3);
}

// Skills planner, step 3: changes the curves and the angles at the goals until the SIMULATED robot
// (tests/skills_sim.cpp) is quick and keeps its distance from everything, also with noise, a weak battery or one strong side.
// g++ -std=c++20 -O3 -pthread smooth.cpp -o smooth && ./smooth 60 4 > 188.legs && python3 make_code.py 188   (seconds, threads; add -DRUN=183 to g++ for the 183)
#define NO_MAIN
#include "../../tests/skills_sim.cpp"
#include <chrono>
#include <mutex>
#include <thread>
#include <vector>
int main(int, char** v) {
	const int N = ROUTE_COUNT;
	double secs = atof(v[1]);
	auto t0 = std::chrono::steady_clock::now();
	auto el = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
	std::mutex m;
	std::vector<PlanStep> best(ROUTE, ROUTE + N);
	double bestCost = 1e9;
	auto run = [&](int seed) {
		std::mt19937 r(seed);
		std::normal_distribution<float> g(0, 1);
		std::uniform_real_distribution<double> u(0, 1);
		std::vector<PlanStep> q(ROUTE, ROUTE + N);
		route = q.data();
		auto cost = [&](int from, int to, bool more) { // average over different robots
			double c = 0;
			const struct { float power, lean, start; int seed; } robots[] = {{1, 0, 0, 0}, {0.96f, 0.03f, 0.2f, 7}, {1.04f, -0.03f, -0.2f, 8}, {1, 0.03f, -0.2f, 9}, {1 - WEAK, -0.04f, 0.2f, 10}, {1.05f, 0.04f, 0.1f, 11}, {0.98f, -0.02f, 0, 12}, {1.02f, 0.02f, 0, 13}};
			const float grips[] = {1, 1.05f - LESS_GRIP, 1.2f, 0.9f, 1.1f, 1.02f - LESS_GRIP, 1.22f, 1};
			int n = more ? 8 : 4;
			for (int k = 0; k < n; k++) {
				Result a = drive(robots[k].power, robots[k].lean, robots[k].start, false, robots[k].seed > 0, robots[k].seed, nullptr, from, to, grips[k]);
				c += a.time + (a.hits > 0 ? 4 + 0.05 * a.hits : 0) + 6 * std::max(0.0f, 0.45f - a.close) + 6 * std::max(0.0f, 0.30f - a.wall) + 4 * std::max(0.0f, a.sweep - 1.7f) +
				     std::max(0.0f, a.endOff - 0.5f) + 0.1 * std::max(0.0f, a.endTurn - 4) + 0.3 * a.pinCount() + 6 * std::max(0.0f, a.over);
			}
			return c / n;
		};
		double T0 = el(), share = T0 + (secs - T0) * 0.4;
		// it wanders: keep the best whole run it has seen, and go back to it when it gets much worse
		std::vector<PlanStep> top = q;
		double topCost = cost(0, N, true), look = T0;
		while (el() < secs) {
			if (el() > look) {
				look += (secs - T0) / 40;
				double now = cost(0, N, true);
				if (now < topCost) topCost = now, top = q;
				else if (now > topCost + 0.25) std::copy(top.begin(), top.end(), q.begin());
			}
			double temp = (getenv("TEMP0") ? atof(getenv("TEMP0")) : 0.03) * std::max(0.0, 1 - (el() - T0) / ((secs - T0) * 0.8)) + 1e-4;
			int i = 1 + r() % (N - 1), from = std::max(0, i - 2), to = std::min(N, i + 3);
			PlanStep old = q[i], next = i + 1 < N ? q[i + 1] : q[i];
			double before = cost(from, to, el() > share);
			bool more = el() > share;
			if (more) before = cost(from, to, true);
			float size = u(r) < 0.3 ? 2.5f : 0.8f;
			for (int k = 1 + r() % 2; k > 0; k--) {
				mlib::Leg& l = q[i].leg;
				switch (r() % 8) {
					case 0: l.ease = std::max(0.0f, l.ease + g(r) * size); if (l.ease > 0.2f && old.leg.ease <= 0.2f) l.easeTo = q[i - 1].heading; break;
					case 1: l.easeTo += g(r) * 6 * size; break;
					case 2: l.face += g(r) * 5 * size; break;
					case 3: l.k1 = std::clamp(l.k1 + g(r) * 0.05f * size, 0.05f, 0.7f); break;
					case 4: l.k2 = std::clamp(l.k2 + g(r) * 0.05f * size, 0.05f, 0.7f); break;
					case 5: if (u(r) < 0.1) { l.spin = !l.spin; l.face = q[i].heading + g(r) * 20; } break;
					default: { // another angle at the goal or stack
						if (q[i].act == 'L' || q[i].act == 'M') break;
						if (q[i].act == 'H') { if (q[i].y > -60) break; q[i].x = std::clamp(q[i].x + g(r) * size, -9.0f, 9.0f); break; }
						float turn = g(r) * 4 * size;
						Spot at = fromTouching(q[i].tx, q[i].ty, q[i].reach, q[i].heading + turn);
						q[i].x = at.x, q[i].y = at.y, q[i].heading = static_cast<float>(wrap(at.heading));
						if (r() % 2) l.face += turn;
						if (i + 1 < N && r() % 2) q[i + 1].leg.easeTo += turn;
					}
				}
			}
			double after = cost(from, to, more);
			if (!(after < before || u(r) < std::exp((before - after) / temp))) { q[i] = old; if (i + 1 < N) q[i + 1] = next; }
		}
		double c = cost(0, N, true);
		if (topCost < c) c = topCost, std::copy(top.begin(), top.end(), q.begin());
		std::lock_guard<std::mutex> lock(m);
		if (c < bestCost) bestCost = c, best = q;
	};
	std::vector<std::thread> t;
	for (int k = 0; k < atoi(v[2]); k++) t.emplace_back(run, k + 1);
	for (auto& x : t) x.join();
	float done[ROUTE_COUNT];
	route = best.data();
	drive(1, 0, 0, false, false, 5, done);
	for (int i = 0; i < N; i++) {
		auto& l = best[i].leg;
		printf("%d %.2f %.1f %d %.1f %.3f %.3f %.2f %.2f %.2f %.2f\n", i, l.ease, wrap(l.easeTo), l.spin, wrap(l.face), l.k1, l.k2, best[i].x, best[i].y, best[i].heading, done[i]);
	}
	int clean = 0; // the same 200 robots as the test
	std::mt19937 rng(1);
	for (int n = 0; n < 200; n++) {
		float a, b, s, grip;
		randomRobot(rng, a, b, s, grip);
		Result r = drive(a, b, s, false, true, n + 10, nullptr, 0, N, grip);
		clean += r.hits == 0 && r.wall > -0.15f && r.sweep < CLAW_SWEEP + 0.2f;
	}
	fprintf(stderr, "%.2f s, cost %.2f, clean %d of 200\n", done[N - 1], bestCost, clean);
}

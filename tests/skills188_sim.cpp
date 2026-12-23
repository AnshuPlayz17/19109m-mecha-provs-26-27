// Drives the whole 188 route on a computer: the robot's real route table and path follower, a simple model of the
// drivetrain, and a crash check against the goals, walls, clusters and stacks still on the field.
#include "../include/skills188.hpp"

#include <cstdio>
#include <cstdlib>
#include <random>
using namespace mlib;

static const float T = 23.8f, W = 71.4f;
static const float OBST[][3] = {{-2*T,-T,3.5},{-T,-2*T,3.5},{0,0,4.5},{-2*T,T,3.5},{T,-2*T,3.5},{-T,2*T,3.5},{2*T,-T,3.5},{T,2*T,3.5},{2*T,T,3.5}, // goals
                                {-T,T,5.9f},{T,-T,5.9f},{-2*T,2*T,5.9f},{2*T,-2*T,5.9f}}; // clusters
static const float STACKS[][2] = {{-69.5f,24},{-69.5f,-24},{-T,-T},{-2*T,-2*T},{-24,-69.5f},{24,-69.5f},{69.5f,24},{T,T},{2*T,2*T},{24,69.5f},{-24,69.5f},{69.5f,-24}};

static const float CLAW_SWEEP = 2.2f; // in: how far to the side the stack may be while the open claw leaves it (PLANNED)
static thread_local const PlanStep* route = SKILLS_188; // docs/planner/smooth.cpp tries changed ones

struct Result { float time = 0, close = 99, endOff = 0, endTurn = 0, wall = 99; int hits = 0; float sweep = 0; bool pins[4] = {}; int pinCount() const { return pins[0] + pins[1] + pins[2] + pins[3]; } };

/** `power`: battery / motor strength (1 = normal). `lean`: one side this much stronger. `slip`: how much more it rolls than planned at the start. */
static Result drive(float power, float lean, float startOff, bool print, bool resets = false) {
	Result r;
	DriveLimits lim;
	const float k = lim.accel / lim.top;
	double x = route[0].x + startOff, y = route[0].y, h = route[0].heading * RAD, wl = 0, wr = 0;
	bool gone[12] = {};
	static thread_local Path parts[3];
	float stepWall = 99;
	bool leaving = false;
	std::mt19937 rng(5);
	std::normal_distribution<float> noise(0, 1);
	int ticks = 0;
	auto check = [&](int step) {
		double c = std::cos(h), s = std::sin(h);
		auto gap = [&](float ox, float oy, double& side) {
			double dx = ox - x, dy = oy - y;
			side = std::abs(dx * c - dy * s);
			return std::hypot(std::max(side - 6.5, 0.0), std::max(std::abs(dx * s + dy * c) - 7.25, 0.0));
		};
		double side;
		for (auto& o : OBST) {
			float g = static_cast<float>(gap(o[0], o[1], side)) - o[2];
			if (g < r.close) r.close = g;
			if (g < 0) { r.hits++; if (print) printf("  step %d touches (%.1f, %.1f) by %.2f\n", step, o[0], o[1], -g); }
		}
		// driving off a goal: the open claw is still around the stack, so it may not swing sideways into it
		if (leaving && step && route[step - 1].act == 'S') {
			double dx = route[step - 1].tx - x, dy = route[step - 1].ty - y, ahead = dx * s + dy * c;
			side = std::abs(dx * c - dy * s);
			float reach = route[step - 1].reach - 11.35f;
			if (ahead < -13 - reach) leaving = false;
			else r.sweep = std::max(r.sweep, static_cast<float>(side));
		}
		const float PINS[][2] = {{-T, 0}, {0, -T}, {T, 0}, {0, T}}; // loose midfield pins: pushing one costs a little speed
		for (int i = 0; i < 4; i++) if (gap(PINS[i][0], PINS[i][1], side) < 1) r.pins[i] = true;
		for (int i = 0; i < 12; i++) {
			if (gone[i]) continue;
			float g = static_cast<float>(gap(STACKS[i][0], STACKS[i][1], side)) - 1.6f;
			bool mine = std::hypot(STACKS[i][0] - route[step].tx, STACKS[i][1] - route[step].ty) < 0.3f;
			if (g < 0 && !(mine && side < 3.5)) { r.hits++; if (print) printf("  step %d touches stack %d by %.2f\n", step, i, -g); }
		}
		float wall = static_cast<float>(W - std::max(std::abs(x) + 6.5 * std::abs(c) + 7.25 * std::abs(s), std::abs(y) + 6.5 * std::abs(s) + 7.25 * std::abs(c)));
		if (route[step].act == 'H' || (step && route[step - 1].act == 'H')) wall = 99; // at a toggle it's meant to push on the wall
		if (wall < stepWall) stepWall = wall;
		r.wall = std::min(r.wall, wall);
	};
	float prev = 0;
	for (int i = 0; i < SKILLS_188_COUNT; i++) {
		const PlanStep& st = route[i];
		float before = r.time;
		leaving = true;
		if (i > 0) {
			Spot now {static_cast<float>(x), static_cast<float>(y), static_cast<float>(h / RAD)};
			int n = planLeg(now, {st.x, st.y, st.heading}, route[i - 1].leaves(), st.arrives(), st.leg, lim.half, parts);
			for (int j = 0; j < n; j++) {
				PathFollower f(parts[j], lim);
				Spot seen {static_cast<float>(x), static_cast<float>(y), static_cast<float>(h / RAD)};
				for (int ms = 0; ms < 4000; ms += 10) {
					Spot told = seen;
					if (resets) { // a little noise, and a position reset that jumps back and forth twice a second
						told.x += noise(rng) * 0.01f + ((ticks / 25) % 2 ? 0.2f : 0), told.y += noise(rng) * 0.01f, told.heading += noise(rng) * 0.05f;
						ticks++;
					}
					auto p = f.step(told); // 10 ms old, like on the robot
					seen = {static_cast<float>(x), static_cast<float>(y), static_cast<float>(h / RAD)};
					if (p.done) break;
					for (int q = 0; q < 10; q++) {
						wl += (p.left * lim.top * power * (1 + lean) - wl) * k * 0.001;
						wr += (p.right * lim.top * power - wr) * k * 0.001;
						double v = (wl + wr) / 2, turn = (wl - wr) / 2 / lim.half;
						h += turn * 0.001;
						x += v * std::sin(h) * 0.001, y += v * std::cos(h) * 0.001;
					}
					r.time += 0.01f;
					check(i);
				}
			}
			float off = static_cast<float>(std::hypot(x - st.x, y - st.y)), turn = static_cast<float>(std::abs(wrap(h / RAD - st.heading)));
			r.endOff = std::max(r.endOff, off), r.endTurn = std::max(r.endTurn, turn);
			if (print) printf("%2d %c  drove %.2f s (all planned %.2f)  off %.2f in %.1f deg, wall %.2f\n", i, st.act, r.time - before, st.planned - prev, off, turn, stepWall);
			stepWall = 99;
			wl = wr = 0; // it stops to do something
		}
		prev = st.planned;
		r.time += st.act == 'H' ? (i ? 0.35f : 0.37f) : st.act == 'S' ? 0.2f : st.act == 'I' ? 0.4f : st.act == 'L' ? 0.5f : 0.07f;
		for (int s = 0; s < 12; s++) if (std::hypot(STACKS[s][0] - st.tx, STACKS[s][1] - st.ty) < 0.3f) gone[s] = true;
	}
	return r;
}

#ifndef NO_MAIN
int main(int argc, char**) {
	bool ok = true;
	struct { const char* name; float power, lean, start, most; bool resets = false; } runs[] = {{"as planned", 1, 0, 0, 60}, {"5% weaker", 0.95f, 0, 0, 62}, {"5% stronger", 1.05f, 0, 0, 60}, {"one side 4% stronger", 1, 0.04f, 0, 60}, {"starts 0.3 in off", 1, 0, 0.3f, 60}, {"noise and resets", 1, 0, 0, 60, true}};
	for (auto& t : runs) {
		Result r = drive(t.power, t.lean, t.start, argc > 1 && t.power == 1 && t.lean == 0 && t.start == 0 && !t.resets, t.resets);
		bool good = r.hits == 0 && r.sweep < CLAW_SWEEP && r.wall > 0 && r.time < t.most && r.endOff < 1;
		ok &= good;
		printf("%s  188 %-22s %.2f s, goals and clusters %.2f in clear, wall %.2f, worst stop %.2f in %.1f deg off, touches %d, claw sideways %.1f, pins pushed %d\n", good ? "ok  " : "FAIL", t.name, r.time, r.close, r.wall, r.endOff, r.endTurn, r.hits, r.sweep, r.pinCount());
	}
	return !ok;
}
#endif

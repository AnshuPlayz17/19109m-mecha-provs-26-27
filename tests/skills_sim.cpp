// Drives a whole skills route on a computer (188 by default, others with -DRUN=183, -DRUN=A1 ...): the robot's real route table and path follower, a simple model of the
// drivetrain, and a crash check against the goals, walls, clusters and stacks still on the field.
#ifndef RUN
#define RUN 188
#endif
#include "../include/routes/all.hpp"
#include "../include/measured.hpp"
#define JOIN2(a, b) a##b
#define JOIN(a, b) JOIN2(a, b)
static constexpr PlannedRun PLAN = JOIN(RUN_, RUN);
#define ROUTE PLAN.steps
static constexpr int ROUTE_COUNT = PLAN.count;
static constexpr float LIMIT = PLAN.match ? 15 : 60; // s
// how different the 200 test robots are: weaker / stronger battery, how much easier the wheels slide, start spot (in)
struct Spread { float weak, strong, slide, start; };
static constexpr Spread SPREAD = PLAN.cruise < 74 ? Spread {0.12f, 0.05f, 0.4f, 0.5f} : PLAN.grip < 40 ? Spread {0.08f, 0.05f, 0.4f, 0.4f} : PLAN.grip < 50 ? Spread {0.08f, 0.05f, 0.3f, 0.4f} : Spread {0.05f, 0.05f, 0.25f, 0.3f};
#ifndef SLIPPERY // -DSLIPPERY=0.4 when tuning: also for wheels that slide 40% easier
#define SLIPPERY SPREAD.slide
#endif
static constexpr float WEAK = SPREAD.weak, STRONG = SPREAD.strong, LESS_GRIP = SLIPPERY, START_OFF = SPREAD.start;

#include <cstdio>
#include <cstdlib>
#include <random>
using namespace mlib;

static const float T = 23.8f, W = 71.4f;
static const float OBST[][3] = {{-2*T,-T,3.5},{-T,-2*T,3.5},{0,0,4.5},{-2*T,T,3.5},{T,-2*T,3.5},{-T,2*T,3.5},{2*T,-T,3.5},{T,2*T,3.5},{2*T,T,3.5}, // goals
                                {-T,T,5.9f},{T,-T,5.9f},{-2*T,2*T,5.9f},{2*T,-2*T,5.9f}}; // clusters
static const float STACKS[][2] = {{-69.5f,24},{-69.5f,-24},{-T,-T},{-2*T,-2*T},{-24,-69.5f},{24,-69.5f},{69.5f,24},{T,T},{2*T,2*T},{24,69.5f},{-24,69.5f},{69.5f,-24},{-T,0},{0,-T}}; // the last two: on the corners of the midfield tape

static const float CLAW_SWEEP = 2.2f; // in: how far to the side the stack may be while the open claw leaves it (PLANNED)
// how long things take while standing still, s (PLANNED: measure on the robot)
static const float SCORE_S = 0.2f, GRAB_S = 0.07f, LOAD_S = 0.5f, TOGGLE_S = 0.35f, START_S = 0.37f, INTAKE_S = 0.2f, PIN_S = 0.3f; // PIN_S: a loose cluster pin takes a bit longer than a stack
static const float FINISH_INTAKE_S = 0.25f; // the stack goes on into the claw while it already drives off; then it can lift
static const float UP = 30, DOWN = 40; // the cascade, in/s
static thread_local const PlanStep* route = ROUTE; // docs/planner/smooth.cpp tries changed ones

struct Result { float time = 0, close = 99, endOff = 0, endTurn = 0, wall = 99; int hits = 0; float sweep = 0, lift = 0; bool pins[4] = {}; float over = -99, must = 0; /* must: when the part that has to fit was done */ int pinCount() const { return pins[0] + pins[1] + pins[2] + pins[3]; } };

/** `power`: battery / motor strength (1 = normal). `lean`: one side this much stronger. `slip`: how much more it rolls than planned at the start. */
static float slide = measured::SLIDE; // in/s^2: how hard the wheels hold it from sliding sideways in a curve. All omni: low (PLANNED, 0.15 g: include/measured.hpp)
static FILE* frames = nullptr; // the video is made from this (docs/video3d/make_run.py)

static Result drive(float power, float lean, float startOff, bool print, bool resets = false, int seed = 5, float* done = nullptr, int from = 0, int to = ROUTE_COUNT, float gripScale = 1) {
	const double hold = slide * gripScale;
	Result r;
	const DriveLimits lim = measured::limits(PLAN);
	const float k = lim.accel / lim.top;
	double x = route[from].x + startOff, y = route[from].y, h = route[from].heading * RAD, wl = 0, wr = 0, drift = 0;
	bool gone[14] = {};
	static thread_local Path parts[3];
	float stepWall = 99;
	bool leaving = false;
	std::mt19937 rng(seed);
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
		for (int i = PLAN.match ? 2 : 0; i < 4; i++) if (gap(PINS[i][0], PINS[i][1], side) < 1) r.pins[i] = true;
		for (int i = 0; i < 14; i++) {
			if (gone[i] || (i > 11 && !PLAN.match)) continue; // (in skills they are only loose pins, see above)
			float g = static_cast<float>(gap(STACKS[i][0], STACKS[i][1], side)) - 1.6f;
			bool mine = std::hypot(STACKS[i][0] - route[step].tx, STACKS[i][1] - route[step].ty) < 0.3f;
			if (g < 0 && !(mine && side < 3.5)) { r.hits++; if (print) printf("  step %d touches stack %d by %.2f\n", step, i, -g); }
		}
		if (PLAN.zones) {
			float o = static_cast<float>(zone::over(PLAN.zones, x, y, c, s));
			r.over = std::max(r.over, o);
			if (o > 0.4f) { r.hits++; if (print) printf("  step %d leaves its zone by %.2f\n", step, o); }
		}
		float wall = static_cast<float>(W - std::max(std::abs(x) + 6.5 * std::abs(c) + 7.25 * std::abs(s), std::abs(y) + 6.5 * std::abs(s) + 7.25 * std::abs(c)));
		if (route[step].act == 'H' || (step && route[step - 1].act == 'H')) wall = 99; // at a toggle it's meant to push on the wall
		if (wall < stepWall) stepWall = wall;
		r.wall = std::min(r.wall, wall);
	};
	float prev = 0, height = 0, freeAt = 0; // of the claw, and when it may start to lift
	int on[5] = {0, 0, PLAN.match, PLAN.match, PLAN.match}; // in a match every neutral goal starts with a pin
	for (int i = 0; i < from; i++) { // only part of the run: what happened before
		if (route[i].act == 'S') on[route[i].goal]++;
		for (int s = 0; s < 14; s++) if (std::hypot(STACKS[s][0] - route[i].tx, STACKS[s][1] - route[i].ty) < 0.3f) gone[s] = true;
	}
	for (int i = from; i < to; i++) {
		const PlanStep& st = route[i];
		float before = r.time;
		leaving = true;
		if (i > from) {
			Spot now {static_cast<float>(x), static_cast<float>(y), static_cast<float>(h / RAD)};
			int n = planLeg(now, {st.x, st.y, st.heading}, route[i - 1].leaves(), st.arrives(), st.leg, lim.half, parts);
			for (int j = 0; j < n; j++) {
				PathFollower f(parts[j], lim);
				Spot seen {static_cast<float>(x), static_cast<float>(y), static_cast<float>(h / RAD)};
				for (int ms = 0; ms < 4000; ms += 10) {
					Spot told = seen;
					if (resets) { // a little noise, and a position reset that jumps back and forth twice a second
						(seed % 2 ? told.x : told.y) += (ticks / 25) % 2 ? 0.2f : 0;
						told.x += noise(rng) * 0.01f, told.y += noise(rng) * 0.01f, told.heading += noise(rng) * 0.05f;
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
						// sideways: it wants to go on straight while the robot turns under it, only the wheels' grip stops that
						drift -= v * turn * 0.001;
						drift -= std::clamp(drift, -hold * 0.001, hold * 0.001);
						x += (v * std::sin(h) + drift * std::cos(h)) * 0.001, y += (v * std::cos(h) - drift * std::sin(h)) * 0.001;
					}
					r.time += 0.01f;
					if (frames) fprintf(frames, "F %.3f %.3f %.3f %.3f %d\n", r.time, x, y, h / RAD, i);
					check(i);
				}
			}
			float off = static_cast<float>(std::hypot(x - st.x, y - st.y)), turn = static_cast<float>(std::abs(wrap(h / RAD - st.heading)));
			r.endOff = std::max(r.endOff, off), r.endTurn = std::max(r.endTurn, turn);
			if (print) printf("%2d %c  drove %.2f s (all planned %.2f)  off %.2f in %.1f deg, wall %.2f\n", i, st.act, r.time - before, st.planned - prev, off, turn, stepWall);
			stepWall = 99;
			wl = wr = drift = 0; // it stops to do something
		}
		if (frames) fprintf(frames, "F %.3f %.3f %.3f %.3f %d\n", r.time, x, y, h / RAD, i);
		float there = r.time;
		if (st.act == 'S') { // wait for the cascade if it isn't up yet
			const float goals[5] = {3.25f, 3.25f, 8.77f, 5.77f, 5.77f};
			height = goals[st.goal] + (on[st.goal] ? 5.9f + 6.5f * (on[st.goal] - 1) : 0) + 1.2f;
			on[st.goal]++;
			float ready = i > from + 1 ? freeAt + height / UP + 0.1f : 0;
			if (ready > r.time) r.lift += ready - r.time, r.time = ready;
		} else if (st.act != 'H') { // down again before the next pickup
			float ready = freeAt + height / DOWN;
			if (ready > r.time) r.lift += ready - r.time, r.time = ready;
			height = 0;
		}
		prev = st.planned;
		r.time += st.act == 'M' ? 0 : st.act == 'H' ? (i ? TOGGLE_S : START_S) : st.act == 'S' ? SCORE_S : st.act == 'I' ? INTAKE_S : st.act == 'C' ? PIN_S : st.act == 'L' ? LOAD_S : GRAB_S;
		if (st.act != 'H') freeAt = r.time + (st.act == 'I' || st.act == 'C' ? FINISH_INTAKE_S : 0);
		if (i < PLAN.must) r.must = r.time;
		if (done) done[i] = r.time;
		if (frames) fprintf(frames, "E %d %c %d %.1f %.1f %.3f %.3f %.2f\n", i, st.act, st.goal, st.tx, st.ty, there, r.time, height);
		for (int s = 0; s < 14; s++) if (std::hypot(STACKS[s][0] - st.tx, STACKS[s][1] - st.ty) < 0.3f) gone[s] = true;
	}
	return r;
}

/** A robot that's a bit different every time: battery, one side stronger, start spot, wheel grip. */
static void randomRobot(std::mt19937& rng, float& power, float& lean, float& off, float& grip) {
	std::uniform_real_distribution<float> any(-1, 1);
	power = any(rng), lean = 0.04f * any(rng), off = START_OFF * any(rng), grip = any(rng);
	power = 1 + power * (power < 0 ? WEAK : STRONG), grip = 1 + grip * (grip < 0 ? LESS_GRIP : 0.25f);
}

#ifndef NO_MAIN
int main(int argc, char** argv) {
	if (argc > 2) { // skills_sim frames <file>
		frames = fopen(argv[2], "w");
		drive(1, 0, 0, false);
		return fclose(frames);
	}
	bool ok = true;
	struct { const char* name; float power, lean, start, most; bool resets = false; } runs[] = {{"as planned", 1, 0, 0, LIMIT}, {"5% weaker", 0.95f, 0, 0, PLAN.match ? LIMIT : 62}, {"5% stronger", 1.05f, 0, 0, LIMIT}, {"one side 4% stronger", 1, 0.04f, 0, LIMIT}, {"starts 0.3 in off", 1, 0, 0.3f, LIMIT}, {"noise and resets", 1, 0, 0, LIMIT, true}};
	for (auto& t : runs) {
		Result r = drive(t.power, t.lean, t.start, argc > 1 && t.power == 1 && t.lean == 0 && t.start == 0 && !t.resets, t.resets);
		if (PLAN.match && r.over > -5) printf("      %.2f in inside its zone\n", -r.over);
		bool good = r.hits == 0 && r.sweep < CLAW_SWEEP && r.wall > 0 && r.must < t.most && r.endOff < 1;
		ok &= good;
		printf("%s  %s %-22s %.2f s, goals and clusters %.2f in clear, wall %.2f, worst stop %.2f in %.1f deg off, touches %d, claw sideways %.1f, pins pushed %d, waits for the lift %.1f s\n", good ? "ok  " : "FAIL", PLAN.name, t.name, r.time, r.close, r.wall, r.endOff, r.endTurn, r.hits, r.sweep, r.pinCount(), r.lift);
	}
	// 200 different robots: battery, sides, start spot, noise and resets all a bit different every time
	std::mt19937 rng(1);
	int clean = 0, inTime = 0, all = 0, runsN = 200;
	float slowest = 0, sum = 0;
	for (int n = 0; n < runsN; n++) {
		float power, lean, off, grip;
		randomRobot(rng, power, lean, off, grip);
		Result r = drive(power, lean, off, false, true, n + 10, nullptr, 0, ROUTE_COUNT, grip);
		clean += r.hits == 0 && r.wall > -0.15f && r.sweep < CLAW_SWEEP + 0.2f;
		inTime += r.must < LIMIT, all += r.time < LIMIT;
		sum += r.time, slowest = std::max(slowest, r.time);
	}
	printf("%s  %s 200 random robots: %d without touching anything, %d in time, %.2f s on average, slowest %.2f s\n", clean >= 190 && inTime >= 190 ? "ok  " : "FAIL", PLAN.name, clean, inTime, sum / runsN, slowest);
	if (PLAN.must < ROUTE_COUNT) printf("      and the extra at the end fits in %d of them\n", all);
	return !ok || clean < 190 || inTime < 190;
}
#endif

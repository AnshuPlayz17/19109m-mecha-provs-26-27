// Tests for mlib. Run: sh tests/run.sh   (on a computer, no robot needed)
#include "../include/mlib/mlib.hpp"

#include <cstdio>
#include <array>
#include <random>
#include <string>
#include <vector>

using namespace mlib;

static int passed = 0, failed = 0;
static void check(const char* what, bool ok) {
	ok ? passed++ : failed++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}
static bool near(double a, double b, double by = 0.01) { return std::abs(a - b) <= by; }

static const float WALL = 71.4f, HALF = 7.25f, BAR = 13;

static void geometry() {
	check("wrap 350 = -10", near(wrap(350), -10));
	check("wrap -190 = 170", near(wrap(-190), 170));
	Spot s = fromTouching(-47.6f, -23.8f, 11.35f, 0);
	check("claw on Goal 2 facing away: robot is 11.35 in front of it", near(s.x, -47.6) && near(s.y, -12.45));
	check("standing exactly there misses by 0", near(missBy(s, 11.35f, -47.6f, -23.8f), 0));
	check("1 in to the side misses by 1", near(missBy({s.x + 1, s.y, 0}, 11.35f, -47.6f, -23.8f), 1));
	check("A1 start: front 0.65 in from the left toggle", near(gapToBar({-63.5f, -9, 270}, 270, WALL, HALF, BAR), 0.65));
	check("A1 bottom toggle: front 0.35 in from it", near(gapToBar({-0.8f, -63.8f, 180}, 180, WALL, HALF, BAR), 0.35));
	check("facing away from the toggle = 99", gapToBar({-63.5f, -9, 90}, 270, WALL, HALF, BAR) == 99);
	check("sideways to the toggle = 99", gapToBar({-63.5f, 0, 180}, 270, WALL, HALF, BAR) == 99);
	check("pointing past the end of the bar = 99", gapToBar({-63.5f, -14, 270}, 270, WALL, HALF, BAR) == 99);
	WallFix f = wallFix(0, -5, 0, -90, 20, WALL, 8); // facing up, left sensor reads 20 in
	check("left sensor gives x", f.x && !f.y && near(f.value, -46.4));
	f = wallFix(180, -5, 0, -90, 20, WALL, 8); // turned around: the same sensor sees the right wall
	check("turned around it gives x from the right wall", f.x && near(f.value, 46.4));
	f = wallFix(30, -5, 0, -90, 20, WALL, 8);
	check("30 degrees off square = no fix", !f.x && !f.y);
}

static void motion() {
	DriveExit slow(0, 24, 0.7f, 15, 0, 0);
	bool early = false;
	int steps = 0;
	for (float y = 0; y < 23.4f && !early; y += 0.6f) early = slow.step(0, y); // 60 in/s right up to the target
	check("fast and close is not done (it would slide past)", !early && !slow.step(0, 23.9f));
	bool done = false;
	while (!done && steps++ < 10) done = slow.step(0, 24);
	check("done a moment later, once it's slow", done && steps <= 4);
	DriveExit stuck(0, 24, 0.7f, 15, 0, 22);
	steps = 0;
	while (!stuck.step(0, 22) && steps < 100) steps++;
	check("pushing against something 2 in away: done after 60 ms", steps == 5);
	DriveExit far(0, 24, 0.7f, 15, 0, 10);
	bool any = false;
	for (int i = 0; i < 100; i++) any |= far.step(0, 10);
	check("stopped 14 in away is NOT done", !any);
	TurnExit turn(90, 4, 90, 0);
	check("turning too fast through the target is not done", !turn.step(88));
	check("then slow = done", turn.step(88.5f));
	TurnExit around(-10, 4, 90, 350);
	check("350 and -10 are the same heading", around.step(350));
}

static void sensors() {
	check("two IMUs: average", near(backedUp(10, 12), 11));
	check("one unplugged: use the other", near(backedUp(INFINITY, 12), 12) && near(backedUp(10, NAN), 10));
	check("both gone: says so", std::isinf(backedUp(INFINITY, INFINITY)));
	Steady s(50);
	for (int i = 0; i < 4; i++) s.step(true, 10);
	check("40 of 50 ms is not enough", !s.done());
	s.step(false, 10);
	for (int i = 0; i < 4; i++) s.step(true, 10);
	check("one miss starts it over", !s.done());
	check("50 ms in a row is", s.step(true, 10));
}

static void timing() {
	check("a 1.1 s retry fits at 2.6 s with 10.5 s to go", fits(2.6f, 1.1f, 10.5f, 14.7f));
	check("it doesn't fit 1 s later", !fits(3.6f, 1.1f, 10.5f, 14.7f));
	check("2 toggles share 1.6 s of spare time", near(longestWait(0.4f, 12.7f, 14.7f, 2, 0.3f), 0.8));
	check("running late: still the shortest wait", near(longestWait(13, 2.5f, 14.7f, 1, 0.3f), 0.3));
}

static StackReader reader;
static void feed(Piece p, int ms, int power = 127, bool holding = true, bool dropped = false) {
	for (int t = 0; t < ms; t += 10) reader.update(p, power, holding, dropped, 10);
}
static bool reads(const std::string& want) {
	std::string got;
	for (int i = 0; i < reader.count(); i++) got += "-RBYC"[static_cast<int>(reader.part(i))];
	return got == want;
}
static void stack() {
	feed(Piece::NONE, 100), feed(Piece::RED, 80), feed(Piece::NONE, 20), feed(Piece::YELLOW, 80), feed(Piece::CUP, 80);
	check("red/yellow pin, then a cup", reads("RYC"));
	feed(Piece::CUP, 2000, 0);
	check("stopped in front of the sensor: not counted again", reads("RYC"));
	reader.update(Piece::NONE, 0, false, true, 10);
	check("claw opens = scored, empty", reads(""));
	feed(Piece::NONE, 100), feed(Piece::YELLOW, 80), feed(Piece::NONE, 80), feed(Piece::YELLOW, 80);
	check("two of the same with a gap = two", reads("YY"));
	feed(Piece::NONE, 150, -127, false);
	check("spitting out, not sure yet", reads("YY"));
	feed(Piece::NONE, 100, -127, false);
	check("spat out", reads(""));
	feed(Piece::NONE, 100), feed(Piece::BLUE, 20), feed(Piece::NONE, 100);
	check("a 20 ms flicker is ignored", reads(""));
	for (int i = 0; i < 4; i++) feed(Piece::RED, 50), feed(Piece::YELLOW, 50);
	check("more than 6 keeps the newest", reads("RYRYRY"));
	reader.update(Piece::YELLOW, 127, true, true, 10);
	check("claw opens but one is still in the intake: kept", reads("RYRYRY"));
}

static Recorder box; // big, so not on the stack
static void recorder() {
	char line[96];
	box.clear();
	box.onStep(3);
	box.add(1500, -63.5f, -9.01f, 630, 12.34f, true);
	box.line(0, line, sizeof line);
	check("one line of the file", std::string(line) == "p,1500,-63.50,-9.01,-90.0,3,1,12.3\n");
	box.add(1520, NAN, 1e9f, 0, NAN, false);
	box.line(1, line, sizeof line);
	check("crazy readings stay obviously wrong", std::string(line) == "p,1520,-327.67,327.67,0.0,3,0,-1.0\n");
	box.arrived(3, 1500), box.finished(3, 1540), box.finished(99, 1), box.finished(-1, 1);
	check("step 3 finished at 1.54 s, step 4 never", box.arrivedAt(3) == 1500 && box.finishedAt(3) == 1540 && box.finishedAt(4) == 0);
	bool room = true;
	int more = 0;
	while (room && more < 10000) room = box.add(2000, 0, 0, 0, 0, false), more += room;
	check("stops when full", box.count() == Recorder::MAX_SAMPLES && !room);
	box.clear();
	check("a new run starts empty", box.count() == 0 && box.finishedAt(3) == 0);
}

// The formulas from before mlib (build 46), to prove nothing changed when the code moved.
static float oldGap(float x, float y, float deg, bool left) {
	float h = deg * M_PI / 180, s = std::sin(h), c = std::cos(h), facing = left ? -s : -c;
	if (facing < 0.8f) return 99;
	float ahead = (WALL + (left ? x : y)) / facing, along = left ? y + ahead * c : x + ahead * s;
	return std::abs(along) < 13 ? ahead - HALF : 99;
}
static WallFix oldWall(double theta, float wx, float wy, float wf, double d) {
	auto wr = [](double a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; };
	double t = theta * M_PI / 180, sx = wx * std::cos(t) + wy * std::sin(t), sy = -wx * std::sin(t) + wy * std::cos(t), facing = wr(theta + wf);
	for (int w = 0; w < 4; w++) {
		double off = wr(facing - w * 90.0);
		if (std::abs(off) > 8) continue;
		double along = d * std::cos(off * M_PI / 180);
		if (w == 0 || w == 2) return {false, true, (w == 0 ? WALL - along : -WALL + along) - sy};
		return {true, false, (w == 1 ? WALL - along : -WALL + along) - sx};
	}
	return {};
}
static void sameAsBefore() {
	std::mt19937 rng(1);
	auto r = [&](float a, float b) { return std::uniform_real_distribution<float>(a, b)(rng); };
	int badGap = 0, badWall = 0, badDrive = 0, hits = 0, fixes = 0, ends = 0;
	for (int i = 0; i < 1000000; i++) {
		bool left = i & 1;
		float a = r(-71, 71), b = r(-20, 20), h = (left ? 270 : 180) + r(-60, 60) + 360 * (i % 3 - 1), x = left ? a : b, y = left ? b : a;
		float o = oldGap(x, y, h, left), n = gapToBar({x, y, h}, left ? 270 : 180, WALL, HALF, BAR);
		hits += o != 99;
		if (!near(o, n)) badGap++;
		double th = r(-720, 720), d = r(1, 70);
		float wx = r(-7, 7), wy = r(-7, 7), wf = i & 2 ? 90 : -90;
		WallFix p = oldWall(th, wx, wy, wf, d), q = wallFix(th, wx, wy, wf, d, WALL, 8);
		fixes += p.x || p.y;
		if (p.x != q.x || p.y != q.y || !near(p.value, q.value)) badWall++;
	}
	for (int run = 0; run < 20000; run++) { // random drives that slow down near the target
		float tx = r(-50, 50), ty = r(-50, 50), x = r(-50, 50), y = r(-50, 50), lx = x, ly = y, speed = 999, k = r(0.02f, 0.3f);
		int still = 0;
		DriveExit e(tx, ty, 0.7f, 15, x, y);
		for (int s = 0; s < 300; s++) {
			float step = std::min(0.75f, k * std::hypot(tx - x, ty - y)), d0 = std::hypot(tx - x, ty - y) + 1e-6f;
			x += (tx - x) / d0 * step + r(-0.01f, 0.01f), y += (ty - y) / d0 * step + r(-0.01f, 0.01f);
			float d = std::hypot(tx - x, ty - y), m = std::hypot(x - lx, y - ly);
			speed = speed > 900 ? m * 100 : 0.5f * speed + 0.5f * m * 100;
			still = m < 0.02f ? still + 1 : 0;
			lx = x, ly = y;
			bool was = (d <= 0.7f && speed <= 15) || (d < 3 && still >= 6), now = e.step(x, y);
			if (was != now) badDrive++;
			if (was) { ends++; break; }
		}
	}
	printf("      compared: %d toggle gaps, %d wall fixes, %d finished drives\n", hits, fixes, ends);
	check("toggle gap: same as the old code (1,000,000 spots; the very edge can round)", badGap <= 5 && hits > 1000);
	check("wall reset: same as the old code (1,000,000 readings)", badWall <= 5 && fixes > 1000);
	check("drive end: same step as the old code (20,000 drives)", badDrive == 0 && ends > 1000);
	printf("      differences: %d, %d, %d\n", badGap, badWall, badDrive);
}

static void path() {
	static Path p; // used again and again on the robot, so old points are still behind the end
	p.start({0, 0, 0}, 1);
	for (int i = 1; i <= 300; i++) p.add(0, 0, static_cast<float>(i * 3), 5.5f); // a turn on the spot
	p.start({0, 0, 0}, 1);
	for (int i = 1; i <= 40; i++) p.add(0, i * 0.3f, 0, 5.5f);
	PathFollower f(p, DriveLimits {});
	float y = 0, worst = 0;
	for (int i = 0; i < 60; i++) { // comes in much too fast and rolls past the end
		auto power = f.step({0, y, 0});
		if (power.done) break;
		worst = std::max(worst, std::abs(power.left - power.right));
		y += 0.6f;
	}
	check("straight path, rolls past the end too fast: it doesn't start to spin", worst < 0.05f);
}

static void nudge() {
	const std::array list {Nudge {"L3", 5, 0.5f, 0.2f, 3}, Nudge {"B4", 2, 1, 0, 0}, Nudge {"L4", 2, -1, 0, 0}};
	Spot a = nudged({10, 10, 0}, -1, findNudge(list, "L3", 5)); // facing away from the driver, backs onto the goal
	check("nudge: deeper goes further the way it arrives, right is the robot's right", std::abs(a.y - 9.5f) < 1e-4f && std::abs(a.x - 10.2f) < 1e-4f && a.heading == 3);
	Nudge b = findNudge(list, "B3", 5);
	check("nudge: B3 uses L3's, turned over", b.deeper == 0.5f && b.right == -0.2f && b.turn == -3);
	check("nudge: its own fix wins", findNudge(list, "B4", 2).deeper == 1);
	check("nudge: other runs and steps stay the same", findNudge(list, "A3", 5).deeper == 0 && findNudge(list, "L3", 4).deeper == 0);
	check("nudge: a typing mistake can't throw it across the field", nudged({0, 0, 0}, 1, {"", 0, 50, 0, 0}).y == 3);
	// turning a spot over the diagonal and then nudging = nudging and then turning over
	Spot l = nudged({-40, -20, 120}, -1, {"", 0, 0.7f, 0.4f, 2}), m = nudged({-20, -40, -30}, -1, {"", 0, 0.7f, -0.4f, -2});
	check("nudge: the turned over fix is the same on the real field", std::abs(l.x - m.y) < 1e-3f && std::abs(l.y - m.x) < 1e-3f && std::abs(wrap(90 - l.heading - m.heading)) < 1e-3);
}

static void identify() {
	bool speeds = true, delays = true, grips = true;
	std::mt19937 rng(3);
	std::normal_distribution<double> noise(0, 1);
	for (int n = 0; n < 40; n++) { // 40 made-up robots; can it find out what they are?
		double top = 55 + n, accel = 120 + 5 * ((n * 7) % 40), v = 0, s = 0;
		int late = n % 5;
		static DriveFit fit;
		fit = DriveFit();
		std::vector<double> told;
		fit.add(0, 0);
		for (int i = 0; i < 260; i++) {
			int at = i % 130;
			double u = at < 45 ? 1 : at < 65 ? -0.6 : at < 110 ? -1 : at < 128 ? 0.6 : 0;
			told.push_back(u);
			double now = i >= late ? told[i - late] : 0;
			for (int k = 0; k < 10; k++) v += (now * top - v) * accel / top * 0.001, s += v * 0.001;
			fit.add(static_cast<float>(u), static_cast<float>(s + noise(rng) * 0.02));
		}
		auto r = fit.fit();
		speeds &= r.ok && std::abs(r.top / top - 1) < 0.03 && std::abs(r.accel / accel - 1) < 0.05;
		delays &= std::abs(r.lag - late * 0.01) < 0.011;
		// the circle: sideways grip between 30 and 108
		double hold = 30 + 2 * n, drift = 0;
		GripFit g;
		for (int i = 0; i < 400 && !g.slides(); i++) {
			double p = 0.18 + 0.82 * i / 400, l = p * top, q = 0.4 * p * top, w = (l - q) / 11, ahead = (l + q) / 2;
			for (int k = 0; k < 10; k++) drift -= ahead * w * 0.001, drift -= std::clamp(drift, -hold * 0.001, hold * 0.001);
			if (i > 40) g.add(static_cast<float>(ahead * 0.01), static_cast<float>(drift * 0.01 + noise(rng) * 0.002), static_cast<float>(w * 0.01 / RAD));
		}
		if (!g.slides() || std::abs(g.grip() - hold) > std::max(7.0, 0.2 * hold)) grips = false, printf("      robot %d: grip %.0f, found %.0f\n", n, hold, g.grip());
	}
	check("measure: finds top speed (3%) and strength (5%) of 40 different robots", speeds);
	check("measure: finds the delay", delays);
	check("measure: finds the grip (20%, or 7 in/s^2 for a very slippery robot)", grips);
	DriveFit still;
	for (int i = 0; i < 200; i++) still.add(1, 0);
	check("measure: a robot that didn't move gives no numbers", !still.fit().ok);
	check("measure: no samples, no numbers", !DriveFit().fit().ok);
}

// ---- color sort: a pretend intake with a motor that needs time to turn round ----
struct SortRig {
	ColorSort s;
	SortInput in;
	int mv = 0, ms = 0, quickTurn = 0, lastSign = 0;
	bool jam = false;
	std::string states = "I";
	void step(End e) {
		in.end = e;
		mv = s.update(in, 10);
		ms += 10;
		int sign = mv > 0 ? 1 : mv < 0 ? -1 : 0;
		if (sign && lastSign && sign != lastSign && std::abs(in.rpm) > 60) quickTurn++; // turned round without stopping first
		if (sign) lastSign = sign;
		in.rpm += ((jam ? 0 : mv / 20.0) - in.rpm) * 0.3;
		in.degrees += in.rpm * 6 * 0.01;
		in.mA = jam && mv ? 2500 : 900;
		const char* letters = "IFRXTHS"; // X = flip
		char now = letters[static_cast<int>(s.state())];
		if (states.back() != now) states += now;
	}
	void see(End e, int t) { for (int i = 0; i < t; i += 10) step(e); }
	bool in_() const { return mv > 0; }
	bool back() const { return mv < 0; }
};
/** A pretend piece: `ends[0]` comes first. Forward it goes past the optical; backward for a while it turns over, and the
 * optical is blank in the middle of that. `bad`: this many flips that don't work (it only comes back). */
struct Piece2 {
	End ends[2];
	int bad = 0;
	double at = -80, turn = 0; // at: ms of forward running until it's in front of the optical
	bool flipped = false;
	End see(const SortRig& r, bool seat) {
		if (r.in.rpm > 60) at += 10, turn = 0, flipped = false;
		else if (r.in.rpm < -60 && at > 0) {
			turn += 10;
			at = 10; // the conveyor keeps the bottom in front of the kicker
			if (turn >= 300 && !flipped) {
				flipped = true;
				if (bad > 0) bad--;
				else std::swap(ends[0], ends[1]);
			}
			if (turn >= 120 && turn < 420) return End::NOTHING; // in the middle of the somersault
		}
		if (seat || at <= 0) return End::NOTHING;
		return at < 130 ? ends[0] : at < 200 ? ends[1] : End::NOTHING;
	}
};
static void colorSort() {
	using S = ColorSort::State;
	using N = ColorSort::Note;
	auto eye = [](double h, double s, double b, int p) { return readEnd({h, s, b, p}); };
	check("sort: reads the pin colors", eye(60, .6, .5, 200) == End::YELLOW && eye(10, .6, .5, 200) == End::RED && eye(345, .6, .5, 200) == End::RED && eye(220, .6, .5, 200) == End::BLUE);
	check("sort: reads both cup halves", eye(60, .1, .25, 200) == End::CLEAR && eye(60, .29, .24, 200) == End::SOLID);
	check("sort: too far or a dead sensor = nothing; a strange color = unclear", eye(60, .6, .5, 79) == End::NOTHING && eye(130, .6, .5, 200) == End::UNCLEAR && eye(INFINITY, INFINITY, INFINITY, 2147483647) == End::NOTHING);
	auto run = [](Piece2 p, End pinWant, SortRig& r, int most = 8000) {
		r.s.pinFirst(pinWant);
		r.s.press();
		N last = N::NONE;
		std::string notes;
		for (int t = 0; t < most && r.s.state() != S::HOLD && r.s.state() != S::STUCK; t += 10) {
			r.step(p.see(r, false));
			last = r.s.takeNote();
			if (last != N::NONE) notes += "NHASTD"[static_cast<int>(last)];
		}
		return notes; // H = home, A = as it is, S = stuck, T = too many, D = dropped
	};
	{
		SortRig r;
		std::string notes = run({{End::YELLOW, End::RED}}, End::YELLOW, r);
		check("sort: right-way pin: straight in, never backward", notes == "H" && r.states == "IFRTH" && r.s.flips() == 0 && r.s.first() == End::YELLOW && r.s.second() == End::RED);
		r.see(End::NOTHING, 500);
		check("sort: in = motor off, even with the button still held", r.mv == 0 && r.s.home());
	}
	{
		SortRig r;
		std::string notes = run({{End::RED, End::YELLOW}}, End::YELLOW, r);
		check("sort: wrong-way pin: ONE flip, though the optical goes blank in the middle", notes == "H" && r.s.flips() == 1 && r.s.first() == End::YELLOW);
		check("sort: the motor stops before it turns round", r.quickTurn == 0);
		SortRig q;
		notes = run({{End::YELLOW, End::BLUE}}, End::BLUE, q);
		check("sort: our color on top (blue): flips a yellow-first pin", notes == "H" && q.s.flips() == 1 && q.s.first() == End::BLUE);
		SortRig o;
		notes = run({{End::RED, End::YELLOW}}, End::NOTHING, o);
		check("sort: sorting off: takes it as it comes", notes == "H" && o.s.flips() == 0);
	}
	{
		SortRig r, q;
		std::string notes = run({{End::SOLID, End::CLEAR}}, End::YELLOW, r);
		bool ok = notes == "H" && r.s.flips() == 0 && r.s.first() == End::SOLID;
		notes = run({{End::CLEAR, End::SOLID}}, End::YELLOW, q);
		check("sort: cups: solid half goes in first (on top), one flip if it's the wrong way", ok && notes == "H" && q.s.flips() == 1 && q.s.first() == End::SOLID);
	}
	{
		SortRig r, q;
		std::string notes = run({{End::RED, End::BLUE}}, End::YELLOW, r);
		check("sort: a red-blue pin when we want yellow: taken in after both ends, and the driver knows", notes == "AH" && r.s.flips() == 1);
		notes = run({{End::YELLOW, End::YELLOW}}, End::RED, q);
		check("sort: a yellow-yellow pin when we want red: 3 flips at most, then in, and the driver knows", notes == "AH" && q.s.flips() == 3);
	}
	{
		SortRig r;
		r.s.press();
		int raised = 0, raisedAt = -1;
		Piece2 cup {{End::CLEAR, End::SOLID}, 99};
		for (int t = 0; t < 9000 && r.s.state() != S::STUCK; t += 10) {
			r.step(cup.see(r, false));
			if (r.s.raise() && r.s.state() != S::STUCK) raised += 10, raisedAt = raisedAt < 0 ? r.s.flips() : raisedAt;
		}
		check("sort: a cup that won't flip: raises the intake 0.25 s only for the 3rd try, then STUCK", r.s.state() == S::STUCK && raised >= 240 && raised <= 250 && raisedAt == 3 && r.mv == 0 && r.s.raise());
		r.s.release(), r.see(End::NOTHING, 500);
		bool ok = r.s.state() == S::STUCK;
		r.s.press();
		check("sort: STUCK isn't forgotten: the next press goes on with the same piece", ok && r.s.state() == S::FEED && r.s.flips() == 3 && !r.s.raise());
		SortRig q;
		std::string notes = run({{End::CLEAR, End::SOLID}, 1}, End::YELLOW, q);
		check("sort: a flip that didn't work: tries again", notes == "H" && q.s.flips() == 2 && q.s.first() == End::SOLID);
	}
	{
		SortRig r;
		r.s.press(), r.see(End::NOTHING, 200), r.see(End::RED, 30), r.see(End::NOTHING, 100);
		check("sort: a stray reading does nothing", r.in_() && r.s.state() == S::FEED && r.s.flips() == 0);
		r.see(End::UNCLEAR, 280);
		int fast = r.mv;
		r.see(End::UNCLEAR, 100);
		check("sort: no clear color for 0.3 s: feeds slowly", fast == 10200 && r.mv == 4800 && r.s.state() == S::READ);
	}
	{
		SortRig r;
		r.s.press(), r.see(End::NOTHING, 100), r.see(End::YELLOW, 150), r.see(End::NOTHING, 50);
		r.in.seat = true, r.see(End::NOTHING, 10);
		check("sort: a pin stops as soon as switch D is pressed", r.s.home() && r.mv == 0);
		SortRig q;
		q.s.press(), q.see(End::NOTHING, 100), q.see(End::SOLID, 150);
		q.in.seat = true, q.see(End::NOTHING, 100);
		bool ok = !q.s.home();
		q.in.claw = true, q.see(End::NOTHING, 10);
		check("sort: a cup ignores switch D and stops at the claw", ok && q.s.home());
		SortRig c;
		c.in.claw = true; // the claw already holds something
		c.s.press(), c.see(End::NOTHING, 100), c.see(End::SOLID, 150), c.see(End::NOTHING, 100);
		check("sort: a piece that was in the claw before doesn't count as this one", !c.s.home());
	}
	{
		SortRig r;
		r.s.press(), r.see(End::NOTHING, 300);
		r.jam = true;
		int t = 0;
		while (r.s.state() != S::STUCK && t < 3000) r.step(End::YELLOW), t += 10;
		check("sort: jammed 0.25 s: STUCK, motor off, never backward", t <= 400 && r.mv == 0 && r.states.find('X') == std::string::npos && r.s.takeNote() == N::STUCK);
		SortRig q;
		q.s.press(), q.see(End::NOTHING, 100);
		for (t = 0; q.s.state() != S::STUCK && t < 5000; t += 10) q.step(End::YELLOW);
		check("sort: not in after 2 s: STUCK", t >= 2000 && t <= 2200);
	}
	{
		SortRig r;
		r.s.press(true, false), r.see(End::NOTHING, 100), r.see(End::RED, 100);
		bool ok = r.s.state() == S::STUCK && r.s.takeNote() == N::TOO_MANY;
		SortRig q;
		q.s.press(true, false), q.see(End::NOTHING, 100), q.see(End::SOLID, 100);
		ok &= q.s.state() == S::TAKE_IN; // a cup on top of the pin is fine
		SortRig b;
		b.s.press(true, true), b.see(End::NOTHING, 100);
		check("sort: at most 1 pin + 1 cup (SG6)", ok && b.mv == 0 && b.s.state() == S::IDLE && b.s.takeNote() == N::TOO_MANY);
	}
	{
		SortRig r;
		r.in.clawWorks = true;
		r.s.press(), r.see(End::NOTHING, 100), r.see(End::SOLID, 100), r.see(End::NOTHING, 800);
		bool ok = r.s.home() && r.s.takeNote() == N::HOME;
		r.see(End::NOTHING, 1100);
		check("sort: in, but nobody sees it for 1 s: dropped, feeds again", ok && r.s.takeNote() == N::DROPPED && r.s.state() == S::FEED);
		SortRig q;
		q.s.press(), q.see(End::NOTHING, 100), q.see(End::SOLID, 100), q.see(End::NOTHING, 3000);
		check("sort: claw sensor not measured: never says dropped", q.s.home() && q.s.takeNote() == N::HOME);
	}
	{
		bool ok = true;
		for (int stop = 10; stop < 3000; stop += 10) { // let go at any moment
			SortRig r;
			Piece2 p {{End::RED, End::YELLOW}};
			r.s.press();
			for (int t = 0; t < stop; t += 10) r.step(p.see(r, false));
			r.s.release();
			r.step(End::RED);
			ok &= r.mv == 0 && !r.s.running();
		}
		check("sort: letting go stops the motor at any moment (300 moments)", ok);
	}
	{ // 20,000 pieces: every kind, both ways round, some flips fail, the optical sometimes blinks
		std::mt19937 rng(3);
		auto chance = [&](double p) { return std::uniform_real_distribution<double>(0, 1)(rng) < p; };
		int good = 0, wrong = 0, stuck = 0, quick = 0, n = 20000;
		for (int k = 0; k < n; k++) {
			bool isPin = chance(0.5);
			Piece2 p {{isPin ? End::RED : End::CLEAR, isPin ? End::YELLOW : End::SOLID}, chance(0.1) ? 1 : 0};
			if (chance(0.5)) std::swap(p.ends[0], p.ends[1]);
			SortRig r;
			r.s.press();
			for (int t = 0; t < 9000 && r.s.state() != S::HOLD && r.s.state() != S::STUCK; t += 10) r.step(chance(0.02) ? End::NOTHING : p.see(r, false));
			if (r.s.state() == S::HOLD) (r.s.first() == (isPin ? End::YELLOW : End::SOLID) && p.ends[0] == r.s.first() ? good : wrong)++;
			else stuck++;
			quick += r.quickTurn;
		}
		printf("      pretend intake, 20,000 pieces: %d right, %d wrong way, %d stuck\n", good, wrong, stuck);
		// a few go wrong when the optical blinks twice while the first end goes past: the back end is then the first clear one
		check("sort: the pretend intake gets them right (less than 1 in 1000 wrong)", wrong < n / 1000 && good >= n * 0.99 && quick == 0);
	}
}

static void armPlan() {
	using A = mlib::ArmPlan;
	// a pretend arm: 4-bar 2 deg per loop, intake 5 rpm per loop, turners flat for 12 of every 120 deg of the motor
	struct Rig {
		A plan;
		A::In in;
		double turner = 40;
		bool dead = false, tooEarly = false, spun = false, lowered = false, badTilt = false, stood = false;
		int gaveUp = 0, lifts = 0, opens = 0;
		double most = 0;
		void run(double goal, int ms, bool from = true) {
			if (from) plan.go(goal);
			for (int t = 0; t < ms; t += 10) {
				A::Out o = plan.update(in, 10);
				in.stands = o.stand;
				in.rpm += std::clamp((o.park ? 60. : 0.) - in.rpm, -30., 30.);
				turner = std::fmod(turner + in.rpm * 0.06, 120);
				in.flat = !dead && turner < 12;
				double before = in.deg;
				in.deg += std::clamp(o.bar - in.deg, -2., 2.);
				most = std::max(most, in.deg);
				bool middle = in.deg > 31 && in.deg < 109;
				if (middle && !in.flat) tooEarly = true;
				if (middle && in.deg == before) tooEarly = true;
				if (in.deg > 100 && !in.stands) spun = true;
				if (in.deg < 19.3 && in.stands) lowered = true;
				if (in.stands != stood && !(in.deg >= 19.3 && in.deg < 23 && in.tiltOk && in.clawReady)) badTilt = true;
				stood = in.stands;
				gaveUp += o.fail == A::Fail::NOT_FLAT, lifts += o.fail == A::Fail::LIFT_LOW, opens += o.fail == A::Fail::CLAW_OPEN;
			}
		}
	};
	Rig up;
	up.run(129, 5000);
	check("arm: up only with the turners flat and the claw stood up", up.in.deg == 129 && up.in.stands && !up.tooEarly && !up.spun);
	up.turner = 70, up.in.flat = false; // turned a toggle meanwhile
	up.run(1, 6000);
	check("arm: down again flat, then the claw is laid down, then it tucks in", up.in.deg == 1 && !up.in.stands && !up.tooEarly && !up.spun && !up.lowered && !up.badTilt);
	Rig stay;
	stay.run(129, 5000), stay.run(19.8, 5000);
	check("arm: back at the low stop the claw stays stood up (saves air)", stay.in.deg == 19.8 && stay.in.stands);
	stay.in.tiltOk = false;
	stay.run(1, 2000);
	check("arm: lift too low to lay the claw down: stays at the low stop and says so once", stay.in.deg == 19.8 && stay.in.stands && stay.lifts == 1 && stay.plan.target() == 19.8);
	stay.in.tiltOk = true;
	stay.run(1, 3000);
	check("arm: tucks in only after the claw is laid down", stay.in.deg == 1 && !stay.in.stands && !stay.lowered && !stay.badTilt);
	stay.run(19.8, 2000);
	check("arm: out to the low stop the claw stands up by itself", stay.in.deg == 19.8 && stay.in.stands && !stay.badTilt);
	stay.in.stands = stay.stood = false; // the driver lays it down
	stay.run(19.8, 1000, false);
	check("arm: and stays down if the driver lays it down", !stay.in.stands);
	Rig closing;
	closing.in.clawReady = false;
	closing.run(19.8, 600);
	bool waited = closing.in.deg == 19.8 && !closing.in.stands;
	closing.in.clawReady = true;
	closing.run(19.8, 600, false);
	check("arm: waits until the claw is closed before it stands up", waited && closing.in.stands && closing.opens == 0);
	Rig open;
	open.in.clawReady = false;
	open.run(129, 5000);
	check("arm: claw stays open: gives up and frees the intake", open.opens == 1 && open.most <= 19.8 && !open.in.stands && !open.plan.update(open.in, 10).block);
	Rig lowLift;
	lowLift.in.tiltOk = false;
	lowLift.run(129, 3000);
	check("arm: lift too low to stand the claw up: doesn't go", lowLift.most <= 19.8 && !lowLift.in.stands && lowLift.lifts == 1);
	// the high stop: starts 2 deg wrong, ends exactly on the screws
	mlib::FourBar fb;
	fb.STOP_DEG = 129.9, fb.CLOSE_DEG = 0.5;
	double real = 100, off = -2;
	int touches = 0, power = 0;
	fb.go(129.9);
	for (int i = 0; i < 300; i++) {
		double was = real;
		real = std::min(129.9, real + power * 0.02);
		power = fb.update(real + off, (real - was) / 0.01 / 6 * 3, 10);
		if (fb.onStop()) touches++, off += 129.9 - (real + off);
	}
	check("4-bar: finds the high stop, corrects its angle once and lets go", touches == 1 && std::abs(off) < 1e-6 && power == 0 && !fb.stalled());
	mlib::FourBar none;
	none.STOP_DEG = 129.9;
	none.go(129.9);
	int pushes = 0;
	for (int i = 0; i < 300; i++) pushes += none.update(129, 50, 10) != 0;
	check("4-bar: no stop there: gives up and changes nothing", pushes < 90 && !none.onStop());
	Rig dead;
	dead.dead = true;
	dead.run(129, 5000);
	check("arm: turners never flat: stays low and says so once", dead.gaveUp == 1 && dead.most <= 19.8);
	Rig back;
	back.run(129, 400);
	back.run(1, 4000); // changed their mind
	check("arm: changing your mind before the swing is fine", back.in.deg == 1 && !back.tooEarly && !back.in.stands && !back.lowered);
	mlib::MotorClaw c;
	c.more(300);
	int n = 0;
	for (int i = 0; i < 100; i++) n += c.update(true, true, 10) > 0;
	check("claw: pulls in 0.3 s more after standing up", n == 30);
}

static void armMath() {
	mlib::ArmShape a;
	auto near = [](double x, double y, double by = 0.02) { return std::abs(x - y) <= by; };
	check("arm math: heights and reaches of the CAD table", near(a.height(19.3, 0), 3.17) && near(a.height(39.6, 0), 5.16) && near(a.height(53, 0), 6.8) && near(a.height(129.9, 0), 16.33) &&
	                                                          near(a.reach(19.3), 7.98) && near(a.reach(39.6), 9.98) && near(a.reach(53), 10.86) && near(a.reach(129.9), 7.98));
	check("arm math: reaching out, the lift keeps the claw's height", near(a.height(74.6, a.liftToStay(19.3, 10, 74.6)), a.height(19.3, 10)) && a.liftToStay(19.3, 0, 50) < 0);
	mlib::GoalHeights alliance {.PIN = 4.9, .CUP = 6.6}, tall {.PIN = 10.45, .CUP = 12.1};
	auto pose = [&](double claw) { return mlib::poseFor(claw, a, 19.3, 129.9, 25.6); };
	check("arm math: lift heights of the CAD table", near(pose(alliance.claw(0)).lift, 1.75, .03) && near(pose(alliance.claw(1)).lift, 3.45, .03) && near(pose(tall.claw(1)).lift, 8.95, .03) && !pose(tall.claw(1)).high && pose(tall.claw(2)).high);
	check("arm math: the tall goal takes 5 pins and cups, not a 6th", pose(tall.claw(9)).reaches && !pose(tall.claw(10)).reaches && pose(41.9).reaches);
}

static void barRules() {
	using B = mlib::BarRules;
	B b;
	check("4-bar: going high passes the turners, low to low doesn't", b.passes(1, 133) && b.passes(133, 1) && b.passes(50, 50) && !b.passes(1, 18) && !b.passes(133, 133));
	check("4-bar: never with the puller down", b.mayGo(1, 19.8, true, false, false, 5) == B::PULLER_DOWN);
	check("4-bar: never stops between its low and high stop", b.mayGo(1, 70, false, false, false, 5) == B::STOPS_HALFWAY && b.mayGo(1, 48, false, false, false, 5) == B::STOPS_HALFWAY && b.mayGo(1, 19.8, false, false, false, 5) == B::OK);
	check("claw: high up it only opens with the lift up", !b.openOk(133, 5) && !b.openOk(133, NAN) && b.openOk(133, 12) && b.openOk(50, 0) && b.openOk(18, NAN));
	check("4-bar: not up and not tucked in with the claw wide, down to the low stop is fine", b.mayGo(18, 133, false, true, false, 5) == B::CLAW_WIDE && b.mayGo(133, 1, false, true, false, 5) == B::CLAW_WIDE && b.mayGo(133, 19.8, false, true, true, 5) == B::OK);
	check("claw: stands up and lies down only with the lift 2 in up", b.mayGo(19.8, 1, false, false, true, 1.9) == B::LIFT_TOO_LOW && b.mayGo(19.8, 1, false, false, true, 2) == B::OK && b.mayGo(1, 19.8, false, false, false, 1.9) == B::LIFT_TOO_LOW && b.mayGo(1, 133, false, false, false, NAN) == B::LIFT_TOO_LOW);
	check("claw: and only closed", b.mayGo(1, 19.8, false, true, false, 5) == B::CLAW_WIDE);
	check("claw: stood up it goes down to lift 0 at the low stop, not lower with the 4-bar", b.standOk(19.8, 0) && b.standOk(19.8, NAN) && !b.standOk(12, 1) && !b.standOk(1, NAN));
	check("4-bar: from the low stop up it doesn't need the lift", b.mayGo(19.8, 129.9, false, false, true, 0) == B::OK);
	mlib::MotorClaw c; // opened a little lying down, the rest once it stands up
	c.OPEN_MS = 120;
	c.out();
	int n = 0;
	for (int i = 0; i < 100; i++) n += c.update(false, false, 10) < 0;
	c.OPEN_MS = 300;
	c.widen();
	int rest = 0;
	for (int i = 0; i < 100; i++) rest += c.update(false, false, 10) < 0;
	check("claw: a little open, then only the rest (there is no hard stop)", n == 12 && rest == 18 && c.wide());
	c.in(); // closed only halfway, then opened again: never further than from closed
	for (int i = 0; i < 12; i++) c.update(false, false, 10);
	c.out();
	int again = 0;
	for (int i = 0; i < 100; i++) again += c.update(false, false, 10) < 0;
	check("claw: opened again from halfway, not too far", again >= 12 && again <= 16);
	c.in();
	for (int i = 0; i < 100; i++) c.update(false, false, 10);
	c.out();
	int whole = 0;
	for (int i = 0; i < 100; i++) whole += c.update(false, false, 10) < 0;
	check("claw: from closed it opens the whole way", whole == 30);
}

static void mechanism() {
	check("lift: full power in the middle, slow near the end it goes to", softEnds(127, 20, 40, 3.5, 45) == 127 && softEnds(127, 37, 40, 3.5, 45) == 45 && softEnds(-127, 3, 40, 3.5, 45) == -45);
	check("lift: full power away from an end", softEnds(-127, 39, 40, 3.5, 45) == -127 && softEnds(127, 1, 40, 3.5, 45) == 127);
	check("drive with the lift up: power changes in small steps, both ways", ramp(0, 127, 3) == 3 && ramp(100, -127, 3) == 97 && ramp(126, 127, 3) == 127);
	{
		FourBar b; // a pretend 4-bar: 50 rpm at full power
		double at = 0, rpm = 0;
		int t = 0, p = 0;
		b.go(139);
		do p = b.update(at, rpm, 10), rpm = p / 127.0 * 200, at += rpm / 4 * 6 * 0.01, t += 10; while (!b.there() && t < 3000);
		check("4-bar: gets to the other side, then stops pushing", b.there() && p == 0 && std::abs(at - 139) <= 3 && t < 1200);
		b.go(2), rpm = 0;
		int stuck = 0;
		while ((p = b.update(at, 0, 10)) < 0 && stuck < 2000) stuck += 10;
		check("4-bar: stalled for 250 ms: backs off", stuck == 240 && p == b.BACK_POWER && b.stalled());
		int back = 0;
		while (b.update(at, 0, 10) != 0 && back < 2000) back += 10;
		check("4-bar: ... for a moment, then waits for a new command", back <= b.BACK_MS && b.update(at, 0, 10) == 0 && !b.there());
		b.go(2);
		check("4-bar: a new command tries again", b.update(at, 0, 10) < 0 && !b.stalled());
	}
	{
		MotorClaw c;
		auto run = [&](bool sees, int ms, bool sensor = true) {
			int way = 0;
			for (int i = 0; i < ms; i += 10) way = c.update(sees, sensor, 10);
			return way;
		};
		c.out();
		bool ok = run(false, 200) == -1 && !c.closed() && run(false, 200) == 0;
		check("claw: opens wide, then the motor is off", ok);
		c.in(); // onto a stack on the field: the sensor already sees it while the claw is still wide
		ok = run(true, 200) == 1;
		check("claw: a stack on the field: closes all the way first", ok && run(true, 100) == 0 && c.holding());
		run(false, 50), run(true, 50);
		check("claw: 50 ms of nothing isn't a drop", c.holding() && !c.dropped());
		bool told = false;
		int times = 0;
		for (int i = 0; i < 50; i++) c.update(false, true, 10), told |= c.dropped(), times += c.dropped();
		check("claw: empty for 100 ms = dropped, told once", told && times == 1 && !c.holding());
		c.in();
		ok = run(false, 1000) == 1 && c.rolling();
		check("claw: wall stack or loader: rolls until it sees the piece, then stops", ok && run(true, 90) == 0 && c.holding());
		c.out(), told = false;
		for (int i = 0; i < 100; i++) c.update(false, true, 10), told |= c.dropped();
		check("claw: letting go isn't a drop", !told);
		c.in();
		check("claw: rollers give up after 5 s", run(false, 5100) == 0 && !c.holding());
		MotorClaw d;
		d.in();
		int way = 1, t = 0;
		while (way != 0 && t < 2000) way = d.update(false, false, 10), t += 10;
		for (int i = 0; i < 100; i++) d.update(false, false, 10), told |= d.dropped();
		check("claw: sensor not measured yet: closes by time, never says dropped", t == d.NO_SENSOR_MS && !told);
	}
	{
		using A = IntakeWatch::Alarm;
		IntakeWatch w;
		int lost = 0, jams = 0;
		auto run = [&](bool sees, bool arrived, bool pulling, bool flipping, int mA, int ms) {
			for (int i = 0; i < ms; i += 10) {
				A a = w.update(sees, arrived, pulling, flipping, mA, 10);
				lost += a == A::LOST, jams += a == A::JAM;
			}
		};
		run(true, false, true, false, 800, 200), run(false, false, true, false, 800, 900);
		bool ok = lost == 0;
		run(false, false, true, false, 800, 2000);
		check("intake: a piece gone for 1 s that nobody has: lost, told once", ok && lost == 1);
		run(true, false, true, false, 800, 200), run(false, false, true, false, 800, 500), run(false, true, true, false, 800, 100), run(false, false, true, false, 800, 3000);
		check("intake: switch D or the claw has it: fine", lost == 1);
		run(true, false, true, false, 800, 200), run(false, false, false, true, 800, 300), run(false, false, true, false, 800, 3000);
		check("intake: flipping it isn't losing it", lost == 1);
		run(true, false, true, false, 800, 200), run(false, false, false, false, 0, 5000);
		check("intake: nothing is counted while the motor is off", lost == 1);
		run(true, false, true, false, 800, 10), run(false, false, true, false, 800, 3000);
		run(false, false, false, false, 0, 100), run(false, false, true, false, 2500, 240);
		check("intake: starting up isn't a jam", jams == 0);
		run(false, false, true, false, 2500, 1000);
		check("intake: high current = jam, told once", jams == 1);
	}
}

static void toggles() {
	const Wall walls[4] = {Wall::RED_STATION, Wall::AUDIENCE, Wall::BLUE_STATION, Wall::FAR};
	const auto L = ToggleMove::LEAVE, T = ToggleMove::TURN, P = ToggleMove::PULL;
	// the team's table, word for word: {yellow, red, blue}
	const ToggleMove table[2][2][3] = {{{P, L, T}, {T, P, L}}, {{T, L, P}, {P, T, L}}}; // [red walls, blue walls][we're red, blue]
	const Face faces[3] = {Face::YELLOW, Face::RED, Face::BLUE};
	bool same = true;
	for (int w = 0; w < 4; w++) for (int us = 0; us < 2; us++) for (int f = 0; f < 3; f++) same &= toggleMove(walls[w], faces[f], us == 0) == table[w / 2][us][f];
	check("toggle: all 24 cases of the team's table", same);
	check("toggle: we're red, blue toggle on the blue side: PULL", toggleMove(Wall::BLUE_STATION, Face::BLUE, true) == ToggleMove::PULL && toggleMove(Wall::FAR, Face::BLUE, true) == ToggleMove::PULL);
	check("toggle: no wall or no clear color = do nothing", toggleMove(Wall::NONE, Face::RED, true) == ToggleMove::NOTHING && toggleMove(Wall::FAR, Face::UNCLEAR, true) == ToggleMove::NOTHING);
	{ // the table fits a real 3-sided toggle: every wall has one fixed order of colors, and both moves end on our color
		bool ok = true;
		for (int w = 0; w < 4; w++) for (int us = 0; us < 2; us++) for (int f = 0; f < 3; f++) {
			// lower face under yellow, red, blue: red walls blue, yellow, red; blue walls red, blue, yellow
			const int below[2][3] = {{2, 0, 1}, {1, 2, 0}};
			int lower = below[w / 2][f], hidden = 3 - f - lower;
			ToggleMove m = toggleMove(walls[w], faces[f], us == 0);
			int end = m == T ? lower : m == P ? hidden : f;
			ok &= faces[end] == (us == 0 ? Face::RED : Face::BLUE);
		}
		check("toggle: one move always ends on our color", ok);
	}
	auto at = [](float x, float y, float h) { return toggleWall({x, y, h}, 71.4f, 7.25f, 13, 3.5f, 6); };
	check("toggle: finds all 4 walls", at(-63.5f, -9, 270) == Wall::RED_STATION && at(0, -63.8f, 180) == Wall::AUDIENCE && at(63.5f, 9, 90) == Wall::BLUE_STATION && at(0, 63.8f, 0) == Wall::FAR);
	check("toggle: heading 630 or -90 is still the red wall", at(-63.5f, 0, 630) == Wall::RED_STATION && at(-63.5f, 0, -90) == Wall::RED_STATION);
	{
		std::mt19937 rng(7);
		std::uniform_real_distribution<float> off(-5, 5), turned(-10, 10);
		bool ok = true;
		for (int i = 0; i < 100000; i++) ok &= at(-64 + off(rng), off(rng), 270 + turned(rng)) == Wall::RED_STATION;
		check("toggle: position 5 in off and 10 deg turned: still the right wall (100,000 tries)", ok);
	}
	check("toggle: not at one: middle of the field, or facing away", at(0, 0, 270) == Wall::NONE && at(-63.5f, 0, 90) == Wall::NONE && at(-63.5f, -50, 270) == Wall::NONE);
	// a pretend toggle: 200 motor degrees turn it one face up, backing 2 in with the puller down pulls one face the other way
	struct Setup { double pullIn = 2; bool works = true, agree = true, barIn = true, sorterEmpty = true; int stopAt = -1; };
	struct Try { ToggleJob::Result how; int turned, pulled, ms, blind; double ahead; bool puller, out; };
	auto play = [](Wall wall, Face from, bool red, Setup s) {
		const Face order[2][3] = {{Face::YELLOW, Face::BLUE, Face::RED}, {Face::YELLOW, Face::RED, Face::BLUE}};
		const Face* o = order[wall == Wall::RED_STATION || wall == Wall::AUDIENCE ? 0 : 1];
		int face = 0;
		while (o[face] != from) face++;
		ToggleJob j;
		j.PULL_IN = s.pullIn;
		j.start(red);
		double deg = 0, ahead = 0, turned = 0, pulled = 0;
		bool puller = false;
		int ms = 0, down = 0, moves = 0, blind = 0, seen = 0;
		bool moving = false;
		while (j.busy() && ms < 20000) {
			double part = std::fmod(std::abs(turned / 200 - pulled / 2), 1);
			Face now = part > 0.1 && part < 0.9 ? Face::UNCLEAR : o[((face + static_cast<int>(std::lround(turned / 200 - pulled / 2))) % 3 + 3) % 3];
			ToggleJob::Power p = j.update({wall, now, s.agree ? now : Face::UNCLEAR, deg, ahead, s.barIn, s.sorterEmpty}, 10);
			puller = p.puller, down = puller ? down + 10 : 0;
			bool pulling = p.drive < 0 && down >= 200;
			bool m = p.turner != 0 || pulling;
			seen = m || p.drive != 0 || p.puller ? 0 : seen + 10;
			if (seen >= 100) moves = 0;
			if (m && !moving && moves++ > 0) blind++; // a second move without 100 ms of reading
			moving = m;
			deg += p.turner * 20, turned += s.works ? p.turner * 20 : 0;
			double step = p.drive < 0 || ahead < 0 ? p.drive * 0.002 : 0;
			if (pulling && s.works) pulled -= step;
			ahead = std::min(0.0, ahead + step);
			if ((ms += 10) == s.stopAt) {
				bool out = j.pullerOut();
				j.stop();
				return Try {j.how(), 0, 0, ms, 0, ahead, puller, out};
			}
		}
		return Try {j.how(), static_cast<int>(std::lround(turned / 200)), static_cast<int>(std::lround(pulled / 2)), ms, blind, ahead, puller, false};
	};
	{ // every wall, every color, both alliances
		bool ok = true;
		int slowest = 0;
		for (int w = 0; w < 4; w++) for (int us = 0; us < 2; us++) for (int f = 0; f < 3; f++) {
			Try t = play(walls[w], faces[f], us == 0, {});
			ToggleMove m = table[w / 2][us][f];
			ok &= t.how == ToggleJob::OURS && t.turned == (m == T) && t.pulled == (m == P) && t.blind == 0 && !t.puller;
			slowest = std::max(slowest, t.ms);
		}
		printf("      slowest toggle in this pretend run: %d ms\n", slowest);
		check("toggle: all 24 cases played: the right one move, ours, puller folded", ok);
	}
	Try t = play(Wall::RED_STATION, Face::RED, true, {});
	check("toggle: already ours: never moves", t.how == ToggleJob::OURS && t.ahead == 0);
	t = play(Wall::RED_STATION, Face::YELLOW, true, {.pullIn = 0});
	check("toggle: pull not measured: says so, doesn't move", t.how == ToggleJob::PULL_NOT_SET && t.ahead == 0 && !t.puller);
	t = play(Wall::RED_STATION, Face::BLUE, true, {.agree = false});
	check("toggle: the opticals disagree: does nothing", t.how == ToggleJob::CANT_READ && t.turned == 0 && t.ahead == 0);
	t = play(Wall::RED_STATION, Face::BLUE, true, {.works = false});
	check("toggle: it doesn't turn: tries twice, then gives up", t.how == ToggleJob::NOT_MOVED && t.blind == 0);
	t = play(Wall::RED_STATION, Face::YELLOW, true, {.works = false});
	check("toggle: the pull slips: a new reading before the second try, then gives up", t.how == ToggleJob::NOT_MOVED && t.blind == 0 && !t.puller);
	t = play(Wall::RED_STATION, Face::YELLOW, true, {.barIn = false});
	check("toggle: 4-bar out: never drops the puller (24 in limit)", t.how == ToggleJob::BAR_OUT && t.ahead == 0 && !t.puller);
	t = play(Wall::RED_STATION, Face::BLUE, true, {.sorterEmpty = false});
	check("toggle: a piece in the sorter: doesn't turn", t.how == ToggleJob::SORTER_FULL && t.turned == 0);
	t = play(Wall::RED_STATION, Face::YELLOW, true, {.sorterEmpty = false});
	check("toggle: a piece in the sorter: pulling is fine", t.how == ToggleJob::OURS && t.pulled == 1);
	t = play(Wall::RED_STATION, Face::YELLOW, true, {.stopAt = 300});
	check("toggle: the driver can stop it, and it knows the puller is out", t.how == ToggleJob::STOPPED && t.out);
	{ // driver control: it starts by itself
		ToggleWatch w;
		double ahead = 0;
		auto run = [&](Wall wall, ToggleMove m, double inPerS, bool free, int ms) {
			int starts = 0;
			for (int i = 0; i < ms; i += 10) ahead += inPerS / 100, starts += w.update(wall, m, ahead, free, 10);
			return starts;
		};
		check("auto toggle: standing at one that needs a move: starts", run(Wall::FAR, P, 0, true, 150) == 1);
		w.finished(false);
		check("auto toggle: didn't work: not again while it stays there", run(Wall::FAR, P, 0, true, 3000) == 0);
		run(Wall::NONE, ToggleMove::NOTHING, 10, true, 500);
		check("auto toggle: drove away and came back: tries again", run(Wall::FAR, P, 0, true, 150) == 1);
		w.finished(true);
		check("auto toggle: ours: leaves it", run(Wall::FAR, L, 0, true, 3000) == 0);
		check("auto toggle: the other team changes it back while we're there: starts again", run(Wall::FAR, P, 0, true, 150) == 1);
		w.finished(true);
		check("auto toggle: not while driving, with the lift up, or when the opticals disagree", run(Wall::FAR, T, 20, true, 2000) == 0 && run(Wall::FAR, T, 0, false, 2000) == 0 && run(Wall::FAR, ToggleMove::NOTHING, 0, true, 2000) == 0);
	}
}

int main() {
	toggles();
	mechanism();
	barRules();
	armPlan();
	armMath();
	colorSort();
	nudge(), identify();
	geometry(), motion(), sensors(), timing(), stack(), recorder(), path(), sameAsBefore();
	printf("\n%d passed, %d failed\n", passed, failed);
	return failed != 0;
}

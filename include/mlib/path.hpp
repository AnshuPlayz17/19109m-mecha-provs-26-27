#pragma once

#include <algorithm>
#include <cmath>

#include "geometry.hpp"

// Drives a planned curve exactly. LemLib's own moves pick their own curve, which is fine in the open but not
// when the plan passes a goal by half an inch.
namespace mlib {

/** How to get from one step to the next, from the planner: ease off, then maybe turn on the spot, then one smooth curve. */
struct Leg {
		float ease = 0;    // in: first roll this far away from what it's touching (0 = don't)
		float easeTo = 0;  // heading at the end of that
		bool spin = false; // then turn on the spot to `face`
		float face = 0;
		float k1 = 0.3f, k2 = 0.3f; // how round the start and the end of the curve are
};

/** What the drivetrain can do. */
struct DriveLimits {
		float top = 74;      // in/s at full power
		float cruise = 74;   // in/s: never plans to go faster than this
		float accel = 190;   // in/s^2 from standing still at full power
		float brake = 190;   // in/s^2 it plans to slow down with
		float grip = 55;     // in/s^2 sideways before it slides in a curve (all omni wheels slide early); it slows down for that
		float half = 5.5f;   // in: middle of the robot to the wheels
		float speedGain = 0.12f; // power per in/s a wheel is off
		float turnGain = 10;     // 1/s: heading error
		float sideGain = 30;     // sideways error
		float lag = 0.025f;      // s: how old the position is when the motors act on it
};

/** One piece of a leg with no stop in it. Points about 0.3 in apart. */
class Path {
	public:
		static constexpr int MAX = 400;
		struct Point {
				float x, y, heading, travel; // heading never jumps by 360; travel = what the outside wheels have rolled
		};
		void start(Spot at, int direction) {
			n = 0;
			dir = direction;
			p[n++] = {at.x, at.y, at.heading, 0};
		}
		void add(float x, float y, float heading, float half) {
			if (n >= MAX) return;
			const Point& a = p[n - 1];
			float h = a.heading + static_cast<float>(wrap(heading - a.heading));
			float roll = std::hypot(x - a.x, y - a.y) + half * std::abs(h - a.heading) * static_cast<float>(RAD);
			if (roll < 1e-4f) return;
			p[n++] = {x, y, h, a.travel + roll};
		}
		int count() const { return n; }
		const Point& operator[](int i) const { return p[i]; }
		Spot end() const { return {p[n - 1].x, p[n - 1].y, p[n - 1].heading}; }
		float length() const { return p[n - 1].travel; }
		int direction() const { return dir; } // 1 forwards, -1 backwards

	private:
		Point p[MAX];
		int n = 0, dir = 1;
};

/** The whole leg from where the robot REALLY is: up to 3 paths with a stop after each. `leave` / `arrive`:
 * 1 = forwards, -1 = backwards. Returns how many. */
inline int planLeg(Spot from, Spot to, int leave, int arrive, const Leg& leg, float half, Path (&out)[3]) {
	int count = 0;
	Spot c = from;
	bool chain = !leg.spin && leave == arrive;
	if (leg.ease > 0.2f) {
		out[0].start(c, leave);
		float bend = static_cast<float>(wrap(leg.easeTo - c.heading));
		int steps = std::clamp(static_cast<int>(std::max(leg.ease / 0.3f, std::abs(bend) / 2)), 4, 80);
		for (int i = 1; i <= steps; i++) {
			double mid = (from.heading + bend * (i - 0.5) / steps) * RAD;
			c.x += leave * leg.ease / steps * static_cast<float>(std::sin(mid));
			c.y += leave * leg.ease / steps * static_cast<float>(std::cos(mid));
			c.heading = from.heading + bend * i / steps;
			out[0].add(c.x, c.y, c.heading, half);
		}
		if (!chain) count = 1;
	}
	if (leg.spin) {
		Path& path = out[count];
		path.start(c, 1);
		float turn = static_cast<float>(wrap(leg.face - c.heading)), begin = c.heading;
		int steps = std::max(2, static_cast<int>(std::abs(turn) / 2));
		for (int i = 1; i <= steps; i++) path.add(c.x, c.y, begin + turn * i / steps, half);
		c.heading = begin + turn;
		if (path.count() > 1) count++;
	}
	Path& path = out[count];
	if (!(chain && leg.ease > 0.2f)) path.start(c, arrive);
	float far = std::hypot(to.x - c.x, to.y - c.y);
	double h0 = c.heading * RAD, h1 = to.heading * RAD;
	double x1 = c.x + arrive * std::sin(h0) * leg.k1 * far, y1 = c.y + arrive * std::cos(h0) * leg.k1 * far;
	double x2 = to.x - arrive * std::sin(h1) * leg.k2 * far, y2 = to.y - arrive * std::cos(h1) * leg.k2 * far;
	int steps = std::clamp(static_cast<int>(far / 0.3f), 12, 300);
	for (int i = 1; i <= steps; i++) {
		double u = static_cast<double>(i) / steps, v = 1 - u;
		double x = v * v * v * c.x + 3 * v * v * u * x1 + 3 * v * u * u * x2 + u * u * u * to.x;
		double y = v * v * v * c.y + 3 * v * v * u * y1 + 3 * v * u * u * y2 + u * u * u * to.y;
		double tx = v * v * (x1 - c.x) + 2 * v * u * (x2 - x1) + u * u * (to.x - x2);
		double ty = v * v * (y1 - c.y) + 2 * v * u * (y2 - y1) + u * u * (to.y - y2);
		path.add(static_cast<float>(x), static_cast<float>(y), static_cast<float>(std::atan2(arrive * tx, arrive * ty) / RAD), half);
	}
	return count + 1;
}

/** Follows one Path. Give it the position every `stepMs`; it gives the power for each side. */
class PathFollower {
	public:
		struct Power {
				float left = 0, right = 0; // -1..1
				bool done = false;
		};
		PathFollower(const Path& path, const DriveLimits& limits, float within = 0.4f, float endSpeed = 10, int stepMs = 10)
			: path(path), lim(limits), within(within), endSpeed(endSpeed), dt(stepMs / 1000.0f), stillSteps(80 / stepMs) {
			// the most speed at every point: slow enough for the curve there, and able to brake for what comes next
			for (int i = path.count() - 1; i >= 0; i--) {
				at = i;
				Split s = split(path[i].travel);
				float drive = std::abs(s.left + s.right) / 2, turn = std::abs(s.left - s.right) / 2 / lim.half;
				most[i] = std::min(std::min(lim.top, lim.cruise), std::sqrt(lim.grip / std::max(1e-4f, drive * turn)));
				if (i + 1 < path.count()) most[i] = std::min(most[i], std::sqrt(most[i + 1] * most[i + 1] + 2 * lim.brake * (path[i + 1].travel - path[i].travel)));
				else most[i] = 0;
			}
			at = 0;
		}

		Power step(Spot now) {
			// the speed of each side, from how the position moved
			double t = now.heading * RAD;
			if (first) last = now;
			float ahead = static_cast<float>((now.x - last.x) * std::sin(t) + (now.y - last.y) * std::cos(t)) / dt;
			float spin = static_cast<float>(wrap(now.heading - last.heading) * RAD) / dt * lim.half;
			float l = ahead + spin, r = ahead - spin;
			// a position reset makes the position jump; that isn't speed, so only believe what the motors could do
			const float jump = lim.accel * 3 * dt;
			if (!first) l = std::clamp(l, left - jump, left + jump), r = std::clamp(r, right - jump, right + jump);
			left = first ? l : 0.5f * left + 0.5f * l;
			right = first ? r : 0.5f * right + 0.5f * r;
			last = now;
			float speed = std::max(std::abs(left), std::abs(right));
			if (first) ref = 0;
			first = false;

			// the position is a little old by the time the motors act on it: use where the robot will be
			double mid = (now.heading + (left - right) / 2 / lim.half / RAD * lim.lag / 2) * RAD;
			now.x += (left + right) / 2 * lim.lag * static_cast<float>(std::sin(mid));
			now.y += (left + right) / 2 * lim.lag * static_cast<float>(std::cos(mid));
			now.heading += (left - right) / 2 / lim.half / static_cast<float>(RAD) * lim.lag;

			while (at + 1 < path.count() && away(at + 1, now) <= away(at, now)) at++;
			// after sliding, a point a bit further on can be closer although the next one isn't: don't get stuck on this one
			for (int i = at + 1, from = at; i < path.count() && path[i].travel < path[from].travel + 2.5f; i++) if (away(i, now) < away(at, now)) at = i;
			// and it can't be further back on the path than what it has rolled
			rolled += speed * dt;
			while (at + 1 < path.count() && path[at].travel < rolled - 2.5f) at++;
			const auto& p = path[at];
			float toGo = path.length() - p.travel;

			still = speed < 1 ? still + 1 : 0;
			if ((toGo <= within && speed <= endSpeed) || (toGo < 3 && still >= stillSteps)) return {0, 0, true};

			// how fast the outside wheels should go: speed up as hard as the motors can, then brake for the end
			const float k = lim.accel / lim.top;
			float faster = ref + std::max(0.0f, lim.top * 0.97f - ref) * k * dt;
			float stop = toGo < 1.5f ? std::sqrt(2 * lim.brake * std::max(0.0f, toGo - 0.1f)) : most[std::min(path.count() - 1, at + 1)];
			float next = std::max(3.0f, std::min(faster, stop));
			float change = (next - ref) / dt;
			ref = next;

			// split over the sides, with the change that's coming (motors need time to change speed)
			Split s = split(p.travel), s2 = split(p.travel + std::max(ref, speed) * 0.02f);
			float wantL = s.left * ref, wantR = s.right * ref;
			float changeL = s.left * change + (s2.left - s.left) / 0.02f * ref, changeR = s.right * change + (s2.right - s.right) / 0.02f * ref;

			// steer back onto the curve
			double h = p.heading * RAD;
			float side = static_cast<float>((p.x - now.x) * std::cos(h) - (p.y - now.y) * std::sin(h)); // + = the curve is to the right
			float off = static_cast<float>(wrap(p.heading - now.heading) * RAD);
			float roll = (s.left + s.right) / 2 * ref; // how fast it drives (+ forwards)
			// the faster it drives, the more a small angle moves it sideways, so it needs less
			float fix = (lim.turnGain * off + lim.sideGain * side * roll / std::max(roll * roll, 225.0f)) * lim.half;
			fix = std::clamp(fix, -25.0f, 25.0f);
			wantL += fix, wantR -= fix;

			Power out;
			out.left = (wantL + changeL / k) / lim.top + lim.speedGain * (wantL - left);
			out.right = (wantR + changeR / k) / lim.top + lim.speedGain * (wantR - right);
			float over = std::max({1.0f, std::abs(out.left), std::abs(out.right)});
			if (over > 1) { // too much for one side: keep the difference between the sides, that's what steers
				float middle = (out.left + out.right) / 2, diff = std::clamp((out.left - out.right) / 2, -1.0f, 1.0f);
				middle = std::clamp(middle, -(1 - std::abs(diff)), 1 - std::abs(diff));
				out.left = middle + diff, out.right = middle - diff;
			}
			return out;
		}
		/** Inches (of the outside wheels) left to roll. */
		float toGo() const { return path.length() - path[at].travel; }

	private:
		struct Split {
				float left, right; // of the outside wheel's speed
		};
		/** How the two sides share the speed there (averaged over an inch, so the start of a curve isn't a jump). */
		Split split(float travel) const {
			travel = std::min(travel, path.length()); // a fast robot looks past the end, and there's only garbage there
			int a = at, b;
			while (a > 0 && path[a].travel > travel - 0.5f) a--;
			b = std::max(a + 1, std::min(at, path.count() - 1));
			while (b + 1 < path.count() && path[b].travel < travel + 0.5f) b++;
			const auto &p = path[a], &q = path[b];
			float len = std::max(1e-3f, q.travel - p.travel);
			float drive = path.direction() * std::hypot(q.x - p.x, q.y - p.y) / len;
			float turn = (q.heading - p.heading) * static_cast<float>(RAD) * lim.half / len;
			return {drive + turn, drive - turn};
		}
		float away(int i, Spot now) const {
			float turn = static_cast<float>(wrap(path[i].heading - now.heading) * RAD) * lim.half;
			float dx = path[i].x - now.x, dy = path[i].y - now.y;
			return dx * dx + dy * dy + turn * turn;
		}
		float most[Path::MAX];
		const Path& path;
		DriveLimits lim;
		float within, endSpeed, dt;
		int stillSteps, still = 0, at = 0;
		float ref = 0, left = 0, right = 0, rolled = 0;
		bool first = true;
		Spot last;
};

} // namespace mlib

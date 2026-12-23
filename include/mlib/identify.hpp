#pragma once

#include <algorithm>
#include <cmath>

// The robot measures itself: how fast, how strong, how late and how grippy it really is.
// The path follower and the simulator use the numbers, so the computer drives the same robot as we do.
namespace mlib {

/** Speed and strength of one side, from driving hard forwards and backwards.
 * A motor pulls hard when slow and less when fast: speed' = accel * power - (accel / top) * speed. Added up twice over time that is
 *   travel = accel * (power added up twice) - (accel / top) * (travel added up once),
 * so it only needs where the robot is. Working out speeds from positions would make the noise much bigger. */
class DriveFit {
	public:
		static constexpr int MAX = 600, LATEST = 8; // samples; tries a delay of 0 to 8 samples
		struct Result {
				bool ok = false;
				float top = 0, accel = 0, lag = 0, error = 0; // in/s, in/s^2, s, in (how far the fit is off on average)
		};
		explicit DriveFit(float dt = 0.01f) : dt(dt) {}
		/** One sample: the power it was told (-1..1) and how far the side has rolled, in. Start standing still. */
		void add(float power, float travel) {
			if (n < MAX) u[n] = power, s[n] = travel, n++;
		}
		Result fit() const {
			Result best;
			if (n < 40) return best;
			for (int lag = 0; lag <= LATEST; lag++) {
				double once = 0, twice = 0, rolled = 0, aa = 0, ab = 0, bb = 0, ay = 0, by = 0, yy = 0;
				for (int i = 0; i < n; i++) {
					double y = s[i] - s[0];
					aa += twice * twice, ab += twice * rolled, bb += rolled * rolled, ay += twice * y, by += rolled * y, yy += y * y;
					once += (i >= lag ? u[i - lag] : 0) * dt, twice += once * dt, rolled += y * dt;
				}
				double det = aa * bb - ab * ab;
				if (!(std::abs(det) > 1e-12 * aa * bb)) continue; // it didn't move
				double accel = (ay * bb - by * ab) / det, slow = (ay * ab - by * aa) / det;
				double left = std::sqrt(std::max(0.0, yy - accel * ay + slow * by) / n);
				if (accel <= 0 || slow <= 0) continue;
				if (!best.ok || left < best.error) best = {true, static_cast<float>(accel / slow), static_cast<float>(accel), lag * dt, static_cast<float>(left)};
			}
			// numbers no robot has: the wheels slipped, or a sensor was wrong
			if (best.error > 1 || best.top < 20 || best.top > 150 || best.accel < 30 || best.accel > 900) best.ok = false;
			return best;
		}

	private:
		float dt;
		float u[MAX] = {}, s[MAX] = {};
		int n = 0;
};

/** How hard it can take a curve: drive a circle faster and faster until the robot slides out of it. */
class GripFit {
	public:
		explicit GripFit(float dt = 0.01f) : dt(dt) {}
		/** One sample: how far it moved ahead and sideways (in the robot's own directions, in) and turned (degrees). True once it slides. */
		bool add(float ahead, float side, float turned) {
			auto smooth = [](float& old, float now) { old += 0.15f * (now - old); };
			smooth(v, ahead / dt), smooth(w, turned / dt * 0.0174533f), smooth(out, side / dt);
			float pull = std::abs(v * w);
			if (std::abs(out) < 0.8f && !count) held = pull; // it starts to slide long before it's sliding fast
			count = std::abs(out) < 3 ? 0 : count + 1;
			return slid = slid || count >= 5;
		}
		bool slides() const { return slid; }
		/** in/s^2 sideways: the hardest curve it still held (if it never slid: at least this). */
		float grip() const { return held; }

	private:
		float dt, v = 0, w = 0, out = 0, held = 0;
		int count = 0;
		bool slid = false;
};

} // namespace mlib

#pragma once

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>

// The black box: remembers what the robot did during an auto, to replay it on a computer (tools/replay.html).
namespace mlib {

class Recorder {
	public:
		static constexpr int MAX_SAMPLES = 3200; // 64 s, one every 20 ms
		static constexpr int MAX_STEPS = 64;

		struct Sample {
				std::uint16_t ms;   // since the auto started
				std::int16_t x, y;  // 1/100 in
				std::int16_t turn;  // 1/10 degree
				std::int16_t lift;  // 1/10 in, -1 = unknown
				std::int8_t step;   // step it was on, -1 = none
				bool claw;          // closed
		};

		void clear() {
			n = 0;
			step = -1;
			for (auto& d : doneMs) d = 0;
			for (auto& a : arriveMs) a = 0;
		}
		/** The route moved on to this step (called by the route, any time). */
		void onStep(int i) { step = static_cast<std::int8_t>(i); }
		/** The route finished this step. */
		void finished(int i, std::uint32_t ms) { note(doneMs, i, ms); }
		/** The drive of this step ended, before it does anything there (score, grab, toggle). */
		void arrived(int i, std::uint32_t ms) { note(arriveMs, i, ms); }
		/** One reading. False when it's full. */
		bool add(std::uint32_t ms, float x, float y, float heading, float lift, bool claw) {
			int i = n;
			if (i >= MAX_SAMPLES || ms > 65535) return false;
			samples[i] = {static_cast<std::uint16_t>(ms), small(x, 100), small(y, 100), small(std::remainder(heading, 360.0f), 10),
			              static_cast<std::int16_t>(std::isfinite(lift) ? small(lift < 0 ? 0 : lift, 10) : -1), step, claw};
			n = i + 1;
			return true;
		}
		int count() const { return n; }
		const Sample& sample(int i) const { return samples[i]; }
		/** When step i was finished, ms (0 = never). */
		int finishedAt(int i) const { return i >= 0 && i < MAX_STEPS ? doneMs[i].load() : 0; }

		int arrivedAt(int i) const { return i >= 0 && i < MAX_STEPS ? arriveMs[i].load() : 0; }

		/** Writes sample i as a line of the file: p,ms,x,y,heading,step,claw,lift */
		int line(int i, char* out, std::size_t size) const {
			const Sample& s = samples[i];
			return std::snprintf(out, size, "p,%d,%.2f,%.2f,%.1f,%d,%d,%.1f\n", s.ms, s.x / 100.0, s.y / 100.0, s.turn / 10.0, s.step, s.claw ? 1 : 0,
			                     s.lift < 0 ? -1.0 : s.lift / 10.0);
		}

	private:
		static void note(std::atomic<std::uint16_t>* list, int i, std::uint32_t ms) {
			if (i >= 0 && i < MAX_STEPS) list[i] = static_cast<std::uint16_t>(ms < 1 ? 1 : ms > 65535 ? 65535 : ms);
		}
		/** Rounded and kept in range, so a crazy reading can't wrap around into a normal looking one. */
		static std::int16_t small(float v, float scale) {
			float s = v * scale;
			if (!(s > -32767)) return -32767; // also NaN
			return s > 32767 ? 32767 : static_cast<std::int16_t>(std::lround(s));
		}
		Sample samples[MAX_SAMPLES];
		std::atomic<int> n {0};
		std::atomic<std::int8_t> step {-1};
		std::atomic<std::uint16_t> doneMs[MAX_STEPS] = {}, arriveMs[MAX_STEPS] = {};
};

} // namespace mlib

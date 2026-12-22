#pragma once

#include <cmath>

// Making sensors trustworthy.
namespace mlib {

/** Two sensors that measure the same thing: the average, or the one that still works if the other gives
 * infinity or NaN. INFINITY if both are gone. */
inline double backedUp(double a, double b) {
	bool okA = std::isfinite(a), okB = std::isfinite(b);
	if (okA && okB) return (a + b) / 2;
	return okA ? a : okB ? b : INFINITY;
}

/** True once something has been seen for `needMs` without a break, so one bad reading can't trigger it. */
class Steady {
	public:
		explicit Steady(int needMs) : needMs(needMs) {}
		/** One reading, taken every `ms`. */
		bool step(bool seen, int ms) {
			heldMs = seen ? heldMs + ms : 0;
			return done();
		}
		bool done() const { return heldMs >= needMs; }

	private:
		int needMs, heldMs = 0;
};

} // namespace mlib

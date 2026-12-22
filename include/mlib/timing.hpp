#pragma once

#include <algorithm>

// Spending the 15 seconds: everything in seconds since the auto started.
namespace mlib {

/** Whether something extra that takes `extra` s still fits, if `rest` s of the plan come after it and it all has
 * to be over by `latest`. */
inline bool fits(float now, float extra, float rest, float latest) { return now + extra + rest < latest; }

/** How long to wait for a sensor at most: the spare time in the plan, shared between the `waits` that are left
 * (this one included), but never less than `least`. */
inline float longestWait(float now, float rest, float latest, int waits, float least) {
	return std::max(least, (latest - rest - now) / std::max(1, waits));
}

} // namespace mlib

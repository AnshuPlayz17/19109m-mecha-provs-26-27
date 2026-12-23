#pragma once

#include <algorithm>
#include <cmath>
#include <string_view>

#include "geometry.hpp"

// Small fixes to one stop of an auto, said the way a person sees them: "it stopped 0.5 in short".
namespace mlib {

struct Nudge {
		std::string_view run; // "L3"
		int step;             // the number on the replay page and in the report (the first step is 1)
		float deeper;         // in: further onto the goal or stack (- = less far)
		float right;          // in: to the robot's own right side (- = left)
		float turn;           // degrees clockwise
};

/** The stop with its fix. `arrives`: 1 = it gets there forwards, -1 = backwards. Never more than 3 in or 10 degrees: a bigger miss is another problem. */
inline Spot nudged(Spot at, int arrives, const Nudge& n) {
	double h = at.heading * RAD;
	float deep = std::clamp(n.deeper, -3.0f, 3.0f) * arrives, side = std::clamp(n.right, -3.0f, 3.0f);
	at.x += deep * static_cast<float>(std::sin(h)) + side * static_cast<float>(std::cos(h));
	at.y += deep * static_cast<float>(std::cos(h)) - side * static_cast<float>(std::sin(h));
	at.heading += std::clamp(n.turn, -10.0f, 10.0f);
	return at;
}

/** The fix for one step out of the list (all zero if there is none). B runs are L runs turned over, so a fix for L3 also counts for B3, turned
 * over too, until that step of B3 gets its own. */
template <typename List> Nudge findNudge(const List& list, std::string_view run, int step) {
	Nudge twin {run, step, 0, 0, 0};
	for (const Nudge& n : list) {
		if (n.step != step) continue;
		if (n.run == run) return n;
		if (!run.empty() && run[0] == 'B' && !n.run.empty() && n.run[0] == 'L' && run.substr(1) == n.run.substr(1)) twin = {run, step, n.deeper, -n.right, -n.turn};
	}
	return twin;
}

} // namespace mlib

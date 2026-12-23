#pragma once

#include <array>

#include "mlib/nudge.hpp"

// Small fixes from the real robot. The replay page writes this file ("Fix a miss"), or type a line yourself:
//   {"L3", 5, 0.5f, 0.0f, 0.0f},  = in L3, step 5, go 0.5 in deeper
// Run, step, deeper (in), right (in), turn (degrees clockwise). A fix for L3 also counts for B3, turned over.
inline constexpr std::array NUDGES {
	mlib::Nudge {"", 0, 0, 0, 0}, // (keeps the list from being empty)
};

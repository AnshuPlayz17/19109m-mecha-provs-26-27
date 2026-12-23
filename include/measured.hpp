#pragma once

#include "plan_step.hpp"

// How the real robot drives, for the robot AND the simulator. Run T4 on the robot and copy its numbers here,
// then `python3 tools/auto.py tune all` fits every auto to them.
namespace measured {
inline constexpr bool DONE = false;  // MEASURE: true once the numbers below come from T4
inline constexpr float TOP = 74;     // PLANNED, in/s: full speed
inline constexpr float ACCEL = 190;  // PLANNED, in/s^2: from standing still at full power
inline constexpr float LAG = 0.025f; // PLANNED, s: from the command to the wheels
inline constexpr float SLIDE = 60;   // PLANNED, in/s^2 sideways: harder curves make the wheels slide

/** What a run may use. The runs are planned with the PLANNED numbers, so their curve speed goes up or down with the real grip. */
inline mlib::DriveLimits limits(const PlannedRun& run) {
	mlib::DriveLimits l;
	l.top = TOP, l.accel = l.brake = ACCEL, l.lag = LAG;
	l.grip = run.grip * SLIDE / 60;
	l.cruise = run.cruise >= 74 ? TOP : run.cruise;
	return l;
}
} // namespace measured

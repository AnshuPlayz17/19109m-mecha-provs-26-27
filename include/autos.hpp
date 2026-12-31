#pragma once

#include <atomic>

#include "robot.hpp"

// The autos. Each one is written for the RED side; on BLUE it runs turned 180° (x and y flipped,
// heading + 180), because the blue side of this field is the red side rotated, not mirrored.
// Add new autos to the list in src/autos.cpp.

struct AutoEntry {
		const char* name;      // short, fits on the controller (19 characters)
		void (*run)();
		float startX, startY, startHeading; // where the robot starts, red side (field inches, degrees)
};

extern const AutoEntry AUTOS[];
extern const int AUTO_COUNT;

/** The robot stands on the picked auto's start spot: sets the position from it. False if that auto has no spot. */
bool placeAtStart();

/** Which auto is picked (index into AUTOS). */
extern std::atomic<int> selectedAuto;
/** true = red, false = blue. */
extern std::atomic<bool> isRed;

/** Runs the picked auto (sets the start position first). */
void runSelectedAuto();

// ---- helpers for writing autos (turned 180° automatically on blue) ----
/** x on our side: as written on red, flipped on blue. */
float mx(float x);
/** y on our side: as written on red, flipped on blue. */
float my(float y);
/** a heading on our side. */
float mh(float heading);
/** Drive to a point (red-side coordinates). */
void goTo(float x, float y, int timeout = 2000, bool forwards = true, float maxSpeed = 127);
/** Turn to a heading (red-side). */
void turnTo(float heading, int timeout = 1000);
/** Turn to face a point (red-side). */
void face(float x, float y, int timeout = 1000, bool forwards = true);
/** Waits until the current move is done. */
void waitMove();

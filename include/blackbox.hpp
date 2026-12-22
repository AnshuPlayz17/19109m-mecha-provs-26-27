#pragma once

// Records every auto and saves it to the brain's SD card as run_001.csv, run_002.csv, ...
// Open them in tools/replay.html to see where the robot lost time or missed. Without an SD card nothing changes.
namespace blackbox {

/** Starts the recorder's own task (call once, from initialize()). */
void setup();

/** An auto starts now. */
void start(const char* name);
/** The plan of one step, red-side coordinates (`act` as in the autos' step list). Call before the route drives. */
void plan(int step, char act, float x, float y, float heading, float planned);
/** The route is on this step / got to its spot / finished it. */
void onStep(int step);
void arrived(int step);
void finished(int step);
/** The auto is over: save it in the background. If the field cuts the auto off, it saves by itself. */
void stop();

} // namespace blackbox

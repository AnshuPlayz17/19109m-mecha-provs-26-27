#pragma once

// Records every auto and sends it to the laptop, no SD card needed: `python3 tools/wireless.py` (Bluetooth), or plug the controller in and run
// `pros terminal --output runs.csv`. With an SD card in the brain it's also saved there (run_001.csv, ...).
// Open them in tools/replay.html to see where the robot lost time or missed.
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

/** Sends the last run to the laptop again (the SEND button). Not while a field or competition switch is plugged in. */
void send();
bool sending();

} // namespace blackbox

#include "blackbox.hpp"

#include <atomic>
#include <cstdio>
#include <string>

#include "autos.hpp"
#include "robot.hpp"
#include "ui.hpp"

namespace blackbox {

namespace {

mlib::Recorder recorder;
struct Plan {
		char act;
		float x, y, heading, planned;
};
Plan plans[mlib::Recorder::MAX_STEPS];
std::atomic<int> planCount {0};
std::atomic<const char*> runName {""};
std::atomic<std::uint32_t> startedAt {0};

// The field can stop the auto at any moment, so the auto only sets these, and never holds a lock.
enum State { IDLE, RECORDING, SAVING };
std::atomic<int> state {IDLE};

/** The next free number, kept in a small file so it goes on counting after the robot is switched off. */
int nextNumber() {
	int number = 0;
	if (FILE* f = std::fopen("/usd/lastrun.txt", "r")) {
		if (std::fscanf(f, "%d", &number) != 1) number = 0;
		std::fclose(f);
	}
	number++;
	if (FILE* f = std::fopen("/usd/lastrun.txt", "w")) {
		std::fprintf(f, "%d\n", number);
		std::fclose(f);
	}
	return number;
}

void save() {
	if (recorder.count() == 0) return;
	if (!pros::usd::is_installed()) {
		ui::report("black box: no SD card, run not saved");
		return;
	}
	char path[32], line[96];
	int number = nextNumber();
	std::snprintf(path, sizeof path, "/usd/run_%03d.csv", number);
	FILE* f = std::fopen(path, "w");
	if (!f) {
		ui::report("black box: can't write to the SD card");
		return;
	}
	bool ok = std::fprintf(f, "run,%d,%s,%s,%d,%d\n", number, runName.load(), isRed ? "RED" : "BLUE", ui::BUILD,
	                       static_cast<int>(pros::battery::get_capacity())) > 0;
	for (int i = 0; i < planCount; i++) {
		const Plan& s = plans[i];
		std::fprintf(f, "step,%d,%c,%.1f,%.1f,%.1f,%.2f,%d,%d\n", i, s.act, s.x, s.y, s.heading, s.planned, recorder.arrivedAt(i),
		             recorder.finishedAt(i));
	}
	for (int i = 0; i < recorder.count(); i++) {
		recorder.line(i, line, sizeof line);
		ok = std::fputs(line, f) >= 0 && ok;
		if (i % 50 == 49) pros::delay(5); // let everything else run
	}
	// the report too, one line each
	std::string text = ui::reportText();
	for (std::size_t at = 0; at < text.size();) {
		std::size_t end = text.find('\n', at);
		if (end == std::string::npos) end = text.size();
		std::fprintf(f, "report,%s\n", text.substr(at, end - at).c_str());
		at = end + 1;
	}
	ok = std::fclose(f) == 0 && ok;
	if (ok) ui::report("black box: saved run_%03d.csv", number);
	else ui::report("black box: SD card error, run_%03d.csv is not complete", number);
}

void loop() {
	while (true) {
		if (state == RECORDING) {
			lemlib::Pose p = chassis.getPose();
			// mx, my and mh turn blue back into red, so every run looks the same way round
			bool room = recorder.add(pros::millis() - startedAt, mx(p.x), my(p.y), mh(p.theta), static_cast<float>(cascadeInches()), clawClosed());
			bool cutOff = pros::competition::is_connected() && !pros::competition::is_autonomous();
			if (!room || cutOff) state = SAVING;
		}
		if (state == SAVING) {
			save();
			int saving = SAVING;
			state.compare_exchange_strong(saving, IDLE); // unless a new auto started meanwhile
		}
		pros::delay(20);
	}
}

} // namespace

void setup() {
	static pros::Task task(loop, TASK_PRIORITY_DEFAULT - 1, TASK_STACK_DEPTH_DEFAULT, "black box");
}

void start(const char* name) {
	if (state == SAVING) return; // still writing the last one: skip this run rather than mix them up
	state = IDLE;
	pros::delay(1);
	recorder.clear();
	planCount = 0;
	runName = name;
	startedAt = pros::millis();
	state = RECORDING;
}

void plan(int step, char act, float x, float y, float heading, float planned) {
	if (state != RECORDING || step < 0 || step >= mlib::Recorder::MAX_STEPS) return;
	plans[step] = {act, x, y, heading, planned};
	if (step >= planCount) planCount = step + 1;
}

void onStep(int step) {
	if (state == RECORDING) recorder.onStep(step);
}

void arrived(int step) {
	if (state == RECORDING) recorder.arrived(step, pros::millis() - startedAt);
}

void finished(int step) {
	if (state == RECORDING) recorder.finished(step, pros::millis() - startedAt);
}

void stop() {
	int recording = RECORDING;
	state.compare_exchange_strong(recording, SAVING);
}

} // namespace blackbox

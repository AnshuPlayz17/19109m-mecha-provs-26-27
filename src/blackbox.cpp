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
enum State { IDLE, RECORDING, SAVING, SENDING };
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

// set when a run ends, so sending it again later gives the same run
int number = 0;
int battery = 0;

/** Gives the whole run to `put`, line by line; `every` = 5 keeps every 5th reading. Stops when `put` returns false. */
template <typename Put> bool writeRun(int every, Put put) {
	char line[160];
	std::snprintf(line, sizeof line, "run,%d,%s,%s,%d,%d\n", number, runName.load(), isRed ? "RED" : "BLUE", ui::BUILD, battery);
	if (!put(line)) return false;
	for (int i = 0; i < planCount; i++) {
		const Plan& s = plans[i];
		std::snprintf(line, sizeof line, "step,%d,%c,%.1f,%.1f,%.1f,%.2f,%d,%d\n", i, s.act, s.x, s.y, s.heading, s.planned,
		              recorder.arrivedAt(i), recorder.finishedAt(i));
		if (!put(line)) return false;
	}
	int sent = 0;
	for (int i = 0; i < recorder.count(); i += every) {
		recorder.line(i, line, sizeof line);
		if (!put(line)) return false;
		sent++;
	}
	std::string text = ui::reportText(); // the report too, one line each
	for (std::size_t at = 0; at < text.size();) {
		std::size_t end = text.find('\n', at);
		if (end == std::string::npos) end = text.size();
		std::snprintf(line, sizeof line, "report,%s\n", text.substr(at, end - at).c_str());
		if (!put(line)) return false;
		at = end + 1;
	}
	// how many lines there should be, so the replay page can tell if some got lost
	std::snprintf(line, sizeof line, "end,%d,%d\n", planCount.load(), sent);
	return put(line);
}

void save() {
	battery = static_cast<int>(pros::battery::get_capacity());
	if (!pros::usd::is_installed()) {
		number++;
		return;
	}
	number = nextNumber();
	char path[32];
	std::snprintf(path, sizeof path, "/usd/run_%03d.csv", number);
	FILE* f = std::fopen(path, "w");
	if (!f) {
		ui::report("black box: can't write to the SD card");
		return;
	}
	int lines = 0;
	bool ok = writeRun(1, [&](const char* line) {
		if (++lines % 50 == 0) pros::delay(5); // let everything else run
		return std::fputs(line, f) >= 0;
	});
	ok = std::fclose(f) == 0 && ok;
	if (ok) ui::report("black box: saved run_%03d.csv", number);
	else ui::report("black box: SD card error, run_%03d.csv is not complete", number);
}

/** Sends the last run to the laptop: `pros terminal`, through the controller or a cable to the brain.
 *  Its own task, so a connection that hangs can't stop the next auto from being recorded. */
void sendLoop() {
	while (true) {
		if (state == SENDING) {
			std::fputs("\n", stdout);
			bool ok = writeRun(5, [](const char* line) {
				if (state != SENDING) return false; // a new auto started
				std::fputs(line, stdout);
				std::fflush(stdout);
				pros::delay(30); // the radio is slow
				return true;
			});
			int sending = SENDING;
			if (state.compare_exchange_strong(sending, IDLE) && ok) ui::report("black box: sent run %d", number);
		}
		pros::delay(50);
	}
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
			bool any = recorder.count() > 0;
			if (any) save();
			// not on a field: the radio is for driving there (tap SEND on the brain after the match)
			state = any && !pros::competition::is_connected() ? SENDING : IDLE;
		}
		pros::delay(20);
	}
}

} // namespace

void setup() {
	static pros::Task task(loop, TASK_PRIORITY_DEFAULT - 1, TASK_STACK_DEPTH_DEFAULT, "black box");
	static pros::Task sender(sendLoop, TASK_PRIORITY_DEFAULT - 1, TASK_STACK_DEPTH_DEFAULT, "black box send");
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

void send() {
	int idle = IDLE;
	if (recorder.count() > 0 && !pros::competition::is_connected()) state.compare_exchange_strong(idle, SENDING);
}

bool sending() { return state == SENDING; }

void stop() {
	int recording = RECORDING;
	state.compare_exchange_strong(recording, SAVING);
}

} // namespace blackbox

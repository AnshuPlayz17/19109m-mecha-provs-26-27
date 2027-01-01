#include "ui.hpp"
#include "autos.hpp"
#include "blackbox.hpp"
#include "config.hpp"
#include "robot.hpp"
#include "liblvgl/lvgl.h"

#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <string>

using namespace cfg;

namespace ui {

namespace {

constexpr std::uint32_t GREEN = 0x2ecc40, RED = 0xff4136, YELLOW = 0xffdc00, WHITE = 0xffffff, GREY = 0x333333;

// ---- the report (written by the auto, shown by the screen) ----
pros::Mutex reportLock;
std::string reportLines;
std::atomic<std::uint32_t> reportUntil {0};
std::atomic<bool> reportShown {false};

// ---- checks ----
struct Check {
		std::string text;
		std::uint32_t color;
};

enum CheckId { C_IMU, C_PORTS, C_BATTERY, C_ARM, C_CASCADE, C_CLAW, C_TOGGLES, C_SETTINGS, C_AIR, C_COUNT };

struct Port {
		int port;
		pros::DeviceType type;
		const char* name;
};

const Port PORTS[] = {
	{std::abs(LEFT_FRONT), pros::DeviceType::motor, "LF"},
	{std::abs(LEFT_BACK), pros::DeviceType::motor, "LB"},
	{std::abs(RIGHT_FRONT), pros::DeviceType::motor, "RF"},
	{std::abs(RIGHT_BACK), pros::DeviceType::motor, "RB"},
	{std::abs(CASCADE_A), pros::DeviceType::motor, "LiftA"},
	{std::abs(CASCADE_B), pros::DeviceType::motor, "LiftB"},
	{std::abs(INTAKE_MOTOR), pros::DeviceType::motor, "Intake"},
	{std::abs(CLAW_MOTOR), pros::DeviceType::motor, "Claw"},
	{std::abs(FOUR_BAR_MOTOR), pros::DeviceType::motor, "4-bar"},
	{IMU_A, pros::DeviceType::imu, "IMU A"},
	{IMU_B, pros::DeviceType::imu, "IMU B"},
	{std::abs(TRACK_VERTICAL), pros::DeviceType::rotation, "TrackV"},
	{std::abs(TRACK_HORIZONTAL), pros::DeviceType::rotation, "TrackH"},
	{DIST_LEFT, pros::DeviceType::distance, "DistL"},
	{DIST_RIGHT, pros::DeviceType::distance, "DistR"},
	{CLAW_DIST, pros::DeviceType::distance, "ClawDist"},
	{std::abs(CASCADE_ROT), pros::DeviceType::rotation, "LiftRot"},
	{OPTICAL_LEFT, pros::DeviceType::optical, "OptL"},
	{OPTICAL_RIGHT, pros::DeviceType::optical, "OptR"},
	{INTAKE_OPTICAL, pros::DeviceType::optical, "IntakeOpt"},
};

/** How many measurements in config.hpp are still placeholders. */
int unmeasured() {
	double values[] = {CASCADE_IN_PER_DEG, CASCADE_TRAVEL, CLAW_HEIGHT_DOWN, static_cast<double>(CLAW_PIN_MM), static_cast<double>(LANDED_CURRENT_MA),
	                   PULL_BACK_IN, HELD_PIECE_BELOW_CLAW_IN, WALL_STACK_GRAB_IN};
	int n = 0;
	for (double v : values)
		if (v == 0) n++;
	return n + !WALL_SENSORS_OK + !TOGGLE_SENSORS_OK;
}

char buf[160];

Check checkImu() {
	bool calibrating = imu.is_calibrating();
	bool a = imu.okA(), b = imu.okB();
	if (calibrating) return {"IMUs: calibrating, keep still", YELLOW};
	if (!a || !b) return {std::string("IMU ") + (!a ? "A" : "") + (!a && !b ? "+" : "") + (!b ? "B" : "") + " not working", RED};
	double diff = std::abs(imu.rotationA() - imu.rotationB());
	std::snprintf(buf, sizeof buf, "IMUs ok, differ %.1f deg, heading %.1f", diff, imu.get_rotation());
	return {buf, diff <= IMU_MAX_DISAGREE ? GREEN : RED};
}

Check checkPorts() {
	std::string missing;
	for (const Port& p : PORTS)
		if (pros::Device::get_plugged_type(p.port) != p.type)
			missing += std::string(missing.empty() ? "" : ", ") + std::to_string(p.port) + " " + p.name;
	if (missing.empty()) return {"All " + std::to_string(sizeof(PORTS) / sizeof(Port)) + " devices plugged in", GREEN};
	return {"Unplugged: " + missing, RED};
}

Check checkBattery() {
	int pct = static_cast<int>(pros::battery::get_capacity());
	std::snprintf(buf, sizeof buf, "Battery %d%%", pct);
	return {buf, pct >= BATTERY_MIN_PERCENT ? GREEN : RED};
}

Check checkArm() {
	if (wedgeIsOut() || armFlipped() || intakeIsUp()) return {"Wedge, arm flip or intake raise is OUT: put it in", RED};
	double deg = fourBarDegrees();
	if (std::isnan(deg)) return {"4-bar motor not working", RED};
	std::snprintf(buf, sizeof buf, "4-bar at %.0f deg%s", deg, std::abs(deg) < 5 ? " (start)" : ": NOT at its start");
	return {buf, std::abs(deg) < 5 ? GREEN : RED};
}

Check checkCascade() {
	double in = cascadeInches();
	if (std::isnan(in)) return {"Lift: not measured yet, runs slowly", YELLOW};
	std::snprintf(buf, sizeof buf, "Lift %.1f in (%.0f deg), %d mA, %s", in, cascadeRot.get_position() / 100.0,
	              cascadeCurrent(), cascadeAtBottom() ? "at bottom" : "NOT at bottom");
	return {buf, cascadeAtBottom() ? GREEN : RED};
}

Check checkClaw() {
	std::snprintf(buf, sizeof buf, "Claw %s, %s (%d mm) | intake %s (p %d)", clawClosed() ? "closed" : "open",
	              clawHasPin() ? "pin in" : "no pin", static_cast<int>(clawDist.get_distance()),
	              intakeHasStack() ? "piece" : "empty", static_cast<int>(intakeOptical.get_proximity()));
	return {buf, WHITE};
}

const char* faceName(mlib::Face f) {
	const char* names[] = {"-", "YELLOW", "RED", "BLUE"};
	return names[static_cast<int>(f)];
}
const char* wallName(mlib::Wall w) {
	const char* names[] = {"not at one", "red station", "audience", "blue station", "far wall"};
	return names[static_cast<int>(w)];
}
const char* moveName(mlib::ToggleMove m) {
	const char* names[] = {"do nothing", "leave it", "TURN", "PULL"};
	return names[static_cast<int>(m)];
}

Check checkToggles() {
	std::snprintf(buf, sizeof buf, "Toggle: L %s %.0f  R %s %.0f | %s: %s", faceName(toggleFace(opticalLeft)), opticalLeft.get_hue(),
	              faceName(toggleFace(opticalRight)), opticalRight.get_hue(), placeKnown() ? wallName(toggleHere()) : "place unknown",
	              moveName(toggleAdvice()));
	return {buf, WHITE};
}

Check checkSettings() {
	int n = unmeasured();
	if (n == 0) return {"All measurements filled in", GREEN};
	std::snprintf(buf, sizeof buf, "%d measurements still MEASURE in config.hpp", n);
	return {buf, RED};
}

Check checkAir() {
	std::snprintf(buf, sizeof buf, "Turners %s | air gauge? (%d moves) VEXnet for matches?", turnersFlat() ? "flat" : "NOT FLAT: turn them by hand", airMoves());
	return {buf, turnersFlat() ? YELLOW : RED};
}

Check runCheck(int i) {
	switch (i) {
		case C_IMU: return checkImu();
		case C_PORTS: return checkPorts();
		case C_BATTERY: return checkBattery();
		case C_ARM: return checkArm();
		case C_CASCADE: return checkCascade();
		case C_CLAW: return checkClaw();
		case C_TOGGLES: return checkToggles();
		case C_SETTINGS: return checkSettings();
		default: return checkAir();
	}
}

std::atomic<bool> good {false};

// ---- screen objects ----
lv_obj_t* banner;
lv_obj_t* checkLabels[C_COUNT];
lv_obj_t* autoLabel;
lv_obj_t* allianceButton;
lv_obj_t* allianceLabel;
lv_obj_t* poseLabel;
lv_obj_t* intakeLabel;
lv_obj_t* stackBox[StackReader::MAX];
lv_obj_t* stackLetter[StackReader::MAX];
lv_obj_t* reportBox;
lv_obj_t* reportLabel;
lv_obj_t* reportTimer;
lv_obj_t* sendLabel;

void color(lv_obj_t* label, std::uint32_t c) { lv_obj_set_style_text_color(label, lv_color_hex(c), 0); }

lv_obj_t* label(lv_obj_t* parent, int x, int y, const lv_font_t* font, std::uint32_t c = WHITE) {
	lv_obj_t* l = lv_label_create(parent);
	lv_obj_set_pos(l, x, y);
	lv_obj_set_style_text_font(l, font, 0);
	color(l, c);
	lv_label_set_text(l, "");
	return l;
}

lv_obj_t* button(lv_obj_t* parent, int x, int y, int w, int h, const char* text, lv_event_cb_t cb) {
	lv_obj_t* b = lv_button_create(parent);
	lv_obj_set_pos(b, x, y);
	lv_obj_set_size(b, w, h);
	lv_obj_set_style_bg_color(b, lv_color_hex(GREY), 0);
	lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, nullptr);
	lv_obj_t* l = lv_label_create(b);
	lv_label_set_text(l, text);
	lv_obj_set_style_text_font(l, &lv_font_montserrat_20, 0);
	lv_obj_center(l);
	return b;
}

char pieceLetter(Piece p) {
	switch (p) {
		case Piece::RED: return 'R';
		case Piece::BLUE: return 'B';
		case Piece::YELLOW: return 'Y';
		case Piece::CUP: return 'C';
		default: return '-';
	}
}

std::uint32_t pieceColor(Piece p) {
	switch (p) {
		case Piece::RED: return 0xc0392b;
		case Piece::BLUE: return 0x2980b9;
		case Piece::YELLOW: return 0xf1c40f;
		case Piece::CUP: return 0x95a5a6;
		default: return GREY;
	}
}

/** Part i of the stack counted from the bottom. */
Piece fromBottom(const StackReader& stack, int i) { return stack.part(FIRST_IN_IS_TOP ? stack.count() - 1 - i : i); }

bool canPick() { return pros::competition::is_disabled() || !pros::competition::is_connected(); }

void prevAuto(lv_event_t*) {
	if (canPick()) selectedAuto = (selectedAuto + AUTO_COUNT - 1) % AUTO_COUNT;
}
void nextAuto(lv_event_t*) {
	if (canPick()) selectedAuto = (selectedAuto + 1) % AUTO_COUNT;
}
void flipAlliance(lv_event_t*) {
	if (canPick()) isRed = !isRed;
}
void sendRun(lv_event_t*) { blackbox::send(); }
void closeReport(lv_event_t*) { reportUntil = 0; }

void refresh(lv_timer_t*) {
	// report
	std::uint32_t now = pros::millis();
	bool showing = reportUntil > now;
	if (showing) {
		if (reportLock.take(20)) {
			lv_label_set_text(reportLabel, reportLines.c_str());
			reportLock.give();
		}
		std::snprintf(buf, sizeof buf, "%lu s  (tap to close)", static_cast<unsigned long>((reportUntil - now) / 1000 + 1));
		lv_label_set_text(reportTimer, buf);
	}
	if (showing != reportShown) {
		if (showing) lv_obj_remove_flag(reportBox, LV_OBJ_FLAG_HIDDEN);
		else lv_obj_add_flag(reportBox, LV_OBJ_FLAG_HIDDEN);
		reportShown = showing;
	}

	lv_label_set_text(sendLabel, blackbox::sending() ? "..." : "SEND");

	// checks
	bool allGreen = true;
	for (int i = 0; i < C_COUNT; i++) {
		Check c = runCheck(i);
		if (c.color == RED) allGreen = false;
		lv_label_set_text(checkLabels[i], c.text.c_str());
		color(checkLabels[i], c.color);
	}
	good = allGreen;
	lv_label_set_text(banner, allGreen ? "READY" : "NOT READY");
	color(banner, allGreen ? GREEN : RED);

	lv_label_set_text(autoLabel, AUTOS[selectedAuto].name);
	lv_label_set_text(allianceLabel, isRed ? "RED" : "BLUE");
	lv_obj_set_style_bg_color(allianceButton, lv_color_hex(isRed ? 0xc0392b : 0x2980b9), 0);

	lemlib::Pose p = chassis.getPose();
	std::snprintf(buf, sizeof buf, "x %.1f  y %.1f  h %.1f", p.x, p.y, p.theta);
	lv_label_set_text(poseLabel, buf);

	// the intake optical, and the stack that went in (left = bottom, right = top)
	std::snprintf(buf, sizeof buf, "intake %c h%.0f s%.2f p%d\naligner %s", pieceLetter(intakePiece()), intakeOptical.get_hue(),
	              intakeOptical.get_saturation(), static_cast<int>(intakeOptical.get_proximity()),
	              alignerTouching() ? "TOUCHING" : "not touching");
	lv_label_set_text(intakeLabel, buf);
	StackReader stack = robotStack();
	for (int i = 0; i < StackReader::MAX; i++) {
		Piece part = fromBottom(stack, i);
		char letter[2] = {part == Piece::NONE ? ' ' : pieceLetter(part), 0};
		lv_obj_set_style_bg_color(stackBox[i], lv_color_hex(pieceColor(part)), 0);
		lv_label_set_text(stackLetter[i], letter);
	}
}

void build() {
	lv_obj_t* scr = lv_screen_active();
	lv_obj_set_style_bg_color(scr, lv_color_hex(0x000000), 0);

	lv_obj_t* title = label(scr, 6, 4, &lv_font_montserrat_16);
	std::snprintf(buf, sizeof buf, "19109M  build %d", BUILD);
	lv_label_set_text(title, buf);
	banner = label(scr, 6, 24, &lv_font_montserrat_24);

	for (int i = 0; i < C_COUNT; i++) {
		checkLabels[i] = label(scr, 6, 54 + i * 20, &lv_font_montserrat_14);
		lv_obj_set_width(checkLabels[i], 300);
		lv_label_set_long_mode(checkLabels[i], LV_LABEL_LONG_DOT);
	}

	sendLabel = lv_obj_get_child(button(scr, 216, 6, 90, 40, "SEND", sendRun), 0); // the last run, to the laptop

	// auto picker on the right
	autoLabel = label(scr, 316, 8, &lv_font_montserrat_16);
	lv_obj_set_width(autoLabel, 160);
	lv_label_set_long_mode(autoLabel, LV_LABEL_LONG_WRAP);
	button(scr, 316, 60, 75, 50, "<", prevAuto);
	button(scr, 399, 60, 75, 50, ">", nextAuto);
	allianceButton = button(scr, 316, 118, 158, 50, "", flipAlliance);
	allianceLabel = lv_obj_get_child(allianceButton, 0);
	poseLabel = label(scr, 316, 170, &lv_font_montserrat_12);
	lv_obj_set_width(poseLabel, 160);
	intakeLabel = label(scr, 316, 184, &lv_font_montserrat_12);
	lv_obj_set_width(intakeLabel, 164);
	lv_label_set_text(label(scr, 316, 218, &lv_font_montserrat_12), "bot");
	lv_label_set_text(label(scr, 454, 218, &lv_font_montserrat_12), "top");
	for (int i = 0; i < StackReader::MAX; i++) {
		stackBox[i] = lv_obj_create(scr);
		lv_obj_set_pos(stackBox[i], 340 + i * 19, 215);
		lv_obj_set_size(stackBox[i], 17, 22);
		lv_obj_set_style_border_width(stackBox[i], 0, 0);
		lv_obj_set_style_pad_all(stackBox[i], 0, 0);
		lv_obj_set_style_radius(stackBox[i], 4, 0);
		lv_obj_remove_flag(stackBox[i], LV_OBJ_FLAG_SCROLLABLE);
		stackLetter[i] = label(stackBox[i], 0, 0, &lv_font_montserrat_14, 0x000000);
		lv_obj_center(stackLetter[i]);
	}

	// the report, full screen on top
	reportBox = lv_obj_create(scr);
	lv_obj_set_pos(reportBox, 0, 0);
	lv_obj_set_size(reportBox, 480, 240);
	lv_obj_set_style_bg_color(reportBox, lv_color_hex(0x101820), 0);
	lv_obj_set_style_border_width(reportBox, 0, 0);
	lv_obj_set_style_radius(reportBox, 0, 0);
	lv_obj_remove_flag(reportBox, LV_OBJ_FLAG_SCROLLABLE);
	lv_obj_add_event_cb(reportBox, closeReport, LV_EVENT_CLICKED, nullptr);
	reportLabel = label(reportBox, 0, 0, &lv_font_montserrat_14);
	lv_obj_set_width(reportLabel, 440);
	reportTimer = label(reportBox, 300, 196, &lv_font_montserrat_12, YELLOW);
	lv_obj_add_flag(reportBox, LV_OBJ_FLAG_HIDDEN);

	lv_timer_create(refresh, 200, nullptr);
}

std::atomic<const char*> said {nullptr};
std::atomic<std::uint32_t> saidUntil {0};

/** Controller: the build at boot, then the picked auto. Left / Right / A pick while disabled; off the field hold Down too. */
void controllerTask() {
	std::snprintf(buf, sizeof buf, "19109M build %d   ", BUILD);
	controller.print(0, 0, "%s", buf);
	pros::delay(3000);
	int line = 0;
	while (true) {
		if (pros::competition::is_disabled() || (canPick() && controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN))) {
			if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT))
				selectedAuto = (selectedAuto + AUTO_COUNT - 1) % AUTO_COUNT;
			if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT))
				selectedAuto = (selectedAuto + 1) % AUTO_COUNT;
			if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) isRed = !isRed;
		}
		// one line every 60 ms (the controller can't take more)
		char text[20];
		if (line == 0) std::snprintf(text, sizeof text, "%-19s", AUTOS[selectedAuto].name);
		else if (line == 1)
			std::snprintf(text, sizeof text, "%-4s bat %3d%% B%-4d", isRed ? "RED" : "BLUE",
			              static_cast<int>(pros::battery::get_capacity()), BUILD);
		else if (pros::millis() < saidUntil) std::snprintf(text, sizeof text, "%-19s", said.load());
		else if (toggleAdvice() != mlib::ToggleMove::NOTHING) std::snprintf(text, sizeof text, "TOGGLE: %-11s", moveName(toggleAdvice()));
		else {
			// the stack that went in, bottom to top ("IN: C Y R"), or READY / NOT READY if there is none
			StackReader stack = robotStack();
			std::string parts = "IN:";
			for (int i = 0; i < stack.count(); i++) parts += std::string(" ") + pieceLetter(fromBottom(stack, i));
			std::snprintf(text, sizeof text, "%-19s", stack.count() > 0 ? parts.c_str() : good ? "READY" : "NOT READY");
		}
		controller.print(line, 0, "%s", text);
		line = (line + 1) % 3;
		pros::delay(60);
	}
}

} // namespace

void say(const char* words) {
	said = words;
	saidUntil = pros::millis() + 3000;
}

void start() {
	build();
	pros::Task ctrl(controllerTask, "controller");
}

void report(const char* fmt, ...) {
	char line[96];
	va_list args;
	va_start(args, fmt);
	std::vsnprintf(line, sizeof line, fmt, args);
	va_end(args);
	// never waits for good: the field can stop the auto while it holds this lock, which would freeze the screens
	if (!reportLock.take(50)) return;
	reportLines += line;
	reportLines += "\n";
	reportLock.give();
}

void clearReport() {
	if (!reportLock.take(50)) return;
	reportLines.clear();
	reportLock.give();
}

std::string reportText() {
	if (!reportLock.take(50)) return "";
	std::string copy = reportLines;
	reportLock.give();
	return copy;
}

void showReport(int ms) { reportUntil = pros::millis() + ms; }

bool allGood() { return good; }

} // namespace ui

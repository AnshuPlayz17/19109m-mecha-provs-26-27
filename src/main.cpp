#include "main.h"
#include "autos.hpp"
#include "blackbox.hpp"
#include "colorsort.hpp"
#include "config.hpp"
#include "robot.hpp"
#include "ui.hpp"

#include <cmath>

void initialize() {
	robotStart();
	ui::start();
	blackbox::setup();
	calibrate(); // keep the robot still for ~3 s after the program starts
}

void disabled() {}

void competition_initialize() {}

/** Runs the picked auto and shows the 30 s report after it. */
void autonomous() {
	std::uint32_t start = pros::millis();
	ui::clearReport();
	ui::report("%s  %s   build %d", AUTOS[selectedAuto].name, isRed ? "RED" : "BLUE", ui::BUILD);
	blackbox::start(AUTOS[selectedAuto].name);
	runSelectedAuto();
	lemlib::Pose p = chassis.getPose();
	ui::report("done in %.2f s", (pros::millis() - start) / 1000.0);
	ui::report("end: x %.1f  y %.1f  heading %.1f", p.x, p.y, p.theta);
	ui::report("IMUs differ %.1f deg, battery %d%%", std::abs(imu.rotationA() - imu.rotationB()),
	           static_cast<int>(pros::battery::get_capacity()));
	if (!std::isnan(cascadeInches())) ui::report("cascade %.1f in, claw %s", cascadeInches(), clawClosed() ? "closed" : "open");
	blackbox::stop(); // saves the run to the SD card
	ui::showReport(30000);
}

// joystick movement smaller than this (0-127) is ignored so the robot doesn't creep. If the robot creeps
// with nobody touching the sticks, raise it toward 10
constexpr int DEADBAND = 5;

/**
 * Driver controls (first try; tell us what you want changed):
 *   Left stick up/down: drive    Right stick left/right: turn
 *   R1 / R2: cascade up / down (holds when let go)    B: cascade all the way down
 *   Scoring: hold R2 to lower the stack onto a goal. When it lands, the claw opens and the
 *   cascade goes to the bottom by itself (let go of R2).
 *   L1: claw open / close
 *   Matchloading: claw open and down, back onto the loader. When the aligner switch is pressed and the claw
 *   sees the load, the claw closes by itself (short buzz).
 *   L2 (hold): color sort. Flips the piece the right way up, takes it in and stops by itself (short buzz). Let go and
 *   press again for the next one. The intake can't spit a piece out (running it backwards only flips the piece).
 *   Y: intake up / down (piston)
 *   Up: toggle hit (the intake runs the toggle arm)    X: arm flip piston
 *   Off the field only: B + Down together runs the picked auto (with the report).
 */
void opcontrol() {
	liveResets(false); // in case the field cut an auto off mid-run
	intake(0);
	bool wasHome = piece_home();
	while (true) {
		int throttle = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int turn = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
		if (std::abs(throttle) < DEADBAND) throttle = 0;
		if (std::abs(turn) < DEADBAND) turn = 0;
		chassis.arcade(throttle, turn);

		// practice: run the auto off the field
		if (!pros::competition::is_connected() && controller.get_digital(pros::E_CONTROLLER_DIGITAL_B) &&
		    controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
			controller.rumble(".");
			pros::delay(1000);
			autonomous();
			continue;
		}

		// cascade
		bool up = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
		bool down = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
		static bool wasManual = false;
		static bool dropping = false; // landed, scored, going to the bottom: ignore R2 until it's let go
		if (down && !dropping && clawClosed() && cascadeLanded()) {
			clawOpen(false);
			cascadeTo(0);
			dropping = true;
			controller.rumble(".");
		}
		if (dropping && !down) dropping = false;
		if (dropping) {
			// keep going down on its own
		} else if (up || down) {
			cascadeManual(up ? 127 : -100);
			wasManual = true;
		} else if (wasManual) {
			cascadeManual(0); // hold here
			wasManual = false;
		}
		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) cascadeTo(0);

		// claw
		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
			if (clawClosed()) clawOpen(false);
			else clawClose(false);
		}

		// matchloading: close by itself once the aligner touches AND the claw sensor sees the load.
		// Only for a load that came in after the claw was empty, so it never grabs back what was just let go
		static bool loadArmed = false;
		static std::uint32_t loadSince = 0;
		bool sees = clawHasPin();
		if (clawClosed()) loadArmed = false;
		else if (!sees) loadArmed = true;
		if (loadArmed && sees && alignerTouching() && (cascadeAtBottom() || cascadeInches() < cfg::AUTO_CLOSE_BELOW_IN)) {
			if (loadSince == 0) loadSince = pros::millis();
			if (pros::millis() - loadSince >= static_cast<std::uint32_t>(cfg::LOAD_SETTLE_MS)) {
				clawClose(false);
				controller.rumble(".");
				loadSince = 0;
			}
		} else {
			loadSince = 0;
		}

		// intake
		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) intakeUp(!intakeIsUp());
		sort_button(controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)); // its own task does the rest
		if (piece_home() && !wasHome) controller.rumble(".");
		wasHome = piece_home();

		// arms
		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP) && !sort_running())
			pros::Task([] { toggleHit(); }, "toggle hit"); // runs on its own so driving doesn't stop
		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) armFlip(!armFlipped());

		pros::delay(10);
	}
}

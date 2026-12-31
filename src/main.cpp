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
	if (!std::isnan(cascadeInches())) ui::report("lift %.1f in, claw %s", cascadeInches(), clawClosed() ? "closed" : "open");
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
 *   L1: claw open wide / close (narrow, the rollers pull until the claw sensor sees a piece: short buzz)
 *   Matchloading: claw open and lift down, back onto the loader. When the aligner switch is pressed the claw closes and
 *   pulls the load in by itself.
 *   L2 (hold): color sort. Flips the piece the right way up, takes it in and stops by itself (short buzz). Let go and
 *   press again for the next one. The intake can't spit a piece out (running it backwards only flips the piece).
 *   X: 4-bar up and out the back / low    Y: front wedge out / in
 *   Left: arm flip (claw tilt)    Right: intake up / down
 *   Up: set the toggle in front to our color (reads it, turns or pulls one face, reads again). Touch a stick to stop it.
 *   It knows which toggle that is from where the auto started and how it drove since.
 *   Buzzes: -- the claw dropped its piece    -. a piece got lost in the intake    ... intake jam    .- 4-bar stuck
 *   Off the field only: hold Down, then Left / Right picks the auto and A the alliance (do it on the start spot:
 *   that's how it knows where it is without running an auto). B + Down together runs the picked auto (with the report).
 */
void opcontrol() {
	if (!placeKnown()) placeAtStart(); // no auto ran: it still stands on the picked auto's start spot
	int placedFor = selectedAuto * 2 + isRed;
	liveResets(placeKnown()); // keep the position right from the walls while driving too (only if it was known)
	toggleStop(); // in case the field cut an auto off mid-run
	intake(0);
	bool wasHome = piece_home();
	while (true) {
		int throttle = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int turn = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
		if (std::abs(throttle) < DEADBAND) throttle = 0;
		if (std::abs(turn) < DEADBAND) turn = 0;
		// with the lift up: speed up and brake gently, so it doesn't tip
		static int gentle = 0;
		gentle = liftIsUp() ? mlib::ramp(gentle, throttle, cfg::LIFT_UP_DRIVE_STEP) : throttle;
		static bool toggling = false; // the toggle button drives by itself for a moment; touching a stick, the lift or L2 stops it
		if (toggling && (throttle != 0 || turn != 0 || controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2) || controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1) ||
		                 controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2) || controller.get_digital(pros::E_CONTROLLER_DIGITAL_B))) toggleStop(), toggling = false;
		if (toggling) {
			toggling = toggleStep();
			if (!toggling) {
				toggleStop();
				intake(0);
				ui::say(toggleHow());
				controller.rumble(".");
			}
		} else {
			chassis.arcade(gentle, turn);
		}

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

		// matchloading: at the loader the claw goes narrow and its rollers pull the load in, then stop when the claw sensor
		// sees it. Only once the claw was empty, so it never grabs back what was just let go
		static bool loadArmed = false;
		if (clawClosed()) loadArmed = false;
		else if (!clawHasPin()) loadArmed = true;
		if (cfg::CLAW_PIN_MM > 0 && loadArmed && alignerTouching() && (cascadeAtBottom() || cascadeInches() < cfg::AUTO_CLOSE_BELOW_IN)) clawClose(false);
		static bool wasRolling = false;
		if (wasRolling && !clawRolling() && clawClosed() && clawHasPin()) controller.rumble("."); // it has a piece
		wasRolling = clawRolling();

		// intake
		sort_button(controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)); // its own task does the rest
		if (piece_home() && !wasHome) controller.rumble(".");
		wasHome = piece_home();

		// toggle: our color, one face at a time
		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP) && !sort_running()) {
			toggleStart();
			toggling = true;
		}
		// Down held = picking the auto off the field (ui.cpp), so Left, Right and A don't move anything then
		bool picking = !pros::competition::is_connected() && controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);
		// practice: picking an auto also says "I'm standing on its start spot"
		if (!pros::competition::is_connected() && placedFor != selectedAuto * 2 + isRed) {
			placedFor = selectedAuto * 2 + isRed;
			ui::say(placeAtStart() ? "PLACE: START SPOT" : "PLACE NOT KNOWN");
			liveResets(placeKnown());
		}

		// pistons and the 4-bar
		if (!picking && controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) armFlip(!armFlipped());
		if (!picking && controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) intakeUp(!intakeIsUp());
		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) fourBar(!fourBarOver());
		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) wedgeOut(!wedgeIsOut());

		// something dropped or stuck: a different buzz for each
		switch (takeTrouble()) {
			case Trouble::CLAW_DROPPED: controller.rumble("--"); break;
			case Trouble::INTAKE_LOST: controller.rumble("-."); break;
			case Trouble::INTAKE_JAM: controller.rumble("..."); break;
			case Trouble::FOUR_BAR_STUCK: controller.rumble(".-"); break;
			default: break;
		}

		pros::delay(10);
	}
}

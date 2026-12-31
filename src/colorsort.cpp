#include "colorsort.hpp"
#include "blackbox.hpp"
#include "config.hpp"
#include "main.h"
#include "mlib/colorsort.hpp"
#include "robot.hpp"

#include <atomic>
#include <cstdio>

// ============================================================================
// Ports are in include/config.hpp (INTAKE_MOTOR, INTAKE_OPTICAL, SEAT_SWITCH), the times, speeds and
// colors at the top of include/mlib/colorsort.hpp. The motor and the optical are set up in robotStart().
// ============================================================================
constexpr int LOOP_MS = 10;
constexpr int PRINT_MS = 100;     // the printout for tuning (pros terminal)
constexpr int BUTTON_LOST_MS = 100; // no sort_button() for this long = let go (the field stopped driver control)

using mlib::ColorSort;
using mlib::End;

namespace {
pros::adi::DigitalIn seatSwitch(cfg::SEAT_SWITCH);

std::atomic<bool> held {false}, yellowFirst {true}, clearFirst {true}, home {false}, running {false}, flipping {false}, pulling {false}, jammed {false};
std::atomic<std::uint32_t> heldAt {0};

const char* name(End e) {
	switch (e) {
		case End::YELLOW: return "YELLOW";
		case End::ALLIANCE: return "ALLIANCE";
		case End::CLEAR: return "CLEAR";
		case End::DARK: return "DARK";
		default: return "nothing";
	}
}
const char* name(ColorSort::State s) {
	switch (s) {
		case ColorSort::State::WAITING: return "WAITING";
		case ColorSort::State::KICK: return "KICK";
		case ColorSort::State::PASS: return "PASS";
		case ColorSort::State::HOME: return "HOME";
		default: return "off";
	}
}

void drive(const mlib::SortMotor& m) {
	if (m.kind == mlib::SortMotor::POWER) intakeMotor.move_voltage(m.value);
	else if (m.kind == mlib::SortMotor::SPEED) intakeMotor.move_velocity(m.value);
	else intake(0); // brakes
}

/** One end of the piece that just got home, for the stack on the brain screen. */
Piece asPiece(End e, bool red) {
	return e == End::YELLOW ? Piece::YELLOW : e == End::ALLIANCE ? (red ? Piece::RED : Piece::BLUE) : e == End::NOTHING ? Piece::NONE : Piece::CUP;
}

void sortTask() {
	ColorSort sort;
	bool was = false, red = true;
	int sincePrint = 0;
	std::uint32_t wake = pros::millis();
	while (true) {
		mlib::OpticalReading r {intakeOptical.get_hue(), intakeOptical.get_saturation(), intakeOptical.get_brightness(),
		                        static_cast<int>(intakeOptical.get_proximity())};
		End end = mlib::readEnd(r, sort.n);
		if (end == End::ALLIANCE) red = r.hue < sort.n.BLUE_MIN || r.hue > sort.n.BLUE_MAX;
		bool seat = seatSwitch.get_value() == 1;

		bool now = held && pros::millis() - heldAt < static_cast<std::uint32_t>(BUTTON_LOST_MS);
		if (now && !was) {
			sort.pinFirst(yellowFirst);
			sort.cupFirst(clearFirst);
			sort.press();
			running = true;
		}
		if (now) {
			bool wasHome = sort.home();
			mlib::SortMotor m = sort.update(end, seat, intakeMotor.get_actual_velocity(), LOOP_MS);
			drive(m);
			intakePop(sort.popUp());
			jammed = sort.clearingJam();
			flipping = m.value < 0 || jammed;
			pulling = m.value > 0;
			if (sort.home() && !wasHome) {
				stackAdd(asPiece(sort.first(), red));
				if (sort.isPin()) stackAdd(asPiece(sort.second(), red));
			}
		} else if (was) { // let go: off once, then hands off the motor (the toggle and the autos use it too)
			sort.release();
			drive({});
			intakePop(false);
			running = flipping = pulling = jammed = false;
		}
		was = now;
		home = sort.home();

		// Not in a match, and not while an auto is being sent to the laptop.
		if ((sincePrint += LOOP_MS) >= PRINT_MS) {
			sincePrint = 0;
			if (!pros::competition::is_connected() && !blackbox::sending())
				std::printf("sort: h %.0f  s %.2f  b %.2f  p %d  (%s)  seat %d  -> %s  [%s%s, %d kicks]\n", r.hue, r.saturation,
				            r.brightness, r.proximity, intakeHasStack() ? "piece" : "empty", seat, name(end),
				            name(sort.state()), sort.clearingJam() ? " jam" : "", sort.kicks());
		}
		pros::Task::delay_until(&wake, LOOP_MS);
	}
}
} // namespace

void sort_start() {
	static pros::Task task(sortTask, "color sort");
}
void sort_button(bool isHeld) {
	heldAt = pros::millis();
	held = isHeld;
}
void sort_pin_first(bool yellow) { yellowFirst = yellow; }
void sort_cup_first(bool clear) { clearFirst = clear; }
bool piece_home() { return home; }
bool sort_running() { return running; }
bool sort_flipping() { return flipping; }
bool sort_pulling() { return pulling; }
bool sort_jammed() { return jammed; }
bool piece_seated() { return seatSwitch.get_value() == 1; }

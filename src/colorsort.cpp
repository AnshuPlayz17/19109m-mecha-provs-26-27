#include "colorsort.hpp"
#include "autos.hpp"
#include "blackbox.hpp"
#include "config.hpp"
#include "main.h"
#include "mlib/colorsort.hpp"
#include "robot.hpp"

#include <atomic>
#include <cstdio>

constexpr int LOOP_MS = 10;
constexpr int PRINT_MS = 100;       // the readings, for calibrating the optical (pros terminal), while the sort is off
constexpr int BUTTON_LOST_MS = 100; // no sort_button() for this long = let go (the field stopped driver control)
constexpr int AGAIN_MS = 1500;      // "too many pieces", but pressed again within this: the driver knows better

using mlib::ColorSort;
using mlib::End;

namespace {
pros::adi::DigitalIn seatSwitch(cfg::SEAT_SWITCH);

std::atomic<bool> held {false}, pinYellow {true}, running {false}, stuck {false};
std::atomic<std::uint32_t> heldAt {0};
std::atomic<ColorSort::Note> news {ColorSort::Note::NONE};

const char* name(End e) {
	const char* names[] = {"nothing", "unclear", "YELLOW", "RED", "BLUE", "CLEAR", "SOLID"};
	return names[static_cast<int>(e)];
}
const char* name(ColorSort::State s) {
	const char* names[] = {"IDLE", "FEED", "READ", "FLIP", "TAKE_IN", "HOLD", "STUCK"};
	return names[static_cast<int>(s)];
}

Piece asPiece(End e) {
	switch (e) {
		case End::YELLOW: return Piece::YELLOW;
		case End::RED: return Piece::RED;
		case End::BLUE: return Piece::BLUE;
		case End::CLEAR:
		case End::SOLID: return Piece::CUP;
		default: return Piece::NONE;
	}
}

void sortTask() {
	ColorSort sort;
	sort.n = cfg::SORT;
	bool was = false, wasRunning = false;
	int sincePrint = 0;
	std::uint32_t tooManyAt = 0;
	std::uint32_t wake = pros::millis();
	while (true) {
		mlib::OpticalReading r {intakeOptical.get_hue(), intakeOptical.get_saturation(), intakeOptical.get_brightness(),
		                        static_cast<int>(intakeOptical.get_proximity())};
		mlib::SortInput in;
		in.end = mlib::readEnd(r, sort.n);
		in.seat = piece_seated();
		in.claw = clawHasPin();
		in.clawWorks = cfg::CLAW_PIN_MM > 0;
		in.rpm = intakeMotor.get_actual_velocity();
		in.degrees = intakeMotor.get_position();
		in.mA = intakeMotor.get_current_draw();
		const ColorSort::State before = sort.state();

		bool now = held && !intakeIsBlocked() && pros::millis() - heldAt < static_cast<std::uint32_t>(BUTTON_LOST_MS);
		if (now && !was) {
			sort.pinFirst(!cfg::SORT_PINS ? End::NOTHING : pinYellow ? End::YELLOW : isRed ? End::RED : End::BLUE);
			sort.cupFirst(!cfg::SORT_CUPS ? End::NOTHING : cfg::SORT_CUP_SOLID_TOP ? End::SOLID : End::CLEAR);
			if (tooManyAt != 0 && pros::millis() - tooManyAt < static_cast<std::uint32_t>(AGAIN_MS)) stackForget();
			bool pin = false, cup = false; // at most 1 of each on the robot (rule SG6)
			StackReader stack = robotStack();
			for (int i = 0; i < stack.count(); i++) (stack.part(i) == Piece::CUP ? cup : pin) = true;
			sort.press(pin, cup);
		} else if (!now && was) {
			sort.release();
		}
		was = now;

		int mv = sort.update(in, LOOP_MS);
		if (sort.running()) intakeVoltage(mv);
		else if (wasRunning) intake(0); // off once, then hands off the motor (the toggles and the autos use it too)
		running = wasRunning = sort.running();
		stuck = sort.state() == ColorSort::State::STUCK;
		intakePop(sort.raise());

		ColorSort::Note note = sort.takeNote();
		if (note == ColorSort::Note::HOME) {
			stackAdd(asPiece(sort.first()));
			if (sort.isPin()) stackAdd(asPiece(sort.second()));
		}
		if (note == ColorSort::Note::DROPPED) stackForget();
		if (note == ColorSort::Note::TOO_MANY) tooManyAt = pros::millis();
		if (note != ColorSort::Note::NONE) news = note;

		// the log: every change of state, and the readings while it's off. Not in a match, and not while an auto is being sent
		sincePrint += LOOP_MS;
		bool changed = sort.state() != before;
		if (changed || (!sort.running() && sincePrint >= PRINT_MS)) {
			sincePrint = 0;
			if (!pros::competition::is_connected() && !blackbox::sending())
				std::printf("sort %lu ms: %s%s%s  h %.0f  s %.2f  b %.2f  p %d = %s  D %d  claw %d  %.0f rpm  %d mA  %.0f C  flips %d\n",
				            static_cast<unsigned long>(pros::millis()), changed ? name(before) : "", changed ? " -> " : "", name(sort.state()),
				            r.hue, r.saturation, r.brightness, r.proximity, name(in.end), in.seat, in.claw, in.rpm, in.mA,
				            intakeMotor.get_temperature(), sort.flips());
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
void sort_pin_yellow(bool yellow) { pinYellow = yellow; }
bool sort_pin_yellow() { return pinYellow; }
bool sort_running() { return running; }
bool sorter_empty() { return !running && !stuck && !intakeHasStack() && !piece_seated(); }
bool piece_seated() { return seatSwitch.get_value() == 1; }

bool sort_news(const char*& words, const char*& buzz) {
	switch (news.exchange(ColorSort::Note::NONE)) {
		case ColorSort::Note::HOME: words = "PIECE IN", buzz = "."; return true;
		case ColorSort::Note::AS_IT_IS: words = "PIN: WRONG COLORS", buzz = ".."; return true;
		case ColorSort::Note::STUCK: words = "STUCK: BACK UP 9 IN", buzz = "..."; return true;
		case ColorSort::Note::TOO_MANY: words = "MAX 1 PIN + 1 CUP", buzz = "---"; return true;
		case ColorSort::Note::DROPPED: words = "PIECE DROPPED", buzz = "-."; return true;
		default: return false;
	}
}

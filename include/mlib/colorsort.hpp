#pragma once

#include <algorithm>
// The color sort: flips a pin or cup until the end we want goes in first, then stops it when it's home.
// No PROS in here: one reading in, what the motor should do out. The robot side is src/colorsort.cpp.
//
// How the intake behaves: FORWARD everything pulls in. REVERSE only the kicker and the exit roller turn back (a swing
// gear keeps the front roller and the conveyor pulling in), so the piece stands up and flips end for end. It can never
// spit a piece out. The end that goes in first ends up on TOP.
//
// TUNING ORDER (nothing here has run on a real robot: every number is a starting value)
//   1. Robot up on blocks, hands clear.
//   2. Hold each pin half and cup half in the lane and read the printout (pros terminal). Set the hues, saturation,
//      brightness and proximity.
//   3. Pins the right way round: tune CREEP_RPM until the pin stops in the right spot.
//   4. Pins the wrong way round: tune the PIN_KICK times.
//   5. Cups: tune the CUP_KICK times, then CUP_HOME_MS.

namespace mlib {

struct SortNumbers {
		// ---- reading the optical, checked in this order ----
		int MIN_PROXIMITY = 80;                      // under this = nothing there
		float COLOR_SATURATION = 0.3f;               // this or more = a color (pin), less = a cup
		float YELLOW_MIN = 35, YELLOW_MAX = 90;      // hues
		float RED_MAX = 28, RED_MIN = 330;           // red: under / over
		float BLUE_MIN = 180, BLUE_MAX = 260;
		float CLEAR_BRIGHTNESS = 0.25f;              // a GUESS: a cup half this bright or more = the clear one
		// ---- times (ms) ----
		int SEEN_MS = 20;                            // an end counts after this long in a row
		int GONE_MS = 30;                            // nothing for this long = it has gone past
		int PIN_KICK_MIN_MS = 240, PIN_KICK_CLEAR_MS = 90, PIN_KICK_MAX_MS = 400;
		int CUP_KICK_MIN_MS = 80, CUP_KICK_CLEAR_MS = 200, CUP_KICK_MAX_MS = 900;
		int CUP_POP_MS = 250;                        // the intake pops up this long when a cup gets flipped
		int MAX_KICKS = 8;                           // on one piece, then it goes in as it is
		int CREEP_MAX_MS = 1500;                     // creeping without the seat switch: stop anyway
		int CUP_HOME_MS = 700;                       // a cup keeps going this long after it has gone past
		// ---- motor ----
		int FULL_MV = 12000;
		int CREEP_RPM = 180;
		// ---- jam ----
		int JAM_RPM = 60, JAM_MS = 200;              // slower than this for this long = jammed
		int JAM_IGNORE_MS = 250;                     // after the motor starts or turns round
		int JAM_BACK_MS = 150;                       // the other way for this long
};

/** What the optical sees. ALLIANCE = the red or blue half of a pin; CLEAR and DARK = the halves of a cup. */
enum class End { NOTHING, YELLOW, ALLIANCE, CLEAR, DARK };

struct OpticalReading {
		double hue = 0, saturation = 0, brightness = 0;
		int proximity = 0;
};

/** The table, from top to bottom: the first row that fits. */
inline End readEnd(const OpticalReading& r, const SortNumbers& n = {}) {
	if (!(r.proximity >= n.MIN_PROXIMITY && r.proximity <= 255)) return End::NOTHING; // PROS errors are huge numbers
	if (!(r.hue >= 0 && r.hue <= 360 && r.saturation >= 0 && r.saturation <= 1)) return End::NOTHING;
	if (r.saturation >= n.COLOR_SATURATION) {
		if (r.hue >= n.YELLOW_MIN && r.hue <= n.YELLOW_MAX) return End::YELLOW;
		if (r.hue < n.RED_MAX || r.hue > n.RED_MIN || (r.hue >= n.BLUE_MIN && r.hue <= n.BLUE_MAX)) return End::ALLIANCE;
		return End::NOTHING;
	}
	return r.brightness >= n.CLEAR_BRIGHTNESS ? End::CLEAR : End::DARK;
}

/** What the motor should do. */
struct SortMotor {
		enum Kind { OFF, POWER, SPEED } kind = OFF; // OFF = brake, POWER = mV, SPEED = rpm (velocity control)
		int value = 0;                               // + = in
		bool operator==(const SortMotor&) const = default;
};

class ColorSort {
	public:
		enum class State { OFF, WAITING, KICK, PASS, HOME };
		SortNumbers n;

		/** Which end goes in first (it ends up on top). Counts from the next press. */
		void pinFirst(bool yellow) { yellowFirst = yellow; }
		void cupFirst(bool clear) { clearFirst = clear; }

		/** The button went down: start fresh, forget the last piece. */
		void press() {
			wantPin = yellowFirst ? End::YELLOW : End::ALLIANCE;
			wantCup = clearFirst ? End::CLEAR : End::DARK;
			firstEnd = secondEnd = seen = End::NOTHING;
			kickCount = seenMs = turning = backMs = popMs = 0;
			go(State::WAITING);
		}
		/** The button was let go: motor off. A piece that is home stays home. */
		void release() {
			if (now != State::HOME) now = State::OFF;
			popMs = 0;
		}

		/** One reading, every `ms`. `seat`: the seat switch is pressed. `rpm`: the motor's real speed (+ = in). */
		SortMotor update(End end, bool seat, double rpm, int ms) {
			if (now == State::OFF || now == State::HOME) return {};
			popMs = std::max(0, popMs - ms);
			if (backMs > 0) { // clearing a jam: the state waits
				backMs -= ms;
				if (backMs > 0) return power(-jamWay);
				seenMs = 0; // look again
			} else if (jammed(rpm, ms)) {
				backMs = n.JAM_BACK_MS;
				jamWay = turning;
				return power(-jamWay);
			}
			seenMs = end == seen ? seenMs + ms : ms;
			seen = end;
			timer += ms;

			if (now == State::WAITING && seen != End::NOTHING && seenMs >= n.SEEN_MS) {
				pin = seen == End::YELLOW || seen == End::ALLIANCE;
				if (seen == (pin ? wantPin : wantCup) || kickCount >= n.MAX_KICKS) {
					firstEnd = seen;
					go(State::PASS);
				} else {
					kickCount++;
					if (!pin) popMs = n.CUP_POP_MS;
					go(State::KICK);
				}
			} else if (now == State::KICK) {
				bool gone = seen == End::NOTHING && seenMs >= (pin ? n.PIN_KICK_CLEAR_MS : n.CUP_KICK_CLEAR_MS);
				if ((timer >= (pin ? n.PIN_KICK_MIN_MS : n.CUP_KICK_MIN_MS) && gone) || timer >= (pin ? n.PIN_KICK_MAX_MS : n.CUP_KICK_MAX_MS)) {
					go(State::WAITING);
					seen = End::NOTHING, seenMs = 0; // whichever end comes next
				}
			} else if (now == State::PASS && pin) {
				bool second = (seen == End::YELLOW || seen == End::ALLIANCE) && seen != firstEnd && seenMs >= n.SEEN_MS;
				if (second) secondEnd = seen;
				if (seat || (creeping && timer >= n.CREEP_MAX_MS)) go(State::HOME);
				else if (!creeping && (second || (seen == End::NOTHING && seenMs >= n.GONE_MS))) creeping = true, timer = 0;
			} else if (now == State::PASS) {
				if (!cupPast && seen == End::NOTHING && seenMs >= n.GONE_MS) cupPast = true, timer = 0;
				else if (cupPast && timer >= n.CUP_HOME_MS) go(State::HOME);
			}

			switch (now) {
				case State::WAITING: return power(1);
				case State::KICK: return power(-1);
				case State::PASS: return creeping ? SortMotor {SortMotor::SPEED, n.CREEP_RPM} : power(1);
				default: return {};
			}
		}

		State state() const { return now; }
		bool home() const { return now == State::HOME; }
		int kicks() const { return kickCount; }
		bool isPin() const { return pin; }
		/** The intake should be popped up right now (a cup is being flipped). */
		bool popUp() const { return popMs > 0; }
		bool clearingJam() const { return backMs > 0; }
		/** The ends of the piece that is going in (first = top). second() is NOTHING if it was never seen. */
		End first() const { return firstEnd; }
		End second() const { return secondEnd; }

	private:
		void go(State next) {
			now = next;
			timer = 0;
			creeping = cupPast = false;
		}
		SortMotor power(int way) {
			if (way != turning) turning = way, turnMs = slowMs = 0;
			return {SortMotor::POWER, way * n.FULL_MV};
		}
		/** Told to turn but it doesn't. Never while a pin passes: creeping is slow on purpose. */
		bool jammed(double rpm, int ms) {
			if (turning == 0 || (now == State::PASS && pin)) return false;
			turnMs += ms;
			if (turnMs <= n.JAM_IGNORE_MS || rpm * turning >= n.JAM_RPM) slowMs = 0;
			else slowMs += ms;
			return slowMs >= n.JAM_MS;
		}

		State now = State::OFF;
		bool yellowFirst = true, clearFirst = true;
		End wantPin = End::YELLOW, wantCup = End::CLEAR;
		End seen = End::NOTHING, firstEnd = End::NOTHING, secondEnd = End::NOTHING;
		int seenMs = 0, timer = 0, kickCount = 0;
		bool pin = true, creeping = false, cupPast = false;
		int turning = 0, turnMs = 0, slowMs = 0; // which way the motor is told to turn, for how long
		int backMs = 0, popMs = 0, jamWay = 0;
};

} // namespace mlib

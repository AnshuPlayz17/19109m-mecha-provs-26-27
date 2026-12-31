#pragma once

#include <algorithm>
#include <cmath>

// The color sort: one motor takes a piece in (+) or flips it end over end (-) while the front roller and conveyor keep
// pulling in. Backward can NOT spit a piece out. No PROS in here: readings in, motor power out.
// The robot uses the numbers in include/config.hpp (SORT); the ones here are only the same starting values for the tests.
namespace mlib {

struct SortNumbers {
		// ---- reading the optical ----
		int MIN_PROXIMITY = 80;            // under this = nothing there
		float COLOR_SATURATION = 0.3f;     // this or more = a color (pin), less = a cup
		float YELLOW_MIN = 35, YELLOW_MAX = 90; // hues
		float RED_MAX = 28, RED_MIN = 330;      // red: under / over
		float BLUE_MIN = 180, BLUE_MAX = 260;
		float CLEAR_BRIGHTNESS = 0.25f;    // a cup half this bright or more = the clear one
		// ---- motor, mV ----
		int FEED_MV = 10200;               // 85%
		int SLOW_MV = 4800;                // no clear color yet
		int FLIP_MV = 11900;               // 99%
		int TAKE_IN_MV = 11900;
		int ZERO_RPM = 40, ZERO_MAX_MS = 150; // before it turns round: wait until it's slower than this
		// ---- times, ms ----
		int READ_MS = 50;                  // the same answer 5 times in a row
		int GONE_MS = 40;                  // nothing for this long = gone
		int IGNORE_MS = 250;               // going in: its other end doesn't count until nothing was seen for this long
		int UNCLEAR_MS = 300;              // no clear color for this long: feed slowly
		int PIN_FLIP_MIN_MS = 110, PIN_FLIP_MAX_MS = 560; // running back for a flip: a color only counts after the shorter time
		int CUP_FLIP_MIN_MS = 290, CUP_FLIP_MAX_MS = 930;
		int CUP_RAISE_MS = 250;            // the last try for a cup: intake raised for this long
		int TAKE_IN_MAX_MS = 2000;         // not in by then = stuck
		int LOST_MS = 1000;                // nobody sees it for this long = dropped
		int MAX_FLIPS = 3;
		// ---- after it has passed the optical, the motor turns this much more ----
		double PIN_DEG = 300, CUP_DEG = 700;
		// ---- stuck: high current and hardly turning ----
		int JAM_MA = 2200, JAM_RPM = 40, JAM_MS = 250;
		int JAM_IGNORE_MS = 250;           // after the motor starts or turns round
};

/** What the optical sees. SOLID and CLEAR = the halves of a cup. UNCLEAR = a piece, but no clear color. */
enum class End { NOTHING, UNCLEAR, YELLOW, RED, BLUE, CLEAR, SOLID };

struct OpticalReading {
		double hue = 0, saturation = 0, brightness = 0;
		int proximity = 0;
};

inline End readEnd(const OpticalReading& r, const SortNumbers& n = {}) {
	if (!(r.proximity >= n.MIN_PROXIMITY && r.proximity <= 255)) return End::NOTHING; // PROS errors are huge numbers
	if (!(r.hue >= 0 && r.hue <= 360 && r.saturation >= 0 && r.saturation <= 1)) return End::NOTHING;
	if (r.saturation >= n.COLOR_SATURATION) {
		if (r.hue >= n.YELLOW_MIN && r.hue <= n.YELLOW_MAX) return End::YELLOW;
		if (r.hue < n.RED_MAX || r.hue > n.RED_MIN) return End::RED;
		if (r.hue >= n.BLUE_MIN && r.hue <= n.BLUE_MAX) return End::BLUE;
		return End::UNCLEAR;
	}
	return r.brightness >= n.CLEAR_BRIGHTNESS ? End::CLEAR : End::SOLID;
}

/** Everything the sort looks at, every loop. */
struct SortInput {
		End end = End::NOTHING;
		bool seat = false;       // a sensor for a pin that is all the way in (the robot has none now)
		bool claw = false;       // the claw distance sensor sees a piece
		bool clawWorks = false;  // ... and that sensor is measured
		double rpm = 0, degrees = 0; // the motor's own
		int mA = 0;
};

class ColorSort {
	public:
		enum class State { IDLE, FEED, READ, FLIP, TAKE_IN, HOLD, STUCK };
		/** Something to tell the driver, once. */
		enum class Note { NONE, HOME, AS_IT_IS, STUCK, TOO_MANY, DROPPED };
		SortNumbers n;

		/** The end that goes in first, so it ends up on top. NOTHING = don't sort those. Counts from the next press. */
		void pinFirst(End e) { pinWant = e; }
		void cupFirst(End e) { cupWant = e; }

		/** The button went down. `hasPin`, `hasCup`: already on the robot (at most 1 of each, rule SG6). After STUCK it goes on
		 * where it was, so the piece can't go in the wrong way round. */
		void press(bool hasPin = false, bool hasCup = false) {
			pinOn = hasPin, cupOn = hasCup;
			if (now != State::STUCK) forget(), wantPin = pinWant, wantCup = cupWant;
			held = true;
			raiseMs = 0;
			go(State::FEED);
			if (hasPin && hasCup) note = Note::TOO_MANY, go(State::IDLE);
		}
		/** The button was let go: motor off, whatever it was doing. STUCK stays, so the next press goes on with that piece. */
		void release() {
			held = false;
			raiseMs = 0;
			if (now != State::HOLD && now != State::STUCK) go(State::IDLE);
		}

		/** One loop. Returns the motor power in mV: + = take in, - = flip, 0 = brake. */
		int update(const SortInput& in, int ms) {
			raiseMs = std::max(0, raiseMs - ms);
			seenMs = in.end == seen ? seenMs + ms : ms;
			goneMs = in.end == End::NOTHING ? goneMs + ms : 0;
			seen = in.end;
			timer += ms;
			int mv = step(in);
			int way = mv > 0 ? 1 : mv < 0 ? -1 : 0;
			if (way == 0) {
				if (std::abs(in.rpm) <= n.ZERO_RPM) lastWay = 0;
				runMs = jamMs = zeroMs = 0;
				return 0;
			}
			if (lastWay != 0 && way != lastWay) { // through zero first, or the swinging gear skips
				zeroMs += ms;
				if (zeroMs <= ms || (std::abs(in.rpm) > n.ZERO_RPM && zeroMs < n.ZERO_MAX_MS)) return 0;
				timer = 0; // the state's time counts from when the motor really runs
				runMs = jamMs = 0;
			}
			zeroMs = 0;
			lastWay = way;
			runMs += ms;
			jamMs = runMs > n.JAM_IGNORE_MS && std::abs(in.rpm) < n.JAM_RPM && in.mA >= n.JAM_MA ? jamMs + ms : 0;
			if (jamMs >= n.JAM_MS) return stuck(Note::STUCK);
			return mv;
		}

		State state() const { return now; }
		bool home() const { return now == State::HOLD; }
		/** It uses the motor. */
		bool running() const { return now == State::FEED || now == State::READ || now == State::FLIP || now == State::TAKE_IN; }
		/** The intake should be raised right now: the last try for a cup, or stuck until the next press. */
		bool raise() const { return now == State::STUCK || raiseMs > 0; }
		int flips() const { return flipCount; }
		bool isPin() const { return pin; }
		/** The ends of the piece (first = top). second() is NOTHING if it was never seen. */
		End first() const { return firstEnd; }
		End second() const { return secondEnd; }
		Note takeNote() {
			Note was = note;
			note = Note::NONE;
			return was;
		}

	private:
		State now = State::IDLE;
		Note note = Note::NONE;
		End pinWant = End::YELLOW, cupWant = End::SOLID, wantPin = End::YELLOW, wantCup = End::SOLID;
		End seen = End::NOTHING, firstEnd = End::NOTHING, secondEnd = End::NOTHING, wrongEnd = End::NOTHING;
		bool held = false, pin = false, had = false, asItIs = false, passed = false, arrived = false, clawBefore = false, pinOn = false, cupOn = false;
		int timer = 0, seenMs = 0, goneMs = 0, flipCount = 0, raiseMs = 0, lastWay = 0, zeroMs = 0, runMs = 0, jamMs = 0, gapMs = 0;
		double passedAt = 0;

		static bool isColor(End e) { return e == End::YELLOW || e == End::RED || e == End::BLUE; }
		static bool isCup(End e) { return e == End::CLEAR || e == End::SOLID; }
		void go(State s) { now = s, timer = seenMs = goneMs = 0; }
		void forget() {
			flipCount = 0;
			had = asItIs = false;
			firstEnd = secondEnd = wrongEnd = End::NOTHING;
		}
		int stuck(Note why) {
			note = why;
			go(State::STUCK);
			return 0;
		}
		int takeIn(End e, const SortInput& in) {
			firstEnd = e, secondEnd = End::NOTHING;
			passed = arrived = false;
			gapMs = 0;
			clawBefore = in.claw;
			go(State::TAKE_IN);
			return n.TAKE_IN_MV;
		}
		int step(const SortInput& in) {
			switch (now) {
				case State::FEED:
					if (flipCount > 0 && in.rpm < n.ZERO_RPM) return n.FEED_MV; // after a flip: first really push it forward again
					if (seen != End::NOTHING) {
						go(State::READ);
						seenMs = 10;
					} else if (had && goneMs >= n.LOST_MS) {
						note = Note::DROPPED;
						forget();
					}
					return n.FEED_MV;
				case State::READ:
					if (goneMs >= n.GONE_MS) go(State::FEED);
					else if (seen != End::NOTHING && seen != End::UNCLEAR && seenMs >= n.READ_MS) return decide(in);
					return timer >= n.UNCLEAR_MS ? n.SLOW_MV : n.FEED_MV;
				case State::FLIP: {
					// ends when the right end shows, never because the optical goes blank: it does that in the middle of the flip
					if (in.rpm > -n.ZERO_RPM) seenMs = 0; // not flipping yet: that is still the piece rolling on
					if (timer < (pin ? n.PIN_FLIP_MIN_MS : n.CUP_FLIP_MIN_MS)) seenMs = 0; // it can't be round yet
					bool sure = seenMs >= n.READ_MS && (pin ? isColor(seen) : isCup(seen));
					if (sure && seen == (pin ? wantPin : wantCup)) return takeIn(seen, in);
					if (sure && pin && seen != wrongEnd) { // both ends seen and neither is the one we want
						asItIs = true;
						note = Note::AS_IT_IS;
						return takeIn(seen, in);
					}
					if (timer < (pin ? n.PIN_FLIP_MAX_MS : n.CUP_FLIP_MAX_MS)) return -n.FLIP_MV;
					if (flipCount >= n.MAX_FLIPS) {
						if (!pin) return stuck(Note::STUCK);
						asItIs = true; // it goes in whichever way it comes next
						note = Note::AS_IT_IS;
					}
					go(State::FEED); // forward until the optical sees it again, then another try
					return n.FEED_MV;
				}
				case State::TAKE_IN: {
					bool there = (pin && in.seat) || (in.claw && !clawBefore);
					if (pin && isColor(seen) && seen != firstEnd && seenMs >= 20) secondEnd = seen;
					if (!there && !passed && goneMs >= n.GONE_MS) passed = true, passedAt = in.degrees;
					if (goneMs > 0) gapMs = goneMs;
					else if (passed && gapMs < n.IGNORE_MS) passed = false; // still the same piece going past
					if (!there && passed && seen != End::NOTHING && seen != End::UNCLEAR && seenMs >= n.READ_MS) { // bounced back
						go(State::READ);
						seenMs = n.READ_MS;
						return n.FEED_MV;
					}
					if (there || (passed && std::abs(in.degrees - passedAt) >= (pin ? n.PIN_DEG : n.CUP_DEG))) {
						arrived = there;
						note = Note::HOME;
						go(State::HOLD);
						return 0;
					}
					return timer >= n.TAKE_IN_MAX_MS ? stuck(Note::STUCK) : n.TAKE_IN_MV;
				}
				case State::HOLD:
					arrived |= (pin && in.seat) || (in.claw && !clawBefore);
					if (!arrived && in.clawWorks && timer >= n.LOST_MS) {
						note = Note::DROPPED;
						forget();
						go(held ? State::FEED : State::IDLE);
					}
					return 0;
				default: return 0;
			}
		}
		/** The same clear reading 5 times: which way round is it? */
		int decide(const SortInput& in) {
			pin = isColor(seen);
			had = true;
			if (pin ? pinOn : cupOn) return stuck(Note::TOO_MANY);
			End want = pin ? wantPin : wantCup;
			if (asItIs || want == End::NOTHING || seen == want) return takeIn(seen, in);
			if (flipCount >= n.MAX_FLIPS) {
				if (!pin) return stuck(Note::STUCK);
				note = Note::AS_IT_IS;
				return takeIn(seen, in);
			}
			wrongEnd = seen;
			flipCount++;
			if (!pin && flipCount == n.MAX_FLIPS) raiseMs = n.CUP_RAISE_MS; // uses air, so only the last try
			go(State::FLIP);
			return -n.FLIP_MV;
		}
};

} // namespace mlib

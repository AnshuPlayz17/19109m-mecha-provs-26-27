#pragma once

// Works out what a stack looks like from the colors the intake optical sees go past.
namespace mlib {

enum class Piece { NONE, RED, BLUE, YELLOW, CUP };

class StackReader {
	public:
		static constexpr int MAX = 6;       // most parts it remembers (a pin has two color halves = 2 parts)
		static constexpr int HOLD_MS = 30;  // a color has to be seen this long to count (skips the blur between colors)
		static constexpr int GAP_MS = 60;   // this long without a piece = the next one is a new piece
		static constexpr int CLEAR_MS = 200; // robot empty this long while spitting out = forget the stack

		/** One reading. `intakePower`: + = in. `holding`: the intake or the claw has a piece (distance sensors).
		 * `dropped`: the claw just opened with nothing left in the intake. */
		void update(Piece seen, int intakePower, bool holding, bool dropped, int ms) {
			if (dropped && seen == Piece::NONE) clear();
			emptyMs = (seen == Piece::NONE && !holding && intakePower < 0) ? emptyMs + ms : 0;
			if (emptyMs >= CLEAR_MS) clear();
			if (intakePower <= 0) { // only reads pieces coming in
				candidate = Piece::NONE;
				candidateMs = 0;
				return;
			}
			if (seen != candidate) {
				candidate = seen;
				candidateMs = 0;
			}
			candidateMs += ms;
			if (seen == Piece::NONE) {
				if (candidateMs >= GAP_MS) last = Piece::NONE;
			} else if (candidateMs >= HOLD_MS && seen != last) {
				add(seen);
				last = seen;
			}
		}
		/** Adds a part that something else worked out (the color sort). */
		void add(Piece part) {
			if (part == Piece::NONE) return;
			if (n == MAX) { // full: forget the oldest
				for (int i = 1; i < MAX; i++) parts[i - 1] = parts[i];
				n--;
			}
			parts[n++] = part;
		}
		void clear() {
			n = 0;
			last = Piece::NONE;
		}
		int count() const { return n; }
		/** Part i, in the order they went in (0 = first in). */
		Piece part(int i) const { return i >= 0 && i < n ? parts[i] : Piece::NONE; }

	private:
		Piece parts[MAX] = {};
		int n = 0;
		Piece candidate = Piece::NONE, last = Piece::NONE;
		int candidateMs = 0, emptyMs = 0;
};

} // namespace mlib

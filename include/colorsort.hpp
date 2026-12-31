#pragma once

// The color sort on the robot. The logic is include/mlib/colorsort.hpp (all the numbers and the tuning order are there too).

/** Starts the color sort's own task. Once, in robotStart(). */
void sort_start();
/** Call this every loop of opcontrol() with whether the button is held. If the calls stop (auto, disabled), it lets go. */
void sort_button(bool held);
/** Which half of a pin goes in first, so it ends up on top (true = yellow). Counts from the next press. */
void sort_pin_first(bool yellow);
/** Which half of a cup goes in first (true = clear). Counts from the next press. */
void sort_cup_first(bool clear);
/** Whether the last piece is all the way in. Stays true until the next press. */
bool piece_home();
/** Whether the color sort is using the intake motor right now. */
bool sort_running();
/** It is flipping a piece / pulling one in right now (for noticing a lost piece). */
bool sort_flipping();
bool sort_pulling();
/** It found a jam and is clearing it. */
bool sort_jammed();
/** Switch D: a lone pin is all the way in (a cup folds it flat too). */
bool piece_seated();

#pragma once

// The color sort on the robot. The logic is include/mlib/colorsort.hpp, all the numbers are in include/config.hpp.

/** Starts the color sort's own task. Once, in robotStart(). */
void sort_start();
/** Call this every loop of opcontrol() with whether the button is held. Letting go cancels it. If the calls stop (auto,
 * disabled), that counts as letting go. */
void sort_button(bool held);
/** Which half of a pin goes in first, so it ends up on top: yellow (we own that toggle) or our alliance color (we don't).
 * Counts from the next press. */
void sort_pin_yellow(bool yellow);
bool sort_pin_yellow();
/** Something the driver should know, once: words for the controller and a buzz. False if there's nothing new. */
bool sort_news(const char*& words, const char*& buzz);
/** Whether the color sort is using the intake motor right now. */
bool sort_running();
/** Whether there's no piece in the sorter (then turning a toggle can't move one). */
bool sorter_empty();
/** Switch D: a lone pin is all the way in (a cup folds it flat too). */
bool piece_seated();

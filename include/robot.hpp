#pragma once

#include "api.h"
#include "lemlib/api.hpp"
#include "mlib/mlib.hpp"

using mlib::Piece;
using mlib::StackReader;

#include <atomic>

// Devices and mechanisms of the rebuild, used by driver control and the autos.

/** Two IMUs that act like one: LemLib reads the average of both. If one stops working,
 * it uses the other one alone. */
class DualImu : public pros::Imu {
	public:
		DualImu(std::uint8_t portA, std::uint8_t portB);
		std::int32_t reset(bool blocking = false) const override;
		bool is_calibrating() const override;
		double get_rotation() const override;
		double get_heading() const override;
		std::int32_t set_rotation(double target) const override;
		std::int32_t set_heading(double target) const override;
		std::int32_t tare_rotation() const override;
		std::int32_t tare_heading() const override;
		/** Each IMU's own reading (infinity if it isn't working), for the check screen. */
		double rotationA() const;
		double rotationB() const;
		bool okA() const;
		bool okB() const;
	private:
		pros::Imu b;
};

extern pros::MotorGroup leftDrive, rightDrive;
extern pros::MotorGroup cascadeMotors; // the lift
extern pros::Motor intakeMotor, clawMotor, fourBarMotor;
extern DualImu imu;
extern pros::Rotation verticalEnc, horizontalEnc, cascadeRot;
extern pros::Distance distLeft, distRight, clawDist;
extern pros::Optical optical1, optical2, intakeOptical;
extern lemlib::Chassis chassis;
extern pros::Controller controller;

/** Starts the background tasks (cascade). Call once from initialize(). */
void robotStart();

/** Calibrates both IMUs and the odometry (robot must sit still ~3 s). */
void calibrate();

// ---- cascade ----
/** Claw rise in inches above all the way down (0 = down). NAN if not set up yet. */
double cascadeInches();
/** Bottom of the claw above the floor, inches. */
double clawHeight();
/** Starts moving the cascade so the claw rise is `inches`; returns right away. */
void cascadeTo(double inches);
/** Starts moving so the bottom of the claw is `inches` above the floor. */
void clawHeightTo(double inches);
/** Waits until the cascade gets there (or timeout ms). Returns true if it got there. */
bool cascadeWait(int timeout = 2000);
/** Driver control: drives the cascade at this power (-127..127) and stops any move to a height. */
void cascadeManual(int power);
/** True once, while lowering, the string has gone slack for LANDED_MS (current dropped, or the
 * slack switch opened): the stack has landed on the goal. Cleared when it stops lowering. */
bool cascadeLanded();
/** Whether the bottom limit switch is pressed (cascade all the way down). */
bool cascadeAtBottom();
/** The cascade motors' average current, mA (check screen, and how landing is felt). */
int cascadeCurrent();
/** Autos: lower until the stack lands on the goal, open the claw, then send the cascade to the
 * bottom (returns right away after opening). Gives up after `timeout` ms. Returns true if it landed. */
bool scoreByFeel(int timeout = 2000);

/** Change the drive / turn settings (kP, kD) while running, for the T3 tuning. Only while nothing is moving. */
void setDriveGains(float kP, float kD);
void setTurnGains(float kP, float kD);

/** Fast version for the 15 s autos: lower until it lands (or `dropMs`), open the claw, and return after
 * `releaseMs` with the cascade on its way down. Always lets go. Returns true if it felt the landing. */
bool scoreFast(int dropMs, int releaseMs);

/** Whether the lift is up far enough that the robot should drive gently. */
bool liftIsUp();

// ---- intake ----
/** Spins the intake (-127..127, + = in). */
void intake(int power);
/** The front wedge (does nothing until WEDGE_PISTON is set). */
void wedgeOut(bool out);
bool wedgeIsOut();

// ---- claw (a motor; the ratchet holds) ----
// Stacks on the field: open wide, back onto it, clawClose. Stacks on the wall and the loader: clawClose first (narrow, the
// rollers turn), then back in. Both stop by themselves when the claw sensor sees the piece.
void clawClose(bool wait = true);
void clawOpen(bool wait = true);
bool clawClosed();
/** Closed, but still pulling: the rollers turn. */
bool clawRolling();
/** Whether the claw distance sensor sees a pin in the claw. */
bool clawHasPin();
/** Whether the intake optical sees a piece (by how close it is). */
bool intakeHasStack();
/** Whether the aligner's limit switch is pressed (touching the loader). */
bool alignerTouching();

// ---- what's in the robot (intake optical) ----
/** The piece in front of the intake optical right now. */
Piece intakePiece();
/** The parts of the stack that went in through the intake, first one in first. Pieces the claw picks up
 * from the back never pass the sensor, so they aren't in it. */
StackReader robotStack();
/** Adds a part to it (the color sort does this when a piece is home; the reader itself waits while it flips). */
void stackAdd(Piece part);

// ---- match loading ----
/** Main way: cascade down, claw open, wait for a load dropped in from the back, close, lift a
 * little. Returns false if nothing came within LOAD_TIMEOUT_MS (claw stays open). */
bool loadFromBack();
/** Other way: run the intake until the load reaches the claw, then close. Returns false if
 * nothing came in time. */
bool loadFromIntake(int timeout = 3000);

// ---- toggle arm (driven by the intake) ----
/** Flips a toggle: runs the intake at TOGGLE_INTAKE_POWER for TOGGLE_INTAKE_MS, then stops it.
 * Waits until done, so the robot can keep driving if this runs in its own task. Does nothing
 * until TOGGLE_INTAKE_MS is measured. */
void toggleHit();
/** The toggle puller (does nothing until TOGGLE_PULLER_PISTON is set). */
void togglePuller(bool down);
bool togglePullerDown();

// ---- 4-bar ----
/** To one end (false = where it starts) or the other. Works while the lift moves. */
void fourBar(bool over);
bool fourBarOver();
/** Its angle, degrees from where it started. */
double fourBarDegrees();

// ---- dropped or stuck pieces ----
enum class Trouble { NONE, CLAW_DROPPED, INTAKE_LOST, INTAKE_JAM, FOUR_BAR_STUCK };
/** The newest one since the last call (driver control buzzes the controller with it). */
Trouble takeTrouble();

// ---- toggle optical ----
enum class ToggleColor { NONE, RED, BLUE };
/** Which toggle optical (both face the front). */
enum class Side { ONE, TWO };
/** The color a toggle optical sees (NONE if nothing is close or the color isn't clear). */
ToggleColor toggleColor(Side side);
/** Whether the toggle in front of that sensor shows our alliance's color. */
bool toggleIsOurs(Side side);
/** The hue that sensor reads (check screen). */
double toggleHue(Side side);

// ---- wall resets ----
/** Which walls a reset used (for the report). */
struct WallReset {
		bool x = false, y = false;
		float dx = 0, dy = 0; // how much it moved the robot
};
/** Fixes the robot's X and/or Y from the wall distance sensors, if they point square at a wall
 * and agree with odometry within a few inches. Robot should be still. */
WallReset wallReset();
/** Same, but only moves the robot `blend` of the way (0..1) and ignores readings off by more than
 * `maxJump` inches. Used by the live resets while driving. */
WallReset wallResetBlend(float blend, float maxJump);
/** The robot is touching a known point (a goal it just scored on, a stack it just picked up):
 * puts the robot `reach` inches from it along its heading (+ = behind the robot, the claw;
 * - = in front, the intake). Ignored if that moves the robot more than POINT_RESET_MAX_JUMP. */
bool pointReset(float x, float y, float reach);
/** Live wall resets in the background while an auto drives (on / off). */
void liveResets(bool on);
/** How many resets of each kind ran since the last clear, and the biggest fix, for the report. */
struct ResetStats {
		int wall = 0, point = 0, live = 0;
		float biggest = 0;
};
ResetStats resetStats();
void clearResetStats();

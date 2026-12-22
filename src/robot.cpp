#include <atomic>
#include "robot.hpp"

#include <new>
#include "config.hpp"
#include "field.hpp"

#include <algorithm>
#include <cmath>

using namespace cfg;

// ============================================================================
// Two IMUs averaged
// ============================================================================

namespace {
bool good(double v) { return std::isfinite(v) && v != PROS_ERR_F; }
} // namespace

DualImu::DualImu(std::uint8_t portA, std::uint8_t portB) : pros::Imu(portA), b(portB) {}

std::int32_t DualImu::reset(bool blocking) const {
	b.reset(false);
	std::int32_t r = pros::Imu::reset(false);
	if (blocking) {
		pros::delay(100);
		while (is_calibrating()) pros::delay(10);
	}
	return r;
}

bool DualImu::is_calibrating() const { return pros::Imu::is_calibrating() || b.is_calibrating(); }

double DualImu::rotationA() const {
	double v = pros::Imu::get_rotation();
	return good(v) ? v * IMU_A_SCALE : INFINITY;
}

double DualImu::rotationB() const {
	double v = b.get_rotation();
	return good(v) ? v * IMU_B_SCALE : INFINITY;
}

bool DualImu::okA() const { return std::isfinite(rotationA()); }
bool DualImu::okB() const { return std::isfinite(rotationB()); }

double DualImu::get_rotation() const {
	double ra = rotationA(), rb = rotationB();
	if (std::isfinite(ra) && std::isfinite(rb)) return (ra + rb) / 2;
	if (std::isfinite(ra)) return ra;
	if (std::isfinite(rb)) return rb;
	return PROS_ERR_F;
}

double DualImu::get_heading() const {
	double r = get_rotation();
	if (!good(r)) return PROS_ERR_F;
	double h = std::fmod(r, 360);
	return h < 0 ? h + 360 : h;
}

std::int32_t DualImu::set_rotation(double target) const {
	b.set_rotation(target / IMU_B_SCALE);
	return pros::Imu::set_rotation(target / IMU_A_SCALE);
}

std::int32_t DualImu::set_heading(double target) const { return set_rotation(target); }
std::int32_t DualImu::tare_rotation() const { return set_rotation(0); }
std::int32_t DualImu::tare_heading() const { return set_rotation(0); }

// ============================================================================
// Devices
// ============================================================================

pros::MotorGroup leftDrive({LEFT_FRONT, LEFT_BACK}, pros::MotorGears::blue);
pros::MotorGroup rightDrive({RIGHT_FRONT, RIGHT_BACK}, pros::MotorGears::blue);
pros::MotorGroup cascadeMotors({CASCADE_A, CASCADE_B, CASCADE_C});
pros::Motor intakeMotor(INTAKE_MOTOR);

DualImu imu(IMU_A, IMU_B);
pros::Rotation verticalEnc(TRACK_VERTICAL);
pros::Rotation horizontalEnc(TRACK_HORIZONTAL);
pros::Rotation cascadeRot(CASCADE_ROT);
pros::Distance distLeft(DIST_LEFT), distRight(DIST_RIGHT), clawDist(CLAW_DIST);
pros::Optical optical1(OPTICAL_1), optical2(OPTICAL_2), intakeOptical(INTAKE_OPTICAL);
pros::Distance intakeDist(INTAKE_DIST);

pros::adi::Pneumatics clawPiston(CLAW_PISTON, false);
pros::adi::Pneumatics armFlipPiston(ARM_FLIP_PISTON, false);
pros::adi::Pneumatics balancerPiston(BALANCER_PISTON, !BALANCER_OUT_IS_EXTENDED);
pros::adi::Pneumatics balancerPiston2(BALANCER_PISTON_2, !BALANCER_OUT_IS_EXTENDED);
pros::adi::Pneumatics intakeRaisePiston(INTAKE_RAISE_PISTON, false);
pros::adi::DigitalIn cascadeBottom(CASCADE_BOTTOM_SWITCH);
pros::adi::DigitalIn matchloadSwitch(MATCHLOAD_SWITCH);

pros::Controller controller(pros::E_CONTROLLER_MASTER);

// ============================================================================
// LemLib
// ============================================================================

lemlib::Drivetrain drivetrain(&leftDrive, &rightDrive, TRACK_WIDTH, lemlib::Omniwheel::NEW_325, DRIVE_RPM,
                              HORIZONTAL_DRIFT);
lemlib::TrackingWheel verticalWheel(&verticalEnc, TRACK_WHEEL_DIAMETER, VERTICAL_OFFSET);
lemlib::TrackingWheel horizontalWheel(&horizontalEnc, TRACK_WHEEL_DIAMETER, HORIZONTAL_OFFSET);
lemlib::OdomSensors sensors(&verticalWheel, nullptr, &horizontalWheel, nullptr, &imu);

// Starting numbers. Tune at the robot (drive 24", turn 90°, watch the overshoot).
lemlib::ControllerSettings lateralPid(LATERAL_KP, // kP
                                      0, // kI
                                      LATERAL_KD, // kD
                                      3, // anti-windup range, in
                                      0.5, // small error range, in
                                      100, // small error timeout, ms
                                      1.5, // large error range, in
                                      400, // large error timeout, ms
                                      20); // slew
lemlib::ControllerSettings angularPid(ANGULAR_KP, // kP
                                      0, // kI
                                      ANGULAR_KD, // kD
                                      3, // anti-windup range, deg
                                      1, // small error range, deg
                                      100, // small error timeout, ms
                                      3, // large error range, deg
                                      400, // large error timeout, ms
                                      0); // slew

lemlib::Chassis chassis(drivetrain, lateralPid, angularPid, sensors);

// LemLib's gains can't be changed, so the whole PID is rebuilt in place. Only while nothing is moving.
void setDriveGains(float kP, float kD) {
	chassis.lateralPID.~PID();
	new (&chassis.lateralPID) lemlib::PID(kP, 0, kD, lateralPid.windupRange, true);
}

void setTurnGains(float kP, float kD) {
	chassis.angularPID.~PID();
	new (&chassis.angularPID) lemlib::PID(kP, 0, kD, angularPid.windupRange, true);
}

void calibrate() {
	imu.reset(true);
	chassis.calibrate(false); // the IMUs are done; this resets the tracking wheels
}

// ============================================================================
// Cascade + intake
// ============================================================================

namespace {
std::atomic<bool> cascadeAuto {false};
std::atomic<double> cascadeTarget {0};
std::atomic<int> cascadeManualPower {0};
std::atomic<bool> cascadeThere {false};
std::atomic<bool> landed {false};
std::atomic<int> lastPower {0};

bool cascadeSetUp() { return CASCADE_IN_PER_DEG != 0; }

/** Power to the 2 cascade motors (0 = hold). */
void cascadePower(int power) {
	lastPower = power;
	if (power == 0) cascadeMotors.brake();
	else cascadeMotors.move(power);
}

} // namespace

int cascadeCurrent() {
	double sum = 0;
	int n = 0;
	for (int i = 0; i < 3; i++) {
		std::int32_t mA = cascadeMotors.get_current_draw(i);
		if (mA != PROS_ERR) sum += mA, n++;
	}
	return n ? static_cast<int>(sum / n) : 0;
}

namespace {
pros::adi::DigitalIn* slackSwitch = SLACK_SWITCH ? new pros::adi::DigitalIn(SLACK_SWITCH) : nullptr;

/** Watches for the stack landing while lowering: the string goes slack, so the cascade motors'
 * current drops (or the slack switch opens). The spool keeps turning, so its speed can't tell. */
void updateLanded() {
	static std::uint32_t slackSince = 0;
	double in = cascadeInches();
	bool pushingDown = lastPower < -CASCADE_HOLD_POWER;
	bool slack;
	if (slackSwitch) slack = !slackSwitch->get_value(); // switch let go = string slack
	else if (LANDED_CURRENT_MA > 0) slack = cascadeCurrent() < LANDED_CURRENT_MA;
	else slack = false; // not set up yet
	bool tooLow = !std::isnan(in) && in < LANDED_MIN_IN;
	if (!pushingDown || tooLow || !slack) {
		slackSince = 0;
		landed = false;
		return;
	}
	if (slackSince == 0) slackSince = pros::millis();
	if (pros::millis() - slackSince >= static_cast<std::uint32_t>(LANDED_MS)) landed = true;
}

std::atomic<bool> balancersAreOut {false};

/** Balancers out at the top of the cascade, in again once it comes down. */
void updateBalancers() {
	double in = cascadeInches();
	bool out = balancersAreOut;
	if (std::isnan(in)) out = false;
	else if (in >= BALANCER_OUT_AT) out = true;
	else if (in < BALANCER_IN_AT) out = false;
	if (out == balancersAreOut) return;
	balancersAreOut = out;
	for (pros::adi::Pneumatics* p : {&balancerPiston, &balancerPiston2}) {
		if (out == BALANCER_OUT_IS_EXTENDED) p->extend();
		else p->retract();
	}
}

void cascadeTask() {
	while (true) {
		// all the way down: the height is exactly 0 here, so any string stretch or slip is wiped out
		if (cascadeBottom.get_value() && std::abs(cascadeRot.get_position()) > 50) cascadeRot.reset_position();
		updateBalancers();
		updateLanded();
		if (cascadeAuto && cascadeSetUp()) {
			double error = cascadeTarget - cascadeInches();
			if (std::abs(error) < CASCADE_TOLERANCE) {
				cascadeThere = true;
				cascadePower(cascadeTarget > CASCADE_TOLERANCE ? CASCADE_HOLD_POWER : 0);
			} else {
				cascadeThere = false;
				int power = std::clamp(static_cast<int>(error * CASCADE_KP), -127, 127);
				if (std::abs(power) < CASCADE_MIN_POWER) power = error > 0 ? CASCADE_MIN_POWER : -CASCADE_MIN_POWER;
				cascadePower(power);
			}
		} else {
			cascadePower(cascadeManualPower);
		}
		pros::delay(10);
	}
}
} // namespace

double cascadeInches() {
	if (!cascadeSetUp()) return NAN;
	// the 2 cascade motors are always on the cascade: their encoders give the height (average of both)
	std::int32_t pos = cascadeRot.get_position();
	if (pos == PROS_ERR) return NAN; // sensor unplugged
	return pos / 100.0 * CASCADE_IN_PER_DEG;
}

bool balancersOut() { return balancersAreOut; }

bool cascadeLanded() { return landed; }

bool cascadeAtBottom() { return cascadeBottom.get_value(); }

bool scoreByFeel(int timeout) {
	std::uint32_t start = pros::millis();
	cascadeManual(-90);
	pros::delay(LANDED_MS); // let it get moving first
	while (!landed) {
		if (pros::millis() - start > static_cast<std::uint32_t>(timeout)) {
			cascadeManual(0);
			return false;
		}
		pros::delay(10);
	}
	clawOpen(true);
	cascadeTo(0);
	return true;
}

bool scoreFast(int dropMs, int releaseMs) {
	std::uint32_t start = pros::millis();
	cascadeManual(-90);
	while (!landed && pros::millis() - start < static_cast<std::uint32_t>(dropMs)) pros::delay(5);
	bool felt = landed;
	clawOpen(false);
	pros::delay(releaseMs);
	cascadeTo(0);
	return felt;
}

double clawHeight() { return CLAW_HEIGHT_DOWN + cascadeInches(); }

void cascadeTo(double inches) {
	cascadeTarget = std::clamp(inches, 0.0, CASCADE_TRAVEL);
	cascadeThere = false;
	cascadeAuto = true;
}

void clawHeightTo(double inches) { cascadeTo(inches - CLAW_HEIGHT_DOWN); }

bool cascadeWait(int timeout) {
	std::uint32_t start = pros::millis();
	while (!cascadeThere) {
		if (pros::millis() - start > static_cast<std::uint32_t>(timeout) || !cascadeSetUp()) return false;
		pros::delay(10);
	}
	return true;
}

void cascadeManual(int power) {
	cascadeAuto = false;
	cascadeManualPower = power;
}

namespace {
std::atomic<int> intakePower {0}; // the last power sent, for the stack reader
}

void intake(int power) {
	intakePower = power;
	if (power == 0) intakeMotor.brake();
	else intakeMotor.move(power);
}

void intakeUp(bool up) {
	if (up == INTAKE_OUT_IS_UP) intakeRaisePiston.extend();
	else intakeRaisePiston.retract();
}

bool intakeIsUp() { return intakeRaisePiston.is_extended() == INTAKE_OUT_IS_UP; }

// ============================================================================
// Claw
// ============================================================================

void clawClose(bool wait) {
	if (CLAW_OUT_IS_CLOSED) clawPiston.extend();
	else clawPiston.retract();
	if (wait) pros::delay(CLAW_MS);
}

void clawOpen(bool wait) {
	if (CLAW_OUT_IS_CLOSED) clawPiston.retract();
	else clawPiston.extend();
	if (wait) pros::delay(CLAW_MS);
}

bool clawClosed() { return clawPiston.is_extended() == CLAW_OUT_IS_CLOSED; }

bool clawHasPin() {
	if (CLAW_PIN_MM <= 0) return false;
	int mm = clawDist.get_distance();
	return mm > 0 && mm <= CLAW_PIN_MM;
}

bool intakeHasStack() {
	if (INTAKE_STACK_MM <= 0) return false;
	int mm = intakeDist.get_distance();
	return mm > 0 && mm <= INTAKE_STACK_MM;
}

bool alignerTouching() { return matchloadSwitch.get_value() == 1; }

// ============================================================================
// What's in the robot (intake optical)
// ============================================================================

Piece intakePiece() {
	int near = intakeOptical.get_proximity();
	if (near == PROS_ERR || near < PIECE_MIN_PROXIMITY) return Piece::NONE;
	double hue = intakeOptical.get_hue(), sat = intakeOptical.get_saturation();
	if (!std::isfinite(hue) || !std::isfinite(sat)) return Piece::NONE;
	if (sat <= CUP_SATURATION_MAX) return Piece::CUP;
	if (hue <= RED_HUE_MAX || hue >= RED_HUE_MIN) return Piece::RED;
	if (hue >= YELLOW_HUE_MIN && hue <= YELLOW_HUE_MAX) return Piece::YELLOW;
	if (hue >= BLUE_HUE_MIN && hue <= BLUE_HUE_MAX) return Piece::BLUE;
	return Piece::NONE;
}

namespace {
StackReader stack;
pros::Mutex stackLock;

/** Reads the intake optical all the time. Its own task, so the field can't stop it. */
void stackTask() {
	bool wasClosed = clawClosed();
	while (true) {
		Piece seen = intakePiece();
		bool inIntake = intakeHasStack(), closed = clawClosed();
		stackLock.take();
		stack.update(seen, intakePower, inIntake || clawHasPin(), wasClosed && !closed && !inIntake, 10);
		stackLock.give();
		wasClosed = closed;
		pros::delay(10);
	}
}
} // namespace

StackReader robotStack() {
	stackLock.take();
	StackReader copy = stack;
	stackLock.give();
	return copy;
}

// ============================================================================
// Match loading
// ============================================================================

namespace {
/** Waits until the claw sensor sees a load (true) or the timeout (false). */
bool waitForLoad(int timeout = LOAD_TIMEOUT_MS) {
	std::uint32_t start = pros::millis();
	while (!clawHasPin()) {
		if (pros::millis() - start > static_cast<std::uint32_t>(timeout)) return false;
		pros::delay(10);
	}
	return true;
}
} // namespace

bool loadFromBack() {
	clawOpen(false);
	cascadeTo(0);
	if (!waitForLoad()) return false;
	pros::delay(LOAD_SETTLE_MS);
	clawClose();
	cascadeTo(LOAD_LIFT); // lift right away; the caller drives off without waiting
	return true;
}

bool loadFromIntake(int timeout) {
	clawOpen(false);
	cascadeTo(0);
	intake(127);
	bool got = waitForLoad(timeout);
	intake(0);
	if (got) {
		pros::delay(LOAD_SETTLE_MS);
		clawClose();
	}
	if (got) cascadeTo(LOAD_LIFT);
	return got;
}

// ============================================================================
// Toggle arm (the intake runs it)
// ============================================================================

void toggleHit() {
	if (TOGGLE_INTAKE_MS <= 0) return;
	intake(TOGGLE_INTAKE_POWER);
	pros::delay(TOGGLE_INTAKE_MS);
	intake(0);
}

void armFlip(bool out) {
	if (out) armFlipPiston.extend();
	else armFlipPiston.retract();
}

bool armFlipped() { return armFlipPiston.is_extended(); }

// ============================================================================
// Toggle optical
// ============================================================================

#include "autos.hpp" // isRed

namespace {
pros::Optical& optical(Side side) {
	return side == Side::TWO ? optical2 : optical1;
}
} // namespace

double toggleHue(Side side) { return optical(side).get_hue(); }

ToggleColor toggleColor(Side side) {
	pros::Optical& sensor = optical(side);
	if (sensor.get_proximity() < TOGGLE_MIN_PROXIMITY) return ToggleColor::NONE;
	double hue = sensor.get_hue();
	if (!good(hue)) return ToggleColor::NONE;
	if (hue <= RED_HUE_MAX || hue >= RED_HUE_MIN) return ToggleColor::RED;
	if (hue >= BLUE_HUE_MIN && hue <= BLUE_HUE_MAX) return ToggleColor::BLUE;
	return ToggleColor::NONE;
}

bool toggleIsOurs(Side side) { return toggleColor(side) == (isRed ? ToggleColor::RED : ToggleColor::BLUE); }

// ============================================================================
// Wall resets
// ============================================================================

namespace {
constexpr double DEG = M_PI / 180;

struct WallSensor {
		pros::Distance* sensor;
		float x, y;   // where it sits on the robot (x right, y forward)
		float facing; // which way it points, degrees from the robot's front (clockwise)
};

/** -180..180 */
double wrap(double a) {
	while (a > 180) a -= 360;
	while (a < -180) a += 360;
	return a;
}
} // namespace

namespace {
ResetStats stats;
pros::Mutex statsMutex;
std::atomic<bool> liveOn {false};
void noteFix(int kind, float dx, float dy) {
	statsMutex.take(20);
	if (kind == 0) stats.wall++;
	else if (kind == 1) stats.point++;
	else stats.live++;
	stats.biggest = std::max(stats.biggest, static_cast<float>(std::hypot(dx, dy)));
	statsMutex.give();
}
} // namespace

ResetStats resetStats() {
	statsMutex.take(20);
	ResetStats s = stats;
	statsMutex.give();
	return s;
}

void clearResetStats() {
	statsMutex.take(20);
	stats = ResetStats {};
	statsMutex.give();
}

bool pointReset(float x, float y, float reach) {
	lemlib::Pose pose = chassis.getPose();
	double t = pose.theta * DEG;
	double nx = x + reach * std::sin(t), ny = y + reach * std::cos(t);
	double dx = nx - pose.x, dy = ny - pose.y;
	if (std::hypot(dx, dy) > POINT_RESET_MAX_JUMP) return false;
	chassis.setPose(nx, ny, pose.theta);
	noteFix(1, dx, dy);
	return true;
}

void liveResets(bool on) {
	static bool started = false;
	liveOn = on;
	if (on && !started) {
		started = true;
		pros::Task([] {
			while (true) {
				if (liveOn) {
					WallReset r = wallResetBlend(LIVE_RESET_BLEND, LIVE_RESET_MAX_JUMP);
					if (r.x || r.y) noteFix(2, r.dx, r.dy);
				}
				pros::delay(LIVE_RESET_MS);
			}
		}, "live resets");
	}
}

WallReset wallReset() {
	WallReset r = wallResetBlend(1.0f, WALL_RESET_MAX_JUMP);
	if (r.x || r.y) noteFix(0, r.dx, r.dy);
	return r;
}

WallReset wallResetBlend(float blend, float maxJump) {
	WallSensor wallSensors[] = {
		{&distLeft, DIST_LEFT_X, DIST_LEFT_Y, -90},
		{&distRight, DIST_RIGHT_X, DIST_RIGHT_Y, 90},
	};
	lemlib::Pose pose = chassis.getPose();
	double t = pose.theta * DEG;
	WallReset result;
	double newX = pose.x, newY = pose.y;

	for (const WallSensor& w : wallSensors) {
		int mm = w.sensor->get_distance();
		if (mm <= 0 || mm > WALL_RESET_MAX_MM || mm == PROS_ERR) continue;
		double d = mm / 25.4;
		// where the sensor is on the field, from the robot's center (LemLib: heading 0 = +Y, clockwise)
		double sx = w.x * std::cos(t) + w.y * std::sin(t);
		double sy = -w.x * std::sin(t) + w.y * std::cos(t);
		double facing = wrap(pose.theta + w.facing);
		// which wall it points at, and how far off square
		for (int wall = 0; wall < 4; wall++) {
			double wallAngle = wall * 90.0; // 0 = far wall (+Y), 90 = right (+X), 180 = near (-Y), 270 = left (-X)
			double off = wrap(facing - wallAngle);
			if (std::abs(off) > WALL_RESET_MAX_ANGLE) continue;
			double along = d * std::cos(off * DEG); // straight-line distance to the wall
			if (wall == 0 || wall == 2) {
				double y = (wall == 0 ? field::WALL - along : -field::WALL + along) - sy;
				if (std::abs(y - pose.y) <= maxJump && !result.y) newY = pose.y + (y - pose.y) * blend, result.y = true;
			} else {
				double x = (wall == 1 ? field::WALL - along : -field::WALL + along) - sx;
				if (std::abs(x - pose.x) <= maxJump && !result.x) newX = pose.x + (x - pose.x) * blend, result.x = true;
			}
		}
	}
	result.dx = newX - pose.x;
	result.dy = newY - pose.y;
	if (result.x || result.y) chassis.setPose(newX, newY, pose.theta);
	return result;
}

// ============================================================================

void robotStart() {
	cascadeMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	intakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
	cascadeRot.reset_position(); // the cascade starts all the way down
	for (pros::Optical* o : {&optical1, &optical2, &intakeOptical}) o->set_led_pwm(100);
	optical1.set_integration_time(20); // fast, so the auto stops at a toggle right when it turns our color
	optical2.set_integration_time(20);
	intakeOptical.set_integration_time(10); // fast, pieces go past quickly
	pros::Task cascadeLoop(cascadeTask, "cascade");
	pros::Task stackLoop(stackTask, "stack reader");
}

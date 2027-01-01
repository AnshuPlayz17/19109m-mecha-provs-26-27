#include <atomic>
#include "robot.hpp"

#include <new>
#include "colorsort.hpp"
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
	double r = mlib::backedUp(ra, rb);
	if (std::isfinite(r)) return r;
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
pros::MotorGroup cascadeMotors({CASCADE_A, CASCADE_B}, pros::MotorGears::green);
pros::Motor intakeMotor(INTAKE_MOTOR, pros::MotorGears::blue); // 600 rpm cartridge
pros::Motor clawMotor(CLAW_MOTOR, pros::MotorGears::green), fourBarMotor(FOUR_BAR_MOTOR, pros::MotorGears::green); // 5.5 W: always 200 rpm

DualImu imu(IMU_A, IMU_B);
pros::Rotation verticalEnc(TRACK_VERTICAL);
pros::Rotation horizontalEnc(TRACK_HORIZONTAL);
pros::Rotation cascadeRot(CASCADE_ROT);
pros::Distance distLeft(DIST_LEFT), distRight(DIST_RIGHT), clawDist(CLAW_DIST);
pros::Optical opticalLeft(OPTICAL_LEFT), opticalRight(OPTICAL_RIGHT), intakeOptical(INTAKE_OPTICAL);

namespace {
std::atomic<int> airUsed {0};
/** A piston on a 3-wire port. All start in. Never fires one that is already there (that would waste air). */
class Piston {
	public:
		explicit Piston(char port) : air(port, false) {}
		void set(bool out) {
			if (out == air.is_extended()) return;
			airUsed++;
			movedAt = pros::millis();
			if (out) air.extend();
			else air.retract();
		}
		bool out() const { return air.is_extended(); }
		/** It was told to move less than `ms` ago. */
		bool moving(int ms) const { return movedAt != 0 && pros::millis() - movedAt < static_cast<std::uint32_t>(ms); }
	private:
		std::atomic<std::uint32_t> movedAt {0};
		pros::adi::Pneumatics air;
};
Piston wedge(WEDGE_PISTON), armTilt(ARM_FLIP_PISTON), intakeRaise(INTAKE_RAISE_PISTON), puller(PULLER_PISTON);
std::atomic<Trouble> trouble {Trouble::NONE};
} // namespace

int airMoves() { return airUsed; }
void airMovesReset() { airUsed = 0; }

Trouble takeTrouble() { return trouble.exchange(Trouble::NONE); }

pros::adi::DigitalIn turnerSwitch(TURNER_SWITCH);
pros::adi::DigitalIn cascadeBottom(CASCADE_BOTTOM_SWITCH);
pros::adi::DigitalIn matchloadSwitch(MATCHLOAD_SWITCH);

pros::Controller controller(pros::E_CONTROLLER_MASTER);

// ============================================================================
// LemLib
// ============================================================================

lemlib::Drivetrain drivetrain(&leftDrive, &rightDrive, TRACK_WIDTH, DRIVE_WHEEL, DRIVE_RPM,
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

const mlib::BarRules barRules {FOUR_BAR_SPIN_FROM, FOUR_BAR_SPIN_TO, FOUR_BAR_IN_DEG, STAND_LIFT_IN, FOUR_BAR_STOP_TO, HIGH_OPEN_LIFT_IN, FOUR_BAR_LOW_MIN_DEG};
std::atomic<double> fourBarGoal {0}; // the angle it was last sent to
std::atomic<bool> intakeBlocked {false}; // the 4-bar is in, or on its way through, the part where the turners could hit it

bool clawNarrow();

std::atomic<bool> liftWaits {false};
std::atomic<float> liftWaitX {0}, liftWaitY {0};

/** The lower one of where the 4-bar is and where it's going. */
double barLowest() {
	double deg = fourBarDegrees();
	return std::isnan(deg) ? 0.0 : std::min(deg, fourBarGoal.load());
}

bool cascadeSetUp() { return CASCADE_IN_PER_DEG != 0 && CASCADE_TRAVEL > 0; }

/** Power to the 2 lift motors (0 = hold), slower near the ends. */
void cascadePower(int power) {
	double in = cascadeInches();
	if (std::isnan(in)) power = std::clamp(power, -LIFT_NOT_MEASURED_POWER, LIFT_NOT_MEASURED_POWER);
	else power = mlib::softEnds(power, in, CASCADE_TRAVEL, LIFT_SLOW_IN, LIFT_SLOW_POWER);
	power = std::max(power, -LIFT_DOWN_POWER);
	if (power < 0 && armTilt.moving(STAND_MS) && !(in > STAND_LIFT_IN + 0.5)) power = 0; // the claw is just standing up or lying down
	if (power < 0 && armTilt.out() && !barRules.standOk(barLowest(), in)) power = 0; // the stood up claw would hit the robot
	if (power < 0 && !clawClosed() && !barRules.openOk(fourBarDegrees(), in)) power = 0; // so would the open one, with the 4-bar high
	if (power > 0 && liftWaits) { // loader and wall stacks: drive out first
		lemlib::Pose now = chassis.getPose();
		if (std::hypot(now.x - liftWaitX, now.y - liftWaitY) < LOAD_OUT_IN) power = 0;
		else liftWaits = false;
	}
	lastPower = power;
	if (power == 0) cascadeMotors.brake();
	else cascadeMotors.move(power);
}

} // namespace

int cascadeCurrent() {
	double sum = 0;
	int n = 0;
	for (int i = 0; i < 2; i++) {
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

void cascadeTask() {
	while (true) {
		// all the way down: the height is exactly 0 here, so any string stretch or slip is wiped out
		if (cascadeBottom.get_value() && std::abs(cascadeRot.get_position()) > 50) cascadeRot.reset_position();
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
	std::int32_t pos = cascadeRot.get_position();
	if (pos == PROS_ERR) return NAN; // sensor unplugged
	return pos / 100.0 * CASCADE_IN_PER_DEG;
}

bool liftIsUp() {
	double in = cascadeInches();
	return std::isnan(in) ? !cascadeAtBottom() : in > LIFT_UP_IN;
}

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

void liftAfterDrivingOut(bool wait) {
	lemlib::Pose now = chassis.getPose();
	liftWaitX = now.x, liftWaitY = now.y;
	liftWaits = wait;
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

namespace {
std::atomic<bool> intakeLocked {true}; // from boot until the auto or driver control starts
}
void intakeLock(bool on) {
	intakeLocked = on;
	if (on) intakeMotor.brake();
}

void intake(int power) {
	if (intakeLocked || intakeBlocked) power = 0;
	intakePower = power;
	if (intakeBlocked && !intakeLocked) return; // the 4-bar's task has the motor
	if (power == 0) intakeMotor.brake();
	else intakeMotor.move(power);
}

void intakeVoltage(int mV) {
	if (intakeBlocked && !intakeLocked) return;
	if (mV == 0 || intakeLocked) intakeMotor.brake();
	else intakeMotor.move_voltage(mV);
}

bool intakeIsBlocked() { return intakeBlocked; }

void wedgeOut(bool out) { wedge.set(out); }
bool wedgeIsOut() { return wedge.out(); }
const char* armFlip(bool out) {
	if (out == armTilt.out()) return nullptr;
	double deg = fourBarDegrees();
	if (std::max(deg, fourBarGoal.load()) > FOUR_BAR_SPIN_FROM) return "4-BAR IS HIGH";
	if (!(deg >= FOUR_BAR_LOW_MIN_DEG && fourBarAtLow())) return "4-BAR LOW FIRST";
	if (std::isnan(cascadeInches())) return "LIFT NOT MEASURED";
	if (!barRules.tiltOk(cascadeInches())) return "LIFT UP FIRST";
	if (!clawNarrow()) return "CLOSE CLAW FIRST";
	armTilt.set(out);
	return nullptr;
}
bool turnersFlat() { return turnerSwitch.get_value() == 1; }
bool armFlipped() { return armTilt.out(); }

namespace {
std::atomic<bool> intakeWantUp {false}, intakePopped {false};
}
void intakeUp(bool up) {
	intakeWantUp = up;
	intakeRaise.set(up || intakePopped);
}
bool intakeIsUp() { return intakeWantUp; }
void intakePop(bool up) {
	if (intakePopped.exchange(up) != up) intakeRaise.set(up || intakeWantUp);
}

// ============================================================================
// Claw
// ============================================================================

namespace {
// The claw's own task turns the motor. Commands only set these, so an auto the field stops can't leave a lock behind
std::atomic<int> clawWant {0}; // counts up with every command: odd = close, even = open
std::atomic<bool> clawIsClosed {true}, clawIsRolling {false};
std::atomic<std::uint32_t> clawClosedAt {0};

/** Closed, and long enough that it really is. */
bool clawNarrow() { return clawIsClosed && (clawClosedAt == 0 || pros::millis() - clawClosedAt >= static_cast<std::uint32_t>(CLAW_CLOSE_MS)); }

void clawCommand(bool close) {
	int was = clawWant, next;
	do next = was + ((was % 2 == 1) == close ? 2 : 1);
	while (!clawWant.compare_exchange_weak(was, next));
	if (close && !clawIsClosed) clawClosedAt = pros::millis();
	clawIsClosed = close; // right away, for whoever asks next
	clawIsRolling = close && !clawHasPin();
}

void clawTask() {
	mlib::MotorClaw claw;
	bool partOpen = false;
	int stoodMs = 0;
	claw.CLOSE_MS = CLAW_CLOSE_MS, claw.OPEN_MS = CLAW_OPEN_MS, claw.ROLL_MAX_MS = CLAW_ROLL_MAX_MS, claw.DROP_MS = CLAW_DROP_MS;
	int done = clawWant;
	int last = 0;
	while (true) {
		int want = clawWant;
		if (want != done) {
			if (want % 2 == 1) claw.in();
			else claw.out();
			done = want;
		}
		// lying down it only opens a little; stood up, at the low stop or higher, it opens the rest
		double bar = fourBarDegrees();
		bool wide = bar >= FOUR_BAR_LOW_MIN_DEG && armTilt.out() && !armTilt.moving(STAND_MS); // room for all of it
		claw.OPEN_MS = wide ? CLAW_OPEN_MS : bar < CLAW_ROOM_DEG || armTilt.moving(STAND_MS) ? CLAW_OPEN_IN_MS : CLAW_OPEN_LYING_MS;
		if (!wide && !clawIsClosed && !claw.wide()) partOpen = true;
		if (clawIsClosed) partOpen = false;
		if (wide && partOpen && claw.wide()) claw.widen(), partOpen = false;
		// just stood up with a piece: pull it in a little more
		stoodMs = armTilt.out() ? stoodMs + 10 : 0;
		if (stoodMs == STAND_MS && clawIsClosed && (CLAW_PIN_MM == 0 || clawHasPin())) claw.more(STAND_ROLL_MS);
		int way = claw.update(clawHasPin(), CLAW_PIN_MM > 0, 10);
		if (way != last && way != 0) clawMotor.set_current_limit(way < 0 ? CLAW_OPEN_MA : CLAW_MA);
		if (way != 0) clawMotor.move(way * 127);
		else if (last != 0) clawMotor.brake(); // the ratchet holds
		last = way;
		if (want == clawWant) clawIsRolling = claw.rolling();
		if (claw.dropped()) trouble = Trouble::CLAW_DROPPED;
		pros::delay(10);
	}
}
} // namespace

void clawClose(bool wait) {
	clawCommand(true);
	if (!wait) return;
	std::uint32_t start = pros::millis();
	pros::delay(20);
	while (clawIsRolling && pros::millis() - start < static_cast<std::uint32_t>(CLAW_MS)) pros::delay(5);
}

bool clawOpen(bool wait) {
	if (!barRules.openOk(fourBarDegrees(), cascadeInches())) return false;
	clawCommand(false);
	if (wait) pros::delay(CLAW_MS);
	return true;
}

bool clawClosed() { return clawIsClosed; }
bool clawRolling() { return clawIsRolling; }

bool clawHasPin() {
	if (CLAW_PIN_MM <= 0) return false;
	int mm = clawDist.get_distance();
	return mm > 0 && mm <= CLAW_PIN_MM;
}

bool intakeHasStack() {
	int near = intakeOptical.get_proximity();
	return near != PROS_ERR && near >= PIECE_MIN_PROXIMITY;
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
	mlib::IntakeWatch watch;
	while (true) {
		Piece seen = intakePiece();
		bool inIntake = intakeHasStack(), closed = clawClosed();
		stackLock.take();
		// while the color sort flips a piece the same ends go past again and again: it adds the piece itself once it's home
		bool dropped = wasClosed && !closed && !inIntake;
		stack.update(sort_running() ? Piece::NONE : seen, sort_running() ? 0 : intakePower.load(), inIntake || clawHasPin(), dropped, 10);
		stackLock.give();
		wasClosed = closed;
		// autos: a piece that went in and never arrived. The color sort notices its own (sort_news)
		auto alarm = watch.update(inIntake, clawHasPin(), !sort_running() && intakePower > 0, sort_running(),
		                          intakeMotor.get_current_draw(), 10);
		// while the claw sensor isn't measured, a stack that went into the claw would look lost
		if (alarm == mlib::IntakeWatch::LOST && CLAW_PIN_MM > 0) trouble = Trouble::INTAKE_LOST;
		pros::delay(10);
	}
}
} // namespace

void stackAdd(Piece part) {
	stackLock.take();
	stack.add(part);
	stackLock.give();
}

void stackForget() {
	stackLock.take();
	stack.clear();
	stackLock.give();
}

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
	liftAfterDrivingOut(true); // drive out first, the lift waits for it
	cascadeTo(LOAD_LIFT);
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
// 4-bar
// ============================================================================

namespace {
std::atomic<double> fourBarOffset {0}; // set again every time it stands on the high stop
std::atomic<int> fourBarAsk {0}; // the number changes with every command

void fourBarTask() {
	mlib::FourBar bar;
	bar.STALL_MS = FOUR_BAR_STALL_MS;
	bar.CLOSE_DEG = FOUR_BAR_CLOSE_DEG, bar.STOP_DEG = FOUR_BAR_HIGH_DEG, bar.PRESS_POWER = FOUR_BAR_PRESS_POWER;
	mlib::ArmPlan plan;
	plan.LOW_DEG = FOUR_BAR_LOW_DEG, plan.LOW_MIN_DEG = FOUR_BAR_LOW_MIN_DEG, plan.SPIN_FROM = FOUR_BAR_SPIN_FROM, plan.SPIN_TO = FOUR_BAR_SPIN_TO;
	plan.STAND_MS = STAND_MS, plan.PARK_MAX_MS = PARK_MAX_MS;
	int done = 0;
	double sent = 0;
	bool wasStuck = false;
	while (true) {
		double deg = fourBarDegrees();
		int ask = fourBarAsk;
		if (ask != done) plan.go(fourBarGoal), done = ask, sent = NAN;
		if (!std::isnan(deg)) {
			double rpm = intakeMotor.get_actual_velocity();
			mlib::ArmPlan::Out o = plan.update({deg, turnersFlat(), good(rpm) ? rpm : 0, armTilt.out(), barRules.tiltOk(cascadeInches()), clawNarrow()}, 10);
			armTilt.set(o.stand);
			bool was = intakeBlocked.exchange(o.block);
			if (o.park && !intakeLocked) intakeMotor.move(PARK_POWER);
			else if (o.block || was) intakeMotor.brake();
			using Fail = mlib::ArmPlan::Fail;
			if (o.fail != Fail::NONE) {
				if (ask == fourBarAsk) fourBarGoal = plan.target();
				trouble = o.fail == Fail::NOT_FLAT ? Trouble::TURNERS_NOT_FLAT : o.fail == Fail::LIFT_LOW ? Trouble::LIFT_TOO_LOW : Trouble::CLAW_IS_OPEN;
			}
			// it sagged below the low stop with the claw stood up: push it back
			if (o.stand && o.bar == FOUR_BAR_LOW_DEG && deg < FOUR_BAR_LOW_MIN_DEG && bar.there()) sent = NAN;
			if (o.bar != sent) bar.go(o.bar), sent = o.bar;
		}
		int power = bar.update(deg, fourBarMotor.get_actual_velocity(), 10);
		if (power != 0) fourBarMotor.move(power);
		else fourBarMotor.brake(); // holds
		if (bar.onStop()) fourBarOffset = fourBarOffset + FOUR_BAR_HIGH_DEG - fourBarDegrees(); // on the screws: this is exactly the high stop
		if (bar.stalled() && !wasStuck) trouble = Trouble::FOUR_BAR_STUCK;
		wasStuck = bar.stalled();
		pros::delay(10);
	}
}
} // namespace

const char* fourBarTo(double degrees) {
	using B = mlib::BarRules;
	double goal = std::clamp(degrees, FOUR_BAR_STOP_GAP, FOUR_BAR_HIGH_DEG), now = fourBarDegrees();
	if (std::isnan(now)) return "4-BAR UNPLUGGED?";
	switch (barRules.mayGo(now, goal, puller.out(), !clawClosed(), armFlipped(), cascadeInches())) {
		case B::PULLER_DOWN: return "PULLER IS DOWN";
		case B::STOPS_HALFWAY: return "4-BAR: BAD ANGLE";
		case B::CLAW_WIDE: return "CLOSE CLAW FIRST";
		case B::LIFT_TOO_LOW: return std::isnan(cascadeInches()) ? "LIFT NOT MEASURED" : "LIFT UP FIRST";
		case B::OK: break;
	}
	fourBarGoal = goal;
	fourBarAsk++;
	return nullptr;
}
const char* fourBar(bool over) { return fourBarTo(over ? FOUR_BAR_HIGH_DEG : FOUR_BAR_LOW_DEG); }
bool fourBarAtLow() { return std::abs(fourBarGoal - FOUR_BAR_LOW_DEG) < 1; }
bool fourBarOver() { return fourBarGoal > FOUR_BAR_SPIN_TO; }
bool fourBarIn() { return fourBarGoal <= FOUR_BAR_IN_DEG && std::abs(fourBarDegrees()) <= FOUR_BAR_IN_DEG; } // motor unplugged = not in
double fourBarDegrees() {
	double deg = fourBarMotor.get_position();
	return good(deg) ? deg / FOUR_BAR_RATIO + fourBarOffset : NAN;
}

// ============================================================================
// Toggles: where are we, turn or pull (mlib/toggle.hpp)
// ============================================================================

#include "autos.hpp" // isRed

namespace {
std::atomic<bool> known {false};
mlib::ToggleJob toggleJob;
mlib::ToggleWatch toggleWatch;

double robotAhead() { // how far it is along the way it faces
	lemlib::Pose p = chassis.getPose(true);
	return p.x * std::sin(p.theta) + p.y * std::cos(p.theta);
}
} // namespace

bool placeKnown() { return known; }
void placeKnown(bool isKnown) { known = isKnown; }

mlib::Face toggleFace(pros::Optical& sensor) {
	int near = sensor.get_proximity();
	double hue = sensor.get_hue();
	if (near == PROS_ERR || near < TOGGLE_MIN_PROXIMITY || !good(hue)) return mlib::Face::UNCLEAR;
	if (hue <= RED_HUE_MAX || hue >= RED_HUE_MIN) return mlib::Face::RED;
	if (hue >= BLUE_HUE_MIN && hue <= BLUE_HUE_MAX) return mlib::Face::BLUE;
	if (hue >= YELLOW_HUE_MIN && hue <= YELLOW_HUE_MAX) return mlib::Face::YELLOW;
	return mlib::Face::UNCLEAR;
}

mlib::Wall toggleHere() {
	if (!known) return mlib::Wall::NONE;
	lemlib::Pose p = chassis.getPose();
	return mlib::toggleWall({p.x, p.y, p.theta}, field::WALL, ROBOT_FRONT_IN, TOGGLE_HALF_BAR_IN, TOGGLE_REACH_IN, TOGGLE_SPARE_IN);
}

mlib::ToggleMove toggleAdvice() {
	mlib::Face left = toggleFace(opticalLeft);
	if (left != toggleFace(opticalRight)) return mlib::ToggleMove::NOTHING;
	return mlib::toggleMove(toggleHere(), left, isRed);
}

bool toggleWanted() {
	mlib::ToggleMove move = toggleAdvice();
	bool free = !liftIsUp() && !sort_running() && (move == mlib::ToggleMove::PULL ? fourBarIn() : sorter_empty());
	return toggleWatch.update(toggleHere(), move, robotAhead(), free, 10);
}

void toggleStart() {
	toggleJob.PULL_IN = PULL_BACK_IN;
	toggleJob.DROP_MS = PULLER_DROP_MS;
	toggleJob.FOLD_MS = PULLER_FOLD_MS;
	toggleJob.TURN_MAX_DEG = TOGGLE_TURN_MAX_DEG;
	toggleJob.TURN_MAX_MS = TOGGLE_TURN_MAX_MS;
	toggleJob.BACK_IN = TOGGLE_BACK_IN;
	toggleJob.BACK_POWER = TOGGLE_DRIVE_POWER;
	toggleJob.READ_MS = TOGGLE_READ_MS;
	toggleJob.start(isRed);
}

bool toggleStep() {
	mlib::ToggleJob::Input in;
	in.wall = toggleHere();
	in.left = toggleFace(opticalLeft), in.right = toggleFace(opticalRight);
	in.motorDeg = intakeMotor.get_position();
	in.ahead = robotAhead();
	in.barIn = fourBarIn();
	in.sorterEmpty = sorter_empty();
	mlib::ToggleJob::Power p = toggleJob.update(in, 10);
	puller.set(p.puller);
	intake(p.turner * TOGGLE_INTAKE_POWER);
	chassis.tank(p.drive, p.drive, true);
	if (!toggleJob.busy()) toggleWatch.finished(toggleJob.how() == mlib::ToggleJob::OURS);
	return toggleJob.busy();
}

void toggleStop() {
	puller.set(false); // always, also after the field cut an auto off in the middle of a pull
	if (!toggleJob.busy()) return;
	toggleJob.stop();
	toggleWatch.finished(false);
	intake(0);
	chassis.tank(0, 0, true);
}

const char* toggleHow() {
	using J = mlib::ToggleJob;
	switch (toggleJob.how()) { // at most 19 letters, for the controller
		case J::OURS: return "TOGGLE OURS";
		case J::NO_PLACE: return known ? "NOT AT A TOGGLE?" : "PLACE NOT KNOWN";
		case J::CANT_READ: return "TOGGLE NOT CLEAR";
		case J::PULL_NOT_SET: return "PULL NOT MEASURED";
		case J::BAR_OUT: return "4-BAR IN FIRST";
		case J::SORTER_FULL: return "PIECE IN SORTER";
		case J::NOT_MOVED: return "TOGGLE DIDN'T MOVE";
		case J::BUSY: return "TOGGLE...";
		default: return "TOGGLE STOPPED";
	}
}

bool toggleSet(int most) {
	std::uint32_t start = pros::millis();
	toggleStart();
	while (toggleStep()) {
		if (pros::millis() - start >= static_cast<std::uint32_t>(most)) toggleStop();
		pros::delay(10);
	}
	toggleStop();
	return toggleJob.how() == mlib::ToggleJob::OURS;
}

// ============================================================================
// Wall resets
// ============================================================================

namespace {
struct WallSensor {
		pros::Distance* sensor;
		float x, y;   // where it sits on the robot (x right, y forward)
		float facing; // which way it points, degrees from the robot's front (clockwise)
};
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
	mlib::Spot at = mlib::fromTouching(x, y, reach, pose.theta);
	double nx = at.x, ny = at.y;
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
	WallReset result;
	if (!WALL_SENSORS_OK) return result;
	double newX = pose.x, newY = pose.y;

	for (const WallSensor& w : wallSensors) {
		int mm = w.sensor->get_distance();
		if (mm <= 0 || mm > WALL_RESET_MAX_MM || mm == PROS_ERR) continue;
		mlib::WallFix fix = mlib::wallFix(pose.theta, w.x, w.y, w.facing, mm / 25.4, field::WALL, WALL_RESET_MAX_ANGLE);
		if (fix.y && !result.y && std::abs(fix.value - pose.y) <= maxJump) newY = pose.y + (fix.value - pose.y) * blend, result.y = true;
		if (fix.x && !result.x && std::abs(fix.value - pose.x) <= maxJump) newX = pose.x + (fix.value - pose.x) * blend, result.x = true;
	}
	result.dx = newX - pose.x;
	result.dy = newY - pose.y;
	if (result.x || result.y) chassis.setPose(newX, newY, pose.theta);
	return result;
}

// ============================================================================

void robotStart() {
	cascadeMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	intakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE); // the color sort stops a piece with it
	cascadeRot.reset_position(); // the lift starts all the way down
	clawMotor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
	fourBarMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	intakeMotor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES); // counts the toggle faces
	fourBarMotor.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
	fourBarMotor.set_current_limit(FOUR_BAR_MA);
	fourBarMotor.tare_position(); // it starts on its hard stop
	for (pros::Optical* o : {&opticalLeft, &opticalRight, &intakeOptical}) o->set_led_pwm(100);
	opticalLeft.set_integration_time(20);
	opticalRight.set_integration_time(20);
	intakeOptical.set_integration_time(10); // fast, pieces go past quickly
	pros::Task cascadeLoop(cascadeTask, "cascade");
	pros::Task stackLoop(stackTask, "stack reader");
	pros::Task clawLoop(clawTask, "claw");
	pros::Task fourBarLoop(fourBarTask, "4-bar");
	sort_start();
}

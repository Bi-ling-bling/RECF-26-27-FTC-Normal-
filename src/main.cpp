#include "main.h"
#include "lemlib/api.hpp"
#include "pto.hpp"
#include "claw.hpp"
#include <cmath>

namespace {
using namespace cfg;
pros::Controller master(pros::E_CONTROLLER_MASTER);
constexpr auto gears = pros::MotorGears::blue;

// LemLib owns all eight ports only in drive mode or during chassis motions.
pros::MotorGroup leftDrive({left[0], left[1], left[2], left[3]}, gears);
pros::MotorGroup rightDrive({right[0], right[1], right[2], right[3]}, gears);
pros::MotorGroup leftFixed({left[0], left[1], left[2]}, gears);
pros::MotorGroup rightFixed({right[0], right[1], right[2]}, gears);
pros::Motor leftShared(left[3], gears, pros::MotorUnits::degrees);
pros::Motor rightShared(right[3], gears, pros::MotorUnits::degrees);

Positions positions() {
    return {leftShared.get_position(), rightShared.get_position()};
}

pros::Imu inertial(imu);
pros::Rotation forwardSensor(vertical), sidewaysSensor(horizontal);
lemlib::TrackingWheel forwardWheel(&forwardSensor, trackerDiameter, verticalOffset);
lemlib::TrackingWheel sidewaysWheel(&sidewaysSensor, trackerDiameter, horizontalOffset);
lemlib::OdomSensors sensors(&forwardWheel, nullptr, &sidewaysWheel, nullptr, &inertial);
lemlib::Drivetrain drivetrain(&leftDrive, &rightDrive, trackWidth, wheelDiameter,
                              wheelRpm, horizontalDrift);
// Starting values only. Tune both controllers on the assembled robot.
lemlib::ControllerSettings linear(10, 0, 3, 3, 1, 100, 3, 500, 20);
lemlib::ControllerSettings angular(2, 0, 10, 3, 1, 100, 3, 500, 0);
lemlib::Chassis chassis(drivetrain, linear, angular, sensors);
bool calibrated = false;
Pto pto; // Retain the selected gear from autonomous through driver control.

bool setLift(bool engage) {
    static pros::adi::DigitalOut valve(piston, !liftValveLevel);
    return valve.set_value(engage == liftValveLevel) == 1;
}

void setClaw(int power) {
    if constexpr (clawVerified) {
        static pros::Motor claw(clawPort);
        claw.move(power);
    }
}

void stopDrive() {
    leftDrive.move(0);
    rightDrive.move(0);
}

void stopMotion() {
    setClaw(0);
    chassis.cancelAllMotions();
    stopDrive();
}

bool sensorsPresent() {
    return inertial.is_installed() && forwardSensor.is_installed() && sidewaysSensor.is_installed();
}

// Shape both sticks before choosing the eight- or six-motor drive path.
lemlib::ExpoDriveCurve tankCurve(driveDeadband, driveMinOutput, driveCurveGain);

int stick(pros::controller_analog_e_t axis) {
    const int value = master.get_analog(axis);
    if (value < -127 || value > 127) return 0;
    return std::lround(tankCurve.curve(value));
}

void holdLift() {
    leftShared.set_brake_mode(pros::MotorBrake::hold);
    rightShared.set_brake_mode(pros::MotorBrake::hold);
    leftShared.brake();
    rightShared.brake();
}

bool apply(Output out, int l, int r) {
    if (!setLift(out.valve)) {
        stopDrive();
        return false;
    }
    if (out.mode == Mode::fault) {
        stopDrive();
        holdLift();
        master.print(0, 0, "Lift fault");
        return false;
    }
    if (out.mode == Mode::drive) {
        chassis.tank(l, r, true); // Inputs already curved by stick().
    } else if (out.mode == Mode::lifting || out.mode == Mode::liftIdle ||
               out.mode == Mode::closing) {
        leftFixed.move(l);
        rightFixed.move(r);
        if (out.mode == Mode::liftIdle) {
            holdLift();
        } else if (out.mode == Mode::lifting) {
            leftShared.move(leftRaiseSign * upPower);
            rightShared.move(rightRaiseSign * upPower);
        } else if (out.startClose) {
            // Absolute targets are in each signed motor's own coordinate system.
            // Issue the nonblocking commands once, then monitor both positions.
            if (leftShared.move_absolute(out.target.left, closeRpm) != 1 ||
                rightShared.move_absolute(out.target.right, closeRpm) != 1) {
                stopDrive();
                holdLift();
                master.print(0, 0, "Close failed");
                return false;
            }
        }
    } else {
        stopDrive();
        if (out.mode == Mode::stoppingLift) {
            leftShared.set_brake_mode(pros::MotorBrake::coast);
            rightShared.set_brake_mode(pros::MotorBrake::coast);
        }
    }
    return true;
}

// Let pending shifts finish without requesting another gear at mode changes.
bool prepareControl() {
    stopMotion();
    while (true) {
        const auto out = pto.update(pros::millis(), false, false, positions(), false);
        if (!apply(out, 0, 0)) return false;
        if (out.mode == Mode::drive || out.mode == Mode::liftIdle) return true;
        pros::delay(10);
    }
}

// For sequential autonomous routines only. Duration excludes gear changes.
// Keep all LemLib chassis motions synchronous before calling this function.
void raiseFor(std::uint32_t duration) {
    if (!duration || chassis.isInMotion()) return;
    bool started = false;
    std::uint32_t start = 0;
    while (pros::competition::is_autonomous() && !pros::competition::is_disabled()) {
        const auto now = pros::millis();
        const bool run = !started || now - start < duration;
        const auto out = pto.update(now, run, false, positions());
        if (!apply(out, 0, 0)) return;
        if (out.mode == Mode::lifting && !started) {
            start = now;
            started = true;
        }
        if (started && out.mode == Mode::liftIdle) return;
        pros::delay(10);
    }
    stopDrive();
}
}

void initialize() {
    if (!cfg::hardwareVerified) {
        master.print(0, 0, "Check config.hpp");
        return;
    }
    setClaw(0);
    // Only a fresh program start selects drive by default.
    stopDrive();
    pros::delay(stopMs);
    if (!setLift(false)) return;
    pros::delay(shiftMs);
    // Calibrate explicitly so a failed IMU cannot silently enable encoder fallback.
    if (!sensorsPresent() || inertial.reset(true) != 1 ||
        !std::isfinite(inertial.get_heading())) {
        master.print(0, 0, "Auto unavailable");
        return;
    }
    chassis.calibrate(false);
    calibrated = true;
}

void disabled() {
    if (cfg::hardwareVerified) stopMotion(); // Leave the valve alone.
}

void competition_initialize() {}

void autonomous() {
    if (!cfg::hardwareVerified || !prepareControl() || !cfg::runDemoAuton ||
        !pto.inDrive() ||
        !calibrated || !sensorsPresent() || !std::isfinite(inertial.get_heading())) return;
    chassis.setPose(0, 0, 0);
    // Example only. Wait for completion before giving the shared motors to the lift.
    chassis.moveToPoint(0, 12, 2000, {.maxSpeed = 45}, false);
    stopDrive();
    const auto pose = chassis.getPose();
    if (sensorsPresent() && std::hypot(pose.x, pose.y - 12) < 1.5)
        raiseFor(cfg::demoLiftMs);
}

void opcontrol() {
    if (!cfg::hardwareVerified || !prepareControl()) return;
    ClawControl claw;
    while (!pros::competition::is_disabled()) {
        const bool connected = master.is_connected() == 1;
        const bool up = connected && master.get_digital(pros::E_CONTROLLER_DIGITAL_R1) == 1;
        const bool down = connected && master.get_digital(pros::E_CONTROLLER_DIGITAL_R2) == 1;
        const bool drive = connected && !(up && down);
        const int l = drive ? stick(pros::E_CONTROLLER_ANALOG_LEFT_Y) : 0;
        const int r = drive ? stick(pros::E_CONTROLLER_ANALOG_RIGHT_Y) : 0;
        const auto out = pto.update(pros::millis(), up, down, positions(), connected);
        if (!apply(out, l, r)) {
            setClaw(0);
            return;
        }
        if constexpr (cfg::clawVerified) {
            const int l1 = master.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
            setClaw(claw.update(drive, l1));
        }
        pros::delay(10);
    }
    setClaw(0);
    stopDrive();
}

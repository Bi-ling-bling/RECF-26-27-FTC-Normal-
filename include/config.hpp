#pragma once
#include <cstdint>

namespace cfg {
// EXAMPLES ONLY. Verify every port, sign, shift time and the lift's mechanical
// support before enabling outputs. Never rely on motor hold through an open PTO.
constexpr bool hardwareVerified = false;
constexpr bool runDemoAuton = false;
// Optional timed raise after reaching the demo target.
// Leave at zero until travel and load retention have been checked on the robot.
constexpr std::uint32_t demoLiftMs = 0;
constexpr std::int8_t left[]  = {1, 2, 3, 4};      // 4th motor shifts
constexpr std::int8_t right[] = {-5, -6, -7, -8};  // negative reverses a motor
// Driver tank sticks, in PROS command units. Higher gain softens the middle.
constexpr int driveDeadband = 5, driveMinOutput = 6;
constexpr float driveCurveGain = 1.010f;

constexpr char piston = 'A';
constexpr bool liftValveLevel = true;
constexpr int leftRaiseSign = 1, rightRaiseSign = 1; // relative to drive forward
constexpr int upPower = 70; // 0..127
// Start fully closed. These limits use motor degrees, before external gearing.
constexpr int closeRpm = 100;
constexpr double closedTolerance = 4, maxMismatch = 30;
constexpr std::uint32_t closeTimeoutMs = 4000;
constexpr std::uint32_t stopMs = 100, shiftMs = 250;

// Independent 11 W ratchet claw. Verify its free-running direction first.
constexpr bool clawVerified = false;
constexpr std::int8_t clawPort = 12; // negate if required by the motor mounting
constexpr int clawPower = 50; // 1..127 in the ratchet's permitted direction
static_assert(clawPower > 0 && clawPower <= 127);

// Two direct-drive V5 Rotation sensors. Reverse a sensor with a negative port.
constexpr std::int8_t vertical = 9, horizontal = 10, imu = 11;
constexpr float trackerDiameter = 2.125f; // inches
constexpr float verticalOffset = -2.0f;   // left of center is negative
constexpr float horizontalOffset = -3.0f; // behind center is negative
constexpr float trackWidth = 12.0f, wheelDiameter = 3.25f;
constexpr float wheelRpm = 450.0f; // after gearing, assuming blue cartridges
constexpr float horizontalDrift = 2.0f;
}

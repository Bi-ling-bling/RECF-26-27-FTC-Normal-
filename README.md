# V5 tank drive, DR4B and ratchet claw

This starter uses PROS 4.2.3 and LemLib 0.5.6. **Motion is disabled by default.**
Review [the hardware configuration](include/config.hpp) before setting `hardwareVerified` to true.

| Control | Action |
| --- | --- |
| Left and right Y | Tank drive with four motors per side in drive gear or three in lift gear |
| Hold L1 | Run the independent 11 W claw in its permitted direction. Release to stop power. |
| Hold R1 | Shift one motor per side to the lift and raise it |
| Release R1 | Stop raising and hold position with the PTO engaged |
| Tap R2 | Automatically return to the starting encoder positions, then shift back to eight-motor drive |
| Tap R2 again while returning | Cancel the return and hold the lift |
| Both lift buttons or controller loss | Cancel motion and keep the current gear |

## Tank drive response

Both Y sticks use the same LemLib exponential curve in six- and eight-motor drive.
The medium setting maps inputs 32, 64, 95 and 127 to commands 16, 37, 71 and 127.
Reverse mirrors forward. Inputs from -5 through 5 give zero to prevent stick drift.
Tune `driveCurveGain` in `include/config.hpp` from its starting value of 1.010.
Moving it closer to 1.0 gives a more linear response. Autonomous motion is unaffected.

## Ratchet claw

The example assumes a one-way ratchet and uses smart port 12. With the robot
powered off, confirm the port and the permitted direction. Set the sign of
`clawPort` to match the mounting and verify `clawPower` in `include/config.hpp`.
Both `clawVerified` and `hardwareVerified` must be true to operate the claw.
The code leaves the motor cartridge setting unchanged. Test unloaded and release
L1 before a hard stop. No reverse command or automatic release is configured.

Release L1 before the first press and after reconnecting the controller.
Pressing both lift buttons also stops the claw until L1 is released.
The autonomous demo leaves the claw off.

## How the return works

**Start with the DR4B fully closed and mechanically supported.** There is no separate
lift sensor. After a 100 ms stop and 250 ms gear shift, the code records the two
shared motors' encoder positions just before raising. It uses these readings for
the entire lift cycle, including additional R1 presses. R2 in drive gear does nothing.

A single R2 press returns each motor to its own recorded angle at up to 100 RPM.
The six fixed drive motors remain available until the shift. When both readings
are within 4 motor degrees of the targets, all motors stop. Both readings must
stay in range for 100 ms before the piston disengages. After another 250 ms, all
eight drive motors can respond again. Center the sticks for shifts. Holding R1
during a return cancels it and starts raising again after the reversal pause.

These are **estimated** closed positions. Gear slip, missed engagement, backlash,
or starting partially raised can cause a false return. Add a bottom limit switch
for direct closure confirmation. Verify the timing, signs, return RPM and motor
degree tolerances in [config.hpp](include/config.hpp) before enabling outputs.

A return timeout (4 seconds), invalid encoder reading, excessive travel below the
target, more than 30 motor degrees of disagreement, or drift outside tolerance
during the stop produces a lift fault. The code stops driving, requests motor
hold and keeps the PTO engaged. Support the mechanism, correct the problem and
fully close the lift before restarting. Motor hold can heat the motors and cannot
be relied on during disable or power loss. Restarting selects drive gear.

## Hardware checks

- **Support the lift mechanically before testing.** Once disconnected, the PTO motors
  cannot hold up the DR4B. Verify independent load retention with the robot unpowered.
  Keep clear of the linkage. There is no upper limit switch. Release R1 before the
  upper stop. Shift timing is open loop.
- The example assumes four 11 W motors per side, blue cartridges, one shifting motor
  last in each array, and a single solenoid on A. Confirm that shifting fully disconnects
  those two motors from the wheels. Set signed drive ports for forward motion, then set
  each raise sign relative to drive forward so the two motors work together.
  Check valve polarity, shift times and power with the wheels elevated and lift unloaded.
- Measure drive track width, wheel diameter, geared wheel RPM and both tracking offsets
  in inches where applicable. Keep the robot still during IMU calibration. The vertical
  tracker measures forward travel and the horizontal tracker measures rightward travel.
  With the robot at heading zero, pushing forward should increase Y and pushing right
  should increase X. Flip sensor port signs as needed. A turn in place should change
  heading with little translation. Tune the LemLib controllers in [main.cpp](src/main.cpp).
- Autonomous is separately gated by `runDemoAuton`. It sets pose (0,0,0), targets
  (0,12) inches at speed up to 45/127 and times out after 2 seconds. With working
  sensors and final position within 1.5 inches, optional `demoLiftMs` gives a timed
  raise. Zero skips it. Keep the pulse disabled until travel limits are known.
  A completed pulse leaves the PTO in lift gear. The demo skips eight-motor motion
  when lift gear is already selected. Never start a LemLib chassis motion in lift gear.

## Build

In a Bash shell with curl, unzip, sha256sum, GNU Make, host g++ and Arm GNU
Embedded GCC on PATH (tested with xPack 13.3.1), run from the checkout:

```sh
./tools/setup.sh
make test
make -j3
```

Setup verifies release archives and fills missing SDK files only. The host tests
exercise [PTO sequencing](include/pto.hpp) and [claw controls](include/claw.hpp). The V5 build produces hot and cold
packages under `bin/`. Upload from a USB-connected computer using the PROS CLI
or extension. No running cloud service is required.

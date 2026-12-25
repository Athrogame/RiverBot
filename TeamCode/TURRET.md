# River Bot turret setup

Use **River Drive Test** with gamepad 1. The existing **Nebula Teleop** still runs a separate test motor when A is held. The turret uses two continuous-rotation Axons with two independent analog feedback inputs.

## Controls

- With the robot stationary, turret physically aligned to the forward mark and cables in their neutral routing, press Y once after START. This records zero. It does not move or mechanically home the turret. A second Y press cannot redefine forward. Recheck the physical mark every run because shaft revolutions are lost across restarts.
- Tap and release one D-pad direction per move. Up selects forward (0°), left +90°, right −90°, and down the available +180° or −180° target. Directions follow the robot chassis. An unavailable preset cancels any ongoing move without substituting an angle.
- B cancels the move and stops the drive. Release B, center the sticks, then release and tap a direction again. STOP ends the OpMode. A still changes only the drive limit.
- Both servos receive zero power inside 2° of the target. There is no active holding torque or automatic firing. Use a new tap to correct drift.

## Hardware map and calibration

All settings are in `subsystems/Turret.java`. The default build displays readings and commands zero turret power. Verify both servos are programmed for continuous rotation before configuring them in FTC.

| Device | Suggested hardware name |
| --- | --- |
| First CR servo | turret1 |
| Second CR servo | turret2 |
| First analog input | turretEncoder1 |
| Second analog input | turretEncoder2 |

The drive still needs the four motors and Pinpoint configured in MecanumDrive. Use a secure test stand, keep the shooter unloaded and keep hands outside the mechanism. Check direction and travel with your team before enabling coupled motion. Do not force the geared assembly by hand.

1. Verify each feedback wire and its voltage range per shaft turn. SPAN_1 and SPAN_2 currently assume a zero-based 3.3 V range. A disconnected wire can look like a valid voltage. Verify the signals change reliably on an independent bench setup.
2. Measure the signed number of encoder turns per turret revolution. For a simple gear train the magnitude is turret gear teeth divided by servo pinion teeth. Include any other reduction stages. Use a positive sign when unwrapped feedback increases as the turret turns left, negative when it decreases. This is independent of the power sign. Enter the results in RATIO_1 and RATIO_2. You do not need a full turret revolution. For example, a known 90° left rotation gives four times the signed shaft-turn readings shown after zeroing. A 45° left reference uses eight times the readings. Use a fixture or known gearing if the mechanism cannot be moved freely.
3. Verify each motor direction independently with the drive gears disengaged. Set POWER_SIGN_1 and POWER_SIGN_2 to +1 or −1 so the pair would both drive the turret left for a positive request. Never assume they are mirrored. Verify neutral does not creep and both servos are mechanically synchronized.
4. Express the cable-safe range from forward in turret degrees. RIGHT_LIMIT_DEG is negative and LEFT_LIMIT_DEG is positive. Leave stopping and wiring clearance inside the physical range. Keep rear blocked unless at least one safe limit reaches 180° from forward. A free-spinning servo by itself does not establish clearance.
5. Rebuild after changing constants. Start from the verified forward mark. Verify low-speed movement, both feedback readings, stopping distance and cancellation before using the turret while driving. MAX_POWER and KP in TurretController are initial tuning values. Recheck backlash, supply voltage and total servo load on hardware. The drive current readout only covers the four drive motors.

## How it works

TurretPad reads one press. TurretController counts signed wraps on both encoder shafts, converts turns into turret degrees and checks that the two estimates agree. It sends bounded proportional power to Turret until the angle reaches the tolerance. It never takes a shortcut across the travel boundary. A discrepancy above 5°, implausible feedback, delayed loop, lost progress, reversed motion, timeout or exceeded travel limit stops the controller until restart. These software checks depend on valid calibration and cannot replace mechanical protection.

## Desktop checks

Run from the repository root with a JDK on the path.

```sh
src=TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems
mkdir -p build/turret-tests
javac -d build/turret-tests "$src/TurretPad.java" "$src/TurretController.java" tests/TurretTest.java
java -cp build/turret-tests TurretTest
```

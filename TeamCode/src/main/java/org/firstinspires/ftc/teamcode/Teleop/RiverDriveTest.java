package org.firstinspires.ftc.teamcode.Teleop;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.PowerManager;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.TurretPad;

@TeleOp(name = "River Drive Test", group = "RiverBot")
public class RiverDriveTest extends LinearOpMode {
    private static final double DEADZONE = 0.05;
    private static final PoseVelocity2d STOP = new PoseVelocity2d(new Vector2d(0, 0), 0);

    @Override
    public void runOpMode() throws InterruptedException {
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        PowerManager power = new PowerManager();
        Turret turret = new Turret(hardwareMap);
        TurretPad pad = new TurretPad();
        ElapsedTime loop = new ElapsedTime();
        ElapsedTime display = new ElapsedTime();
        boolean enabled = false;

        try {
            drive.setDrivePowers(STOP);
            telemetry.addLine("Center sticks and release D-pad before START.");
            telemetry.addData("Turret", turret.status());
            telemetry.addLine("D-pad: up forward, left/right side, down rear if calibrated.");
            telemetry.addLine("A changes drive speed. B stops drive and turret.");
            telemetry.update();
            waitForStart();
            gamepad1.aWasPressed(); // discard any presses from INIT
            gamepad1.yWasPressed();
            loop.reset();

            while (opModeIsActive()) {
                double dt = loop.seconds();
                loop.reset();
                power.update(gamepad1.aWasPressed(), dt);

                // Road Runner uses positive forward, left and counterclockwise.
                double forward = deadzone(-gamepad1.left_stick_y);
                double left = deadzone(-gamepad1.left_stick_x);
                double turn = deadzone(-gamepad1.right_stick_x);
                if (gamepad1.b) {
                    enabled = false;
                } else if (forward == 0 && left == 0 && turn == 0) {
                    enabled = true;
                }

                if (enabled) {
                    PoseVelocity2d request = new PoseVelocity2d(new Vector2d(forward, left), turn);
                    drive.setDrivePowers(request, power.getDrivePower());
                } else {
                    drive.setDrivePowers(STOP);
                }

                TurretPad.Direction direction = pad.read(enabled, gamepad1.dpad_up,
                        gamepad1.dpad_right, gamepad1.dpad_left, gamepad1.dpad_down);
                boolean zero = gamepad1.yWasPressed() && forward == 0 && left == 0 && turn == 0;
                turret.update(direction, dt, enabled, zero);

                // Current reads involve the hubs. Sample at 5 Hz instead of every drive loop.
                if (display.seconds() >= 0.2) {
                    display.reset();
                    double amps = drive.leftFront.getCurrent(CurrentUnit.AMPS)
                            + drive.leftBack.getCurrent(CurrentUnit.AMPS)
                            + drive.rightFront.getCurrent(CurrentUnit.AMPS)
                            + drive.rightBack.getCurrent(CurrentUnit.AMPS);
                    telemetry.addData("Drive", enabled ? "Enabled" : "Stopped - release B and center sticks");
                    turret.show(telemetry);
                    telemetry.addData("A mode", power.isShooting() ? "Shot practice (drive only)" : "Normal");
                    telemetry.addData("Drive limit", "%.0f%%", enabled ? 100 * power.getDrivePower() : 0);
                    telemetry.addData("Battery", "%.2f V", drive.voltageSensor.getVoltage());
                    telemetry.addData("Four drive motors", "%.2f A", amps);
                    telemetry.update();
                }
            }
        } finally {
            try {
                drive.setDrivePowers(STOP);
            } finally {
                turret.stop();
            }
        }
    }

    private static double deadzone(double value) {
        return Math.abs(value) < DEADZONE ? 0 : value;
    }
}

package org.firstinspires.ftc.teamcode.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.subsystems.LimeLight;

@TeleOp(name="Nebula Teleop")
public class NebulaTeleop extends LinearOpMode {

    private DcMotor test;
    private final LimeLight limeLight = new LimeLight();
    @Override
    public void runOpMode() throws InterruptedException{

        test = hardwareMap.get(DcMotor.class,"test");

        limeLight.HardwareMapSubsystem(hardwareMap);
        limeLight.startLimelight();
        try {
            limeLight.pipeline(1);
            waitForStart();

            while (opModeIsActive()) {
                test.setPower(gamepad1.a ? 1.0 : 0.0);

                double distToCenter = limeLight.get3Ddistance();
                if (distToCenter == Integer.MIN_VALUE) {
                    telemetry.addData("Vision", "No Tag Seen");
                } else {
                    telemetry.addData("3D Straight Dist to Center (in)", "%.2f", distToCenter);
                }
                telemetry.update();
            }
        } finally {
            test.setPower(0);
            limeLight.turnoffLimeLight();
        }
    }
}

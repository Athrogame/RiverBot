package org.firstinspires.ftc.teamcode.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.LimeLight;


@TeleOp(name="Nebula Teleop")
public class NebulaTeleop extends LinearOpMode {
    private final LimeLight limeLight = new LimeLight();
    @Override
    public void runOpMode() throws InterruptedException{

        limeLight.HardwareMapSubsystem(hardwareMap);
        limeLight.startLimelight();
        try {
            limeLight.pipeline(1);
            waitForStart();

            while (opModeIsActive()) {
                double distToCenter = limeLight.get3Ddistance();
                if (distToCenter == Integer.MIN_VALUE) {
                    telemetry.addData("Vision", "No Tag Seen");
                } else {
                    telemetry.addData("3D Straight Dist to Center (in)", "%.2f", distToCenter);
                }
                telemetry.update();
            }
        } finally {
            limeLight.turnoffLimeLight();
        }
    }
}

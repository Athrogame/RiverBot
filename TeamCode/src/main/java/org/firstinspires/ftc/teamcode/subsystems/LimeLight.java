package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

public class LimeLight {
    private Limelight3A limelight;
    private static final long MAX_STALENESS_MS = 250; // older than this = dont trust it
    private static final long RESEND_SWITCH_MS = 500;
    public static double SHOOTER_LEFT_OF_CENTER_IN = 3.0;

    private int wantedPipeline = -1; // -1 = never picked one
    private long lastSwitchMs = 0;

    public void HardwareMapSubsystem(HardwareMap hardwareMap){
        limelight = hardwareMap.get(Limelight3A.class,"limelight");
    }

    public void pipeline(int pipeline){
        limelight.pipelineSwitch(pipeline);
    }

    private void sendSwitch() {
        if (wantedPipeline < 0) return;
        limelight.pipelineSwitch(wantedPipeline);
        lastSwitchMs = System.currentTimeMillis();
    }

    public void startLimelight(){
        limelight.setPollRateHz(100);
        limelight.start();
    }

    private LLResult freshResult() {
        LLResult result = limelight.getLatestResult();
        if (result == null) {
            return null;
        }
        // pipelineSwitch is one web request w no retry. if it gets lost the limelight stays on
        // pipeline 0 (red's), so blue would aim at red's tags. keep re-sending til it takes.
        // checked BEFORE isValid: stuck on red's pipeline looking at blue tags = every frame invalid,
        // and the old order never re-sent the switch, so blue could stay stuck forever
        if (wantedPipeline >= 0 && result.getPipelineIndex() != wantedPipeline) {
            if (System.currentTimeMillis() - lastSwitchMs > RESEND_SWITCH_MS) sendSwitch();
            return null;
        }
        if (!result.isValid() || result.getStaleness() > MAX_STALENESS_MS) {
            return null;
        }
        return result;
    }

    private Pose3D botpose() {
        LLResult result = freshResult();
        // tags seen but none of them in this pipeline's tag map = the limelight sends an all-zero pose.
        // that used to read as "right at the cluster" (distance 0, junk aim), so count it as no tag
        if (result == null || result.getBotposeTagCount() == 0) {
            return null;
        }
        return result.getBotpose();
    }

    public double get3Ddistance() {
        Pose3D botpose = botpose();
        if (botpose == null) {
            return Integer.MIN_VALUE;
        }

        double xMeters = botpose.getPosition().x;
        double yMeters = botpose.getPosition().y;
        double zMeters = botpose.getPosition().z;

        return Math.sqrt(
                xMeters * xMeters + yMeters * yMeters + zMeters * zMeters
        ) * 39.3701;
    }

    public void turnoffLimeLight(){
        limelight.stop();
    }
}

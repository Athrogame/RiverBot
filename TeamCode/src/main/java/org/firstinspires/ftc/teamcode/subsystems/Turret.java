package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Two continuous-rotation Axons driving the same turret, each with analog feedback. */
public final class Turret {
    // Change these names to match the Driver Station configuration.
    private static final String SERVO_1 = "turret1", SERVO_2 = "turret2";
    private static final String SENSOR_1 = "turretEncoder1", SENSOR_2 = "turretEncoder2";

    // Verify the feedback voltage span per turn on each channel before enabling motion.
    private static final double SPAN_1 = 3.3, SPAN_2 = 3.3;
    // Signed change in measured shaft turns for a 90-degree LEFT turn, multiplied by four.
    private static final double RATIO_1 = 0, RATIO_2 = 0;
    // Set each to +1 or -1 so positive controller power turns the turret LEFT.
    private static final int POWER_SIGN_1 = 0, POWER_SIGN_2 = 0;
    // Measure from forward. Leave stopping clearance for wiring and mechanism on both sides.
    private static final double RIGHT_LIMIT_DEG = 0, LEFT_LIMIT_DEG = 0;

    private final CRServo first, second;
    private final AnalogInput sensor1, sensor2;
    private final TurretController control;
    private final boolean connected;
    private double v1, v2;

    public Turret(HardwareMap map) {
        first = map.tryGet(CRServo.class, SERVO_1);
        second = map.tryGet(CRServo.class, SERVO_2);
        stop();
        sensor1 = map.tryGet(AnalogInput.class, SENSOR_1);
        sensor2 = map.tryGet(AnalogInput.class, SENSOR_2);
        connected = first != null && second != null && first != second
                && sensor1 != null && sensor2 != null && sensor1 != sensor2;
        boolean signsKnown = Math.abs(POWER_SIGN_1) == 1 && Math.abs(POWER_SIGN_2) == 1;
        control = new TurretController(signsKnown ? RATIO_1 : 0, signsKnown ? RATIO_2 : 0,
                RIGHT_LIMIT_DEG, LEFT_LIMIT_DEG);
    }

    public void update(TurretPad.Direction request, double dt, boolean enabled, boolean zero) {
        if (!connected) return;
        v1 = sensor1.getVoltage();
        v2 = sensor2.getVoltage();
        double power = control.update(v1 / SPAN_1, v2 / SPAN_2, dt, enabled, zero, request);
        first.setPower(POWER_SIGN_1 * power);
        second.setPower(POWER_SIGN_2 * power);
    }

    public void stop() {
        try {
            if (first != null) first.setPower(0);
        } finally {
            if (second != null) second.setPower(0);
        }
    }

    public String status() {
        if (!connected) return "Disabled - check both CR servos and analog inputs";
        return control.status();
    }

    public void show(Telemetry telemetry) {
        telemetry.addData("Turret", status());
        if (!connected) return;
        telemetry.addData("Axon feedback (V)", "%.3f / %.3f", v1, v2);
        telemetry.addData("Shaft turns", "%.3f / %.3f", control.turns1(), control.turns2());
        if (Double.isFinite(control.angle())) telemetry.addData("Turret deg (+ left)", "%.1f", control.angle());
        if (!control.calibrated()) telemetry.addLine("Turret power locked until calibrated");
    }
}
